"""Single-round ROS adapter. Only this node publishes mission commands."""
from collections import deque
from datetime import datetime
import json
import math
import os
from pathlib import Path
import threading
import time

import cv2
import rospy
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Bool, String
from mavros_msgs.msg import RCIn
from std_srvs.srv import Trigger, TriggerResponse
from .control import Journal
from .configuration import Settings
from .sensors import Sensors


def stamp():
    return rospy.Time.now().to_sec()


class Round:
    def __init__(self, config, log):
        self.log = log
        self.start = None
        self.sitl = config.get("sitl", False)
        self.interrupted = threading.Event()
        self.sim = rospy.get_param("~simulation", False)
        if self.sim != rospy.get_param("/use_sim_time", False):
            raise ValueError("Clock and execution mode do not match")
        if self.sim and os.environ.get("V9_ISOLATED") != "race":
            raise ValueError("Use start_sim.sh in the isolated network namespace")
        settings = Settings(config, simulation=self.sim)
        if not self.sim and rospy.get_param("/uav_ctrl_node/if_physical", False) is not True:
            raise ValueError("Missing physical uav_ctrl node")
        self.mission = settings.mission
        self.guidance = settings.guidance
        self.signal_channel = settings.channel
        self.sensors = Sensors(config["sensors"], settings.vision)
        self.ctrl = (None, 0.)
        self.ready = (False, 0.)
        self.status = rospy.Publisher("/race/phase", String, queue_size=5, latch=True)
        self.command = rospy.Publisher("/uav_ctrl/cmd_vel", TwistStamped, queue_size=1)
        self.state_sub = rospy.Subscriber("/uav_ctrl/state", String,
                                          lambda m: setattr(self, "ctrl", (m.data, time.monotonic())))
        self.ready_sub = rospy.Subscriber("/uav_ctrl/ready", Bool,
                                          lambda m: setattr(self, "ready", (m.data, time.monotonic())))
        self.last_phase = None
        self.last_stamp = None
        self.land_at = None
        self.landing = None
        self.land_reply = None
        self.entered_control = False
        self.pose = None
        self.last_sample = -1.
        self.lock = threading.Lock()
        self.low = False
        self.last_rc = 0.
        self.stop_srv = rospy.Service("/race/abort", Trigger, self.abort)
        if self.signal_channel:
            self.trigger = rospy.Subscriber("/mavros/rc/in", RCIn, self._rc, queue_size=1)
        else:
            self.start_srv = rospy.Service("/race/start", Trigger, self.begin)
        self.phase("WAIT_START")

    def phase(self, name):
        if self.last_phase != name:
            self.last_phase = name
            self.status.publish(String(data=name))
            rospy.loginfo("[race] %s", name)
            self.log.log("phase", state=name, ros=stamp())

    def _rc(self, msg):
        # Require a fresh low -> high edge. A switch high at initialization
        # is not a referee signal. No RC channel is mapped to motion.
        if self.start is not None or self.signal_channel > len(msg.channels):
            return
        t = msg.header.stamp.to_sec()
        if t <= self.last_rc or not -.05 <= stamp()-t <= .25:
            return
        if t-self.last_rc > .5:
            self.low = False
        self.last_rc = t
        pwm = msg.channels[self.signal_channel-1]
        if 800 <= pwm < 1300:
            self.low = True
        elif self.low and 1700 < pwm <= 2200:
            self.begin(None)

    def begin(self, _):
        # A one-shot signal carries no coordinates or task answers. FCU mode
        # and arming remain under the platform/operator's control.
        with self.lock:
            if self.start is not None or self.interrupted.is_set() or stamp() <= 0:
                return TriggerResponse(False, "Invalid clock or round already started")
            self.start = stamp()
            return TriggerResponse(True, str(self.start))

    def abort(self, _):
        self.interrupted.set()
        return TriggerResponse(True, "Mission stopped, verify controller and pilot authority")

    def active(self):
        return (not self.interrupted.is_set() and self.ready[0]
                and self.ctrl[0] in ("VEL_CTRL", "HOVER") and self.fresh())

    def fresh(self):
        return time.monotonic() - min(self.ready[1], self.ctrl[1]) < .6

    def send(self, goal):
        # During a local abort send one brake command only while still owning
        # VEL_CTRL. After pilot takeover never publish, including zero commands.
        brake = (goal is None and self.entered_control and self.ctrl[0] == "VEL_CTRL"
                 and self.ready[0] and self.fresh())
        if (not self.active() and not brake) or self.land_at is not None:
            return
        vx, vy, vz, rate = self.guidance.velocity(self.pose, goal)
        m = TwistStamped()
        m.header.stamp = rospy.Time.now()
        m.header.frame_id = "map"
        m.twist.linear.x, m.twist.linear.y = self.sensors.to_map_velocity(vx, vy)
        m.twist.linear.z, m.twist.angular.z = vz, rate
        self.command.publish(m)

    def _request_land(self):
        try:
            rospy.wait_for_service("/uav_ctrl/land", timeout=1.)
            if self.active():
                self.land_reply = rospy.ServiceProxy("/uav_ctrl/land", Trigger)().success
            else:
                self.land_reply = False
        except (rospy.ROSException, rospy.ServiceException, OSError):
            self.land_reply = False

    @staticmethod
    def inputs_ok(now, pose, sample):
        return (pose and -.05 <= now-pose[0] < .25 and sample and -.05 <= now-sample[0] < .6
                and (sample[4] is None or -.08 <= now-sample[4] < .75))

    def finish(self, reason):
        ok = reason == "landed"
        if not ok and self.entered_control:
            self.send(None)
        self.phase("COMPLETE" if ok else "STOPPED")
        result = dict(success=ok, reason=reason, state=self.ctrl[0], pose=self.pose,
                      signal=self.start, elapsed=None if self.start is None else stamp()-self.start,
                      liftoff=self.mission.liftoff, simulation=self.sim, sitl=self.sitl,
                      landing=self.landing)
        self.log.finish(**result)
        (rospy.loginfo if ok else rospy.logerr)("[race] %s", result)
        return 0 if ok else 1

    def _wait(self):
        deadline = time.monotonic() + (120 if self.sim else 180)
        while not rospy.is_shutdown() and not self.interrupted.is_set():
            now = stamp()
            if self.start is not None:
                if now < self.start or now-self.start > 30:
                    return "takeoff_timeout"
            if time.monotonic() > deadline:
                return "preflight_timeout"
            if self.ctrl[0] in ("RELEASED", "LINK_LOST", "DISARMED", "LAND_FAILED", "LANDED", "PAUSED"):
                return "controller_"+self.ctrl[0]
            ready = (self.active() and self.ctrl[0] == "HOVER" and self.command.get_num_connections()
                     and self.inputs_ok(now, self.sensors.pose(), self.sensors.sample()))
            if ready:
                self.phase("READY")
                if self.start is not None:
                    if abs(self.sensors.pose()[1][2]) > .10:
                        return "unexpected_start_height"
                    self.log.log("start", ros=self.start)
                    return None
            else:
                self.phase("WAIT_PLATFORM")
            time.sleep(.04)
        return "interrupted"

    def run(self):
        reason = self._wait()
        if reason:
            return self.finish(reason)
        self.last_stamp = stamp()
        self.last_wall = time.monotonic()
        self.waiting_control = self.last_stamp
        while not rospy.is_shutdown():
            now = stamp()
            if self.interrupted.is_set():
                return self.finish("interrupted")
            if now < self.last_stamp or not self.fresh() or time.monotonic()-self.last_wall > 1.:
                return self.finish("controller_or_clock_stale")
            if now-self.last_stamp < .038:
                time.sleep(.003)
                continue
            self.last_stamp, self.last_wall = now, time.monotonic()
            pose, sample = self.sensors.pose(), self.sensors.sample()
            if pose is None or not -.05 <= now-pose[0] < .25:
                return self.finish("stale_pose")
            self.pose = pose[1]
            self.guidance.observe(pose[0], self.pose)
            elapsed = now-self.start
            if self.land_at is None:
                if not self.active() or not self.command.get_num_connections():
                    return self.finish("authority_lost")
                if self.ctrl[0] == "VEL_CTRL":
                    self.entered_control = True
                elif self.entered_control or now-self.waiting_control > 1.:
                    return self.finish("velocity_not_accepted")
                if not self.inputs_ok(now, pose, sample):
                    return self.finish("stale_vision_or_cloud")
            else:
                if self.land_reply is False or self.ctrl[0] in (
                        "RELEASED", "LINK_LOST", "DISARMED", "PAUSED", "LAND_FAILED"):
                    return self.finish("landing_rejected_or_interrupted")
                if (now-self.land_at > 30. or
                        (now-self.land_at > 2. and self.ctrl[0] not in ("LANDING", "LANDED"))):
                    return self.finish("landing_unconfirmed")
            observations = sample[2]
            if elapsed > 120.:
                return self.finish("race_timeout")
            result = self.mission.tick(elapsed, self.pose, observations, sample[3])
            self.phase(result["state"])
            if now-self.last_sample >= .095 or result["events"]:
                self.log.sample(time=elapsed, pose=self.pose, sample_time=sample[0]-self.start,
                                goal=result["goal"], state=result["state"], objects=observations,
                                obstacles=sample[3], controller=self.ctrl[0])
                self.last_sample = now
            for event in result["events"]:
                self.log.log(**event)
            if result["abort"]:
                return self.finish(result["abort"])
            if self.land_at is not None:
                if self.ctrl[0] == "LANDED":
                    inside = math.dist(self.pose[:2], self.mission.finish) + self.mission.gear <= .4
                    if not inside or abs(self.pose[2]) > .09:
                        return self.finish("landing_outside_tolerance")
                    if not self.sensors.stable_landing():
                        return self.finish("landing_unstable")
                    self.landing = "on_pad"

                    return self.finish("landed")
            elif result["land"]:
                self.send(None)
                self.land_at = now
                threading.Thread(target=self._request_land, daemon=True).start()
            elif result["done"]:
                return self.finish("land_not_requested")
            else:
                self.send(result["goal"])
        return self.finish("shutdown")


def main():
    cv2.setNumThreads(2)
    default = Path.home()/".ros"/"race"/datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    log = Journal(rospy.get_param("~log_dir", str(default)))
    rospy.loginfo("[race] logs at %s", log.dir)
    flight = None
    try:
        cfg = rospy.get_param("~")
        (log.dir/"config.json").write_text(json.dumps(cfg, indent=2, ensure_ascii=False))
        flight = Round(cfg, log)
        return flight.run()
    except Exception as exc:
        rospy.logerr("Mission error: %s", exc)
        if flight is not None and flight.entered_control:
            flight.send(None)
        if not log.events.closed:
            log.finish(success=False, reason=str(exc))
        raise
