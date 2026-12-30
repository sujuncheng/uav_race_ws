#!/usr/bin/env python3
"""Isolated ROS fixture. The mission process never imports the scene."""
import json
import math
import os
from pathlib import Path
import time

import cv2
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandTOL, CommandTOLResponse
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2, PointField, Range
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger
from race_mission.scene import Scene
from race_mission.sensors import Frames, height_above_floor
from tf.transformations import quaternion_from_euler, quaternion_matrix

DT = .025


def image(header, matrix, encoding):
    return Image(header=header, height=matrix.shape[0], width=matrix.shape[1], encoding=encoding,
                 is_bigendian=False, step=matrix.strides[0], data=matrix.tobytes())


def cloud(points, start):
    data = np.asarray(points-start, dtype="<f4")
    fields = [PointField(name=axis, offset=i*4, datatype=PointField.FLOAT32, count=1)
              for i, axis in enumerate("xyz")]
    return PointCloud2(header=Header(frame_id="camera_init"), height=1, width=len(data),
                       fields=fields, is_bigendian=False, point_step=12, row_step=12*len(data),
                       data=data.tobytes(), is_dense=True)


class Field:
    def __init__(self):
        if (not rospy.get_param("/use_sim_time", False)
                or os.environ.get("ROS_MASTER_URI") != "http://127.0.0.1:11311"
                or os.environ.get("V9_ISOLATED") != "race"):
            raise RuntimeError("Start only through start_sim.sh")
        self.directory = Path(rospy.get_param("~log_dir"))
        plan = json.loads((self.directory/"scene.json").read_text())
        choice = "layout"
        setup = {choice: plan[choice], "seed": plan["seed"]}
        self.scene = Scene(plan=plan)
        self.origin = np.array([*plan["public"]["start"], 0.])
        self.points = cloud(self.scene.cloud(), self.origin)
        self.pos = np.array([*self.origin, 0.])
        self.vel = np.zeros(4)
        self.command = None
        self.mode = "OFFBOARD"
        self.armed = True
        self.grounded = 0
        self.phase = ""
        self.signal = None
        self.t = 0.
        self.fault = rospy.get_param("~fault", "none")
        self.sitl = rospy.get_param("~sitl", False)
        self.fcu_pose = None
        self.frames = Frames({"field_start": plan["public"]["start"]})
        self.truth = (self.directory/"fixture.jsonl").open("x", buffering=1)
        self.truth.write(json.dumps(dict(scene=setup, snapshot=True, fault=self.fault, sitl=self.sitl))+"\n")

        def pub(topic, typ):
            return rospy.Publisher(topic, typ, queue_size=1)
        if self.sitl:
            self.armed = False
            self.mode = "WAIT"
            self.reading = None
            self.floor_pub = pub("/floor_range", Range)
            self.ranger = rospy.Subscriber("/v9/floor_scan", LaserScan, self._scan, queue_size=1)
            self.pose = rospy.Subscriber("/mavros/local_position/pose", PoseStamped,
                                         lambda m: setattr(self, "fcu_pose", m), queue_size=1)
            self.speed = rospy.Subscriber("/mavros/local_position/velocity_local", TwistStamped,
                                          self._measured_speed, queue_size=1)
            self.state = rospy.Subscriber("/mavros/state", State, self._state, queue_size=1)
        else:
            self.clock = pub("/clock", Clock)
            self.state = pub("/mavros/state", State)
            self.pose = pub("/mavros/local_position/pose", PoseStamped)
            self.speed = pub("/mavros/local_position/velocity_local", TwistStamped)
            self.land = rospy.Service("/mavros/cmd/land", CommandTOL, self._land)
            self.goal = rospy.Subscriber("/mavros/setpoint_raw/local", PositionTarget,
                                         lambda m: setattr(self, "command", m), queue_size=1)
        self.info = pub("/usb_cam/camera_info", CameraInfo)
        self.color = pub("/usb_cam/image_raw", Image)
        self.lidar = pub("/cloud_registered", PointCloud2)
        self.depth = pub("/camera/depth/image_raw", Image)
        self.status = rospy.Subscriber("/race/phase", String,
                                       lambda m: setattr(self, "phase", m.data), queue_size=1)
        self.start = rospy.ServiceProxy("/race/start", Trigger)
        self.abort = rospy.ServiceProxy("/race/abort", Trigger)
        self.interrupted = False

    def _scan(self, scan):
        # The lower edge of a gate temporarily masks the centre ray. In a
        # flat arena the furthest coherent returns still measure the floor.
        pose = self.fcu_pose
        if pose is None:
            return
        q = pose.pose.orientation
        up = quaternion_matrix([q.x, q.y, q.z, q.w])[2, :3]
        if up[2] < .85:
            return
        distances = []
        for i, r in enumerate(scan.ranges):
            if scan.range_min < r < scan.range_max:
                a = scan.angle_min+i*scan.angle_increment
                distances.append(r*(math.cos(a)-math.sin(a)*up[0]/up[2]))
        if len(distances) < 3:
            return
        distances.sort()
        # Robust against a single long outlier. No layout or model state is read.
        distance = float(distances[-2])
        if min(distance-distances[-3], distances[-1]-distance) > .012:
            return
        self.reading = Range(header=scan.header, radiation_type=Range.INFRARED,
                             field_of_view=.88, min_range=scan.range_min,
                             max_range=scan.range_max, range=distance)
        self.floor_pub.publish(self.reading)

    def _measured_speed(self, msg):
        v = msg.twist.linear
        self.vel[:] = v.x, v.y, v.z, msg.twist.angular.z

    def _state(self, msg):
        self.mode, self.armed = msg.mode, msg.armed

    def _tilt(self, bgr, K, depth=None):
        """Reproject ideal level-camera rays by the measured roll and pitch."""
        level = self.frames.camera(self.pos[:3], quaternion_from_euler(0, 0, self.pos[3]))
        tilted = self.frames.camera(self.pos[:3], self.q)
        transform = tilted[:3, :3].T @ level[:3, :3]
        H = K @ transform @ np.linalg.inv(K)
        h, w = bgr.shape[:2]
        bgr = cv2.warpPerspective(bgr, H, (w, h), borderValue=(175, 175, 175))
        if depth is not None:
            # Optical Z must rotate too. Homography denominator equals Z'/Z.
            scale = H[2, 0]*np.arange(w) + H[2, 1]*np.arange(h)[:, None] + H[2, 2]
            depth = cv2.warpPerspective(depth*scale.astype(np.float32), H, (w, h),
                                        flags=cv2.INTER_NEAREST)
        return bgr, depth

    def _land(self, _):
        self.mode = "AUTO.LAND"
        return CommandTOLResponse(success=True, result=0)

    def dynamics(self):
        cmd = self.command
        velocity = np.zeros(4)
        if self.mode == "AUTO.LAND":
            velocity[2] = -.36
        elif self.mode == "OFFBOARD" and cmd and cmd.type_mask & PositionTarget.IGNORE_PX:
            if self.t-cmd.header.stamp.to_sec() <= .20:
                v = cmd.velocity
                velocity[:] = v.x, v.y, v.z, cmd.yaw_rate
        self.vel += .36*(velocity-self.vel)
        self.pos += self.vel*DT
        if self.pos[2] <= 0.:
            self.pos[2] = self.vel[2] = 0.
            if self.mode == "AUTO.LAND":
                self.grounded += 1
                if self.grounded >= 12:
                    self.armed = False

    def navigation(self, now):
        h = Header(stamp=now, frame_id="map")
        msg = PoseStamped(header=h)
        p = msg.pose.position
        p.x, p.y, p.z = self.pos[:3] - self.origin
        msg.pose.orientation.z = math.sin(self.pos[3]/2)
        msg.pose.orientation.w = math.cos(self.pos[3]/2)
        speed = TwistStamped(header=h)
        v = speed.twist.linear
        v.x, v.y, v.z = self.vel[:3]
        self.pose.publish(msg)
        self.speed.publish(speed)
        self.state.publish(State(header=h, connected=True, armed=self.armed, mode=self.mode))

    def camera(self, now, elapsed):
        h = Header(stamp=now, frame_id="camera_optical_frame")
        bgr, K, depth = self.scene.render(elapsed, self.pos)
        if self.sitl:
            bgr, depth = self._tilt(bgr, K, depth)
        self.depth.publish(image(h, depth, "32FC1"))
        self.points.header.stamp = now
        self.lidar.publish(self.points)
        self.info.publish(CameraInfo(header=h, height=bgr.shape[0], width=bgr.shape[1],
                                     distortion_model="plumb_bob", K=K.flatten().tolist()))
        self.color.publish(image(h, bgr, "bgr8"))

    def run(self):
        n = 0
        while not rospy.is_shutdown():
            started = time.monotonic()
            if self.sitl:
                feedback = self.fcu_pose
                if feedback is None or feedback.header.stamp.to_sec() <= self.t:
                    time.sleep(.005)
                    continue
                now = feedback.header.stamp
                self.t = now.to_sec()
                p, q = feedback.pose.position, feedback.pose.orientation
                self.q = [q.x, q.y, q.z, q.w]
                height = height_above_floor(self.reading, self.q, .013, self.t, (0.09, 0., -.042))
                if height is None:
                    rospy.logwarn_throttle(3., "Waiting for simulated floor range: %s", self.reading)
                    continue
                self.pos[:] = self.frames.field_pose([p.x, p.y, height], self.q)
            else:
                self.t = 1. + n*DT
                now = rospy.Time.from_sec(self.t)
                self.clock.publish(Clock(clock=now))
            if self.phase == "READY" and self.signal is None:
                reply = self.start()
                if reply.success:
                    self.signal = float(reply.message)
            elapsed = self.t-self.signal if self.signal else 0.
            if elapsed > 5. and self.fault == "abort" and not self.interrupted:
                self.abort()
                self.interrupted = True
            if elapsed > 5. and self.fault == "takeover":
                self.mode = "POSCTL"
            if not self.sitl:
                self.dynamics()
            if not self.sitl:
                self.navigation(now)
            if (not n or self.t-last_camera >= .119) and (self.fault != "camera" or elapsed < 5.):
                self.camera(now, elapsed)
                last_camera = self.t
            if self.signal:
                self.truth.write(json.dumps(dict(t=self.t, elapsed=elapsed, pose=list(self.pos),
                                                 mode=self.mode, armed=self.armed))+"\n")
            n += 1
            if not self.sitl:
                time.sleep(max(0., DT - (time.monotonic()-started)))


if __name__ == "__main__":
    cv2.setNumThreads(2)
    rospy.init_node("race_test_field")
    Field().run()
