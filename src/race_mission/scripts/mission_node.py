#!/usr/bin/env python3
import rospy
from race_mission.runner import main

if __name__ == "__main__":
    rospy.init_node("race_mission")
    result = main()
    if result == 0 and rospy.get_param("~simulation", False) and rospy.get_param("~keep_open", False):
        rospy.loginfo("已降落，关闭 Gazebo 窗口或按 Ctrl+C 结束")
        rospy.spin()
    raise SystemExit(result)
