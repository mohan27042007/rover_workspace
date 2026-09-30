#!/usr/bin/env python3
import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from geometry_msgs.msg import PoseStamped
import tf_transformations

def main():
    rclpy.init()
    nav = BasicNavigator()

    # --- CONFIGURATION ---
    goal_x = 6.0
    goal_y = 0.0
    # ---------------------

    # 1. Wait for Nav2 (We assume you already did the "Cheat Code" for location)
    print("⏳ Waiting for Nav2 to wake up...")
    nav.waitUntilNav2Active()

    # 2. Send the Goal (No Initial Pose step!)
    print(f"🚀 Sending Robot to x={goal_x}, y={goal_y}")
    
    goal_pose = PoseStamped()
    goal_pose.header.frame_id = 'map'
    goal_pose.header.stamp = nav.get_clock().now().to_msg()
    goal_pose.pose.position.x = goal_x
    goal_pose.pose.position.y = goal_y
    goal_pose.pose.orientation.w = 1.0 # Simple forward orientation

    nav.goToPose(goal_pose)

    # 3. Watch it go
    while not nav.isTaskComplete():
        feedback = nav.getFeedback()
        # We can print feedback here if we want, but let's keep it clean
        pass
    
    print("✅ DESTINATION REACHED!")
    rclpy.shutdown()

if __name__ == '__main__':
    main()
