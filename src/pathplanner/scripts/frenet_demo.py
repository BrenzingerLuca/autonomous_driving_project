#!/usr/bin/env python3
"""
Frenet Optimal Planner Demo
Demonstrates how to use the frenet_optimal_planner with your system.
"""

import rospy
from std_msgs.msg import String
from nav_msgs.msg import Path
from geometry_msgs.msg import Twist
from visualization_msgs.msg import Marker, MarkerArray


def demo_frenet_planner():
    """Demo function showing how to use frenet_optimal_planner."""
    
    print("=== Frenet Optimal Planner Integration Demo ===\n")
    
    print("1. The frenet_optimal_planner has been integrated into your pathplanner package.")
    print("   - It provides advanced trajectory planning using Frenet coordinates")
    print("   - It can handle dynamic obstacles and lane changes")
    print("   - It generates smooth, optimal trajectories in real-time\n")
    
    print("2. New components added:")
    print("   - frenet_planner_adapter.py: Bridges your system with the frenet planner")
    print("   - frenet_planner.launch: Launch file for the frenet planner")
    print("   - Updated pathplanner.launch with frenet option")
    print("   - Updated autonomous_system.launch with frenet option\n")
    
    print("3. How the integration works:")
    print("   a) Adapter converts your pose/twist to odometry format")
    print("   b) Converts detected objects to Autoware DetectedObjectArray format")
    print("   c) Provides reference path from your CSV files")
    print("   d) Frenet planner generates optimal trajectories avoiding obstacles")
    print("   e) Trajectory commands are forwarded to /car_command topic\n")
    
    print("4. Launch commands:")
    print("   # Launch without frenet planner (default)")
    print("   roslaunch system autonomous_system.launch")
    print("")
    print("   # Launch with frenet planner enabled")
    print("   roslaunch system autonomous_system.launch enable_frenet_planner:=true")
    print("")
    print("   # Launch only pathplanner with frenet")
    print("   roslaunch pathplanner pathplanner.launch enable_frenet_planner:=true")
    print("")
    print("   # Launch only frenet planner components")
    print("   roslaunch pathplanner frenet_planner.launch\n")
    
    print("5. Key topics when frenet planner is active:")
    print("   Inputs:")
    print("   - /simulator/ground_truth/odom (generated from your pose/twist)")
    print("   - /lgsvl_utils/ground_truth/objects (generated from detected objects)")
    print("   - /planning/mission_planning/global_path (generated from your CSV path)")
    print("")
    print("   Outputs:")
    print("   - /auto_vehicle_cmd (frenet planner commands)")
    print("   - /car_command (forwarded to your system)")
    print("   - /local_planner/current_trajectory (current trajectory)")
    print("   - /local_planner/next_trajectory (next planned trajectory)")
    print("   - /local_planner/ref_path (reference path visualization)\n")
    
    print("6. Configuration:")
    print("   - Edit pathplanner/launch/frenet_planner.launch to tune parameters")
    print("   - Key parameters: max_speed, max_accel, target_speed, robot_radius")
    print("   - Cost weights: kj (jerk), kt (time), kd (distance), klat (lateral), klon (longitudinal)")
    print("   - Use rqt_reconfigure for real-time parameter tuning\n")
    
    print("7. Visualization:")
    print("   - Path visualization: /path_markers topic (from path_loader)")
    print("   - Trajectory visualization: /local_planner/* topics")
    print("   - Obstacle visualization: converted objects on /lgsvl_utils/ground_truth/objects")
    print("   - Add these topics to RViz for full visualization\n")
    
    print("8. Next steps:")
    print("   - Test the system: roslaunch system autonomous_system.launch enable_frenet_planner:=true")
    print("   - Monitor topics: rostopic list | grep -E '(local_planner|auto_vehicle|car_command)'")
    print("   - Tune parameters for your specific use case")
    print("   - Integrate with your controller module if needed\n")
    
    print("Integration complete! The frenet_optimal_planner is now ready to use.")


if __name__ == '__main__':
    try:
        demo_frenet_planner()
    except KeyboardInterrupt:
        print("\nDemo interrupted by user.")
