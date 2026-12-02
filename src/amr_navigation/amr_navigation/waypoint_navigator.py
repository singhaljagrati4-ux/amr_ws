#!/usr/bin/env python3
"""
Sequential Waypoint Navigator Node for AMR.
Allows giving multiple navigation goals at a single time.
Robot navigates to the 1st goal, then 2nd, then 3rd sequentially.
"""

import argparse
import json
import math
import sys
import time
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def yaw_to_quaternion(yaw_rad: float):
    return {
        'x': 0.0,
        'y': 0.0,
        'z': math.sin(yaw_rad / 2.0),
        'w': math.cos(yaw_rad / 2.0)
    }


def create_pose_stamped(navigator: BasicNavigator, x: float, y: float, yaw: float = 0.0, frame_id: str = 'map') -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = 0.0

    q = yaw_to_quaternion(yaw)
    pose.pose.orientation.x = q['x']
    pose.pose.orientation.y = q['y']
    pose.pose.orientation.z = q['z']
    pose.pose.orientation.w = q['w']
    return pose


def parse_poses_arg(arg_str: str):
    """
    Parses poses from JSON string format, e.g.:
    "[[1.0, 2.0, 0.0], [3.5, 1.2, 1.57]]"
    or
    "[{\"x\": 1.0, \"y\": 2.0, \"yaw\": 0.0}, ...]"
    """
    try:
        data = json.loads(arg_str)
        waypoints = []
        for item in data:
            if isinstance(item, (list, tuple)):
                x = item[0]
                y = item[1]
                yaw = item[2] if len(item) > 2 else 0.0
                label = item[3] if len(item) > 3 else f"WP{len(waypoints)+1}"
                waypoints.append({'x': float(x), 'y': float(y), 'yaw': float(yaw), 'label': str(label)})
            elif isinstance(item, dict):
                x = item.get('x', 0.0)
                y = item.get('y', 0.0)
                yaw = item.get('yaw', 0.0)
                label = item.get('label', f"WP{len(waypoints)+1}")
                waypoints.append({'x': float(x), 'y': float(y), 'yaw': float(yaw), 'label': str(label)})
        return waypoints
    except Exception as e:
        print(f"[ERROR] Failed to parse poses JSON: {e}")
        return []


def run_mission(waypoints, loop=False, loop_count=1, dwell_time=1.0):
    if not waypoints:
        print("[WARN] No waypoints provided. Exiting.")
        return

    rclpy.init()
    navigator = BasicNavigator()

    print("\n" + "="*60)
    print("📍 AMR SEQUENTIAL WAYPOINT MISSION")
    print("="*60)
    for idx, wp in enumerate(waypoints, 1):
        print(f"  {idx}. {wp.get('label', f'Goal {idx}')}: (x={wp['x']:.2f}, y={wp['y']:.2f}, yaw={wp['yaw']:.2f} rad / {math.degrees(wp['yaw']):.1f}°)")
    loop_desc = "INFINITE" if loop else (f"{loop_count} CYCLES" if loop_count > 1 else "SINGLE RUN")
    print(f"  Loop mode: {loop_desc}")
    print(f"  Hold time at each waypoint: {dwell_time:.1f} seconds")
    print("="*60 + "\n")

    print("[INFO] Waiting for Nav2 to become active...")
    navigator.waitUntilNav2Active()
    print("[INFO] Nav2 is active and ready.")

    cycle = 0
    try:
        while rclpy.ok():
            cycle += 1
            if cycle > 1:
                print(f"\n🔁 Starting Cycle #{cycle}...\n")

            for idx, wp in enumerate(waypoints, 1):
                label = wp.get('label', f"Goal {idx}")
                goal_pose = create_pose_stamped(navigator, wp['x'], wp['y'], wp['yaw'])

                print(f"\n🚀 [{idx}/{len(waypoints)}] Navigating to {label}: x={wp['x']:.2f}, y={wp['y']:.2f}...")
                navigator.goToPose(goal_pose)

                while not navigator.isTaskComplete():
                    feedback = navigator.getFeedback()
                    if feedback:
                        rem_dist = feedback.distance_remaining
                        print(f"\r   Distance to {label}: {rem_dist:.2f} m", end="", flush=True)
                    time.sleep(0.5)

                result = navigator.getResult()
                print()
                if result == TaskResult.SUCCEEDED:
                    print(f"   ✓ Successfully reached {label}!")
                elif result == TaskResult.CANCELED:
                    print(f"   ⚠️ Goal {label} was canceled.")
                    return
                elif result == TaskResult.FAILED:
                    print(f"   ✕ Navigation to {label} failed.")
                    return

                # Pause at waypoint according to dwell_time
                if dwell_time > 0:
                    print(f"   [HOLD] Holding at {label} for {dwell_time:.1f}s...")
                    time.sleep(dwell_time)

            print(f"\n🎉 Cycle #{cycle} ({len(waypoints)} waypoints) completed successfully!")
            if not loop and cycle >= loop_count:
                print(f"Mission finished ({loop_count} cycles completed).")
                break

    except KeyboardInterrupt:
        print("\n[INFO] Mission cancelled by user. Stopping robot...")
        navigator.cancelTask()
    finally:
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description="Sequential Waypoint Navigator for AMR")
    parser.add_argument('--poses', type=str, default=None,
                        help='JSON string with poses: "[[x1,y1,yaw1], [x2,y2,yaw2], ...]"')
    parser.add_argument('--file', type=str, default=None,
                        help='Path to JSON/YAML file containing waypoint list')
    parser.add_argument('--loop', action='store_true',
                        help='Continuously loop through the waypoints indefinitely')
    parser.add_argument('--loop-count', type=int, default=1,
                        help='Number of cycles to run (default: 1)')
    parser.add_argument('--hold', '--dwell', type=float, default=1.0, dest='dwell_time',
                        help='Hold/pause duration in seconds at each reached waypoint (default: 1.0s)')
    parser.add_argument('--interactive', action='store_true',
                        help='Prompt interactively in terminal for waypoint coordinates')

    args = parser.parse_args()

    waypoints = []
    if args.file:
        with open(args.file, 'r') as f:
            content = f.read()
            waypoints = parse_poses_arg(content)
    elif args.poses:
        waypoints = parse_poses_arg(args.poses)
    elif args.interactive:
        print("Enter waypoints one by one. Press Enter with empty X to start.")
        idx = 1
        while True:
            raw_x = input(f"Waypoint {idx} - X (m) [blank to finish]: ").strip()
            if not raw_x:
                break
            try:
                x = float(raw_x)
                y = float(input(f"Waypoint {idx} - Y (m): ").strip())
                yaw_deg = input(f"Waypoint {idx} - Heading in degrees [default 0]: ").strip()
                yaw = math.radians(float(yaw_deg)) if yaw_deg else 0.0
                label = input(f"Waypoint {idx} - Label [default WP{idx}]: ").strip() or f"WP{idx}"
                waypoints.append({'x': x, 'y': y, 'yaw': yaw, 'label': label})
                idx += 1
            except ValueError:
                print("Invalid number, please retry.")
    else:
        print("Usage examples:")
        print('  ros2 run amr_navigation waypoint_navigator --poses "[[1.0, 2.0, 0.0], [3.0, 1.5, 1.57], [0.0, 0.0, 0.0]]"')
        print('  ros2 run amr_navigation waypoint_navigator --interactive')
        print('  ros2 run amr_navigation waypoint_navigator --file ~/amr_ws/waypoints.json --loop')
        return

    if not waypoints:
        print("[ERROR] No valid waypoints found.")
        return

    run_mission(waypoints, loop=args.loop, loop_count=args.loop_count, dwell_time=args.dwell_time)


if __name__ == '__main__':
    main()
