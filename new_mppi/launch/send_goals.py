#!/usr/bin/env python3
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator

def main():
    rclpy.init()

    # 1. ĐỊNH NGHĨA TỌA ĐỘ ĐÍCH CHO TỪNG ROBOT TẠI ĐÂY (Thay đổi X, Y tùy ý)
    robot_goals = {
        'tb1': {'x': 2.5,  'y': 2.5,  'yaw_w': 0.0},
        'tb2': {'x': 2.5, 'y': -2.5,  'yaw_w': 0.0},
        'tb3': {'x': -2.5,  'y': 2.5, 'yaw_w': 0.0},
        'tb4': {'x': -2.5, 'y': -2.5, 'yaw_w': 0.0},
    }

    navigators = {}

    # 2. Khởi tạo và chờ Nav2 của từng robot sẵn sàng
    for robot_name in robot_goals.keys():
        print(f"Đang kết nối tới Nav2 của {robot_name}...")
        nav = BasicNavigator(namespace=robot_name)
        nav.waitUntilNav2Active()
        navigators[robot_name] = nav

    # 3. Phát lệnh di chuyển đồng loạt
    for robot_name, goal_data in robot_goals.items():
        nav = navigators[robot_name]
        
        goal_pose = PoseStamped()
        goal_pose.header.frame_id = 'map'
        goal_pose.header.stamp = nav.get_clock().now().to_msg()
        goal_pose.pose.position.x = goal_data['x']
        goal_pose.pose.position.y = goal_data['y']
        goal_pose.pose.orientation.w = goal_data['yaw_w']

        print(f"[{robot_name}] Đang di chuyển tới tọa độ ({goal_data['x']}, {goal_data['y']})...")
        nav.goToPose(goal_pose)

    rclpy.shutdown()

if __name__ == '__main__':
    main()
