#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped

from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
    DurabilityPolicy,
)

import yaml
import os
import threading


class PathRecorder(Node):
    def __init__(self):
        super().__init__('path_recorder')

        # QoS：必须是 VOLATILE 才能接收 RViz 的 Publish Point
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.subscription = self.create_subscription(
            PointStamped,
            '/clicked_point',
            self.point_callback,
            qos_profile
        )

        self.current_path = []

        self.get_logger().info('路径记录器已启动')
        self.get_logger().info('请在 RViz 中使用 "Publish Point" 点击路径点')
        self.get_logger().info('完成后回到终端按 Enter 保存')

    def point_callback(self, msg: PointStamped):
        self.get_logger().info('>>> 收到点击点 <<<')

        self.current_path.append({
            'x': msg.point.x,
            'y': msg.point.y
        })

        self.get_logger().info(
            f'已记录点位: x={msg.point.x:.2f}, y={msg.point.y:.2f}'
        )

    def save_path(self, room_name: str, file_path: str):
        data = {}

        if os.path.exists(file_path):
            with open(file_path, 'r') as f:
                data = yaml.safe_load(f) or {}

        path_with_orientation = []
        for point in self.current_path:
            path_with_orientation.append({
                'x': point['x'],
                'y': point['y'],
                'z': 0.0,
                'w': 1.0
            })

        data[room_name] = path_with_orientation

        with open(file_path, 'w') as f:
            yaml.dump(data, f, default_flow_style=False, allow_unicode=True)

        self.get_logger().info(
            f"路径已保存到 {file_path}，房间名：{room_name}，共 {len(self.current_path)} 个点"
        )


def main(args=None):
    rclpy.init(args=args)

    path_recorder = PathRecorder()

    # spin 放到线程里，主线程用于 input()
    spin_thread = threading.Thread(
        target=rclpy.spin,
        args=(path_recorder,),
        daemon=True
    )
    spin_thread.start()

    maps_dir = os.path.expanduser('~/ros2_ws/src/my_voice_controller/maps')
    os.makedirs(maps_dir, exist_ok=True)
    file_path = os.path.join(maps_dir, 'cleaning_paths.yaml')

    try:
        input("你可以开始在 RViz 中点击路径点了，完成后按 Enter\n")
        room_name = input("请输入房间名（如：客厅）：").strip()

        if room_name and path_recorder.current_path:
            path_recorder.save_path(room_name, file_path)
        else:
            path_recorder.get_logger().warn(
                "未输入房间名或没有记录任何点，未保存"
            )

    except (KeyboardInterrupt, EOFError):
        path_recorder.get_logger().info('程序被中断')

    finally:
        rclpy.shutdown()
        spin_thread.join()


if __name__ == '__main__':
    main()

