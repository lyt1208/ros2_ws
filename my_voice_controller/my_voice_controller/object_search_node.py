#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import PoseStamped, PointStamped, Point
from sensor_msgs.msg import Image as ImageMsg, CameraInfo
from std_msgs.msg import String
from nav2_msgs.action import NavigateToPose
from yolo_msgs.msg import DetectionArray

import yaml
import time
import numpy as np

from cv_bridge import CvBridge

import tf2_ros
from tf2_geometry_msgs import do_transform_point
from visualization_msgs.msg import Marker
from ament_index_python.packages import get_package_share_directory
import os


class ObjectSearchNode(Node):

    def __init__(self):
        super().__init__('object_search_node')

        # -------- 状态 --------
        self.state = 'IDLE'
        self.current_task_object = None
        self.current_task_location = None

        # -------- 路径 --------
        self.cleaning_paths = {}
        self.load_cleaning_paths()

        # -------- 相机 / 深度 --------
        self.bridge = CvBridge()
        self.camera_info = None
        self.last_depth_msg = None

        # -------- TF --------
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # -------- 订阅 --------
        self.create_subscription(String, 'search_task', self.task_callback, 10)
        self.create_subscription(DetectionArray, '/yolo/detections', self.detection_callback, 10)
        self.create_subscription(ImageMsg, '/camera/depth/image_raw', self.depth_callback, 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.camera_info_callback, 10)

        # -------- Nav2 --------
        self.nav_to_pose_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.goal_handle = None

        # -------- 路径状态 --------
        self.current_waypoint_index = 0

        # -------- Marker --------
        self.marker_pub = self.create_publisher(Marker, 'detected_objects', 10)

        # -------- Marker ID 管理 --------
        self.marker_id_counter = 0

        self.get_logger().info('✅ Object Search Node ready')

    # ======================================================================
    # 数据加载
    # ======================================================================
    def load_cleaning_paths(self):
        try:
            package_share = get_package_share_directory('my_voice_controller')
            maps_dir = os.path.join(package_share, 'maps')
            yaml_path = os.path.join(maps_dir, 'cleaning_paths.yaml')
            self.get_logger().info(f'Loading cleaning paths from: {yaml_path}')

            with open(yaml_path, 'r') as f:
                self.cleaning_paths = yaml.safe_load(f) or {}

            self.get_logger().info(
                f'Loaded cleaning paths: {list(self.cleaning_paths.keys())}'
            )

        except Exception as e:
            self.get_logger().error(f'Load path failed: {e}')
            self.cleaning_paths = {}

    # ======================================================================
    # 传感器
    # ======================================================================
    def depth_callback(self, msg):
        self.last_depth_msg = msg

    def camera_info_callback(self, msg):
        self.camera_info = msg

    # ======================================================================
    # 任务入口
    # ======================================================================
    def task_callback(self, msg: String):
        if self.state != 'IDLE':
            self.get_logger().warn('Busy')
            return

        try:
            _, content = msg.data.split(':', 1)
            obj, loc = content.split('@', 1)

            self.current_task_object = obj
            self.current_task_location = loc

            if loc not in self.cleaning_paths:
                self.get_logger().error(f'No path for {loc}')
                return

            self.state = 'NAVIGATING'
            self.current_waypoint_index = 0
            self.navigate_along_path()

        except Exception:
            self.get_logger().error('Format error: search:object@location')

    # ======================================================================
    # 导航
    # ======================================================================
    def navigate_along_path(self):
        path = self.cleaning_paths[self.current_task_location]

        if self.current_waypoint_index >= len(path):
            self.get_logger().info('❌ Target not found')
            self.state = 'IDLE'
            return

        wp = path[self.current_waypoint_index]

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = wp['x']
        goal.pose.pose.position.y = wp['y']
        goal.pose.pose.orientation.z = wp['z']
        goal.pose.pose.orientation.w = wp['w']

        self.nav_to_pose_client.wait_for_server()
        future = self.nav_to_pose_client.send_goal_async(goal)
        future.add_done_callback(self.nav_response_cb)

    def nav_response_cb(self, future):
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.state = 'IDLE'
            return
        self.goal_handle.get_result_async().add_done_callback(self.nav_result_cb)

    def nav_result_cb(self, future):
        if future.result().status == 4:
            self.current_waypoint_index += 1
            self.navigate_along_path()
        else:
            self.state = 'IDLE'

    # ======================================================================
    # YOLO + 3D
    # ======================================================================
    def detection_callback(self, msg: DetectionArray):
        if self.state != 'NAVIGATING':
            return

        for det in msg.detections:
            if det.class_name.lower() != self.current_task_object.lower():
                continue

            if not self.camera_info or not self.last_depth_msg:
                return

            # 获取图像坐标
            u = int(det.bbox.center.position.x)
            v = int(det.bbox.center.position.y)

            # 转换为地图坐标
            p = self.get_object_3d_coordinates(u, v)
            if p:
                self.get_logger().info(f'✅ FOUND {self.current_task_object} at {p}')

                # 发布红色 Marker
                self.publish_object_marker(p, self.current_task_object, color='red')

                # 不停止机器人，继续导航
                # self.state = 'IDLE'  # 注释掉

                # 如果只想显示第一个目标，break
                break

    def get_object_3d_coordinates(self, u, v):
        depth = self.bridge.imgmsg_to_cv2(self.last_depth_msg, 'passthrough')
        z = float(depth[v, u])
        if z <= 0:
            return None

        fx, fy = self.camera_info.k[0], self.camera_info.k[4]
        cx, cy = self.camera_info.k[2], self.camera_info.k[5]

        x = (u - cx) * z / fx
        y = (v - cy) * z / fy

        p_cam = PointStamped()
        p_cam.header.frame_id = self.camera_info.header.frame_id
        p_cam.point = Point(x=x, y=y, z=z)

        tf = self.tf_buffer.lookup_transform('map', p_cam.header.frame_id, rclpy.time.Time())
        return do_transform_point(p_cam, tf).point

    # ======================================================================
    # Marker
    # ======================================================================
    def publish_object_marker(self, point: Point, name: str, color='red'):
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = name
        marker.id = self.marker_id_counter
        self.marker_id_counter += 1  # 每次加1，保证 Marker 不覆盖

        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position = point
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 0.25

        # 颜色设置
        if color == 'red':
            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
        else:
            marker.color.r = marker.color.g = marker.color.b = 1.0

        marker.color.a = 1.0
        self.marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = ObjectSearchNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

