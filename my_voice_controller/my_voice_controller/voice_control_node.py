#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from nav2_msgs.action import NavigateToPose

import yaml
import os
import threading
import time
import queue
import speech_recognition as sr
from ament_index_python.packages import get_package_share_directory


class VoiceControlNode(Node):

    def __init__(self):
        super().__init__('voice_control_node')

        # ========== 语音识别 ==========
        self.get_logger().info("正在初始化谷歌在线语音识别...")
        self.recognizer = sr.Recognizer()
        self.mic = sr.Microphone()
        self.recognizer.dynamic_energy_threshold = True
        self.get_logger().info("语音识别器已就绪。")

        self.command_queue = queue.Queue()

        # ========== 固定导航点 ==========
        self.locations = {
            '厨房': [7.0, -3.1, 0.0, 1.0],
            '客厅': [5.2, -0.26, 0.0, 1.0],
            '卧室': [-6.28, -0.08, 0.0, 1.0],
            '餐厅': [5.0, 1.0, 0.0, 1.0],
            '休息室': [-5.8, -3.2, 1.0, 0.0],
            '健身房': [0.2, 2.15, 1.0, 0.0]
        }

        # ========== 清扫路径 ==========
        self.cleaning_paths = {}
        self.load_cleaning_paths()

        # ========== 目标物体映射 ==========
        self.object_map = {
            '椅子': 'chair',
            '杯子': 'cup',
            '瓶子': 'bottle',
            '人': 'person',
            '书': 'book',
            '沙发': 'sofa',
            '床': 'bed',
            '餐桌': 'dining table',
            '电视': 'tv'
        }

        # ========== 状态 ==========
        self.is_cleaning_active = False
        self.current_cleaning_path = []
        self.current_waypoint_index = 0
        self.goal_handle = None

        # ========== Nav2 Action Client ==========
        self.nav_to_pose_client = ActionClient(
            self,
            NavigateToPose,
            'navigate_to_pose'
        )

        # ========== 搜索任务发布 ==========
        self.search_task_publisher = self.create_publisher(
            String,
            'search_task',
            10
        )

        # ========== 语音监听线程 ==========
        self.listen_thread = threading.Thread(target=self.start_listening)
        self.listen_thread.daemon = True
        self.listen_thread.start()

        # ========== 键盘输入线程 ==========
        self.keyboard_thread = threading.Thread(target=self.keyboard_input_loop)
        self.keyboard_thread.daemon = True
        self.keyboard_thread.start()

        # ========== 定时处理指令 ==========
        self.queue_check_timer = self.create_timer(
            0.1,
            self.check_command_queue
        )

        self.get_logger().info("一体化智能语音控制节点已启动，请下达指令。")

    # ======================================================
    # 键盘输入
    # ======================================================
    def keyboard_input_loop(self):
        self.get_logger().info("⌨️ 键盘指令模式已启用（直接输入文字回车）")
        while rclpy.ok():
            try:
                cmd = input(">>> ")
                if cmd.strip():
                    self.command_queue.put(cmd.strip())
            except Exception:
                pass

    # ======================================================
    # 语音监听
    # ======================================================
    def start_listening(self):
        with self.mic as source:
            self.recognizer.adjust_for_ambient_noise(source, duration=1.0)
            self.get_logger().info("麦克风已就绪，请开始说话...")

            while rclpy.ok():
                try:
                    audio = self.recognizer.listen(
                        source,
                        timeout=5,
                        phrase_time_limit=5
                    )
                    self.get_logger().info("正在识别...")
                    text = self.recognizer.recognize_google(
                        audio,
                        language='zh-CN'
                    )
                    if text:
                        self.get_logger().info(f"识别结果: {text}")
                        self.command_queue.put(text)

                except (sr.WaitTimeoutError,
                        sr.UnknownValueError,
                        sr.RequestError):
                    pass
                except Exception as e:
                    self.get_logger().error(f"语音监听错误: {e}")

                time.sleep(0.1)

    # ======================================================
    # 指令处理
    # ======================================================
    def check_command_queue(self):
        try:
            command = self.command_queue.get_nowait()
            self.process_command(command)
        except queue.Empty:
            pass

    def process_command(self, command):
        command = command.strip()
        self.get_logger().info(f'处理指令: "{command}"')

        if '找' in command or '寻找' in command:
            self.handle_search_command(command)
            return

        if any(k in command for k in ['停止', '取消']):
            self.cancel_navigation()
            return

        if '清扫' in command:
            self.handle_clean_command(command)
            return

        self.handle_goto_command(command)

    # ======================================================
    # 搜索指令
    # ======================================================
    def handle_search_command(self, command):
        location = None
        obj_ch = None

        for loc in self.cleaning_paths:
            if loc in command:
                location = loc
                break

        for obj in self.object_map:
            if obj in command:
                obj_ch = obj
                break

        if location is None or obj_ch is None:
            self.get_logger().warn("未能解析搜索指令（请包含房间和物体名称）")
            return

        obj_en = self.object_map[obj_ch]
        msg = String()
        msg.data = f"search:{obj_en}@{location}"
        self.search_task_publisher.publish(msg)
        self.get_logger().info(f"发布搜索任务: 在 {location} 寻找 {obj_en}({obj_ch})")

    # ======================================================
    # 清扫指令
    # ======================================================
    def handle_clean_command(self, command):
        room = None
        for r in self.cleaning_paths:
            if r in command:
                room = r
                break

        if room is None:
            self.get_logger().warn("未找到对应清扫路径")
            return

        self.start_cleaning_task(room)

    def start_cleaning_task(self, room_name):
        if self.is_cleaning_active:
            self.get_logger().warn("已有任务进行中。")
            return

        self.current_cleaning_path = self.cleaning_paths[room_name]
        self.current_waypoint_index = 0
        self.is_cleaning_active = True

        self.get_logger().info(
            f'开始清扫 "{room_name}"，共 {len(self.current_cleaning_path)} 个点'
        )

        self.send_next_waypoint()

    def send_next_waypoint(self):
        if not self.is_cleaning_active:
            return

        if self.current_waypoint_index >= len(self.current_cleaning_path):
            self.get_logger().info("清扫完成！")
            self.is_cleaning_active = False
            return

        wp = self.current_cleaning_path[self.current_waypoint_index]
        pose = [wp['x'], wp['y'], wp['z'], wp['w']]
        name = f"路径点 {self.current_waypoint_index + 1}"

        self.send_single_goal(pose, name, is_waypoint=True)

    # ======================================================
    # 普通导航
    # ======================================================
    def handle_goto_command(self, command):
        loc = None
        for l in self.locations:
            if l in command:
                loc = l
                break

        if loc is None:
            self.get_logger().warn("无法识别目标地点")
            return

        self.send_single_goal(self.locations[loc], loc)

    # ======================================================
    # 发送导航目标
    # ======================================================
    def send_single_goal(self, pose, name, is_waypoint=False):
        if not self.nav_to_pose_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Nav2 不可用")
            return

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = pose[0]
        goal.pose.pose.position.y = pose[1]
        goal.pose.pose.orientation.z = pose[2]
        goal.pose.pose.orientation.w = pose[3]

        self.get_logger().info(f"发送目标: {name}")

        future = self.nav_to_pose_client.send_goal_async(goal)
        future.add_done_callback(
            lambda f: self.goal_response_callback(f, is_waypoint)
        )

    # ======================================================
    # Nav2 回调
    # ======================================================
    def goal_response_callback(self, future, is_waypoint):
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.get_logger().error("目标被拒绝")
            self.is_cleaning_active = False
            return

        result_future = self.goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda f: self.get_result_callback(f, is_waypoint)
        )

    def get_result_callback(self, future, is_waypoint):
        status = future.result().status
        self.goal_handle = None

        if status == 4:
            self.get_logger().info("导航成功")
            if self.is_cleaning_active and is_waypoint:
                self.current_waypoint_index += 1
                self.send_next_waypoint()
        else:
            self.get_logger().warn("导航失败或被取消")
            self.is_cleaning_active = False

    def cancel_navigation(self):
        if self.goal_handle:
            self.goal_handle.cancel_goal_async()
            self.is_cleaning_active = False

    # ======================================================
    # 加载路径（使用 ROS2 包路径）
    # ======================================================
    def load_cleaning_paths(self):
        try:
            package_share = get_package_share_directory('my_voice_controller')
            yaml_path = os.path.join(package_share, 'maps', 'cleaning_paths.yaml')

            if not os.path.exists(yaml_path):
                self.get_logger().warn(f"清扫路径 YAML 文件不存在: {yaml_path}")
                return

            with open(yaml_path, 'r') as f:
                self.cleaning_paths = yaml.safe_load(f) or {}

            self.get_logger().info(f"已加载路径: {list(self.cleaning_paths.keys())}")

        except Exception as e:
            self.get_logger().error(f"加载路径失败: {e}")
            self.cleaning_paths = {}


def main(args=None):
    rclpy.init(args=args)
    node = VoiceControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

