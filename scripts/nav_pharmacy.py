#!/usr/bin/env python
# -*- coding: utf-8 -*-

import os
import time
import socket
import json
import threading
import subprocess

import rospy
import actionlib
import dynamic_reconfigure.client  # 导入动态调参库

from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose, Point, Quaternion, Twist, PoseWithCovarianceStamped
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import Odometry
from tf.transformations import quaternion_from_euler
from std_msgs.msg import Int32MultiArray, Bool, Int32, String
from std_srvs.srv import Empty
from math import pi, sqrt


class MoveBaseSquare(object):
    """
    终极融合版：
    TCP 不卡死 + 【AMCL 绝对地图坐标】 + ODOM 合速度 + 坐标镜像反转 + 2秒任务驻留
    【修改】删除 A 窗口中转点，B 窗口 Y 坐标增加 0.2
    【新增】识别区动态收紧停车误差，离开后恢复正常
    【修正】escape_backward 脱困机制：移除危险的 global_localization 调用，
            改为等待 AMCL 粒子自然收敛，避免任务中途定位被彻底重置。
    """
    def __init__(self):
        rospy.init_node('nav_pharmacy', anonymous=False)
        rospy.on_shutdown(self.shutdown)

        # -------------------- 基础成员 --------------------
        self.audio_proc = None
        self.voice_path = "/home/EPRobot/robot_ws/src/pharmacy_pkg/yuyingwenjian/"
        self.fetch_order = ['C', 'A', 'B']   # 取药顺序
        self.qr_wait_timeout = 10.0          # 在识别区最长等待时间
        self.max_move_time = 30.0            # 导航超时时间

        self.count = 9

        self.windows_A = 0
        self.windows_B = 0
        self.windows_C = 0
        self.windows_1234 = 0
        self.windows_count = 0
        self.ram_result = [0, 0, 0, 0, 0]
        self.sample_type = ""

        self.waiting_for_qr = False
        self.qr_received = False

        # -------------------- 裁判系统状态 --------------------
        self.current_speed = 0.0
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_task = "R"

        # 新增 CV1 状态与默认值设置
        self.current_cv1 = "WAIT-0"
        self.current_cv1_wait_seconds = 0
        self.cv1_default_wait_seconds = rospy.get_param('~cv1_default_wait_seconds', 0)

        self.current_cv2 = "WAIT-0"

        self.tcp_ip = "192.168.1.102"
        self.tcp_port = 8888
        self.tcp_rate_hz = 2.0
        self.tcp_socket = None
        self.state_lock = threading.Lock()
        self.last_tcp_log_time = 0.0

        # -------------------- ROS 通信 --------------------
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        self.vision_pub = rospy.Publisher('/vision_enable', Bool, queue_size=1)
        self.cam_sub = rospy.Subscriber('/cam_return', Int32MultiArray, self.detect_result, queue_size=10)

        self.odom_sub = rospy.Subscriber('/odom', Odometry, self.odom_callback, queue_size=10)
        self.amcl_sub = rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped, self.amcl_callback, queue_size=10)

        # 新增 CV1 结果的话题订阅
        self.cv1_wait_sub = rospy.Subscriber('/cv1_wait_seconds', Int32, self.cv1_wait_callback, queue_size=10)
        self.cv1_result_sub = rospy.Subscriber('/cv1_result', String, self.cv1_result_callback, queue_size=10)

        self.move_base = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        rospy.loginfo("Waiting for move_base action server...")
        self.move_base.wait_for_server(rospy.Duration(60))

        rospy.wait_for_service('/move_base/clear_costmaps')
        self.clear_costmaps_service = rospy.ServiceProxy('/move_base/clear_costmaps', Empty)

        # -------------------- 姿态与导航点 --------------------
        self.waypoints = self.build_waypoints()

        # 数字区映射
        self.delivery_target_map = {
            0: self.waypoints[6],   # 1号窗口
            1: self.waypoints[5],   # 2号窗口
            2: self.waypoints[4],   # 3号窗口
            3: self.waypoints[3],   # 4号窗口
        }

        self.delivery_task_map = {
            0: "1",
            1: "2",
            2: "3",
            3: "4",
        }

        self.refresh_cv2_status()
        self.set_cv1_wait_seconds(self.cv1_default_wait_seconds)  # 初始化CV1

        # 初始化 TEB 动态调参客户端
        try:
            self.teb_client = dynamic_reconfigure.client.Client("/move_base/TebLocalPlannerROS", timeout=2.0)
        except Exception:
            self.teb_client = None
            rospy.logwarn("动态调参客户端连接失败！")

        self.tcp_thread = threading.Thread(target=self.tcp_sender_loop)
        self.tcp_thread.daemon = True
        self.tcp_thread.start()

        rospy.loginfo("Starting navigation...")
        rospy.sleep(1)

        self.vision_pub.publish(Bool(False))

    def build_waypoints(self):
        raw_waypoints = [
            (1.450, 2.110, 7 * pi / 12, "0: C窗口"),
            (0.750, 2.600,   pi / 2, "1: A窗口"),
            (1.501, 3.150, pi / 2, "2: B窗口"),
            (-0.807, 0.730, -1 * pi / 2, "3: 数字4"),
            (-1.665, 1.230, -1 * pi / 2, "4: 数字3"),
            (-0.850, 1.720, -pi / 4, "5: 数字2"),
            (-1.644, 2.470, -pi / 2, "6: 数字1"),
            (-0.053, -0.008, 0, "7: 起点"),
            (-0.500, 3.970, -5 * pi / 6, "8: 答题区坐标"),
            (0.900, -0.008, 0, "9: 识别区 (x已减0.2)"),
            (0.656, 3.869, 3 * pi / 4, "10: ABC出口"),
            (-0.894, 0.159, -pi / 4, "11: 1234出口"),
            (1.339, 0.805, pi / 2, "12: 配药区入口"),
            (0.823, 0.202, 0, "13: 识别重试点"),
            (-1.584, 2.480, -pi / 2, "14: 2号窗口专属中转点"),  # 【新增】仅用于2号窗口的中转点
        ]

        waypoints = []
        for x, y, yaw, name in raw_waypoints:
            q_angle = quaternion_from_euler(0, 0, yaw, axes='sxyz')
            q = Quaternion(q_angle[0], q_angle[1], q_angle[2], q_angle[3])
            waypoints.append(Pose(Point(x, y, 0), q))

        return waypoints

    def play_audio(self, file_list, wait=False):
        cmd = ['play', '-q']
        for f in file_list:
            if not f:
                continue
            audio_file = '{}{}.wav'.format(self.voice_path, f)
            if os.path.exists(audio_file):
                cmd.append(audio_file)

        if len(cmd) > 2:
            try:
                if self.audio_proc is not None and self.audio_proc.poll() is None:
                    self.audio_proc.kill()
                self.audio_proc = subprocess.Popen(cmd)
                if wait:
                    self.audio_proc.wait()
            except Exception as e:
                rospy.logwarn("Failed to play audio: %s", str(e))

    def odom_callback(self, msg):
        """只提取底层的瞬时合速度"""
        with self.state_lock:
            vx = msg.twist.twist.linear.x
            vy = msg.twist.twist.linear.y
            self.current_speed = sqrt(vx * vx + vy * vy)

    def amcl_callback(self, msg):
        """直接获取地图 (map) 的绝对精准坐标"""
        with self.state_lock:
            self.current_x = msg.pose.pose.position.x
            self.current_y = msg.pose.pose.position.y

    def detect_result(self, msg):
        if not self.waiting_for_qr or self.qr_received:
            return
        data = list(msg.data)
        if len(data) != 5:
            return

        c, a, b, count, quad = data
        if c not in [0, 1] or a not in [0, 1] or b not in [0, 1]:
            return
        if quad not in [0, 1, 2, 3]:
            return
        if count != (c + a + b) or count <= 0:
            return

        self.ram_result = data
        self.windows_C, self.windows_A, self.windows_B = c, a, b
        self.windows_count, self.windows_1234 = count, quad
        self.qr_received = True
        self.waiting_for_qr = False
        self.refresh_cv2_status()
        rospy.logwarn("✅ 成功锁定视觉指令: %s", str(self.ram_result))

    def build_tcp_payload(self):
        with self.state_lock:
            return {
                "id": "1",
                "speed": float(self.current_speed),
                "odom": [float(self.current_x), float(self.current_y)],
                "task": self.current_task,
                "CV1": self.current_cv1,
                "CV2": self.current_cv2,
            }

    def connect_tcp_socket(self):
        if self.tcp_socket is not None:
            return

        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(2.0)
        sock.connect((self.tcp_ip, self.tcp_port))
        self.tcp_socket = sock
        rospy.loginfo("TCP connected to %s:%d", self.tcp_ip, self.tcp_port)

    def close_tcp_socket(self):
        if self.tcp_socket is None:
            return
        try:
            self.tcp_socket.close()
        except Exception:
            pass
        self.tcp_socket = None

    def tcp_sender_loop(self):
        rate = rospy.Rate(self.tcp_rate_hz)
        while not rospy.is_shutdown():
            try:
                self.connect_tcp_socket()
                message = json.dumps(self.build_tcp_payload()) + '\n'
                self.tcp_socket.sendall(message.encode('utf-8'))
            except Exception as exc:
                now = time.time()
                if now - self.last_tcp_log_time > 5.0:
                    rospy.logwarn("TCP send failed: %s", str(exc))
                    self.last_tcp_log_time = now
                self.close_tcp_socket()
            rate.sleep()

    def set_current_task(self, task_name):
        with self.state_lock:
            self.current_task = task_name

    # ================= CV1 处理逻辑 =================
    def parse_cv1_wait_seconds(self, raw_value):
        text = str(raw_value).strip().upper()
        if not text:
            return None

        if text.startswith("WAIT-"):
            text = text[5:]
        elif text in ["FREE", "IDLE", "PASS", "OK"]:
            return 0
        elif text == "BUSY":
            return 5

        try:
            wait_seconds = int(float(text))
        except Exception:
            return None

        return max(0, wait_seconds)

    def set_cv1_wait_seconds(self, wait_seconds):
        wait_seconds = self.parse_cv1_wait_seconds(wait_seconds)
        if wait_seconds is None:
            wait_seconds = 0

        with self.state_lock:
            self.current_cv1_wait_seconds = wait_seconds
            self.current_cv1 = "WAIT-{}".format(wait_seconds)

    def cv1_wait_callback(self, msg):
        self.set_cv1_wait_seconds(msg.data)

    def cv1_result_callback(self, msg):
        wait_seconds = self.parse_cv1_wait_seconds(msg.data)
        if wait_seconds is None:
            rospy.logwarn("忽略非法 CV1 结果: %s", str(msg.data))
            return
        self.set_cv1_wait_seconds(wait_seconds)

    def get_current_cv1_wait_seconds(self):
        with self.state_lock:
            return int(self.current_cv1_wait_seconds)
    # ===================================================

    def build_cv2_string(self):
        windows = []
        if self.windows_A:
            windows.append('A')
        if self.windows_B:
            windows.append('B')
        if self.windows_C:
            windows.append('C')

        if not windows:
            return "WAIT-0"

        if self.windows_1234 not in [0, 1, 2, 3]:
            return "WAIT-0"

        return "{}-{}".format(''.join(windows), self.windows_1234 + 1)

    def refresh_cv2_status(self):
        cv2_string = self.build_cv2_string()
        with self.state_lock:
            self.current_cv2 = cv2_string

    def move(self, pose):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose = pose

        self.move_base.send_goal(goal)
        if not self.move_base.wait_for_result(rospy.Duration(self.max_move_time)):
            self.move_base.cancel_goal()
            return False

        return self.move_base.get_state() == GoalStatus.SUCCEEDED

    # ================= 后退脱困机制 =================
    def escape_backward(self, duration=2.0, speed=-0.15):
        """
        脱困机制：阿克曼盲退 + 等待 AMCL 自然收敛。
        """
        rospy.logwarn("⚠️ 触发脱困机制：阿克曼盲退 %s 秒...", duration)

        twist = Twist()
        twist.linear.x = speed
        twist.angular.z = 0.0

        start_time = rospy.Time.now().to_sec()
        rate = rospy.Rate(10)
        while not rospy.is_shutdown() and (rospy.Time.now().to_sec() - start_time < duration):
            self.cmd_vel_pub.publish(twist)
            rate.sleep()

        self.cmd_vel_pub.publish(Twist())  # 刹车
        rospy.sleep(0.5)

        self.safe_clear_costmaps()

        rospy.loginfo("等待 AMCL 重新收敛定位（约 1.5 秒）...")
        rospy.sleep(1.5)

        rospy.loginfo("脱困后退完毕，准备二次重试规划。")

    def move_with_retry(self, pose, location_name):
        if self.move(pose):
            return True

        rospy.logerr("❌ 第一次去 [%s] 失败，疑似靠墙卡死！尝试启动后退自救...", location_name)
        self.escape_backward(duration=2.0, speed=-0.15)

        if self.move(pose):
            rospy.loginfo("✅ 自救成功！顺利到达 [%s]。", location_name)
            return True

        self.go_fail_recovery("去 {} 彻底失败".format(location_name))
        return False
    # ========================================================

    def safe_clear_costmaps(self):
        try:
            self.clear_costmaps_service()
        except Exception:
            pass

    def reset_task_data(self):
        self.windows_A = self.windows_B = self.windows_C = 0
        self.windows_1234 = self.windows_count = 0
        self.ram_result = [0, 0, 0, 0, 0]
        self.sample_type = ""
        self.waiting_for_qr = self.qr_received = False

        self.set_cv1_wait_seconds(self.cv1_default_wait_seconds)

        self.refresh_cv2_status()
        self.set_current_task("R")

    def get_sample_type_name(self, quad):
        if quad == 3:
            return "jisujianyan"
        elif quad == 2:
            return "mianyijiance"
        elif quad == 1:
            return "tiye"
        elif quad == 0:
            return "xuechanggui"
        return ""

    def get_fetch_audio_prefix(self):
        windows = []
        if self.windows_A:
            windows.append('A')
        if self.windows_B:
            windows.append('B')
        if self.windows_C:
            windows.append('C')

        if len(windows) > 0:
            win_str = "".join(windows)
            # 完美匹配你最新电脑桌面文件夹截图里的包含下划线的语音文件名格式
            return "qudao_{}_chuangkou_de".format(win_str)
        return ""

    def wait_for_qr_result(self, timeout_sec):
        self.reset_task_data()
        self.waiting_for_qr = True
        self.vision_pub.publish(Bool(True))

        start_time = time.time()
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            if self.qr_received:
                self.vision_pub.publish(Bool(False))
                return True
            if (time.time() - start_time) >= timeout_sec:
                break
            rate.sleep()

        self.waiting_for_qr = False
        self.vision_pub.publish(Bool(False))
        return False

    def go_fail_recovery(self, reason):
        rospy.logerr("进入故障恢复状态(99)，原因：%s", reason)
        self.count = 99
        self.set_current_task("R")

    def run(self):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            if self.count == 9:
                rospy.loginfo("【状态9】从起点到识别区")
                self.set_current_task("R")

                # 去识别区前，收紧停车误差和朝向误差
                if self.teb_client:
                    self.teb_client.update_configuration({'xy_goal_tolerance': 0.08, 'yaw_goal_tolerance': 0.05})

                if self.move_with_retry(self.waypoints[9], "识别区"):
                    self.safe_clear_costmaps()
                    if self.wait_for_qr_result(self.qr_wait_timeout):
                        self.count = 10
                    else:
                        if self.move_with_retry(self.waypoints[13], "识别重试点"):
                            self.safe_clear_costmaps()
                            self.count = 9

            elif self.count == 10:
                rospy.loginfo("【状态10】去ABC取样区")
                self.set_current_task("R")

                # 离开识别区，恢复正常停车误差
                if self.teb_client:
                    self.teb_client.update_configuration({'xy_goal_tolerance': 0.15, 'yaw_goal_tolerance': 0.20})

                if not self.move_with_retry(self.waypoints[12], "配药区入口"):
                    continue

                self.safe_clear_costmaps()
                rospy.sleep(0.5)

                to_visit = [w for w in self.fetch_order if (w == 'C' and self.windows_C) or (w == 'A' and self.windows_A) or (w == 'B' and self.windows_B)]

                for i, w in enumerate(to_visit):
                    target_pose = self.waypoints[{'C': 0, 'A': 1, 'B': 2}[w]]

                    if not self.move_with_retry(target_pose, "{}窗口".format(w)):
                        break

                    self.set_current_task(w)
                    self.safe_clear_costmaps()

                    if i == len(to_visit) - 1:
                        self.sample_type = self.get_sample_type_name(self.windows_1234)
                        self.play_audio([self.get_fetch_audio_prefix(), "{}_yangben".format(self.sample_type) if self.sample_type else ""], wait=True)

                    # 非最后一个窗口（A/B/C中途）停留1.0s，最后一个窗口保持0.5s
                    if i < len(to_visit) - 1:
                        rospy.sleep(1.0)
                    else:
                        rospy.sleep(0.5)
                    self.set_current_task("R")

                if self.count == 99:
                    continue
                self.count = 14

            elif self.count == 14:
                rospy.loginfo("【状态14】去ABC出口")
                self.set_current_task("R")
                if self.move_with_retry(self.waypoints[10], "ABC出口"):
                    self.safe_clear_costmaps()
                    self.count = 11

            elif self.count == 11:
                rospy.loginfo("【状态11】去答题区")
                self.set_current_task("R")
                if self.move_with_retry(self.waypoints[8], "答题区"):
                    self.safe_clear_costmaps()
                    self.count = 12

            elif self.count == 12:
                rospy.loginfo("【状态12】去数字交付区")
                self.set_current_task("R")
                if self.windows_1234 not in self.delivery_target_map:
                    self.go_fail_recovery("数字区编号非法")
                    continue

                # 仅 2 号窗口需要经过专属中转点
                if self.windows_1234 == 1:
                    rospy.loginfo("目标 2 号窗口，先前往 2号专属中转点...")
                    if not self.move_with_retry(self.waypoints[14], "2号窗口专属中转点"):
                        continue
                    self.safe_clear_costmaps()

                    # 到达中转点后，允许倒车入库
                    if self.teb_client:
                        rospy.logwarn("动态修改TEB参数：权重降为1.0，允许直线倒车入库...")
                        self.teb_client.update_configuration({'weight_kinematics_forward_drive': 1.0})

                # 前往最终交付点
                if self.move_with_retry(self.delivery_target_map[self.windows_1234], "数字交付点"):
                    self.set_current_task(str(self.windows_1234 + 1))
                    self.safe_clear_costmaps()
                    self.play_audio([self.get_sample_type_name(self.windows_1234), 'yangbenshu', str(self.windows_count)], wait=True)

                    rospy.sleep(0.5)

                    # 任务完成，若曾开启倒车权限则恢复为 200.0，禁止后续乱倒车
                    if self.windows_1234 == 1 and self.teb_client:
                        rospy.logwarn("重置TEB参数：权重恢复200.0，禁止乱倒车...")
                        self.teb_client.update_configuration({'weight_kinematics_forward_drive': 200.0})

                    self.set_current_task("R")
                    self.count = 15

            elif self.count == 15:
                rospy.loginfo("【状态15】去1234出口")
                self.set_current_task("R")
                if self.move_with_retry(self.waypoints[11], "1234出口"):
                    self.safe_clear_costmaps()
                    self.count = 13

            elif self.count == 13:
                rospy.loginfo("【状态13】返回起点")
                self.set_current_task("R")
                if self.move_with_retry(self.waypoints[7], "起点"):
                    self.reset_task_data()
                    rospy.sleep(1)
                    self.count = 9

            elif self.count == 99:
                rospy.logerr("【故障恢复中】取消目标，清图，尝试回起点...")
                try:
                    self.move_base.cancel_goal()
                except Exception:
                    pass
                self.safe_clear_costmaps()
                rospy.sleep(0.5)

                if self.move(self.waypoints[7]):
                    rospy.loginfo("故障恢复成功，已回起点")
                    self.reset_task_data()
                    self.count = 9
                else:
                    rospy.logerr("故障恢复失败，彻底卡死")

            rate.sleep()

    def shutdown(self):
        rospy.loginfo("Stopping the robot...")
        try:
            self.vision_pub.publish(Bool(False))
            self.move_base.cancel_goal()
            self.close_tcp_socket()
            self.set_current_task("R")
            if self.audio_proc:
                self.audio_proc.kill()
        except Exception:
            pass
        rospy.sleep(0.5)
        self.cmd_vel_pub.publish(Twist())


if __name__ == '__main__':
    try:
        MoveBaseSquare().run()
    except rospy.ROSInterruptException:
        rospy.loginfo("Navigation finished.")