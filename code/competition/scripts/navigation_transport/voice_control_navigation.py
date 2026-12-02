#!/usr/bin/env python3
# encoding: utf-8
# 语音控制导航 —— 主控状态机("开始安全任务"平地流程)
#
# 流程:
#   语音"开始安全任务" → detect(AprilTag) → 过渡点 → pick(对齐+形状夹取) → place
#   → 紫色平台循环(get_boxes 计数 + cube_lab_pick 夹取 + place)
#   → 关闭节点 → back(平移+后退)
#
# 实现要点:
#   - 导航: 发布 move_base goal + 轮询 /move_base/result(带重试/超时/失败跳过)
#   - 状态等待: 轮询 rosparam;
#     shape_recognition 完成后停在 'stop', 需在等待前/后复位为 'start'
#   - 节点关闭服务名沿用 'colse' 拼写
import os
import json
import math
import threading
import time

import rospy
import signal
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String, Int32
from sensor_msgs.msg import Image, CameraInfo
from std_srvs.srv import Trigger, TriggerResponse
from xf_mic_asr_offline import voice_play
from geometry_msgs.msg import Twist, PoseStamped, Pose
from move_base_msgs.msg import MoveBaseActionResult
from servo_controllers import bus_servo_control
from servo_msgs.msg import MultiRawIdPosDur

# ============ AprilTag 映射(以实际卡片为准) ============
# tag1=长方体(box), tag2=正方体(cube), tag3=干扰项
TAG_TO_SHAPE = {1: 'box', 2: 'cube'}

TRIGGER_WORD = '开始安全任务'   # 语音触发词


def parse_tag_id(text):
    """从 get_tags 返回的 message 解析整型 tag id(兼容 "1" 或 "tag_id=1")"""
    if text is None:
        return None
    text = str(text).strip()
    if not text:
        return None
    try:
        return int(text)
    except ValueError:
        pass
    for part in text.replace(',', ' ').split():
        if part.startswith('tag_id='):
            try:
                return int(part.split('=', 1)[1])
            except ValueError:
                return None
    return None


def parse_get_boxes_count(text):
    """解析 get_boxes/count_now 的 "box_count=N cube_count=M"

    注意: get_boxes 的 box_count 字段=正方体数(近正方形轮廓),
    cube_count 字段=长方体数(与字段命名相反, 注意区分)。
    """
    n_box = None
    n_cube = None
    if not text:
        return n_box, n_cube
    for part in str(text).split():
        if '=' not in part:
            continue
        key, _, val = part.partition('=')
        try:
            if key == 'box_count':
                n_box = int(val)
            elif key == 'cube_count':
                n_cube = int(val)
        except ValueError:
            pass
    return n_box, n_cube


# ============ 任务航点 ============
# 若地图(explore)与标定场地不同, 请按实际场地重新标定这些坐标
W_DETECT       = (1.51, -0.252, 98)    # 检测点
W_TRANS_1      = (0.9,  -1.45,    9)    # 过渡点1(检测→夹取)
W_TRANS_2      = (1.3,  -1.5,  -100)   # 过渡点2
W_PICK         = (1.3,  -2.1,    9)    # 夹取点
W_TRANS_3      = (1.25, -1.45,  170)    # 过渡点3(夹取→放置)
W_PLACE        = (1.28, -0.35,  35)    # 放置点
W_PURPLE       = (0.87, -1.4,  -94)    # 紫色平台
W_PURPLE_PLACE = (1.28, -0.41,  35)    # 紫色平台夹取后的放置点
W_BACK         = (0.2,  -0.4,    0)    # 返程点

PURPLE_PLATFORM_COLOR = 'purple_box'   # 紫色平台对齐颜色键(需与 lab_config.yaml 一致)
CUBE_COLOR = 'blue'                    # 平台上待夹取的正方体颜色键(蓝色正方体)
PICK_PLATFORM_COLOR = 'box'            # 常规夹取对齐颜色键
PURPLE_PICK_WAIT_TIMEOUT_SEC = 45.0    # 紫色平台单次夹取等待超时
PURPLE_MAX_PICK_RETRY = 3              # 紫色平台单轮夹取失败最大重试次数
PURPLE_COUNT_RETRY = 3                 # 紫色平台计数为 0 时的重试次数
ALIGN_WAIT_TIMEOUT_SEC = 120.0         # 对齐/夹取状态等待超时(兜底, 防流程卡死)


def rpy2qua(roll, pitch, yaw):
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    q = Pose()
    q.orientation.w = cy * cp * cr + sy * sp * sr
    q.orientation.x = cy * cp * sr - sy * sp * cr
    q.orientation.y = sy * cp * sr + cy * sp * cr
    q.orientation.z = sy * cp * cr - cy * sp * sr
    return q.orientation


class VoiceControlNavNode:
    """语音触发与导航夹取主控("开始安全任务"流程)"""

    def __init__(self, name):
        rospy.init_node(name)

        self.words = None                 # 语音识别到的内容
        self.running = True
        self.mission_started = False      # 防重复触发
        self.move_base_status = 1         # 1 运动中 / 3 成功 / -1 失败终态
        self.pick_location_time = rospy.get_param('/pick_location_time', [10.0])
        # 颜色识别用的 LAB 颜色键(需与部署机 lab_config.yaml 中的键一致)
        self.purple_platform_color = rospy.get_param(
            '~purple_platform_color', PURPLE_PLATFORM_COLOR)
        self.cube_color = rospy.get_param('~cube_color', CUBE_COLOR)

        rospy.Service('~pick', Trigger, self.start_pick_callback)      # 夹取测试(不导航)
        rospy.Service('~place', Trigger, self.start_place_callback)    # 放置测试(不导航)
        rospy.Service('~detect', Trigger, self.start_detect_callback)  # 检测测试(不导航)
        rospy.Service('~back', Trigger, self.start_back_callback)      # 返程测试(不导航)
        rospy.Service('~test', Trigger, self.test_callback)            # 1 免语音启动整场
        rospy.Service('~aligning', Trigger, self.start_aligning_callback)
        rospy.Service('~detect_still', Trigger, self.start_detect_still_callback)      # 2 检测不运动
        rospy.Service('~pick_direct', Trigger, self.start_pick_direct_callback)        # 4 位置放好直接夹
        rospy.Service('~purple_pick', Trigger, self.start_purple_pick_callback)        # 5 核心区夹取
        rospy.Service('~align_platform', Trigger, self.start_align_platform_callback)  # 6 单独对齐平台
        rospy.Service('~count_cubes', Trigger, self.start_count_cubes_callback)        # 7 单独数方块

        rospy.set_param('~target_shape', 'None')
        rospy.set_param('~status', 'start')

        self.language = os.environ.get('ASR_LANGUAGE', 'Chinese')
        self.costmap = '/move_base/local_costmap/costmap'
        self.map_frame = rospy.get_param('~map_frame', '/map')

        # 检测阶段结果缓存
        self.detected_tag_id = None
        self.detected_shape = 'None'
        self.n_square = None              # 紫色平台剩余正方体数
        # 紫色平台夹取后端(可切换): 主 /cube_lab_pick, 备用 /core_pick_color
        self.purple_pick_ns = rospy.get_param('~purple_pick_ns', '/cube_lab_pick')
        self.cube_lab_pick_status = 'idle'

        # 麦轮运动控制节点
        self.mecanum_pub = rospy.Publisher('/controller/cmd_vel', Twist, queue_size=1)
        # 舵机控制
        self.joints_pub = rospy.Publisher(
            '/servo_controllers/port_id_1/multi_id_pos_dur', MultiRawIdPosDur, queue_size=1)
        # 等待舵机节点开启
        while not rospy.is_shutdown():
            try:
                if rospy.get_param('/servo_manager/init_finish') and rospy.get_param(
                        '/joint_states_publisher/init_finish'):
                    break
            except:
                rospy.sleep(0.1)
        # 初始状态
        self.init_servos()
        # 导航点发布
        self.goal_pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1)
        # 订阅路径规划返回话题
        rospy.Subscriber('/move_base/result', MoveBaseActionResult, self.move_callback)
        # 订阅夹取后端状态(话题): /cube_lab_pick/status 或 /core_pick_color/status
        rospy.Subscriber(self.purple_pick_ns + '/status', String,
                         self.cube_lab_pick_status_callback)
        rospy.loginfo('紫色平台夹取后端: %s' % self.purple_pick_ns)
        # 等待语音识别节点启动
        while not rospy.is_shutdown():
            try:
                if rospy.get_param('/voice_control/init_finish'):
                    break
            except:
                rospy.sleep(0.1)

        self.vc_sub = rospy.Subscriber('/asr_node/voice_words', String, self.words_callback)
        rospy.loginfo('唤醒口令: 小迈小迈')
        rospy.loginfo('控制指令: %s' % TRIGGER_WORD)
        # 等待导航启动
        rospy.wait_for_message(self.costmap, OccupancyGrid)

        self.play('running')
        signal.signal(signal.SIGINT, self.shutdown)
        rospy.loginfo('voice_control_nav ready, spin...')
        rospy.spin()

    # ---------------- 基础工具 ----------------
    def init_servos(self):
        """机械臂回默认待机姿态"""
        bus_servo_control.set_servos(
            self.joints_pub, 2,
            ((1, 500), (2, 760), (3, 15), (4, 150), (5, 500), (10, 200)))
        rospy.sleep(2)

    def play(self, name):
        voice_play.play(name, language=self.language)

    def shutdown(self, signum, frame):
        self.running = False
        rospy.loginfo('shutdown')
        try:
            self.mecanum_pub.publish(Twist())
        except Exception:
            pass
        rospy.signal_shutdown('shutdown')

    def call_trigger_result(self, name, timeout=5.0):
        """调用 Trigger 服务, 返回 (success, message)"""
        try:
            rospy.wait_for_service(name, timeout=timeout)
        except rospy.ROSException:
            rospy.logwarn('等待服务 %s 超时' % name)
            return False, ''
        try:
            resp = rospy.ServiceProxy(name, Trigger)()
            return bool(resp.success), (resp.message or '')
        except rospy.ServiceException as e:
            rospy.logwarn('调用 %s 失败: %s' % (name, e))
            return False, ''

    def call_trigger(self, name, timeout=5.0):
        ok, _ = self.call_trigger_result(name, timeout=timeout)
        return ok

    def wait_for_status(self, getter, target='stop', timeout=None, desc='status',
                        leave_first=False, leave_timeout=5.0):
        """轮询状态 getter 直到等于 target 或超时

        leave_first=True: 先等状态离开 target(确认动作已开始)再等回来,
        避免初始已是 stop 时立刻误判完成。
        """
        if leave_first:
            leave_start = time.time()
            last_log = 0.0
            while not rospy.is_shutdown():
                current = getter()
                if current != target:
                    rospy.loginfo('%s 已进入执行态: %s' % (desc, current))
                    break
                now = time.time()
                if (now - leave_start) >= leave_timeout:
                    rospy.logwarn('%s 在 %.1fs 内未离开 %s, 继续等待完成'
                                  % (desc, leave_timeout, target))
                    break
                if now - last_log > 2.0:
                    rospy.loginfo('等待%s开始, 当前仍为: %s' % (desc, current))
                    last_log = now
                rospy.sleep(0.1)

        last_log = 0.0
        start = time.time()
        while not rospy.is_shutdown():
            current = getter()
            if current == target:
                return True
            now = time.time()
            if timeout is not None and (now - start) >= timeout:
                rospy.logwarn('等待%s超时 (%.1fs), 当前状态: %s, 目标: %s'
                              % (desc, timeout, current, target))
                return False
            if now - last_log > 2.0:
                rospy.loginfo('等待%s, 当前状态: %s' % (desc, current))
                last_log = now
            rospy.sleep(0.2)
        return False

    # ---------------- 语音与状态回调 ----------------
    def words_callback(self, msg):
        word = json.dumps(msg.data, ensure_ascii=False)[1:-1]
        if self.language == 'Chinese':
            word = word.replace(' ', '')
        rospy.loginfo('语音识别: %s' % word)

        if word == '唤醒成功(wake-up-success)':
            self.play('awake')
            return
        if word == '休眠(Sleep)':
            return

        if word == TRIGGER_WORD:
            if self.mission_started:
                rospy.loginfo('已收到任务指令, 忽略重复语音')
                return
            self.mission_started = True
            rospy.loginfo('收到开始任务指令, 准备执行比赛流程')
            if self.vc_sub is not None:
                self.vc_sub.unregister()
                self.vc_sub = None
            threading.Thread(target=self.start_mission, daemon=True).start()

    def cube_lab_pick_status_callback(self, msg):
        self.cube_lab_pick_status = msg.data

    def move_callback(self, msg):
        """导航结果: 3=成功; 2/4/5=终态失败; 其余视为运动中"""
        try:
            s = msg.status.status
            if s == 3:
                self.move_base_status = 3
            elif s in (2, 4, 5):
                self.move_base_status = -1
            else:
                self.move_base_status = 1
        except:
            self.move_base_status = 1

    # ---------------- 导航 ----------------
    def nav_position(self, x, y, w, retries=2, timeout=120.0):
        """发布导航目标并等待结果; 失败重试, 全部失败返回 False"""
        attempts = max(1, int(retries) + 1)
        for attempt in range(1, attempts + 1):
            if not self.running or rospy.is_shutdown():
                return False
            pose = PoseStamped()
            pose.header.frame_id = self.map_frame
            pose.header.stamp = rospy.Time.now()
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation = rpy2qua(
                math.radians(0), math.radians(0), math.radians(w))
            rospy.loginfo('导航目标: (%.2f, %.2f, %.1fdeg) (%d/%d)'
                          % (x, y, w, attempt, attempts))
            self.move_base_status = 1
            self.goal_pub.publish(pose)

            start = time.time()
            while not rospy.is_shutdown():
                if self.move_base_status == 3:
                    rospy.loginfo('导航完成')
                    return True
                if self.move_base_status == -1:
                    rospy.logerr('导航失败(终态) (%d/%d)' % (attempt, attempts))
                    break
                if time.time() - start > timeout:
                    rospy.logerr('导航超时 (%.0fs) (%d/%d)' % (timeout, attempt, attempts))
                    break
                rospy.sleep(0.5)
            if attempt < attempts:
                rospy.sleep(1.0)
        return False

    def control(self, x, y, yaw, action):
        """导航到指定位姿后执行命名动作; 导航失败则跳过该动作

        返回值:
          - 普通动作: True=导航+动作已执行, False=导航/动作失败
          - purple_pick: 'ok'   = 成功夹到一个蓝色正方体
                         'empty'= 紫色平台上没有蓝色正方体
                         'fail' = 有正方体但夹取失败/超时
                         False  = 导航失败
        """
        if not self.nav_position(x, y, yaw):
            rospy.logerr('导航失败, 跳过动作: %s' % action)
            return False
        rospy.sleep(1.0)
        if action == 'pick':
            self.execute_pick_sequence()
        elif action == 'place':
            self.execute_place_sequence()
        elif action == 'detect':
            self.execute_detect_sequence()
        elif action == 'purple_pick':
            return self.execute_purple_pick_sequence()
        elif action == 'back':
            self.execute_back_sequence()
        else:
            rospy.logwarn('未知动作: %s' % action)
            return False
        return True

    # ---------------- 任务序列 ----------------
    def start_mission(self):
        """完整比赛流程: 检测 → 夹取 → 放置 → 紫色平台循环 → 返程"""
        rospy.loginfo('开始任务')
        self.play('1')
        twist = Twist()
        twist.linear.x = 0.1
        self.mecanum_pub.publish(twist)
        rospy.sleep(2)
        self.mecanum_pub.publish(Twist())

        # 检测点: 识别 AprilTag, 写入夹取目标
        self.control(*W_DETECT, 'detect')

        # 过渡导航点
        self.nav_position(*W_TRANS_1)
        rospy.sleep(0.5)
        self.nav_position(*W_TRANS_2)
        rospy.sleep(0.5)

        # 夹取点: 对齐后按检测结果夹取
        self.control(*W_PICK, 'pick')

        self.nav_position(*W_TRANS_3)
        rospy.sleep(0.5)

        self.control(*W_PLACE, 'place')

        # 紫色平台: 颜色对齐 → 数蓝色正方体 → >0 循环夹取, 归 0 后回基地
        self._purple_loop()

        # 关闭节点
        self.call_trigger('/get_tags/stop')
        self.call_trigger('/position_correction/colse')
        self.call_trigger('/shape_recognition/colse')
        self.call_trigger(self.purple_pick_ns + '/stop')

        # 回基地(平地)
        rospy.loginfo('紫色平台任务结束, 返回基地')
        self.control(*W_BACK, 'back')
        rospy.loginfo('任务完成')

    def _purple_loop(self):
        """紫色平台循环: 数蓝色正方体 -> 数量>0 则夹取并放置 -> 归 0 或连续失败则结束

        数量以 get_boxes 的 box_count 为准(部署时已配置为只统计蓝色方块)。
        """
        fail_count = 0
        while self.running and not rospy.is_shutdown():
            result = self.control(*W_PURPLE, 'purple_pick')
            if result == 'empty':
                rospy.loginfo('紫色平台上已无蓝色正方体, 结束循环')
                break
            if result == 'ok':
                fail_count = 0
                rospy.loginfo('已夹取一个蓝色正方体, 前往放置点')
                self.control(*W_PURPLE_PLACE, 'place')
                # 夹取前平台上只剩 1 个 -> 刚才夹走的就是最后一个, 不再返回核心区
                if self.n_square is not None and self.n_square <= 1:
                    rospy.loginfo('已夹取最后一个蓝色正方体, 直接回基地')
                    break
                rospy.sleep(1)
                continue
            # result == 'fail' 或 False(导航失败): 计数并重试
            fail_count += 1
            rospy.logwarn('紫色平台夹取未成功(%s), 第 %d/%d 次'
                          % (result, fail_count, PURPLE_MAX_PICK_RETRY))
            if fail_count >= PURPLE_MAX_PICK_RETRY:
                rospy.logerr('紫色平台连续 %d 次夹取失败, 结束循环并回基地'
                             % PURPLE_MAX_PICK_RETRY)
                break
            rospy.sleep(1)

    def execute_detect_sequence(self, rotate=True):
        """检测点: 识别 AprilTag 1/2, 结果写入 shape_recognition/target_shape

        rotate=True : 检测后原地转一圈(整场流程用)
        rotate=False: 只识别, 机器人不动作(单独测试用)
        """
        self.play('reached_explosion-proof_warehouse')
        shape = self.wait_for_tag_shape()
        self.detected_shape = shape if shape else 'None'
        rospy.loginfo('tag 检测结果: tag_id=%s, shape=%s'
                      % (self.detected_tag_id, self.detected_shape))

        if shape == 'box':
            self.play('ruled_out_cube_explosive')
        elif shape == 'cube':
            self.play('ruled_out_cuboid_explosive')
        else:
            rospy.logwarn('未得到有效 tag(1/2), 不播报')

        if shape in ('cube', 'box'):
            rospy.set_param('/shape_recognition/target_shape', shape)
        else:
            rospy.logwarn('检测阶段未能设置有效目标, 夹取阶段将无法执行')

        rospy.sleep(2)
        if not rotate:
            rospy.loginfo('检测完成(不运动): shape=%s tag_id=%s'
                          % (self.detected_shape, self.detected_tag_id))
            return
        twist = Twist()
        twist.angular.z = 1.0
        self.mecanum_pub.publish(twist)
        rospy.sleep(1.5)
        self.mecanum_pub.publish(Twist())

    def execute_pick_sequence(self):
        """夹取: 对齐到夹取位后, 按检测阶段结果调用 shape_recognition 夹取"""
        # 对齐目标设为 box 平台
        rospy.set_param('/position_correction/target_color', PICK_PLATFORM_COLOR)

        twist = Twist()
        twist.linear.x = 0.1
        self.mecanum_pub.publish(twist)
        rospy.sleep(1.2)
        self.mecanum_pub.publish(Twist())

        # 底盘/机械臂对齐到夹取位置
        self.call_trigger('/position_correction/start')
        self.call_trigger('/position_correction/pick_1')
        rospy.loginfo('等待底盘对齐完成...')
        self.wait_for_status(
            lambda: rospy.get_param('/position_correction/status', 'stop'),
            'stop', timeout=ALIGN_WAIT_TIMEOUT_SEC,
            desc='position alignment', leave_first=True)
        # pick_2 的臂动作在服务回调内同步完成(约2s), 返回时状态已是 stop
        self.call_trigger('/position_correction/pick_2')
        rospy.loginfo('等待机械臂初步动作完成...')
        self.wait_for_status(
            lambda: rospy.get_param('/position_correction/status', 'stop'),
            'stop', timeout=ALIGN_WAIT_TIMEOUT_SEC, desc='position action')
        twist = Twist()
        twist.linear.x = 0.05
        self.mecanum_pub.publish(twist)
        rospy.sleep(float(self.pick_location_time[0]))
        self.mecanum_pub.publish(Twist())
        self.call_trigger('/position_correction/stop')

        # 校验检测阶段目标(无效则跳过夹取)
        if self.detected_shape not in ('cube', 'box'):
            rospy.logerr('无有效检测目标(%s), 跳过 shape_recognition 夹取'
                         % self.detected_shape)
            return
        rospy.set_param('/shape_recognition/target_shape', self.detected_shape)
        rospy.loginfo('夹取目标: %s (tag_id=%s)'
                      % (self.detected_shape, self.detected_tag_id))
        rospy.sleep(0.2)

        # 形状识别夹取(shape_recognition 完成后状态停在 'stop',
        # 调用前复位为 'start', 完成后再复位供下一轮使用)
        rospy.set_param('/shape_recognition/status', 'start')
        rospy.loginfo('启动形状识别夹取...')
        self.call_trigger('/shape_recognition/start', timeout=None)
        self.call_trigger('/shape_recognition/pick', timeout=None)
        rospy.loginfo('等待形状识别夹取完成...')
        self.wait_for_status(
            lambda: rospy.get_param('/shape_recognition/status', 'start'),
            'stop', timeout=ALIGN_WAIT_TIMEOUT_SEC, desc='pick_status')
        rospy.set_param('/shape_recognition/status', 'start')
        self.play('7')
        self.call_trigger('/shape_recognition/stop', timeout=None)

        twist = Twist()
        twist.linear.x = -0.12
        self.mecanum_pub.publish(twist)
        rospy.sleep(2.5)
        self.mecanum_pub.publish(Twist())

    def execute_pick_direct_sequence(self, shape=None):
        """位置已摆好, 直接执行形状识别夹取(不做底盘对齐、不前移、不后退)

        shape 为空时取 --shape_recognition/target_shape-- 现有值,
        再退回缓存的自检结果 self.detected_shape。
        返回 True=已发起并完成, False=目标无效。
        """
        if shape is None:
            shape = rospy.get_param('/shape_recognition/target_shape', None)
        if shape in (None, '', 'None'):
            shape = self.detected_shape
        if shape not in ('cube', 'box'):
            rospy.logerr('pick_direct: 无有效目标形状(%r), '
                         '请先 rosparam set /shape_recognition/target_shape cube|box' % shape)
            return False
        rospy.loginfo('【直接夹取】目标形状=%s (不做对齐)' % shape)
        rospy.set_param('/shape_recognition/target_shape', shape)
        rospy.set_param('/shape_recognition/status', 'start')
        self.call_trigger('/shape_recognition/start', timeout=None)
        self.call_trigger('/shape_recognition/pick', timeout=None)
        rospy.loginfo('等待形状识别夹取完成...')
        self.wait_for_status(
            lambda: rospy.get_param('/shape_recognition/status', 'start'),
            'stop', timeout=ALIGN_WAIT_TIMEOUT_SEC, desc='pick_direct')
        rospy.set_param('/shape_recognition/status', 'start')
        self.play('7')
        self.call_trigger('/shape_recognition/stop', timeout=None)
        return True

    def execute_place_sequence(self):
        """放置: position_correction place_3 后后退并转向(place_3 臂动作在服务内完成)"""
        twist = Twist()
        twist.linear.x = 0.2
        self.mecanum_pub.publish(twist)
        rospy.sleep(2.1)
        self.mecanum_pub.publish(Twist())
        self.call_trigger('/position_correction/place_3', timeout=None)
        twist = Twist()
        twist.linear.x = -0.2
        self.mecanum_pub.publish(twist)
        rospy.sleep(0.5)
        self.mecanum_pub.publish(Twist())
        twist = Twist()
        twist.angular.z = 1.0
        self.mecanum_pub.publish(twist)
        rospy.sleep(2)
        self.mecanum_pub.publish(Twist())

    def _align_platform(self, color):
        """单独做底盘颜色对齐(到停靠像素); color 为 lab_config 里的颜色键

        只做底盘对齐(automatic_pick 的 start + pick_1), 不动机械臂、不前移。
        返回 True=对齐完成, False=超时。
        """
        rospy.loginfo('【对齐】颜色=%s' % color)
        rospy.set_param('/position_correction/target_color', color)
        self.call_trigger('/position_correction/start')
        self.call_trigger('/position_correction/pick_1')
        ok = self.wait_for_status(
            lambda: rospy.get_param('/position_correction/status', 'stop'),
            'stop', timeout=ALIGN_WAIT_TIMEOUT_SEC,
            desc='align(%s)' % color, leave_first=True)
        rospy.sleep(1)
        self.call_trigger('/position_correction/stop')
        return ok

    def _count_blue_cubes(self):
        """摆俯视姿态并统计蓝色正方体数量(get_boxes 的 box_count)

        返回数量(int); 解析失败返回 None。
        """
        self.call_trigger('/get_boxes/start')
        rospy.sleep(2.0)   # 等相机流/曝光稳定, 避免刚订阅就计数导致偶发 0
        n_box = None
        count_msg = ''
        for attempt in range(1, PURPLE_COUNT_RETRY + 1):
            count_ok, count_msg = self.call_trigger_result(
                '/get_boxes/count_now', timeout=None)
            if not count_ok:
                rospy.logerr('[get_boxes] 第%d次计数失败 message=%r' % (attempt, count_msg))
            n_box, _n_cube = parse_get_boxes_count(count_msg)
            if n_box is not None and n_box > 0:
                break
            rospy.logwarn('[get_boxes] 第%d次计数=%s, 1s 后重试' % (attempt, n_box))
            rospy.sleep(1.0)
        self.call_trigger('/get_boxes/stop')
        if n_box is None:
            rospy.logwarn('[get_boxes] 蓝色正方体计数解析失败 message=%r' % count_msg)
        else:
            rospy.loginfo('[get_boxes] 蓝色正方体数量=%d' % n_box)
        return n_box

    def execute_purple_pick_sequence(self):
        """紫色平台单轮: 颜色对齐紫色平台 → 数蓝色正方体 → 有则 cube_lab_pick 夹取

        返回:
          'empty' — 平台上没有蓝色正方体(无需夹取)
          'ok'    — 成功夹取一个蓝色正方体
          'fail'  — 有正方体但夹取失败/超时
        """
        # 1) 用"紫色平台自身颜色"识别并对齐底盘
        self._align_platform(self.purple_platform_color)

        # 2) 统计紫色平台上的蓝色正方体数量(get_boxes 的 box_count 字段)
        self.n_square = self._count_blue_cubes()

        if self.n_square is None or self.n_square <= 0:
            rospy.loginfo('紫色平台上没有蓝色正方体, 本轮不夹取')
            return 'empty'

        # 3) 有蓝色正方体 -> 夹取后端视觉对齐并夹取(主/备均可, 只识别蓝色)
        rospy.loginfo('启动 %s 夹取蓝色正方体...' % self.purple_pick_ns)
        self.call_trigger(self.purple_pick_ns + '/start', timeout=None)
        self.call_trigger(self.purple_pick_ns + '/pick', timeout=None)
        rospy.sleep(1)
        rospy.loginfo('等待 %s 蓝色正方体夹取完成...' % self.purple_pick_ns)
        pick_ok = self._wait_cube_lab_pick_finish(
            timeout=PURPLE_PICK_WAIT_TIMEOUT_SEC)
        self.call_trigger(self.purple_pick_ns + '/stop', timeout=None)

        # 恢复常规夹取对齐颜色
        rospy.set_param('/position_correction/target_color', PICK_PLATFORM_COLOR)

        if not pick_ok:
            self._purple_pick_retreat_no_block('夹取超时或未夹到蓝色正方体, 已撤退')
            return 'fail'

        self.play('7')
        # 夹到后从平台上后退一点并转向, 便于主控前往放置点
        twist = Twist()
        twist.linear.x = -0.12
        self.mecanum_pub.publish(twist)
        rospy.sleep(1)
        self.mecanum_pub.publish(Twist())
        twist = Twist()
        twist.angular.z = -0.6
        self.mecanum_pub.publish(twist)
        rospy.sleep(4.7)
        self.mecanum_pub.publish(Twist())
        rospy.sleep(0.5)
        return 'ok'

    def _purple_pick_retreat_no_block(self, reason):
        """紫色平台未夹到时复位机械臂并后退"""
        self.init_servos()
        twist = Twist()
        twist.linear.x = -0.2
        self.mecanum_pub.publish(twist)
        rospy.sleep(0.5)
        self.mecanum_pub.publish(Twist())
        rospy.loginfo(reason)

    def _wait_cube_lab_pick_finish(self, timeout):
        """等待 cube_lab_pick 完成一次夹取

        状态语义: 'pick'=进行中, 'idle'=成功, 'failed'=失败(空场/目标丢失)。
        先等状态离开 idle(确认动作已启动), 避免初始就是 idle 导致误判成功。
        返回 True=夹取成功, False=失败/超时。
        """
        last_log = 0.0
        start = time.time()
        started = False
        while not rospy.is_shutdown():
            status = self.cube_lab_pick_status
            if not started:
                if status != 'idle':
                    rospy.loginfo('cube_lab_pick 已进入执行态: %s' % status)
                    started = True
                else:
                    # 给异步任务一点启动时间; 超过 3s 仍未离开 idle 则认为失败
                    if time.time() - start >= 3.0:
                        rospy.logwarn('cube_lab_pick 未进入执行态(仍为 idle)')
                        return False
                    rospy.sleep(0.1)
                    continue
            if status == 'idle':
                return True
            if status == 'failed':
                rospy.logwarn('cube_lab_pick 报告夹取失败(空场或目标丢失)')
                return False
            now = time.time()
            if timeout is not None and (now - start) >= timeout:
                rospy.logwarn('等待 cube_lab_pick 超时 (%.1fs), 当前状态: %s'
                              % (timeout, status))
                return False
            if now - last_log > 2.0:
                rospy.loginfo('等待 cube_lab_pick, 当前状态: %s' % status)
                last_log = now
            rospy.sleep(0.2)
        return False

    def execute_back_sequence(self):
        """返程(平地): 平移让出场地 → 后退 → 播报完成"""
        twist = Twist()
        twist.linear.y = 0.11
        self.mecanum_pub.publish(twist)
        rospy.sleep(3)
        self.mecanum_pub.publish(Twist())

        twist = Twist()
        twist.linear.x = -0.12
        self.mecanum_pub.publish(twist)
        rospy.sleep(1.5)
        self.mecanum_pub.publish(Twist())
        self.play('mission_accomplished')

    # ---------------- 识别等待 ----------------
    def wait_for_tag_shape(self, max_attempts=5):
        """调用 get_tags 识别; 返回 'cube'/'box', 干扰项跳过重试, 失败返回 None"""
        for attempt in range(1, max_attempts + 1):
            rospy.loginfo('等待 tag 识别结果... (%d/%d)' % (attempt, max_attempts))
            try:
                resp = rospy.ServiceProxy('/get_tags/start', Trigger)()
            except rospy.ServiceException as e:
                rospy.logwarn('调用 /get_tags/start 失败(请确认 get_tags 节点已启动): %s' % e)
                rospy.sleep(0.3)
                continue
            finally:
                # 无论成败都 stop 一次, 确保取消图像订阅
                try:
                    rospy.ServiceProxy('/get_tags/stop', Trigger)()
                except rospy.ServiceException:
                    pass
            if not resp.success:
                rospy.logwarn('本次 tag 识别失败: %s' % resp.message)
                rospy.sleep(0.3)
                continue
            tag_id = parse_tag_id(resp.message)
            if tag_id is None:
                rospy.logwarn('无法解析 tag id: %r' % resp.message)
                continue
            if tag_id == 3:
                rospy.loginfo('检测到干扰项 tag3, 忽略并继续识别')
                continue
            shape = TAG_TO_SHAPE.get(tag_id)
            if shape is None:
                rospy.logwarn('未知 tag id=%d, 忽略并继续识别' % tag_id)
                continue
            rospy.loginfo('检测到有效 tag id=%d -> %s' % (tag_id, shape))
            self.detected_tag_id = tag_id
            return shape
        rospy.logerr('多次 tag 识别仍未得到有效目标(1/2)')
        return None

    # ---------------- 测试服务 ----------------
    def test_callback(self, msg):
        """免语音触发整场任务"""
        self.words_callback(String(data=TRIGGER_WORD))
        return TriggerResponse(success=True)

    def start_detect_callback(self, msg):
        """原地执行检测(不导航; 末尾会原地转一圈)"""
        self.execute_detect_sequence(rotate=True)
        return TriggerResponse(success=True, message='shape=%s tag=%s'
                               % (self.detected_shape, self.detected_tag_id))

    def start_detect_still_callback(self, msg):
        """[2] 只识别 AprilTag, 机器人不动作"""
        rospy.loginfo('【测试】检测(不运动)')
        self.execute_detect_sequence(rotate=False)
        return TriggerResponse(success=(self.detected_shape in ('cube', 'box')),
                               message='shape=%s tag=%s'
                               % (self.detected_shape, self.detected_tag_id))

    def start_pick_callback(self, msg):
        """[3] 原地执行"对齐 -> 夹取"完整序列(不导航)"""
        self.execute_pick_sequence()
        return TriggerResponse(success=True)

    def start_pick_direct_callback(self, msg):
        """[4] 位置已摆好, 直接执行形状识别夹取(不对齐/不移动)

        目标形状: 取 /shape_recognition/target_shape;
        为空则用 --shape_recognition/target_shape-- 现有值/缓存的自检结果。
        """
        ok = self.execute_pick_direct_sequence()
        return TriggerResponse(success=ok, message='pick_direct: %s' % ('ok' if ok else 'invalid_shape'))

    def start_align_platform_callback(self, msg):
        """[6] 单独做底盘颜色对齐(颜色由 /position_correction/target_color 指定)

        先用命令改颜色, 例如:
            rosparam set /position_correction/target_color purple_box
            rosparam set /position_correction/target_color box
            rosparam set /position_correction/target_color orange
        """
        color = rospy.get_param('/position_correction/target_color', 'box')
        ok = self._align_platform(color)
        return TriggerResponse(success=ok, message='align_platform: %s %s'
                               % (color, 'ok' if ok else 'timeout'))

    def start_count_cubes_callback(self, msg):
        """[7] 单独统计蓝色正方体数量(会先摆俯视姿态, 不做对齐)"""
        rospy.loginfo('【测试】单独数蓝色正方体')
        n = self._count_blue_cubes()
        self.n_square = n
        return TriggerResponse(success=(n is not None),
                               message='blue_count=%s' % n)

    def start_place_callback(self, msg):
        """原地执行放置(不导航)"""
        self.execute_place_sequence()
        return TriggerResponse(success=True)

    def start_back_callback(self, msg):
        """原地执行返程动作(不导航)"""
        self.execute_back_sequence()
        return TriggerResponse(success=True)

    def start_purple_pick_callback(self, msg):
        """单独跑一轮紫色平台: 颜色对齐 -> 数蓝色方块 -> 夹取(不导航, 原地执行)

        使用当前紫色平台夹取后端(默认 /cube_lab_pick, 可用 purple_pick_ns 切到备用)。
        message 返回: ok(夹到一个) / empty(平台上没有方块) / fail(夹取失败)
        """
        rospy.loginfo('【测试】紫色平台单轮: 对齐 -> 计数 -> 夹取 (后端=%s)'
                      % self.purple_pick_ns)
        result = self.execute_purple_pick_sequence()
        rospy.loginfo('【测试】紫色平台单轮结束: %s' % result)
        return TriggerResponse(success=(result == 'ok'),
                               message='purple_pick: %s' % result)

    def start_aligning_callback(self, msg):
        """对齐测试"""
        self.call_trigger('/position_correction/start')
        self.call_trigger('/position_correction/pick_1')
        rospy.sleep(1)
        self.wait_for_status(
            lambda: rospy.get_param('/position_correction/status', 'stop'),
            'stop', timeout=ALIGN_WAIT_TIMEOUT_SEC,
            desc='position alignment', leave_first=True)
        self.call_trigger('/position_correction/pick_2')
        rospy.sleep(1)
        self.wait_for_status(
            lambda: rospy.get_param('/position_correction/status', 'stop'),
            'stop', timeout=ALIGN_WAIT_TIMEOUT_SEC, desc='position action')
        twist = Twist()
        twist.linear.x = 0.05
        self.mecanum_pub.publish(twist)
        rospy.sleep(float(self.pick_location_time[0]))
        self.mecanum_pub.publish(Twist())
        return TriggerResponse(success=True)


if __name__ == "__main__":
    VoiceControlNavNode('voice_control_nav')
