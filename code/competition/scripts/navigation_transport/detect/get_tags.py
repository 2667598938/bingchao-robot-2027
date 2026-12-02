#!/usr/bin/env python3
# coding=utf8
"""
AprilTag 检测节点(识别形状卡片 tag1/tag2/tag3)

主要流程:
1. ~/start  — 按需订阅相机图像, 循环识别直到有效 tag / 超时 / 取消, tag id 放在
              TriggerResponse.message 中返回(纯数字字符串)
2. 优先返回 tag id 1/2; tag 3 视为干扰项, 继续等待
3. ~/stop   — 取消进行中的识别并取消图像订阅
4. 可选: display:=true 时把标注画面发布到 ~/image_result, 供 rqt_image_view 调试

实现说明:
- 本环境没有可用的 cv_bridge, 图像转换使用 numpy 手动完成(相机为 rgb8)

依赖: dt-apriltags (pip3 install dt-apriltags), numpy, opencv —— 除 dt-apriltags 外
机器人上均已具备。
"""

import threading
import time

import cv2
import numpy as np
from dt_apriltags import Detector

import rospy
from sensor_msgs.msg import Image as RosImage
from std_srvs.srv import Trigger, TriggerResponse


def _adaptive_resize(bgr, max_width, max_height):
    """按最大宽高等比缩小 BGR 图, 不放大"""
    if bgr is None or bgr.size == 0:
        return bgr
    h, w = bgr.shape[:2]
    if w <= 0 or h <= 0:
        return bgr
    scale = min(float(max_width) / float(w), float(max_height) / float(h), 1.0)
    if scale >= 0.999:
        return bgr
    new_w = max(1, int(round(w * scale)))
    new_h = max(1, int(round(h * scale)))
    return cv2.resize(bgr, (new_w, new_h), interpolation=cv2.INTER_AREA)


class GetTagsNode(object):
    """按需 AprilTag 检测节点: ~/start 触发识别, 结果通过服务响应返回"""

    def __init__(self):
        rospy.init_node('get_tags')

        # --- 显示 / 话题 ---
        self.display = bool(rospy.get_param('~display', False))          # 是否发布调试图
        self.display_max_width = int(rospy.get_param('~display_max_width', 640))
        self.display_max_height = int(rospy.get_param('~display_max_height', 480))
        self.image_topic = rospy.get_param('~image_topic', '/astra_camera/rgb/image_raw')
        # --- 检测 ---
        self.tag_family = rospy.get_param('~tag_family', 'tag36h11')     # tag 族名
        self.detect_timeout_sec = float(rospy.get_param('~detect_timeout_sec', 30.0))
        raw_ids = rospy.get_param('~target_tag_ids', [])                 # 空=接受所有 id
        self.target_tag_ids = {int(i) for i in raw_ids} if raw_ids else None

        # 构造参数(依赖包内置 libapriltag.so 的回退加载)
        self.at_detector = Detector(
            searchpath=['apriltags'],
            families=self.tag_family,
            nthreads=4,
            quad_decimate=1.0,
            quad_sigma=0.0,
            refine_edges=1,
            decode_sharpening=0.25,
            debug=0,
        )

        self._img_lock = threading.Lock()      # 保护最新帧
        self._sub_lock = threading.Lock()      # 保护订阅句柄
        self._detect_lock = threading.Lock()   # 保证同时仅一次检测
        self._latest_bgr = None
        self._detecting = False
        self._cancel = False
        self._image_sub = None

        self.result_pub = rospy.Publisher('~image_result', RosImage, queue_size=1)

        rospy.Service('~start', Trigger, self._start_cb)
        rospy.Service('~stop', Trigger, self._stop_cb)

        rospy.loginfo('get_tags ready: image=%s, family=%s, display=%s'
                      % (self.image_topic, self.tag_family, self.display))

    def _subscribe_image(self):
        """若尚未订阅则创建相机图像订阅(按需订阅, 平时不占带宽)"""
        with self._sub_lock:
            if self._image_sub is not None:
                return
            self._image_sub = rospy.Subscriber(
                self.image_topic, RosImage, self._image_cb, queue_size=1)
            rospy.loginfo('已订阅图像话题: %s' % self.image_topic)

    def _unsubscribe_image(self):
        """注销相机订阅并清空缓存帧"""
        with self._sub_lock:
            sub = self._image_sub
            self._image_sub = None
        if sub is not None:
            try:
                sub.unregister()
                rospy.loginfo('已取消订阅图像话题: %s' % self.image_topic)
            except Exception as e:
                rospy.logwarn('取消图像订阅异常: %s' % e)
        with self._img_lock:
            self._latest_bgr = None

    def _image_cb(self, msg):
        """识别进行中时, 将最新一帧转为 BGR 并缓存(无 cv_bridge, 手动转换)"""
        if not self._detecting:
            return
        try:
            rgb = np.ndarray(shape=(msg.height, msg.width, 3),
                             dtype=np.uint8, buffer=msg.data)
            if msg.encoding == 'bgr8':
                bgr = rgb.copy()
            else:
                # astra 相机为 rgb8; 其他编码也按 rgb8 处理
                bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        except Exception as e:
            rospy.logwarn('图像转换失败: %s' % e)
            return
        with self._img_lock:
            self._latest_bgr = bgr

    def _detect_once(self, bgr):
        """对单帧做 AprilTag 检测, 为匹配 id 绘制标注; 返回 (去重排序 id 列表, 标注图)"""
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        tags = self.at_detector.detect(gray, False, None, 0.025)

        found = []
        for tag in tags:
            tid = int(tag.tag_id)
            if self.target_tag_ids is not None and tid not in self.target_tag_ids:
                continue
            found.append(tid)
            corners = tag.corners.astype(int)
            cv2.drawContours(bgr, [corners], -1, (0, 255, 255), 2, cv2.LINE_AA)
            center = tuple(np.round(tag.center).astype(int))
            label = 'tag%d' % tid
            cv2.putText(bgr, label,
                        (center[0] - 4 * len(label), center[1] + 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        text = 'tag_id=' + (','.join(str(i) for i in found) if found else '-')
        cv2.putText(bgr, text, (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        return sorted(set(found)), bgr

    def _publish_display_image(self, bgr):
        """display:=true 时把缩小后的标注图发布到 ~/image_result(手动构造消息)"""
        if not self.display or bgr is None:
            return
        vis = _adaptive_resize(bgr, self.display_max_width, self.display_max_height)
        msg = RosImage()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = 'get_tags'
        msg.height, msg.width = vis.shape[:2]
        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = msg.width * 3
        msg.data = vis.tobytes()
        self.result_pub.publish(msg)

    def _start_cb(self, req):
        """阻塞式检测循环, 直到有效 tag / 超时 / 取消, 结果放入 message 返回"""
        if not self._detect_lock.acquire(blocking=False):
            return TriggerResponse(success=False,
                                   message='正在检测中, 请先调用 ~/stop 或等待结束')

        got_frame = False
        try:
            self._cancel = False
            self._detecting = True
            with self._img_lock:
                self._latest_bgr = None
            self._subscribe_image()
            rospy.loginfo('开始检测 tag ...')

            deadline = time.time() + max(0.0, self.detect_timeout_sec)
            while not rospy.is_shutdown() and not self._cancel:
                if time.time() >= deadline:
                    if not got_frame:
                        text = ('检测超时(%.1fs)且未收到任何图像, 请检查相机话题: %s'
                                % (self.detect_timeout_sec, self.image_topic))
                    else:
                        text = '检测超时(%.1fs), 未识别到有效 tag' % self.detect_timeout_sec
                    rospy.logwarn(text)
                    return TriggerResponse(success=False, message=text)

                # 取最新帧后清空, 避免重复处理旧图
                with self._img_lock:
                    bgr = None if self._latest_bgr is None else self._latest_bgr.copy()
                    self._latest_bgr = None

                if bgr is None:
                    time.sleep(0.02)
                    continue
                got_frame = True

                tag_ids, vis = self._detect_once(bgr)
                self._publish_display_image(vis)
                # tag3 为干扰项: 优先返回 1/2; 仅有 3 时继续等待
                actionable = [tid for tid in tag_ids if tid != 3]
                if actionable:
                    tag_id = int(actionable[0])
                    rospy.loginfo('检测到 tag id=%d, 停止识别' % tag_id)
                    return TriggerResponse(success=True, message=str(tag_id))
                if tag_ids:
                    rospy.loginfo('仅检测到干扰项 tag=%s, 继续等待有效 tag' % tag_ids)

            return TriggerResponse(success=False, message='检测已取消')
        finally:
            # 无论成功/超时/取消/异常, 结束时一律取消图像订阅
            self._detecting = False
            self._unsubscribe_image()
            self._detect_lock.release()

    def _stop_cb(self, req):
        """取消检测并取消相机订阅"""
        self._cancel = True
        self._detecting = False
        self._unsubscribe_image()
        rospy.loginfo('已停止检测并取消图像订阅')
        return TriggerResponse(success=True, message='已停止检测并取消图像订阅')


if __name__ == '__main__':
    try:
        GetTagsNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
