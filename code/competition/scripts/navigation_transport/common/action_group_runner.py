#!/usr/bin/env python3
# coding=utf8
"""
Hiwonder 动作组(.d6a)执行器(SQLite 格式)

读取 arm_pc 上位机生成的 .d6a 格式(SQLite 数据库, 参照 arm_pc/action_group_controller.py):
  每行 = (序号, 执行时长ms, 舵机1位, 舵机2位, 舵机3位, 舵机4位, 舵机5位, 舵机10位)
其中第 6 个位置列对应夹爪舵机 10(与 arm_pc 控制器 i+1==6 -> id 10 的映射一致)。

解析动作组文件并逐行驱动总线舵机, 供 get_boxes / cube_lab_pick 使用。
"""

import os
import sqlite3
import time

from servo_controllers.bus_servo_control import set_servos

# .d6a 位置列 -> 舵机 id 映射(前 5 列 = 舵机 1-5, 第 6 列 = 舵机 10 夹爪)
_SERVO_ID_MAP = (1, 2, 3, 4, 5, 10)


def stem_action_name(name):
    """去掉动作组名可选的 .d6a 后缀"""
    if not name:
        return name
    n = str(name).strip()
    if n.lower().endswith('.d6a'):
        return n[:-4]
    return n


def read_action_rows(path):
    """读取 .d6a(SQLite) 的 ActionGroup 表, 返回行列表"""
    con = sqlite3.connect(path)
    try:
        cur = con.cursor()
        cur.execute('select * from ActionGroup')
        return cur.fetchall()
    finally:
        con.close()


class ActionGroupRunner(object):
    """读取 ActionGroups 目录下的 .d6a 文件并顺序执行"""

    def __init__(self, servos_pub, action_groups_path):
        """
        Args:
            servos_pub: 舵机话题 publisher(/servo_controllers/port_id_1/multi_id_pos_dur)
            action_groups_path: ActionGroups 目录路径
        """
        self.servos_pub = servos_pub
        self.action_groups_path = action_groups_path

    def has_action(self, name):
        """动作组文件是否存在"""
        path = os.path.join(self.action_groups_path, stem_action_name(name) + '.d6a')
        return os.path.isfile(path)

    def run_action(self, name, log=None):
        """执行动作组; 文件不存在或格式异常时抛 RuntimeError"""
        stem = stem_action_name(name)
        path = os.path.join(self.action_groups_path, stem + '.d6a')
        if not os.path.isfile(path):
            raise RuntimeError('动作组文件不存在: %s' % path)
        if log is not None:
            log('执行动作组: %s (%s)' % (stem, path))
        try:
            rows = read_action_rows(path)
        except sqlite3.Error as exc:
            raise RuntimeError('动作组 %s 读取失败(SQLite): %s' % (stem, exc))
        if not rows:
            raise RuntimeError('动作组 %s 为空: %s' % (stem, path))

        for row_no, act in enumerate(rows, 1):
            if act is None or len(act) < 3:
                continue
            try:
                duration = float(act[1]) / 1000.0
            except (TypeError, ValueError):
                raise RuntimeError(
                    '动作组 %s 第 %d 行时长格式错误: %r' % (stem, row_no, act))
            positions = []
            for i, pos in enumerate(act[2:2 + len(_SERVO_ID_MAP)]):
                try:
                    positions.append((_SERVO_ID_MAP[i], int(pos)))
                except (TypeError, ValueError):
                    raise RuntimeError(
                        '动作组 %s 第 %d 行舵机位置格式错误: %r'
                        % (stem, row_no, act))
            if positions:
                set_servos(self.servos_pub, duration, tuple(positions))
                time.sleep(duration + 0.05)
