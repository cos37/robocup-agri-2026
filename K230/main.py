# ============================================================
# K230 农业采摘视觉主程序
#
# 通信规则：
# MCU -> K230 : 0x25 + CMD + 0xAA
# K230 -> MCU : 0x25 + CMD + DATA
#
# CMD 1 : GET_DXDY      纯感知，返回目标中心相对图像中心的 dx/dy
# CMD 2 : GET_TYPE      纯感知，返回成熟/坏果标志 + 水果名称字符串
# CMD 3 : GET_XYZ       纯感知，预留 XYZ
# CMD 4 : GET_QR        扫描二维码，一次性返回抓取/运动位置顺序
# CMD 5 : GET_DECISION  结合 QR + 当前视觉结果判断是否抓取
#
# 重要约束：
# 1. C区每个二维码任务点，MCU只对该点发送一次“终结性”CMD5。
#    CMD5返回 GRAB/BAD/IMMATURE/WRONG_TYPE 后，K230会推进到下一任务。
#    NO_TARGET/QR_NOT_READY 不推进。
# 2. B区每棵树有2个果实；每个果实处理一次CMD5，两个果实处理完后进入下一棵树。
# 3. BAD优先级最高：一旦当前识别结果为bad，CMD5直接返回DECISION_BAD_GRAB，
#    表示坏果需要抓取并移除，不再检查二维码种类和成熟度。
# ============================================================

# 导入必要的库
from libs.PipeLine import PipeLine, ScopedTiming
from libs.AIBase import AIBase
from libs.AI2D import Ai2d
from libs.YOLO import YOLOv8
from libs.Utils import *
import utime
import os
import ujson
from media.media import *
from time import *
import nncase_runtime as nn
import ulab.numpy as np
import time
import image
import random
import gc
import sys
import aidemo
from media.sensor import Sensor
from media.display import Display
from media.media import MediaManager
from ybUtils.YbUart import YbUart
import struct


# ============================================================
# UART协议常量
# ============================================================
FRAME_HEADER = 0x25
FRAME_TAIL   = 0xAA

# MCU -> K230 命令
K230_GET_DXDY     = 1
K230_GET_TYPE     = 2
K230_GET_XYZ      = 3
K230_GET_QR       = 4
K230_GET_DECISION = 5


# ============================================================
# CMD2 目标属性标志
# ============================================================
# 用户当前MCU协议：
# 成熟   = OBJ_RIPE
# 坏果   = OBJ_GOOFF
# 未成熟 = 0x00
# 无目标 = 0xFF
OBJ_RIPE      = 0x80
OBJ_GOOFF     = 0x40
OBJ_NO_TARGET = 0xFF


# ============================================================
# 内部水果编号
# 保留旧版经过验证的编号，QR匹配继续使用同一套编号
# ============================================================
FRUIT_APPLE   = 11
FRUIT_PEAR    = 12
FRUIT_NANGUA  = 13
FRUIT_LAJIAO  = 14
FRUIT_TOMATO  = 15
FRUIT_ONION   = 16
FRUIT_BAD     = 20


# ============================================================
# 成熟度内部编号
# ============================================================
STATE_RIPE     = 18
STATE_IMMATURE = 19
STATE_BAD      = 20


# ============================================================
# CMD5 决策码
# ============================================================
DECISION_SKIP          = 0x00  # 通用跳过/不抓
DECISION_GRAB          = 0x01  # 正常成熟且满足任务要求 -> 抓取
DECISION_BAD_GRAB      = 0x02  # 坏果 -> 也要抓取，但执行坏果移除流程
DECISION_IMMATURE      = 0x03  # 未成熟 -> 不抓，可播报未成熟
DECISION_WRONG_TYPE    = 0x04  # 与二维码要求不符 -> 不抓，可播报种类不符
DECISION_QR_NOT_READY  = 0x05  # B/C二维码尚未解析完成
DECISION_TASK_DONE     = 0x06  # 当前B/C二维码任务全部完成
DECISION_NO_TARGET     = 0xFF  # 当前没有有效视觉目标


# ============================================================
# QR区域状态
# ============================================================
QR_AREA_NONE = 0
QR_AREA_B    = 1
QR_AREA_C    = 2

# QR扫描超时
QR_SCAN_TIMEOUT_MS = 3000

# YOLO偶发掉帧容忍时间；超过后current_result清空
RESULT_HOLD_MS = 300


# ============================================================
# UART初始化
# ============================================================
uart = YbUart(baudrate=115200)


class FruitDetector(YOLOv8):
    """
    K230视觉模块：
    - 持续YOLO感知
    - MCU查询式通信
    - 二维码解析
    - B/C区抓取合法性判断
    """

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)

        # ------------------------------------------------------------
        # 当前视觉检测状态
        # ------------------------------------------------------------
        self.current_result = None
        # (x, y, w, h, class_id, confidence)

        self.detected_something = False
        self.last_seen_ms = 0
        self.bad_id = None

        self.last_dx = 0
        self.last_dy = 0

        # ------------------------------------------------------------
        # UART接收缓存
        # 解决3字节命令可能被分包/粘包的问题
        # ------------------------------------------------------------
        self.rx_buffer = b''

        # ------------------------------------------------------------
        # YOLO class_id -> [旧版水果编号, 成熟状态]
        #
        # 统一规则：
        # xxx-0 = 未成熟
        # xxx-1 = 成熟
        # ------------------------------------------------------------
        self.transform_list = [
            [FRUIT_TOMATO, STATE_IMMATURE],  # 0 tomato-0
            [FRUIT_TOMATO, STATE_RIPE],      # 1 tomato-1
            [FRUIT_LAJIAO, STATE_IMMATURE],  # 2 lajiao-0
            [FRUIT_LAJIAO, STATE_RIPE],      # 3 lajiao-1
            [FRUIT_NANGUA, STATE_IMMATURE],  # 4 nangua-0
            [FRUIT_NANGUA, STATE_RIPE],      # 5 nangua-1
            [FRUIT_ONION, STATE_IMMATURE],   # 6 onion-0
            [FRUIT_ONION, STATE_RIPE],       # 7 onion-1
            [FRUIT_BAD, STATE_BAD],          # 8 bad
            [FRUIT_APPLE, STATE_IMMATURE],   # 9 apple-0
            [FRUIT_APPLE, STATE_RIPE],       # 10 apple-1
            [FRUIT_PEAR, STATE_IMMATURE],    # 11 pear-0
            [FRUIT_PEAR, STATE_RIPE],        # 12 pear-1
        ]

        # ------------------------------------------------------------
        # QR状态
        # ------------------------------------------------------------
        self.qr_scan_pending = False
        self.qr_scan_start_ms = 0
        self.qr_area = QR_AREA_NONE
        self.qr_valid = False
        # MCU是否已经请求进入B/C二维码任务。用于防止QR解析失败后误按A区抓取。
        self.qr_requested = False
        self.qr_payload = ""

        # 二维码中的水果计划，使用旧版水果编号
        self.qr_fruit_list = []

        # 一次性返回给MCU的位置运动顺序
        self.qr_position_list = []

        # ------------------------------------------------------------
        # B区状态
        # 8棵树，每棵树2个果实
        # ------------------------------------------------------------
        self.b_tree_index = 0
        self.b_fruit_in_tree = 0

        # ------------------------------------------------------------
        # C区状态
        # 8组 (fruit, position)，严格按二维码顺序处理
        # ------------------------------------------------------------
        self.c_task_index = 0

        # 调试：保存最后一次CMD5结果
        self.last_decision = DECISION_NO_TARGET

    # ================================================================
    # UART基础通信
    # ================================================================

    def send_binary_frame(self, cmd, data=b''):
        """
        K230 -> MCU
        0x25 + cmd + data
        回复不加0xAA。
        """
        frame = bytes([FRAME_HEADER, cmd]) + data
        uart.send(frame)

    def read_command(self):
        """
        MCU -> K230固定3字节：
            0x25 + CMD + 0xAA

        使用缓存解析，避免read()分包/粘包导致丢命令。
        每次最多返回一个有效CMD，其余字节保留到下一轮。
        """
        data = uart.read()

        if data is not None:
            try:
                self.rx_buffer += bytes(data)
            except:
                return None

        while len(self.rx_buffer) >= 3:
            # 寻找帧头
            header_pos = self.rx_buffer.find(bytes([FRAME_HEADER]))

            if header_pos < 0:
                self.rx_buffer = b''
                return None

            if header_pos > 0:
                self.rx_buffer = self.rx_buffer[header_pos:]

            if len(self.rx_buffer) < 3:
                return None

            # 固定3字节命令
            if self.rx_buffer[2] != FRAME_TAIL:
                # 当前0x25不是有效帧头，丢1字节继续寻找
                self.rx_buffer = self.rx_buffer[1:]
                continue

            cmd = self.rx_buffer[1]
            self.rx_buffer = self.rx_buffer[3:]

            if cmd in (
                K230_GET_DXDY,
                K230_GET_TYPE,
                K230_GET_XYZ,
                K230_GET_QR,
                K230_GET_DECISION,
            ):
                return cmd

        return None

    # ================================================================
    # CMD1 : DX/DY
    # ================================================================

    def handle_get_dxdy(self):
        """
        保持之前已经验证过的DXDY格式：

        MCU  -> K230 : 25 01 AA
        K230 -> MCU  : 25 01 02 dxH dxL dyH dyL

        data = type(1B=2) + dx(int16 BE) + dy(int16 BE)
        """
        if self.current_result is None:
            dx, dy = 0, 0
        else:
            x, y, w, h, class_id, confidence = self.current_result
            dx = (x + w // 2) - 320
            dy = (y + h // 2) - 240

        self.last_dx = dx
        self.last_dy = dy

        data = struct.pack('>Bhh', 2, dx, dy)
        self.send_binary_frame(K230_GET_DXDY, data)
        print("DXDY reply: dx={}, dy={}".format(dx, dy))

    # ================================================================
    # CMD2 : TYPE，纯视觉感知
    # ================================================================

    def handle_get_type(self):
        """
        MCU  -> K230 : 25 02 AA

        正常目标：
            K230 -> MCU : 25 02 FLAG name\r

        FLAG：
            0x80 = 成熟
            0x40 = 坏果
            0x00 = 未成熟
            0xFF = 无目标（此时不发送name，只保留\r结束符）

        例：
            25 02 80 nangua\r   成熟南瓜
            25 02 00 nangua\r   未成熟南瓜
            25 02 40 bad\r      坏果
            25 02 FF \r         无目标
        """
        if self.current_result is None:
            data = bytes([OBJ_NO_TARGET]) + b'\r'
            self.send_binary_frame(K230_GET_TYPE, data)
            print("TYPE reply: NO_TARGET")
            return

        x, y, w, h, class_id, confidence = self.current_result

        # bad优先
        if class_id == 8:
            flag = OBJ_GOOFF
            name = "bad"
        else:
            fruit_state = self.transform_list[class_id][1]
            fruit_code = self.transform_list[class_id][0]

            if fruit_state == STATE_RIPE:
                flag = OBJ_RIPE
            else:
                # 未成熟按当前MCU协议就是0x00
                flag = 0x00

            name = self._fruit_code_to_ascii(fruit_code)

        data = bytes([flag]) + name.encode('ascii') + b'\r'
        self.send_binary_frame(K230_GET_TYPE, data)

        print(
            "TYPE reply: flag=0x{:02X}, name={}".format(
                flag,
                name
            )
        )

    # ================================================================
    # CMD3 : XYZ
    # ================================================================

    def handle_get_xyz(self):
        """
        暂未实现，保持原来的预留格式：
        25 03 01 x(float) y(float) z(float)
        """
        data = struct.pack('>Bfff', 1, 0.0, 0.0, 0.0)
        self.send_binary_frame(K230_GET_XYZ, data)
        print("XYZ reply: (0,0,0), not implemented")

    # ================================================================
    # CMD4 : QR扫描状态机
    # ================================================================

    def start_qr_scan(self):
        """
        收到 25 04 AA 后进入QR扫描状态。

        QR识别成功：
            25 04 COUNT POS1 POS2 ... POSN

        QR超时/解析失败：
            25 04 00
        """
        self.qr_scan_pending = True
        self.qr_scan_start_ms = utime.ticks_ms()
        self.qr_requested = True

        # 新一轮二维码任务，先清空旧任务，防止旧数据误用
        self.qr_area = QR_AREA_NONE
        self.qr_valid = False
        self.qr_payload = ""
        self.qr_fruit_list = []
        self.qr_position_list = []

        self.b_tree_index = 0
        self.b_fruit_in_tree = 0
        self.c_task_index = 0

        # QR扫描期间清掉旧视觉目标，避免CMD5误用扫描前结果
        self.current_result = None
        self.bad_id = None

        print("QR scan started")

    def process_qr_frame(self, pl, img):
        """
        QR扫描状态每帧调用。
        使用旧版已经验证过的 image.find_qrcodes() 方式。
        """
        pl.osd_img.clear()

        qr_codes = img.find_qrcodes()

        if len(qr_codes) > 0:
            qr = qr_codes[0]
            payload = qr.payload()

            # 画二维码框
            x, y, w, h = qr.rect()
            pl.osd_img.draw_rectangle(
                x, y, w, h,
                thickness=2,
                color=(200, 0, 0)
            )

            # 显示payload
            pl.osd_img.draw_string_advanced(
                0, 0, 24,
                payload,
                color=(255, 255, 255)
            )

            ok = self._parse_qr_payload(payload)

            if ok:
                self.qr_scan_pending = False
                self.qr_valid = True
                self.qr_payload = payload

                # 一次性将运动/抓取位置顺序发给MCU
                # B区固定 1..8
                # C区按二维码给出的顺序
                count = len(self.qr_position_list)
                data = bytes([count] + self.qr_position_list)
                self.send_binary_frame(K230_GET_QR, data)

                print(
                    "QR reply: area={}, fruits={}, positions={}".format(
                        self.qr_area,
                        self.qr_fruit_list,
                        self.qr_position_list
                    )
                )
                return True

            # 找到了QR，但格式不符合要求；继续扫到超时
            pl.osd_img.draw_string_advanced(
                10, 400, 24,
                "QR format invalid",
                color=(255, 255, 255)
            )

        # 超时
        now_ms = utime.ticks_ms()
        if now_ms - self.qr_scan_start_ms > QR_SCAN_TIMEOUT_MS:
            self.qr_scan_pending = False
            self.qr_valid = False
            self.send_binary_frame(K230_GET_QR, bytes([0]))
            print("QR reply: timeout / invalid")
            return False

        return False

    def _parse_qr_payload(self, payload):
        """
        参考旧版二维码解析：
            lines = payload.splitlines()
            fruit_list = lines[:-1]
            number = last_line.split(',')

        这里在旧格式基础上扩展B/C自动判断。

        支持：
        1. C区旧版已验证格式：
               番茄
               洋葱
               ...共8行水果
               4,3,1,10,8,9,2,11

        2. C区规则文本可能出现的16行格式：
               前8行水果名
               后8行位置数字

        3. C区每行配对格式（兼容）：
               番茄,4
               洋葱,3
               ...共8行

        4. B区：
               只有8行水果名
               从上到下自动对应树1~8

        QR中的水果名统一转换成旧版水果编号，
        后续匹配继续使用：
            detected_fruit_code != qr_fruit_list[index]
        与旧版逻辑保持一致。
        """
        try:
            lines = []
            for line in payload.splitlines():
                line = line.strip()
                if line:
                    lines.append(line)

            if len(lines) == 0:
                return False

            # --------------------------------------------------------
            # C格式1：旧版验证格式，最后一行是逗号分隔位置序列
            # --------------------------------------------------------
            last_line = lines[-1].replace('，', ',')
            if ',' in last_line:
                pos_tokens = [x.strip() for x in last_line.split(',') if x.strip()]

                if self._all_integer_tokens(pos_tokens):
                    fruit_lines = lines[:-1]
                    positions = [int(x) for x in pos_tokens]

                    fruit_codes = self._qr_names_to_codes(fruit_lines)

                    if (
                        fruit_codes is not None
                        and len(fruit_codes) == 8
                        and len(positions) == 8
                        and self._valid_c_positions(positions)
                    ):
                        self.qr_area = QR_AREA_C
                        self.qr_fruit_list = fruit_codes
                        self.qr_position_list = positions
                        self.c_task_index = 0
                        return True

            # --------------------------------------------------------
            # C格式2：前8行水果，后8行数字
            # --------------------------------------------------------
            if len(lines) == 16:
                fruit_lines = lines[:8]
                pos_lines = lines[8:]

                if self._all_integer_tokens(pos_lines):
                    positions = [int(x) for x in pos_lines]
                    fruit_codes = self._qr_names_to_codes(fruit_lines)

                    if (
                        fruit_codes is not None
                        and len(fruit_codes) == 8
                        and self._valid_c_positions(positions)
                    ):
                        self.qr_area = QR_AREA_C
                        self.qr_fruit_list = fruit_codes
                        self.qr_position_list = positions
                        self.c_task_index = 0
                        return True

            # --------------------------------------------------------
            # C格式3：8行，每行 “水果,位置”
            # --------------------------------------------------------
            if len(lines) == 8:
                pair_fruits = []
                pair_positions = []
                pair_ok = True

                for line in lines:
                    temp = line.replace('，', ',').replace(':', ',').replace('：', ',')
                    parts = [x.strip() for x in temp.split(',') if x.strip()]

                    if len(parts) != 2:
                        pair_ok = False
                        break

                    fruit_code = self._qr_name_to_code(parts[0])

                    if fruit_code is None or not self._is_integer_string(parts[1]):
                        pair_ok = False
                        break

                    pair_fruits.append(fruit_code)
                    pair_positions.append(int(parts[1]))

                if pair_ok and self._valid_c_positions(pair_positions):
                    self.qr_area = QR_AREA_C
                    self.qr_fruit_list = pair_fruits
                    self.qr_position_list = pair_positions
                    self.c_task_index = 0
                    return True

            # --------------------------------------------------------
            # B区：只有8行水果名，按行对应树1~8
            # --------------------------------------------------------
            if len(lines) == 8:
                fruit_codes = self._qr_names_to_codes(lines)

                if fruit_codes is not None and len(fruit_codes) == 8:
                    self.qr_area = QR_AREA_B
                    self.qr_fruit_list = fruit_codes
                    self.qr_position_list = [1, 2, 3, 4, 5, 6, 7, 8]
                    self.b_tree_index = 0
                    self.b_fruit_in_tree = 0
                    return True

        except Exception as e:
            print("QR parse error:", e)

        return False

    # ================================================================
    # CMD5 : 抓取决策
    # ================================================================

    def handle_get_decision(self):
        """
        MCU -> K230 : 25 05 AA
        K230 -> MCU : 25 05 DECISION

        决策优先级：
        1. 无目标
        2. bad -> 一定返回BAD_GRAB，需要抓取并移除
        3. 未成熟 -> 不抓
        4. B/C二维码类型匹配判断
        5. 成熟且匹配 -> 正常抓取

        注意：
        - BAD不受二维码种类约束。
        - C区沿用旧代码的匹配思想：
              transform_list[class_id][0]
              与 qr_fruit_list[c_task_index]
          直接比较。
        """
        decision = self._calculate_decision()
        self.last_decision = decision

        self.send_binary_frame(
            K230_GET_DECISION,
            bytes([decision])
        )

        print(
            "DECISION reply: 0x{:02X}, area={}, Btree={}, Bfruit={}, Ctask={}".format(
                decision,
                self.qr_area,
                self.b_tree_index,
                self.b_fruit_in_tree,
                self.c_task_index
            )
        )

        # 与旧代码一致：
        # 未成熟、种类不匹配也视为“当前任务已经判断完”，继续下一个顺序。
        # bad也要抓取/移除，处理完也进入下一个任务。
        if decision in (
            DECISION_GRAB,
            DECISION_BAD_GRAB,
            DECISION_IMMATURE,
            DECISION_WRONG_TYPE,
        ):
            self._advance_task_after_decision()

    def _calculate_decision(self):
        """根据当前视觉结果 + QR任务计算CMD5。"""

        # ------------------------------------------------------------
        # 1. 无目标
        # ------------------------------------------------------------
        if self.current_result is None:
            return DECISION_NO_TARGET

        x, y, w, h, class_id, confidence = self.current_result

        # ------------------------------------------------------------
        # 2. BAD最高优先级
        #    一旦识别到bad：直接抓取并执行坏果移除
        #    不检查成熟度，不检查QR是否匹配
        # ------------------------------------------------------------
        if class_id == 8:
            return DECISION_BAD_GRAB

        detected_fruit_code = self.transform_list[class_id][0]
        detected_state = self.transform_list[class_id][1]

        # ------------------------------------------------------------
        # 3. 未成熟不抓
        # ------------------------------------------------------------
        if detected_state == STATE_IMMATURE:
            return DECISION_IMMATURE

        # 理论上普通目标这里只剩成熟
        if detected_state != STATE_RIPE:
            return DECISION_SKIP

        # ------------------------------------------------------------
        # 4. MCU已经请求二维码任务，但QR尚未解析成功
        #    此时禁止把成熟目标误当成A区目标抓取。
        # ------------------------------------------------------------
        if self.qr_requested and not self.qr_valid:
            return DECISION_QR_NOT_READY

        # ------------------------------------------------------------
        # 5. 从未进入二维码任务：按A区/普通区域处理
        #    成熟 -> 可以正常抓
        # ------------------------------------------------------------
        if self.qr_area == QR_AREA_NONE:
            return DECISION_GRAB

        # ------------------------------------------------------------
        # 6. B区
        # 8棵树，每棵树二维码指定一种水果；每树2果
        # ------------------------------------------------------------
        if self.qr_area == QR_AREA_B:
            if self.b_tree_index >= len(self.qr_fruit_list):
                return DECISION_TASK_DONE

            expected_fruit_code = self.qr_fruit_list[self.b_tree_index]

            if detected_fruit_code != expected_fruit_code:
                return DECISION_WRONG_TYPE

            return DECISION_GRAB

        # ------------------------------------------------------------
        # 7. C区
        # 参考旧版：
        # transform_list[now_label_id][0] != fruit_list[order]
        # 即“当前识别水果编号”和“二维码当前序号的要求”直接比较。
        # ------------------------------------------------------------
        if self.qr_area == QR_AREA_C:
            if self.c_task_index >= len(self.qr_fruit_list):
                return DECISION_TASK_DONE

            expected_fruit_code = self.qr_fruit_list[self.c_task_index]

            if detected_fruit_code != expected_fruit_code:
                return DECISION_WRONG_TYPE

            # 类型正确 + 前面已确认成熟
            return DECISION_GRAB

        return DECISION_SKIP

    def _advance_task_after_decision(self):
        """
        CMD5出现终结性结果后推进二维码任务。

        C区：每判断完一个点 -> task_index + 1

        B区：每棵树有2个果实：
             fruit_in_tree + 1
             两个果实完成后 -> tree_index + 1
        """
        if self.qr_area == QR_AREA_C:
            if self.c_task_index < len(self.qr_fruit_list):
                self.c_task_index += 1

        elif self.qr_area == QR_AREA_B:
            self.b_fruit_in_tree += 1

            if self.b_fruit_in_tree >= 2:
                self.b_fruit_in_tree = 0
                self.b_tree_index += 1

    # ================================================================
    # QR名称/水果编号辅助函数
    # ================================================================

    def _qr_name_to_code(self, name):
        """二维码水果名 -> 旧版水果编号。"""
        name = name.strip().lower()

        if name in ("番茄", "西红柿", "tomato", "toma"):
            return FRUIT_TOMATO

        if name in ("辣椒", "lajiao", "pepper"):
            return FRUIT_LAJIAO

        if name in ("南瓜", "nangua", "pumpkin"):
            return FRUIT_NANGUA

        if name in ("洋葱", "onion"):
            return FRUIT_ONION

        if name in ("苹果", "apple"):
            return FRUIT_APPLE

        if name in ("梨", "梨子", "pear"):
            return FRUIT_PEAR

        return None

    def _qr_names_to_codes(self, names):
        result = []

        for name in names:
            code = self._qr_name_to_code(name)

            if code is None:
                return None

            result.append(code)

        return result

    def _fruit_code_to_ascii(self, fruit_code):
        """旧版水果编号 -> CMD2 ASCII名称。"""
        if fruit_code == FRUIT_TOMATO:
            return "tomato"
        elif fruit_code == FRUIT_LAJIAO:
            return "lajiao"
        elif fruit_code == FRUIT_NANGUA:
            return "nangua"
        elif fruit_code == FRUIT_ONION:
            return "onion"
        elif fruit_code == FRUIT_APPLE:
            return "apple"
        elif fruit_code == FRUIT_PEAR:
            return "pear"
        elif fruit_code == FRUIT_BAD:
            return "bad"

        return "unknown"

    def _is_integer_string(self, text):
        try:
            int(text)
            return True
        except:
            return False

    def _all_integer_tokens(self, tokens):
        if len(tokens) == 0:
            return False

        for token in tokens:
            if not self._is_integer_string(token):
                return False

        return True

    def _valid_c_positions(self, positions):
        """
        C区规则位置编号为1~12，二维码一共8个任务。
        """
        if len(positions) != 8:
            return False

        for pos in positions:
            if pos < 1 or pos > 12:
                return False

        return True

    # ================================================================
    # YOLO检测与显示
    # ================================================================

    def detect_box(self, pl, dets):
        """
        返回面积最大的有效目标。

        bad处理沿用旧方案：
        - 只要当前画面检测到class_id=8，就把当前目标属性视为bad；
        - dx/dy仍使用面积最大的果实/目标框中心，适合bad标签贴在果实上的情况。
        """
        with ScopedTiming("display_draw", self.debug_mode > 0):
            pl.osd_img.clear()

            if dets == [[], [], []]:
                return None

            valid_boxes = []

            for i in range(len(dets[0])):
                w = dets[0][i][2]
                h = dets[0][i][3]

                if w > 0 and h > 0:
                    valid_boxes.append(i)

            if not valid_boxes:
                return None

            # 每帧重新判断bad，防止上一帧bad残留
            self.bad_id = None

            all_class_id = [dets[1][i] for i in valid_boxes]

            if 8 in all_class_id:
                bad_pos = all_class_id.index(8)
                self.bad_id = valid_boxes[bad_pos]

            # 取面积最大的有效目标框作为机械臂/底盘对准对象
            areas = [
                dets[0][i][2] * dets[0][i][3]
                for i in valid_boxes
            ]
            max_idx = valid_boxes[areas.index(max(areas))]

            x, y, w, h = dets[0][max_idx]

            if self.bad_id is not None:
                # 坏果标签存在：属性直接视为bad
                class_id = 8
                confidence = dets[2][self.bad_id]
            else:
                class_id = dets[1][max_idx]
                confidence = dets[2][max_idx]

            x, y, w, h = map(int, (x, y, w, h))

            return x, y, w, h, class_id, confidence

    def draw_result(self, pl, dets):
        """
        持续更新current_result并显示。
        不主动发送任何串口动作指令。
        """
        result = self.detect_box(pl, dets)
        now_ms = utime.ticks_ms()

        if result is not None:
            self.current_result = result
            self.detected_something = True
            self.last_seen_ms = now_ms

            x, y, w, h, class_id, confidence = result
            self.last_dx = (x + w // 2) - 320
            self.last_dy = (y + h // 2) - 240

            # 检测框
            pl.osd_img.draw_rectangle(
                x, y, w, h,
                color=self.colors[class_id],
                thickness=4
            )

            # 类别 + 置信度
            pl.osd_img.draw_string_advanced(
                x, y - 50, 32,
                " {} {:.2f}".format(
                    self.labels[class_id],
                    confidence
                ),
                color=self.colors[class_id]
            )

        else:
            self.detected_something = False
            self.last_dx = 0
            self.last_dy = 0

            # 允许极短时间掉帧，但不保留旧结果数秒，避免CMD5误判旧目标
            if now_ms - self.last_seen_ms > RESULT_HOLD_MS:
                self.current_result = None
                self.bad_id = None

        # 左上角显示dx/dy
        pl.osd_img.draw_string_advanced(
            10, 10, 24,
            "dx:{} dy:{}".format(self.last_dx, self.last_dy),
            color=(255, 255, 0)
        )

        # 显示当前QR任务状态，方便现场调试
        if self.qr_area == QR_AREA_B:
            task_text = "QR:B tree:{}/8 fruit:{}/2".format(
                self.b_tree_index + 1,
                self.b_fruit_in_tree + 1
            )
        elif self.qr_area == QR_AREA_C:
            task_text = "QR:C task:{}/8".format(
                self.c_task_index + 1
            )
        else:
            task_text = "QR:NONE"

        pl.osd_img.draw_string_advanced(
            10, 40, 20,
            task_text,
            color=(255, 255, 255)
        )


# ================================================================
# 主程序入口
# ================================================================
if __name__ == "__main__":

    # ------------------------------------------------------------
    # 硬件配置
    # ------------------------------------------------------------
    display_mode = "lcd"
    rgb888p_size = [640, 480]
    display_size = [640, 480]

    # ------------------------------------------------------------
    # 模型配置
    # ------------------------------------------------------------
    kmodel_path = "/sdcard/kmodel/fruit7.kmodel"

    labels = [
        "tomato-0", "tomato-1",
        "lajiao-0", "lajiao-1",
        "nangua-0", "nangua-1",
        "onion-0",  "onion-1",
        "bad",
        "apple-0",  "apple-1",
        "pear-0",   "pear-1",
    ]

    confidence_threshold = 0.5
    model_input_size = [224, 224]

    # ------------------------------------------------------------
    # 初始化Pipeline
    # ------------------------------------------------------------
    pl = PipeLine(
        rgb888p_size=rgb888p_size,
        display_size=display_size,
        display_mode=display_mode
    )

    # QR使用旧版已验证的 sensor.snapshot(chn=1)，因此打开ch1
    pl.create(ch1_frame_size=rgb888p_size)

    # ------------------------------------------------------------
    # 初始化YOLO
    # ------------------------------------------------------------
    yolo = FruitDetector(
        task_type="detect",
        mode="video",
        kmodel_path=kmodel_path,
        labels=labels,
        rgb888p_size=rgb888p_size,
        model_input_size=model_input_size,
        display_size=display_size,
        conf_thresh=confidence_threshold,
        debug_mode=0
    )

    yolo.config_preprocess()

    # ============================================================
    # 主循环
    # ============================================================
    while True:

        # --------------------------------------------------------
        # 1. 检查MCU命令
        # --------------------------------------------------------
        cmd = yolo.read_command()

        if cmd is not None:

            if cmd == K230_GET_DXDY:
                yolo.handle_get_dxdy()

            elif cmd == K230_GET_TYPE:
                yolo.handle_get_type()

            elif cmd == K230_GET_XYZ:
                yolo.handle_get_xyz()

            elif cmd == K230_GET_QR:
                # CMD4不是立即拿旧数据回复，而是进入二维码扫描状态
                yolo.start_qr_scan()

            elif cmd == K230_GET_DECISION:
                yolo.handle_get_decision()

        # --------------------------------------------------------
        # 2. QR扫描状态
        # 使用旧版验证过的原生image对象
        # --------------------------------------------------------
        if yolo.qr_scan_pending:
            qr_img = pl.sensor.snapshot(chn=1)
            yolo.process_qr_frame(pl, qr_img)

        # --------------------------------------------------------
        # 3. 正常YOLO持续感知状态
        # --------------------------------------------------------
        else:
            img = pl.get_frame()
            res = yolo.run(img)
            yolo.draw_result(pl, res)

        # --------------------------------------------------------
        # 4. 显示
        # --------------------------------------------------------
        pl.show_image()

        # --------------------------------------------------------
        # 5. 内存管理
        # --------------------------------------------------------
        gc.collect()

    # 通常无法到达
    yolo.deinit()
    pl.destroy()
