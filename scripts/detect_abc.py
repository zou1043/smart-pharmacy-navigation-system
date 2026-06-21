#!/usr/bin/env python
# -*- coding:utf8 -*-

import cv2
import rospy
import math
import numpy as np
import time
from sensor_msgs.msg import Image
from std_msgs.msg import Int32MultiArray, Bool
from pyzbar.pyzbar import decode, ZBarSymbol

# ================= CORE PARAMETERS =================
approx_poly_dp_epsilon = 0.02
wh_rate = 0.4
min_area = 500
max_area = 20000
min_center_distance = 20

COOLDOWN_TIME = 3.0
VALIDATION_BUFFER_SIZE = 3
CAMERA_URL = "http://127.0.0.1:8080/stream?topic=/camera/rgb/image_raw"

# 【v3 关键】休眠时间太长(60秒/圈)，HTTP 流会堆积上千帧旧数据
# 冲刷少量帧根本不够，必须彻底关闭连接，唤醒时重新建立
# 唤醒后再多冲刷 10 帧（约 1 秒），确保数据彻底新鲜
FLUSH_FRAMES_ON_RESUME = 10
# ===================================================

WINDOW_MAP = {
    0: "Top Left (Area1)",
    1: "Top Right (Area2)",
    2: "Bottom Left (Area3)",
    3: "Bottom Right (Area4)"
}

VALID_TARGETS = {"A", "B", "C", "AB", "AC", "BC", "ABC", "BA", "CA", "CB"}

# 窗口优先级：数字越小越优先，1(Area1) > 3(Area3) > 4(Area4) > 2(Area2)
# idx: 0=Area1, 1=Area2, 2=Area3, 3=Area4
WINDOW_PRIORITY = {0: 1, 2: 2, 3: 3, 1: 4}

last_publish_time = 0.0
validation_buffer = []

# 默认关闭识别，等导航端发开关
is_enabled = False
# 标记需要重新建立摄像头连接
need_reopen_cap = False
# 摄像头对象，初始为 None（不主动打开）
cap = None


def open_camera():
    """新建摄像头连接，并设置最小缓冲"""
    c = cv2.VideoCapture(CAMERA_URL)
    c.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return c


def close_camera(c):
    """安全关闭摄像头连接"""
    if c is not None:
        try:
            c.release()
        except Exception:
            pass


def enable_cb(msg):
    global is_enabled, validation_buffer, need_reopen_cap
    new_state = msg.data
    # 检测从 False -> True 的边沿
    if new_state and not is_enabled:
        need_reopen_cap = True
        rospy.loginfo("[VISION] Received START signal. Will reopen camera stream.")
    elif not new_state and is_enabled:
        del validation_buffer[:]
        rospy.loginfo("[VISION] Received STOP signal. Camera will be released. Sleeping.")
    is_enabled = new_state


def distance(point1, point2):
    return math.sqrt((point1[0] - point2[0]) ** 2 + (point1[1] - point2[1]) ** 2)


def count_abc(text):
    text = text.upper()
    score = 0
    abc_list = []
    if 'A' in text:
        score += 1
        abc_list.append('A')
    if 'B' in text:
        score += 1
        abc_list.append('B')
    if 'C' in text:
        score += 1
        abc_list.append('C')
    return score, abc_list


def safe_decode_qr(data):
    for enc in ('utf-8', 'gbk'):
        try:
            return data.decode(enc)
        except Exception:
            pass
    return ''


def robust_decode_single(crop_gray):
    _, std_dev = cv2.meanStdDev(crop_gray)
    if std_dev[0][0] < 15.0:
        return ""

    binary = cv2.adaptiveThreshold(crop_gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY, 31, 2)

    codes = decode(binary, symbols=[ZBarSymbol.QRCODE])

    if not codes:
        codes = decode(crop_gray, symbols=[ZBarSymbol.QRCODE])

    if codes:
        return safe_decode_qr(codes[0].data).upper()
    return ""


def format_window_position(quad_idx):
    return WINDOW_MAP.get(quad_idx, "Unknown Window")


def print_detailed_stats(crops_results):
    rospy.loginfo("=" * 60)
    rospy.loginfo("[STATS] Detailed Recognition Statistics")
    rospy.loginfo("=" * 60)

    for idx, result in enumerate(crops_results):
        window_pos = format_window_position(idx)
        rospy.loginfo("")
        rospy.loginfo("[*] Window %d (%s):", idx, window_pos)

        if result['decoded_list']:
            for qr_idx, qr_info in enumerate(result['decoded_list']):
                rospy.loginfo("    - QR Code %d: %s", qr_idx + 1, qr_info['text'])
                rospy.loginfo("      |- Targets: %s", ", ".join(qr_info['abc_list']) if qr_info['abc_list'] else "None")
                rospy.loginfo("      |- ABC Count: %d", qr_info['score'])
        else:
            rospy.loginfo("    [!] No QR code detected")

    rospy.loginfo("=" * 60)


def validate_result(current_result):
    global validation_buffer

    validation_buffer.append(current_result)

    if len(validation_buffer) > VALIDATION_BUFFER_SIZE:
        validation_buffer.pop(0)

    if len(validation_buffer) < VALIDATION_BUFFER_SIZE:
        return None, "Waiting for validation... (%d/%d)" % (len(validation_buffer), VALIDATION_BUFFER_SIZE)

    first_result = validation_buffer[0]
    all_same = all(r == first_result for r in validation_buffer)

    if all_same:
        del validation_buffer[:]
        return first_result, "[OK] Validation successful (%d consecutive times)" % VALIDATION_BUFFER_SIZE
    else:
        validation_buffer.pop(0)
        return None, "[!] Result unstable, continuing validation..."


rospy.init_node('detect_abc', anonymous=True)
pub_flag = rospy.Publisher('/cam_return', Int32MultiArray, queue_size=10)
rospy.Subscriber('/vision_enable', Bool, enable_cb)

rospy.loginfo("=" * 60)
rospy.loginfo("[INIT] QR Recognition Node v3 (No Stale Frames Edition)")
rospy.loginfo("       - Default: DISABLED, camera NOT connected")
rospy.loginfo("       - On enable: open new camera, flush %d frames", FLUSH_FRAMES_ON_RESUME)
rospy.loginfo("       - On disable: release camera completely")
rospy.loginfo("       - Frame rate: 10Hz")
rospy.loginfo("=" * 60)

rate = rospy.Rate(10)

while not rospy.is_shutdown():

    # 【v3 关键 1】：未启用时，确保摄像头是关闭状态，然后休眠
    if not is_enabled:
        if cap is not None:
            close_camera(cap)
            cap = None
            rospy.loginfo("[VISION] Camera released.")
        rate.sleep()
        continue

    # 【v3 关键 2】：刚启用时，新建摄像头连接 + 冲刷起始帧
    if need_reopen_cap:
        rospy.loginfo("[VISION] Opening fresh camera stream...")
        cap = open_camera()
        # 给 HTTP 流一点时间稳定
        time.sleep(0.3)
        # 冲刷掉建立连接初期的几帧（HTTP 协议可能先送几帧旧的）
        rospy.loginfo("[VISION] Flushing %d initial frames...", FLUSH_FRAMES_ON_RESUME)
        for _ in range(FLUSH_FRAMES_ON_RESUME):
            cap.read()
        need_reopen_cap = False
        rospy.loginfo("[VISION] Camera ready, fresh frames coming.")

    # 安全检查：cap 应该已经存在
    if cap is None:
        rospy.logwarn_throttle(2.0, "[VISION] cap is None unexpectedly, opening...")
        cap = open_camera()
        time.sleep(0.3)
        for _ in range(FLUSH_FRAMES_ON_RESUME):
            cap.read()

    hx, frame = cap.read()

    if not hx:
        rospy.logerr_throttle(2.0, "[CAM] Camera stream dropped! Reconnecting...")
        close_camera(cap)
        time.sleep(1.0)
        cap = open_camera()
        for _ in range(FLUSH_FRAMES_ON_RESUME):
            cap.read()
        continue

    # 冷却期 sleep，不再死循环
    if time.time() - last_publish_time < COOLDOWN_TIME:
        rate.sleep()
        continue

    height, width = frame.shape[:2]

    angle = 5
    center = (width // 2, height // 2)
    matrix = cv2.getRotationMatrix2D(center, angle, 1.0)
    frame = cv2.warpAffine(frame, matrix, (width, height))

    gray_img = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    edges = cv2.Canny(gray_img, 50, 150, apertureSize=3)

    res = cv2.findContours(edges, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
    contours = res[0] if len(res) == 2 else res[1]

    filtered_contours = []
    for i in range(len(contours)):
        M1 = cv2.moments(contours[i])
        if M1['m00'] < min_area or M1['m00'] > max_area:
            continue
        filtered_contours.append(contours[i])

    quadrilaterals = []
    for c in filtered_contours:
        peri = cv2.arcLength(c, True)
        approx = cv2.approxPolyDP(c, approx_poly_dp_epsilon * peri, True)
        if len(approx) == 4:
            quadrilaterals.append(approx)

    squares = []
    for hull in quadrilaterals:
        rect = cv2.minAreaRect(hull)
        (x, y), (w, h), angle_rect = rect
        if (w + h) > 0 and abs(w - h) / (w + h) < wh_rate:
            squares.append(hull)

    locator_boxes = []
    matched_squares = []
    for i in range(len(squares) - 1):
        M1 = cv2.moments(squares[i])
        if M1['m00'] == 0:
            continue
        cx1, cy1 = int(M1['m10'] / M1['m00']), int(M1['m01'] / M1['m00'])
        for j in range(i + 1, len(squares)):
            M2 = cv2.moments(squares[j])
            if M2['m00'] == 0:
                continue
            cx2, cy2 = int(M2['m10'] / M2['m00']), int(M2['m01'] / M2['m00'])

            res1 = cv2.pointPolygonTest(squares[i], (cx2, cy2), False)
            res2 = cv2.pointPolygonTest(squares[j], (cx1, cy1), False)
            if res1 > 0 and res2 > 0:
                distance_ = distance((cx1, cy1), (cx2, cy2))
                if distance_ < min_center_distance:
                    locator_boxes += [squares[i], squares[j]]
                    matched_squares.append(squares[i])

    if len(locator_boxes) >= 24 and len(matched_squares) >= 4:
        try:
            all_points = []
            for sq in matched_squares:
                for pt in sq:
                    all_points.append(pt[0])

            pts = np.array(all_points)

            s = pts.sum(axis=1)
            tl = pts[np.argmin(s)]
            br = pts[np.argmax(s)]

            diff = np.diff(pts, axis=1)
            tr = pts[np.argmin(diff)]
            bl = pts[np.argmax(diff)]

            src_pts = np.array([tl, tr, bl, br], dtype=np.float32)
            dst_pts = np.array([[50, 50], [550, 50], [50, 550], [550, 550]], dtype=np.float32)

            M = cv2.getPerspectiveTransform(src_pts, dst_pts)
            warped_img = cv2.warpPerspective(frame, M, (600, 600))

            crops = [
                warped_img[65:255, 65:235],
                warped_img[65:255, 365:535],
                warped_img[335:525, 65:235],
                warped_img[335:525, 365:535]
            ]

            best_score = 0
            best_content = ""
            best_abc_list = []
            best_quad = -1  # 【修正】初始设为 -1，防止未识别的默认0窗口参与优先级对比

            crops_results = [
                {'decoded_list': [], 'best_score': 0, 'best_text': ''},
                {'decoded_list': [], 'best_score': 0, 'best_text': ''},
                {'decoded_list': [], 'best_score': 0, 'best_text': ''},
                {'decoded_list': [], 'best_score': 0, 'best_text': ''}
            ]

            for idx, crop in enumerate(crops):
                gray_crop = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
                text = robust_decode_single(gray_crop)

                if text and (text.strip().upper() in VALID_TARGETS):
                    score, abc_list = count_abc(text)

                    crops_results[idx]['decoded_list'].append({
                        'text': text,
                        'score': score,
                        'abc_list': abc_list
                    })

                    if score > crops_results[idx]['best_score']:
                        crops_results[idx]['best_score'] = score
                        crops_results[idx]['best_text'] = text

                    if score > best_score or (score == best_score and (best_quad == -1 or WINDOW_PRIORITY[idx] < WINDOW_PRIORITY[best_quad])):
                        best_score = score
                        best_content = text
                        best_abc_list = abc_list
                        best_quad = idx

            if best_score > 0:
                print_detailed_stats(crops_results)

                current_result = {
                    'quad': best_quad,
                    'content': best_content,
                    'score': best_score,
                    'abc_list': best_abc_list
                }

                validated_result, validation_msg = validate_result(current_result)
                rospy.loginfo("[STATUS] %s", validation_msg)

                if validated_result is not None:
                    target_array = [0, 0, 0, validated_result['score'], validated_result['quad']]
                    if 'C' in validated_result['abc_list']:
                        target_array[0] = 1
                    if 'A' in validated_result['abc_list']:
                        target_array[1] = 1
                    if 'B' in validated_result['abc_list']:
                        target_array[2] = 1

                    msg = Int32MultiArray()
                    msg.data = target_array
                    pub_flag.publish(msg)

                    rospy.logwarn("=" * 60)
                    rospy.logwarn("[SUCCESS] Best QR code confirmed!")
                    rospy.logwarn("[LOCATION]")
                    rospy.logwarn("  |- Window Index: %d", validated_result['quad'])
                    rospy.logwarn("  |- Window Name:  %s", format_window_position(validated_result['quad']))
                    rospy.logwarn("[CONTENT]")
                    rospy.logwarn("  |- Data:         %s", validated_result['content'])
                    rospy.logwarn("  |- Targets:      %s", ", ".join(validated_result['abc_list']))
                    rospy.logwarn("  |- Total Score:  %d", validated_result['score'])
                    rospy.logwarn("[CMD] Array Sent:  %s", str(target_array))
                    rospy.logwarn("=" * 60)

                    last_publish_time = time.time()
                    del validation_buffer[:]

        except Exception as e:
            rospy.logerr("[ERROR] Processing exception: %s", str(e))
            pass

    rate.sleep()

# 退出前关闭摄像头
close_camera(cap)