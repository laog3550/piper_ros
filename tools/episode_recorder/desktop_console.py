#!/usr/bin/env python3
"""本地三路相机与 Episode 控制台。运行：python3 tools/episode_recorder/desktop_console.py --config config.json。"""

import argparse
import base64
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import json
import math
import os
from pathlib import Path
import socket
import sys
import threading
import time
from types import SimpleNamespace

import cv2
import numpy as np
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import (
    QApplication, QComboBox, QDialog, QDialogButtonBox, QFileDialog, QGridLayout,
    QHBoxLayout, QHeaderView, QLabel, QLayout,
    QLineEdit, QMainWindow, QMessageBox, QPushButton, QSpinBox, QTableWidget,
    QTableWidgetItem, QTextEdit, QToolButton, QVBoxLayout, QWidget, QSizePolicy,
)
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image
from std_msgs.msg import String
from piper_msgs.msg import PiperArmVector
from preview_depth import DEPTH_MAX_METERS, camera_topics, depth_to_bgr, overlay_color_edges
from episode_catalog import scan_episode_directory
from episode_audit import audit_saved_episode, failure_report, STATUS_LABELS
from skill_web_console import (SKILLS, ARM_TOPICS, start_request, annotation_request,
                               collection_contract_diagnostics, provisional_collection_versions)


CAMERA_NAMES = ("左腕", "右腕", "顶部")
PREVIEW_RECONNECT_SEC = 5.0
SKILL_LABELS = ("抓起香蕉并放入盒子中（单臂）", "将盒子的盖子翻过来（双臂）", "扣上盒子的盖子（双臂）")
TASK_TEXT = {
    "task": ("香蕉入盒与盒盖操作", "先用单臂抓起香蕉并放入盒中，再双臂翻过盒盖并扣上盒盖，最后双臂回位"),
    SKILLS[0]: ("香蕉入盒", "用{arm}臂抓起香蕉并放入盒中"),
    SKILLS[1]: ("翻转盒盖", "用双臂将盒子的盖子翻过来"),
    SKILLS[2]: ("扣上盒盖", "用双臂扣上盒子的盖子"),
}
STATE_NAMES = {"idle": "空闲", "starting": "启动中", "recording": "录制中",
               "stopped": "已停止，待保存", "failed": "失败，待丢弃",
               "interrupted": "意外中断，待丢弃"}
AUDIT_COLORS = {"pass": "#1f7a33", "partial": "#a86b00", "fail": "#a52121"}


def audit_report_text(report):
    """Show only findings that require attention; retain full report data separately."""
    lines = [f"{report['verdict_text']} · {report.get('episode_id') or ''}".rstrip(' ·')]
    issues = [check for check in report.get("checks", []) if check.get("status") != "pass"]
    lines.extend(f"{check['label']}：{STATUS_LABELS.get(check['status'], check['status'])} · {check['detail']}"
                 for check in issues)
    if not issues:
        lines.append("未发现采集质量异常")
    for segment in report.get("segments", []):
        if not segment["usable"]:
            lines.append(f"不足 16 步的片段：{segment['frames']} 帧/{segment['windows']} 窗口")
    return "\n".join(lines)


def _source_rate_lines(stats):
    return [f"{topic}：接收 Header 统计 {row['observed_fps']:.2f} fps"
            for topic, row in stats.items() if isinstance(row.get('observed_fps'), (int, float))]


def camera_sync_status(metadata):
    report = (metadata or {}).get('camera_sync_monitor') or {}
    if not report or report.get('status') == 'disabled':
        return 'RGB 同步：待检查', ''
    checked, rejected = report.get('checked_samples', 0), report.get('rejected_samples', 0)
    errors = report.get('input_errors', 0)
    skew = report.get('last_skew_ms')
    current = f' · 当前 {skew:.1f} ms' if isinstance(skew, (int, float)) else ''
    status = (f'异常 {rejected}/{checked} 帧' if rejected else
              f'Header 异常 {errors} 次' if errors else '正常' if checked else '检查中')
    tooltip = (f"RGB 偏差须 <{report.get('max_camera_skew_ms', 40):g} ms；"
               f"已检查 {checked} 帧，异常 {rejected} 帧，Header 错误 {errors} 次。\n"
               + (report.get('last_reason') or '') + '\n'
               + '实时监测为预警，最终以录制数据的离线审核为准。')
    rates = _source_rate_lines(report.get('source_header_stats', {}))
    if rates:
        tooltip += f"\n对齐网格 {report.get('fps', 10):g} Hz；原始相机帧率可不同。\n" + '\n'.join(rates)
    return f'RGB 同步：{status}{current}', tooltip


def completion_status_text(metadata):
    """Describe the automatic completion candidate and its SFT gate result."""
    candidate = (metadata or {}).get("auto_completion_candidate") or {}
    if not candidate:
        return (metadata or {}).get("auto_completion_error") or ""
    parts = []
    if candidate.get("candidate_origin") == "task_stale_tail_last_valid_camera":
        parts.append("已选取 stale 裁剪末帧，选择成功并保存后自动记录任务完成，无需手动补标")
    offset = candidate.get("matched_offset_sec")
    if isinstance(offset, (int, float)):
        parts.append(f"候选完成 {offset:.3f}s")
    frames = candidate.get("contiguous_frames")
    if isinstance(frames, int):
        minimum = 31 if (metadata or {}).get("mode") == "task" else 16
        parts.append(f"完成前连续 {frames} 帧（需 {minimum}）")
    total = candidate.get("source_validation_details", {}).get("segment_frames")
    if isinstance(total, int):
        parts.append(f"所在片段共 {total} 帧")
    if candidate.get("source_validation_error"):
        parts.append(candidate["source_validation_error"])
    if (metadata or {}).get("auto_completion_source_warning"):
        parts.append(metadata["auto_completion_source_warning"])
    return "；".join(parts)


def skill_completion_issue(skill, annotations, frame_topics, metadata=None):
    """Explain the raw completion state and the separate SFT continuity gate."""
    completions = [item for item in annotations if item.get("kind") == "skill_complete"]
    if len(completions) != 1 or completions[0].get("value") != skill:
        detail = completion_status_text(metadata)
        return "缺少已确认完成帧" + (f"；{detail}" if detail else "")
    item = completions[0]
    topic, stamp = item.get("source_topic"), item.get("header_stamp_ns")
    if (topic not in frame_topics or not isinstance(topic, str)
            or not topic.endswith("/color/image_raw") or type(stamp) is not int or stamp <= 0):
        return "完成帧缺少已录制彩色相机的有效 Header 引用"
    if item.get("verified_in_bag") is not True or item.get("frame_verification_error"):
        return "完成帧尚未通过 rosbag 核验；可保存为成功待复核，SFT 导出会拒绝"
    if item.get("source_validation_error"):
        return "完成帧已确认，但 SFT 连续性不足：" + item["source_validation_error"]
    proof = item.get("source_validation")
    if not isinstance(proof, dict):
        return "完成帧已确认，但缺少来源连续性与 16 步校验；SFT 导出会拒绝"
    frames = proof.get("contiguous_frames")
    if type(frames) is not int or frames < 16:
        return f"完成帧所在连续片段 {frames} 帧，少于 16；SFT 导出会拒绝"
    if proof.get("alignment_policy") not in ("causal_rgb_bundle_v1",
                                              "causal_follower_next_state_v1"):
        return "完成帧对齐策略不匹配；SFT 导出会拒绝"
    return None


def recorder_request(socket_path, request):
    with socket.socket(socket.AF_UNIX) as client:
        client.settimeout(30)
        client.connect(str(socket_path))
        client.sendall(json.dumps(request, ensure_ascii=False).encode())
        chunks = []
        while chunk := client.recv(1_000_000):
            chunks.append(chunk)
        data = b"".join(chunks)
    if not data:
        raise OSError("录制服务未返回数据")
    result = json.loads(data)
    if not result.get("ok"):
        raise ValueError(result.get("error", "录制操作失败"))
    return result["result"]


def completion_preview_key(metadata):
    metadata = metadata or {}
    kind = 'task_complete' if metadata.get('mode') == 'task' else 'skill_complete'
    confirmed = [a for a in metadata.get('annotations', []) if a.get('kind') == kind]
    frame = confirmed[0] if len(confirmed) == 1 else metadata.get('auto_completion_candidate')
    if not frame:
        return None
    return (metadata.get('episode_id'), frame.get('source_topic'), frame.get('header_stamp_ns'))


def to_pixmap(message):
    width, height, step = message.width, message.height, message.step
    encodings = {
        "rgb8": (3, QImage.Format_RGB888), "bgr8": (3, QImage.Format_BGR888),
        "mono8": (1, QImage.Format_Grayscale8), "rgba8": (4, QImage.Format_RGBA8888),
        "bgra8": (4, QImage.Format_ARGB32),
    }
    if message.encoding in encodings:
        channels, image_format = encodings[message.encoding]
        if not width or not height or step < width * channels or len(message.data) < step * height:
            raise ValueError("图像尺寸或数据长度无效")
        pixels = np.frombuffer(message.data, dtype=np.uint8, count=step * height)
        image = QImage(pixels.data, width, height, step, image_format)
        return QPixmap.fromImage(image)
    if message.encoding in ("yuyv", "yuv422_yuy2"):
        if not width or not height or step < width * 2 or len(message.data) < step * height:
            raise ValueError("图像尺寸或数据长度无效")
        pixels = np.frombuffer(message.data, dtype=np.uint8, count=step * height)
        yuyv = pixels.reshape(height, step)[:, :width * 2].reshape(height, width, 2)
        rgb = cv2.cvtColor(yuyv, cv2.COLOR_YUV2RGB_YUY2)
        return QPixmap.fromImage(QImage(rgb.data, width, height, width * 3, QImage.Format_RGB888))
    raise ValueError(f"不支持的图像编码: {message.encoding}")


def render_depth(message, color_message, index):
    bgr = depth_to_bgr(message, max_dimension=400, max_meters=DEPTH_MAX_METERS[index])
    overlay_color_edges(bgr, color_message, (message.width, message.height))
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


class Cameras:
    def __init__(self, config):
        self.node = rclpy.create_node("piper_collection_desktop_preview")
        pairs = camera_topics(config, require_depth=False)
        self.topics = [color for color, _ in pairs]
        self.depth_topics = [depth for _, depth in pairs]
        self.lock = threading.Lock()
        self.latest = [[None] * 3 for _ in range(2)]
        self.sequence = [[0] * 3 for _ in range(2)]
        self.received_at = [[0.0] * 3 for _ in range(2)]
        self.joints = {arm: None for arm in ARM_TOPICS}
        self.event = None
        self.frame_topics = set(config.get("frame_topics", ()))
        self.image_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                                   reliability=ReliabilityPolicy.BEST_EFFORT,
                                   durability=DurabilityPolicy.VOLATILE)
        self.image_subscriptions = {}
        self.subscription_created_at = {}
        for kind, topics in enumerate((self.topics, self.depth_topics)):
            for index, topic in enumerate(topics):
                if topic is None:
                    continue
                self.subscribe_image(kind, index, topic)
        self.reconnect_timer = self.node.create_timer(1.0, self.reconnect_stale_images)
        for arm, topics in ARM_TOPICS.items():
            self.node.create_subscription(PiperArmVector, topics["slave_feedback"],
                                          lambda msg, side=arm: self.on_joint(side, msg), 10)
        self.node.create_subscription(String, "/collection/events", self.on_event, 10)

    def subscribe_image(self, kind, index, topic):
        key = (kind, index)
        self.image_subscriptions[key] = self.node.create_subscription(
            Image, topic, lambda msg, k=kind, i=index: self.on_image(k, i, msg), self.image_qos)
        self.subscription_created_at[key] = time.monotonic()

    def reconnect_stale_images(self):
        # Run on the ROS executor so subscription replacement cannot race its wait set.
        now = time.monotonic()
        snapshot = self.frame_snapshot()
        for key, subscription in list(self.image_subscriptions.items()):
            kind, index = key
            received_at = snapshot[kind][index][2]
            if now - max(received_at, self.subscription_created_at[key]) < PREVIEW_RECONNECT_SEC:
                continue
            topic = (self.topics, self.depth_topics)[kind][index]
            if not self.node.count_publishers(topic):
                continue
            self.node.destroy_subscription(subscription)
            self.subscribe_image(kind, index, topic)
            self.node.get_logger().warning(
                f"{CAMERA_NAMES[index]}{'彩色' if kind == 0 else '深度'}连续无新帧，已重建预览订阅：{topic}")

    def on_image(self, kind, index, message):
        with self.lock:
            self.latest[kind][index] = message
            self.sequence[kind][index] += 1
            self.received_at[kind][index] = time.monotonic()
            first = self.sequence[kind][index] == 1
        if first:
            self.node.get_logger().info(
                f"收到{CAMERA_NAMES[index]}{'彩色' if kind == 0 else '深度'}首帧："
                f"{message.width}x{message.height} {message.encoding}")

    def frame_snapshot(self):
        with self.lock:
            return [list(zip(self.latest[kind], self.sequence[kind], self.received_at[kind]))
                    for kind in range(2)]

    def snapshot(self):
        with self.lock:
            received = list(self.received_at[0])
        now = time.monotonic()
        rows = []
        for i, topic in enumerate(self.topics):
            online = bool(received[i]) and now - received[i] < 3
            rows.append({"name": CAMERA_NAMES[i], "topic": topic, "online": online,
                         "age_sec": round(now - received[i], 2) if received[i] else None,
                         "error": None if online else ("话题无发布者" if not self.node.count_publishers(topic)
                                  else "尚未收到图像" if not received[i] else "图像已过期")})
        return rows

    def latest_reference(self, index):
        with self.lock:
            message = self.latest[0][index]
            received = self.received_at[0][index]
        if message is None or self.topics[index] not in self.frame_topics or time.monotonic() - received > 0.5:
            return None
        stamp = message.header.stamp
        value = stamp.sec * 1_000_000_000 + stamp.nanosec
        return (self.topics[index], value) if value > 0 else None

    def on_joint(self, arm, message):
        stamps = [s.sec * 1_000_000_000 + s.nanosec for s in message.source_stamps[:3]]
        positions = list(message.position[:6])
        usable = (len(stamps) == 3 and all(s > 0 for s in stamps)
                  and max(stamps) - min(stamps) <= 30_000_000 and len(positions) == 6
                  and all(math.isfinite(v) for v in positions)
                  and not any(message.missing[:3]) and not any(message.stale[:3])
                  and message.source_topic == f"/piper_direct/{arm}/slave_feedback")
        with self.lock:
            self.joints[arm] = {"received": time.monotonic(), "unix_ns": time.time_ns(),
                                "stamp_ns": max(stamps) if stamps else 0,
                                "positions": positions, "usable": usable}

    def joint_snapshot(self):
        with self.lock:
            joints = {arm: dict(row) if row else None for arm, row in self.joints.items()}
        now = time.monotonic()
        return {arm: {"online": bool(row and row["usable"] and now - row["received"] <= 1.5),
                      "age_sec": round(now - row["received"], 2) if row else None,
                      "position_rad": row["positions"] if row and row["usable"] and now - row["received"] <= 1.5 else None,
                      "error": "未收到反馈" if row is None else "反馈过期或来源无效"}
                for arm, row in joints.items()}

    def initial_joint_positions(self, required_arms):
        with self.lock:
            rows = {arm: dict(row) if row else None for arm, row in self.joints.items()}
        result = {}
        for arm in required_arms:
            row = rows[arm]
            if row is None or not row["usable"] or time.monotonic() - row["received"] > 1.5:
                raise ValueError(f"{arm} 臂没有可用的实时关节反馈")
        for arm, row in rows.items():
            if row and row["usable"] and time.monotonic() - row["received"] <= 1.5:
                result[arm] = {"topic": ARM_TOPICS[arm]["slave_feedback"],
                               "header_stamp_ns": row["stamp_ns"], "received_at_unix_ns": row["unix_ns"],
                               "joint_names": [f"joint{i}" for i in range(1, 7)],
                               "position_rad": row["positions"]}
        return result

    def on_event(self, message):
        try:
            event = json.loads(message.data)
        except json.JSONDecodeError:
            return
        with self.lock:
            self.event = event


class CameraPreview(QLabel):
    """Keep the preview widget exactly the size of the scaled camera frame."""

    def __init__(self):
        super().__init__("等待图像…")
        self._source_pixmap = QPixmap()
        self._preview_width = 280
        self.setAlignment(Qt.AlignCenter)
        self.setSizePolicy(QSizePolicy.Fixed, QSizePolicy.Fixed)
        self.set_preview_width(self._preview_width)

    def set_preview_width(self, width):
        self._preview_width = width
        if self._source_pixmap.isNull():
            self.setFixedSize(width, round(width * 3 / 4))
        else:
            scaled = self._source_pixmap.scaledToWidth(width, Qt.FastTransformation)
            self.setFixedSize(scaled.size())
            super().setPixmap(scaled)

    def setPixmap(self, pixmap):
        self._source_pixmap = pixmap
        self.set_preview_width(self._preview_width)


class CameraPanel(QWidget):
    def __init__(self):
        super().__init__()
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.setMaximumWidth(972)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        spacing = self.layout().horizontalSpacing()
        width = max(1, (self.width() - spacing * 2) // 3)
        for preview in self.findChildren(CameraPreview):
            preview.set_preview_width(width)


class AuditResultDialog(QDialog):
    def __init__(self, path, report, parent=None):
        super().__init__(parent)
        self.setWindowTitle("审核结果")
        self.setSizeGripEnabled(True)
        layout = QVBoxLayout(self)
        title = QLabel(f"{Path(path).name} · {report['verdict_text']}")
        title.setTextFormat(Qt.PlainText)
        title.setWordWrap(True)
        title.setStyleSheet(f"font-weight: bold; color: {AUDIT_COLORS.get(report['verdict'], '')}")
        layout.addWidget(title)
        details = QTextEdit()
        details.setReadOnly(True)
        details.setPlainText(audit_report_text(report))
        layout.addWidget(details, 1)
        buttons = QDialogButtonBox()
        buttons.addButton("重新审核", QDialogButtonBox.AcceptRole)
        buttons.addButton("关闭", QDialogButtonBox.RejectRole)
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)
        available = self.screen().availableGeometry()
        self.resize(min(900, max(1, available.width() - 40)),
                    min(640, max(1, available.height() - 40)))
        self.move(available.center() - self.rect().center())


class Console(QMainWindow):
    def __init__(self, config, cameras):
        super().__init__()
        self.cameras = cameras
        root = Path(config["output_dir"]).expanduser().resolve()
        self.socket_path = Path(config.get("socket_path", str(root / "recorder.sock"))).expanduser().resolve()
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.catalog_pool = ThreadPoolExecutor(max_workers=1)
        self.depth_pool = ThreadPoolExecutor(max_workers=2)
        self.audit_pool = ThreadPoolExecutor(max_workers=1)
        self.pending = {}
        self.audit_pending = {}
        self.audit_results = {}
        self.gripper_calibration_path = config.get("gripper_calibration_path")
        self.camera_profile_path = config.get("camera_profile_path")
        self._closing = False
        self.completion_preview = None
        self.completion_preview_requested = None
        self.catalog_refresh_again = False
        self.state = "unknown"
        self.last_sequence = [[0] * 3 for _ in range(2)]
        self.depth_draw_at = [0.0] * 3
        self.depth_jobs = [None] * 3
        self.rendered = [0] * 3
        self.display_fps = [0] * 3
        self.display_latency_samples = [[] for _ in range(3)]
        self.fps_at = time.monotonic()
        self.setWindowTitle("Piper 数据采集控制台")
        available = self.screen().availableGeometry()
        self.resize(min(1600, available.width() - 40), min(900, available.height() - 40))

        container = QWidget()
        self.setCentralWidget(container)
        layout = QVBoxLayout(container)
        self.state_label = QLabel("正在连接录制器…")
        self.state_label.setWordWrap(True)
        state_bar = QHBoxLayout()
        state_bar.addWidget(self.state_label, 1)
        self.camera_sync_label = QLabel('RGB 同步：待检查')
        state_bar.addWidget(self.camera_sync_label)
        layout.addLayout(state_bar)
        top = QHBoxLayout()
        layout.addLayout(top)
        self.camera_panel = CameraPanel()
        camera_grid = QGridLayout(self.camera_panel)
        camera_grid.setContentsMargins(0, 0, 0, 0)
        camera_grid.setSizeConstraint(QLayout.SetNoConstraint)
        top.addWidget(self.camera_panel, 3, Qt.AlignTop)
        self.images, self.depth_images, self.camera_labels, self.depth_labels = [], [], [], []
        for index, name in enumerate(CAMERA_NAMES):
            title = QLabel(name)
            title.setStyleSheet("font-weight: bold; font-size: 16px")
            image = CameraPreview()
            info = QLabel("等待图像…")
            info.setWordWrap(True)
            info.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
            info.setToolTip(self.cameras.topics[index])
            depth_title = QLabel(f"深度 · 0–{DEPTH_MAX_METERS[index]:g} 米")
            depth_title.setToolTip("灰色超距，黑色无效，白线为彩色轮廓")
            depth_image = CameraPreview()
            depth_info = QLabel("等待深度图…")
            depth_info.setWordWrap(True)
            depth_info.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
            depth_info.setToolTip(self.cameras.depth_topics[index] or "")
            if self.cameras.depth_topics[index] is None:
                depth_title.hide()
                depth_image.hide()
                depth_info.hide()
            camera_grid.addWidget(title, 0, index)
            camera_grid.addWidget(image, 1, index)
            camera_grid.addWidget(info, 2, index)
            camera_grid.addWidget(depth_title, 3, index)
            camera_grid.addWidget(depth_image, 4, index)
            camera_grid.addWidget(depth_info, 5, index)
            camera_grid.setColumnStretch(index, 1)
            self.images.append(image)
            self.depth_images.append(depth_image)
            self.camera_labels.append(info)
            self.depth_labels.append(depth_info)

        form_panel = QWidget()
        fields = QGridLayout(form_panel)
        fields.setContentsMargins(12, 0, 0, 0)
        top.addWidget(form_panel, 2, Qt.AlignTop)
        fields.addWidget(QLabel("采集类型"), 3, 2)
        self.mode = QComboBox(); self.mode.addItem("完整任务", "task"); self.mode.addItem("原子技能", "skill")
        fields.addWidget(self.mode, 3, 3)
        fields.addWidget(QLabel("固定技能"), 4, 0)
        self.skill = QComboBox()
        for value, label in zip(SKILLS, SKILL_LABELS): self.skill.addItem(label, value)
        self.skill.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.skill.setMinimumContentsLength(10)
        fields.addWidget(self.skill, 4, 1)
        fields.addWidget(QLabel("执行臂"), 4, 2)
        self.arm_mode = QComboBox()
        for value in ("LEFT", "RIGHT", "BIMANUAL"): self.arm_mode.addItem(value, value)
        fields.addWidget(self.arm_mode, 4, 3)
        fields.addWidget(QLabel("任务名"), 0, 0)
        self.task = QLineEdit()
        self.task.setMaxLength(120)
        self.task.setToolTip("原子技能填写本条技能；完整任务填写总体任务。同一技能会保留上次填写内容")
        fields.addWidget(self.task, 0, 1, 1, 3)
        fields.addWidget(QLabel("语言指令"), 1, 0)
        self.instruction = QTextEdit()
        self.instruction.setFixedHeight(64)
        self.instruction.setToolTip("原子技能只描述本条动作；切换技能时恢复各自的文本")
        fields.addWidget(self.instruction, 1, 1, 1, 3)
        fields.addWidget(QLabel("保存目录"), 2, 0)
        save_location = QHBoxLayout()
        self.save_dir = QLineEdit(str(root))
        self.save_dir.setToolTip("保存时在此目录下自动创建 episode_000001 等目录；每个 Episode 可单独修改")
        browse = QPushButton("浏览…")
        browse.clicked.connect(self.choose_save_dir)
        save_location.addWidget(self.save_dir, 1)
        save_location.addWidget(browse)
        fields.addLayout(save_location, 2, 1, 1, 3)
        fields.addWidget(QLabel("时长上限"), 3, 0)
        self.duration = QSpinBox()
        self.duration.setRange(1, 86400)
        self.duration.setValue(60)
        self.duration.setSuffix(" 秒")
        self.duration.setToolTip("达到时长上限后自动停止录制")
        fields.addWidget(self.duration, 3, 1)
        fields.setColumnStretch(1, 1)

        controls = QHBoxLayout()
        layout.addLayout(controls)
        self.start = QPushButton("开始录制")
        self.stop = QPushButton("停止录制")
        self.finish_task = QPushButton("完成并停止")
        self.finish_task.setToolTip("完成全部步骤（包括回位）后点击，绑定顶部 RGB 时间戳；达到时长上限不默认成功")
        self.outcome = QComboBox()
        self.outcome.addItems(("选择结果", "成功", "失败"))
        self.save = QPushButton("保存 Episode")
        self.discard = QPushButton("丢弃 Episode")
        for widget in (self.start, self.stop, self.finish_task, self.outcome, self.save, self.discard):
            controls.addWidget(widget)
        self.details_toggle = QToolButton()
        self.details_toggle.setText("标注与设置")
        self.details_toggle.setCheckable(True)
        self.details_toggle.setArrowType(Qt.RightArrow)
        self.details_toggle.setToolButtonStyle(Qt.ToolButtonTextBesideIcon)
        controls.addWidget(self.details_toggle)
        self.message = QLabel("就绪")
        self.message.setWordWrap(True)
        layout.addWidget(self.message)
        self.details_panel = QWidget()
        detail_layout = QVBoxLayout(self.details_panel)
        detail_layout.setContentsMargins(0, 0, 0, 0)
        marks = QGridLayout()
        detail_layout.addLayout(marks)
        self.mark_start = QPushButton("开始下一技能", self.details_panel)
        self.mark_start.hide()
        self.mark_complete = QPushButton("录制后补标完成帧")
        self.mark_candidate = QPushButton("确认候选完成帧")
        self.mark_success = QPushButton("标记当前技能成功")
        self.mark_failure = QPushButton("标记本条失败")
        self.mark_exception = QPushButton("标记异常")
        self.mark_recovery = QPushButton("标记恢复")
        self.mark_hold = QPushButton("开始保持（重复最后目标）")
        self.trigger_reason = QLineEdit(); self.trigger_reason.setPlaceholderText("异常或恢复原因")
        self.camera_ref = QComboBox(); self.camera_ref.addItem("无画面关联", None)
        for i, name in enumerate(CAMERA_NAMES): self.camera_ref.addItem(name, i)
        self.camera_ref.setCurrentIndex(3)
        self.review_offset = QLineEdit()
        self.review_offset.setPlaceholderText("完成时刻：录制开始后第几秒")
        self.review_offset.setMaximumWidth(230)
        for index, widget in enumerate((self.mark_complete, self.mark_candidate, self.mark_success,
                                        self.mark_failure, self.mark_exception, self.mark_recovery,
                                        self.mark_hold)):
            marks.addWidget(widget, index // 4, index % 4)
        marks.addWidget(self.trigger_reason, 2, 0, 1, 2)
        marks.addWidget(self.camera_ref, 2, 2)
        marks.addWidget(self.review_offset, 2, 3)
        settings = QGridLayout()
        detail_layout.addLayout(settings)
        settings.addWidget(QLabel("相机内参版本"), 0, 0)
        self.calibration = QLineEdit()
        settings.addWidget(self.calibration, 0, 1)
        settings.addWidget(QLabel("数据约定版本"), 0, 2)
        self.data_convention = QLineEdit()
        settings.addWidget(self.data_convention, 0, 3)
        settings.addWidget(QLabel("扰动编号"), 0, 4)
        self.perturbation = QLineEdit()
        settings.addWidget(self.perturbation, 0, 5)
        defaults = provisional_collection_versions()
        self.calibration.setText(defaults.get("calibration_version", ""))
        self.data_convention.setText(defaults.get("data_convention_version", ""))
        self.calibration.setToolTip("记录在线 CameraInfo 内参快照；训练所需相机身份、安装状态与内参仍须独立验收")
        self.data_convention.setToolTip("记录原始数据顺序与单位；训练集归一化统计尚未生成")
        self.contract = QLabel("训练契约：待检查")
        self.contract.setWordWrap(True)
        detail_layout.addWidget(self.contract)
        self.joint_labels = {}
        for arm in ("left", "right"):
            label = QLabel(f"{arm} 从臂：等待关节反馈")
            label.setWordWrap(True)
            detail_layout.addWidget(label)
            self.joint_labels[arm] = label
        self.annotation_label = QLabel("尚无标注")
        self.annotation_label.setWordWrap(True)
        detail_layout.addWidget(self.annotation_label)
        layout.addWidget(self.details_panel)
        self.details_panel.hide()
        self.details_toggle.toggled.connect(self.toggle_details)
        self.completion_label = QLabel("")
        self.completion_label.setWordWrap(True)
        layout.addWidget(self.completion_label)
        records_bar = QHBoxLayout()
        records_bar.addWidget(QLabel('已保存记录（编号从大到小）'))
        self.records_status = QLabel('等待读取保存目录')
        records_bar.addWidget(self.records_status, 1)
        self.refresh_records_button = QPushButton('刷新记录')
        self.refresh_records_button.setToolTip('重新扫描当前 Episode 保存目录；已删除记录将移除，按目录编号倒序排列')
        self.refresh_records_button.clicked.connect(self.refresh_list)
        records_bar.addWidget(self.refresh_records_button)
        layout.addLayout(records_bar)
        self.table = QTableWidget(0, 10)
        self.table.setHorizontalHeaderLabels(("编号", "类型", "技能", "任务", "语言指令", "结果",
                                              "录制时长", "开始时间", "数据审核", "路径"))
        header = self.table.horizontalHeader()
        header.setSectionResizeMode(QHeaderView.Stretch)
        for column in (0, 1, 2, 5, 6, 7, 8):
            header.setSectionResizeMode(column, QHeaderView.ResizeToContents)
        self.table.verticalHeader().setDefaultSectionSize(28)
        self.table.setWordWrap(False)
        self.table.setSelectionBehavior(QTableWidget.SelectRows)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        layout.addWidget(self.table, 1)

        self.start.clicked.connect(self.start_recording)
        self.stop.clicked.connect(lambda: self.action("stop"))
        self.finish_task.clicked.connect(self.finish_task_recording)
        self.save.clicked.connect(self.save_recording)
        self.discard.clicked.connect(self.discard_recording)
        self.outcome.currentIndexChanged.connect(self.update_buttons)
        self.mode.currentIndexChanged.connect(self.update_contract)
        self.skill.currentIndexChanged.connect(self.update_contract)
        self.arm_mode.currentIndexChanged.connect(self.update_contract)
        self.calibration.textChanged.connect(self.update_contract)
        self.data_convention.textChanged.connect(self.update_contract)
        self.mark_start.clicked.connect(self.mark_next_skill)
        self.mark_complete.clicked.connect(lambda: self.mark_annotation(
            "task_complete" if self.active_mode == "task" else "skill_complete",
            "success" if self.active_mode == "task" else self.active_skill))
        self.mark_success.clicked.connect(self.mark_skill_success)
        self.mark_failure.clicked.connect(self.mark_skill_failure)
        self.mark_exception.clicked.connect(lambda: self.mark_annotation("recovery_trigger", "异常：" + (self.trigger_reason.text().strip() or "人工触发")))
        self.mark_recovery.clicked.connect(lambda: self.mark_annotation("recovery_trigger", "恢复：" + (self.trigger_reason.text().strip() or "人工触发")))
        self.mark_hold.clicked.connect(self.toggle_hold)
        self.mark_candidate.clicked.connect(self.confirm_candidate)
        self.save_dir.editingFinished.connect(self.refresh_list)
        self.config = config
        self.active_skill = None
        self.active_mode = None
        self.annotations = []
        self.hold_segments = []
        self.last_metadata = {}
        self._text_context = None
        self._text_cache = {}
        self.update_contract()
        self.update_buttons()

        self.frames_timer = QTimer(self)
        self.frames_timer.timeout.connect(self.draw_frames)
        self.frames_timer.start(33)
        self.work_timer = QTimer(self)
        self.work_timer.timeout.connect(self.check_futures)
        self.work_timer.start(100)
        self.status_timer = QTimer(self)
        self.status_timer.timeout.connect(self.refresh)
        self.status_timer.start(1000)
        self.list_timer = QTimer(self)
        self.list_timer.timeout.connect(self.refresh_list)
        self.list_timer.start(5000)
        QTimer.singleShot(0, self.refresh)
        QTimer.singleShot(0, self.refresh_list)

    def toggle_details(self, checked):
        self.details_panel.setVisible(checked)
        self.details_toggle.setArrowType(Qt.DownArrow if checked else Qt.RightArrow)

    def submit(self, key, request):
        if not self._closing and key not in self.pending:
            self.pending[key] = self.pool.submit(recorder_request, self.socket_path, request)

    def refresh(self):
        if "action" not in self.pending:
            self.submit("status", {"action": "status"})

    def refresh_list(self):
        if self._closing:
            return
        if 'list' in self.pending:
            self.catalog_refresh_again = True
            return
        directory = self.save_dir.text().strip()
        self.records_status.setText('正在读取保存目录…')
        self.refresh_records_button.setEnabled(False)
        self.pending['list'] = self.catalog_pool.submit(scan_episode_directory, directory)

    def action(self, name, **fields):
        if "action" in self.pending:
            return
        self.message.setText("正在执行…")
        self.submit("action", {"action": name, **fields})
        self.update_buttons()

    def start_recording(self):
        body = {"task": self.task.text(), "language_instruction": self.instruction.toPlainText(),
                "mode": self.mode.currentData(), "skill": self.skill.currentData(),
                "arm_mode": self.arm_mode.currentData(), "perturbation_id": self.perturbation.text(),
                "calibration_version": self.calibration.text(),
                "data_convention_version": self.data_convention.text(), "duration_sec": self.duration.value()}
        try:
            request = start_request(body, self.config, self.cameras)
        except ValueError as exc:
            self.message.setText(str(exc)); return
        self.action(request.pop("action"), **request)

    def update_contract(self):
        skill_mode = self.mode.currentData() == "skill"
        bimanual = self.skill.currentData() in SKILLS[1:]
        self.skill.setEnabled(skill_mode and self.state == "idle")
        for widget in (self.calibration, self.data_convention):
            widget.setEnabled(self.state == "idle")
        self.arm_mode.setEnabled(skill_mode and not bimanual and self.state == "idle")
        if not skill_mode or bimanual:
            self.arm_mode.setCurrentIndex(2)
        elif self.arm_mode.currentData() == "BIMANUAL":
            self.arm_mode.setCurrentIndex(0)
        context = ("task",) if not skill_mode else ("skill", self.skill.currentData(),
                                                   self.arm_mode.currentData())
        if context != self._text_context:
            if self._text_context is not None:
                self._text_cache[self._text_context] = (self.task.text(), self.instruction.toPlainText())
            template = TASK_TEXT["task" if not skill_mode else self.skill.currentData()]
            arm = "左" if self.arm_mode.currentData() == "LEFT" else "右"
            recommended = (template[0], template[1].format(arm=arm))
            saved = self._text_cache.get(context, recommended)
            self.task.setText(saved[0])
            self.instruction.setPlainText(saved[1])
            self.task.setPlaceholderText(recommended[0])
            self.instruction.setPlaceholderText(recommended[1])
            self._text_context = context
        diagnostics = collection_contract_diagnostics(
            self.config, self.arm_mode.currentData(),
            self.calibration.text(), self.data_convention.text())
        declaration_status = ("原始事实声明齐全" if diagnostics["metadata_claimable"] else "原始事实声明尚不齐全")
        self.contract.setText(declaration_status + "；训练待审：" + "；".join(diagnostics["blockers"]))

    def mark_next_skill(self):
        done = [row for row in self.annotations if row.get("kind") == "skill_complete"]
        if len(done) < len(SKILLS): self.mark_annotation("skill_start", SKILLS[len(done)])

    def finish_task_recording(self):
        try:
            request = annotation_request({"kind": "task_complete", "value": "success",
                                          "camera_index": self.camera_ref.currentData()}, self.cameras)
            if "source_topic" not in request:
                raise ValueError("请等待在线顶部彩色相机画面")
        except ValueError as exc:
            self.message.setText(str(exc)); return
        request.pop("action")
        self.action("complete_and_stop", **request)

    def mark_skill_success(self):
        if self.state == "stopped" and self.active_mode == "skill":
            issue = self.success_completion_issue()
            self.outcome.setCurrentIndex(1)
            self.message.setText(
                "完成帧已核验；已选择本条原子技能成功，可保存 Episode" if not issue
                else f"已选择任务成功；{issue}；可保存为成功待复核")
        else:
            self.mark_annotation("skill_complete", self.active_skill)
            self.outcome.setCurrentIndex(1)
            self.message.setText("已记录当前完成帧并选择任务成功；停止后仍可复核")

    def mark_skill_failure(self):
        if self.state == "stopped" and self.active_mode == "skill":
            self.outcome.setCurrentIndex(2)
            self.message.setText("已选择本条原子技能失败；可保存 Episode")
        else:
            self.mark_annotation("outcome", "failure")

    def toggle_hold(self):
        open_hold = any(item.get("end_unix_ns") is None for item in self.hold_segments)
        if open_hold:
            self.mark_annotation("hold_end", "operator_release")
        else:
            self.mark_annotation("hold_start", "operator_keep_last_target")

    def confirm_candidate(self):
        if any(a.get("kind") == "skill_complete" for a in self.annotations):
            self.action("recheck_completion")
            return
        candidate = (self.last_metadata or {}).get("auto_completion_candidate") or {}
        if not candidate:
            self.message.setText("当前没有自动完成候选")
            return
        if (not self.completion_preview or self.completion_preview['key'] !=
                completion_preview_key(self.last_metadata)):
            self.message.setText('请等待已录制的候选画面加载后再确认')
            return
        body = {"kind": "skill_complete", "value": self.active_skill, "candidate": True,
                "review_source_topic": candidate.get("source_topic"),
                "header_stamp_ns": candidate.get("header_stamp_ns")}
        try:
            request = annotation_request(body, self.cameras)
        except ValueError as exc:
            self.message.setText(str(exc))
            return
        self.action(request.pop("action"), **request)

    def mark_annotation(self, kind, value):
        try:
            body = {"kind": kind, "value": value, "camera_index": self.camera_ref.currentData()}
            if kind == "skill_complete" and self.state == "recording":
                if self.camera_ref.currentData() is None:
                    raise ValueError("请选择当前彩色相机画面")
                body["skill_result"] = "success"
            if kind in ("skill_complete", "task_complete") and self.state == "stopped":
                if self.camera_ref.currentData() is None or not self.review_offset.text().strip():
                    raise ValueError("请选择相机并填写录制开始后的完成时刻（秒）")
                try:
                    body["review_offset_sec"] = float(self.review_offset.text().strip())
                except ValueError as exc:
                    raise ValueError("完成时刻须为秒数") from exc
            request = annotation_request(body, self.cameras)
        except ValueError as exc:
            self.message.setText(str(exc)); return
        self.action(request.pop("action"), **request)

    def save_recording(self):
        outcome = (None, "success", "failure")[self.outcome.currentIndex()]
        if outcome:
            path = self.save_dir.text().strip()
            if not path:
                self.message.setText("请填写 Episode 保存目录")
                return
            self.action("save", outcome=outcome, save_dir=path)

    def choose_save_dir(self):
        selected = QFileDialog.getExistingDirectory(self, "选择 Episode 保存目录", self.save_dir.text())
        if selected:
            self.save_dir.setText(selected)
            self.refresh_list()

    def discard_recording(self):
        if QMessageBox.question(self, "确认丢弃", "确定丢弃当前 Episode？录制数据将被删除。") == QMessageBox.Yes:
            self.action("discard")

    def success_completion_issue(self):
        return skill_completion_issue(self.active_skill, self.annotations,
                                      self.cameras.frame_topics, self.last_metadata)

    def update_buttons(self):
        busy = "action" in self.pending
        editable = not busy and self.state == "idle"
        for widget in (self.mode, self.task, self.instruction, self.duration, self.perturbation):
            widget.setEnabled(editable)
        self.skill.setEnabled(editable and self.mode.currentData() == "skill")
        for widget in (self.calibration, self.data_convention):
            widget.setEnabled(editable)
        self.arm_mode.setEnabled(editable and self.mode.currentData() == "skill"
                                 and self.skill.currentData() not in SKILLS[1:])
        self.start.setEnabled(not busy and self.state == "idle")
        self.stop.setEnabled(not busy and self.state == "recording")
        self.finish_task.setEnabled(not busy and self.state == "recording" and self.active_mode == "task")
        success_issue = (self.success_completion_issue() if self.state == "stopped"
                         and self.active_mode == "skill" else None)
        success_selected = self.outcome.currentIndex() == 1
        self.save.setEnabled(not busy and self.state == "stopped" and self.outcome.currentIndex() > 0)
        if self.state == "stopped" and self.active_mode == "skill":
            detail = success_issue or "已确认并通过 SFT 帧门禁。"
            suffix = " 可保存为成功待复核，SFT 导出会继续严格检查。" if success_issue else ""
            self.completion_label.setText("原子技能完成帧：" + detail + suffix)
        else:
            self.completion_label.setText("")
        self.completion_label.setVisible(bool(self.completion_label.text()))
        self.discard.setEnabled(not busy and self.state in ("recording", "stopped", "failed", "interrupted"))
        recording = not busy and self.state == "recording"
        mode = self.active_mode if self.state in ("recording", "stopped") else self.mode.currentData()
        self.mark_start.setEnabled(recording and mode == "task"
                                   and not self.active_skill and len([a for a in self.annotations if a.get("kind") == "skill_complete"]) < len(SKILLS))
        skill_review = not busy and self.state == "stopped" and mode == "skill"
        task_review = not busy and self.state == "stopped" and mode == "task"
        completed = any(a.get("kind") == ("task_complete" if mode == "task" else "skill_complete")
                        for a in self.annotations)
        self.mark_complete.setEnabled((skill_review or task_review) and not completed)
        self.mark_candidate.setEnabled(
            skill_review and (completed or (bool(self.last_metadata.get("auto_completion_candidate"))
                and self.completion_preview is not None and self.completion_preview['key'] ==
                completion_preview_key(self.last_metadata))))
        self.mark_candidate.setText("重新校验已确认帧" if completed else "确认候选完成帧")
        self.review_offset.setEnabled(skill_review or task_review)
        self.camera_ref.setEnabled(recording or skill_review or task_review)
        self.mark_success.setEnabled((recording and bool(self.active_skill)) or skill_review)
        self.mark_failure.setEnabled((recording and mode == "task") or skill_review)
        for widget in (self.mark_exception, self.mark_recovery):
            widget.setEnabled(recording)
        open_hold = any(item.get("end_unix_ns") is None for item in self.hold_segments)
        self.mark_hold.setText("结束保持" if open_hold else "开始保持（重复最后目标）")
        self.mark_hold.setEnabled(recording and bool(self.active_skill))

    def check_futures(self):
        self.poll_audits()
        for key, future in list(self.pending.items()):
            if not future.done():
                continue
            del self.pending[key]
            try:
                result = future.result()
                if key == "status":
                    self.state = result["state"]
                    meta = result.get("metadata") or {}
                    self.active_mode = meta.get("mode")
                    self.active_skill = meta.get("active_skill") or (meta.get("skill") if meta.get("mode") == "skill" else None)
                    self.annotations = meta.get("annotations") or []
                    self.hold_segments = meta.get("hold_segments") or []
                    self.last_metadata = meta
                    sync_text, sync_tooltip = camera_sync_status(meta)
                    self.camera_sync_label.setText(sync_text)
                    self.camera_sync_label.setToolTip(sync_tooltip)
                    sync_warning = (meta.get('camera_sync_monitor') or {}).get('status') == 'warning'
                    self.camera_sync_label.setStyleSheet('color: #a52121' if sync_warning else '')
                    preview_key = completion_preview_key(meta) if self.state == 'stopped' else None
                    if (preview_key and preview_key != self.completion_preview_requested
                            and 'completion_preview' not in self.pending):
                        self.completion_preview_requested = preview_key
                        self.submit('completion_preview', {'action': 'completion_preview'})
                    recorded_outcomes = [item.get("value") for item in self.annotations
                                         if item.get("kind") == "outcome"]
                    if self.outcome.currentIndex() == 0 and recorded_outcomes:
                        self.outcome.setCurrentIndex({"success": 1, "failure": 2}.get(recorded_outcomes[-1], 0))
                    if (meta.get("mode") == "task" and self.outcome.currentIndex() == 0
                            and meta.get("stop_reason") != "duration_limit"
                            and any(item.get("kind") == "task_complete" for item in self.annotations)
                            and not any(item.get("kind") == "outcome" and item.get("value") == "failure"
                                        for item in self.annotations)):
                        self.outcome.setCurrentIndex(1)
                    if (self.state == "stopped" and meta.get("mode") == "skill"
                            and self.outcome.currentIndex() == 0
                            and self.success_completion_issue() is None
                            and any(item.get("kind") == "skill_complete"
                                    and type(item.get("recorded_at_unix_ns")) is int
                                    for item in self.annotations)):
                        self.outcome.setCurrentIndex(1)
                    if self.annotations:
                        last = self.annotations[-1]
                        matched = last.get("matched_offset_sec")
                        position = f" · 匹配录制第 {matched:.3f} 秒" if isinstance(matched, (int, float)) else ""
                        self.annotation_label.setText(
                            f"标注 {len(self.annotations)} 条 · 最近：{last.get('kind')}={last.get('value')}{position}")
                    else:
                        self.annotation_label.setText("尚无标注")
                    detail = f" · {meta.get('task', '')}" if meta else ""
                    if self.state == "recording" and result.get("remaining_sec") is not None:
                        detail += f" · 剩余约 {math.ceil(result['remaining_sec'])} 秒"
                    if meta.get("stop_reason") == "duration_limit":
                        detail += " · 已到时自动停止"
                    if meta.get("auto_completion_error"):
                        detail += f" · 末帧自动标记失败：{meta['auto_completion_error']}；请手动补标"
                    if meta.get("auto_completion_source_warning"):
                        detail += f" · {meta['auto_completion_source_warning']}"
                    unresolved = [item.get("frame_verification_error") for item in self.annotations
                                  if item.get("frame_verification_error")]
                    if unresolved:
                        detail += f" · 技能完成帧核验失败：{unresolved[-1]}"
                    if meta.get("error"):
                        detail += f" · {meta['error']}"
                    self.state_label.setText(f"录制状态：{STATE_NAMES.get(self.state, self.state)}{detail}")
                elif key == "list":
                    if result['directory'] == str(Path(self.save_dir.text().strip()).expanduser().resolve()):
                        self.show_episodes(result['episodes'])
                        warnings = result.get('warnings', [])
                        suffix = f'；{len(warnings)} 条无法读取' if warnings else ''
                        self.records_status.setText(
                            f"已刷新 {len(result['episodes'])} 条 · {datetime.now():%H:%M:%S}{suffix}")
                        self.records_status.setToolTip('\n'.join([result['directory'], *warnings]))
                    else:
                        self.catalog_refresh_again = True
                elif key == 'completion_preview':
                    message = SimpleNamespace(width=result['width'], height=result['height'],
                        step=result['step'], encoding=result['encoding'],
                        data=base64.b64decode(result['data_base64'], validate=True))
                    self.completion_preview = {
                        'key': (result['episode_id'], result['source_topic'], result['header_stamp_ns']),
                        'pixmap': to_pixmap(message), 'offset_sec': result['header_offset_sec']}
                else:
                    if result.get("state") == "saved":
                        self.message.setText(f"已保存至 {result['path']}")
                        if (self.last_metadata.get('camera_sync_monitor') or {}).get('status') == 'warning':
                            self.message.setText('已保存；RGB 同步曾出现异常，请审核完整任务数据')
                    elif (result.get("annotation", {}).get("kind") == "skill_complete"
                          and self.active_mode == "skill" and self.state == "recording"):
                        self.message.setText("已记录原子技能完成时刻；请停止录制，等待完成帧核验")
                    else:
                        self.message.setText("操作完成")
                    if result.get("state") == "saved":
                        self.outcome.setCurrentIndex(0)
                    self.refresh(); self.refresh_list()
            except (OSError, ValueError, KeyError, json.JSONDecodeError) as exc:
                if key == 'list':
                    self.show_episodes([])
                    self.records_status.setText(f'记录刷新失败：{exc}')
                    self.records_status.setToolTip(self.save_dir.text().strip())
                elif key == "status":
                    self.state = "unknown"
                    self.state_label.setText(f"录制服务未连接：{exc}")
                else:
                    self.message.setText(f"操作失败：{exc}")
                    if key == 'completion_preview':
                        self.completion_preview_requested = None
            if key == 'list':
                self.refresh_records_button.setEnabled(True)
                if self.catalog_refresh_again:
                    self.catalog_refresh_again = False
                    self.refresh_list()
            self.update_buttons()

    def show_episodes(self, episodes):
        self.table.setRowCount(len(episodes))
        for row, episode in enumerate(episodes):
            started = episode.get("started_at_unix_ns")
            when = datetime.fromtimestamp(started / 1e9).strftime("%Y-%m-%d %H:%M:%S") if started else ""
            outcome = {"success": "成功", "failure": "失败"}.get(episode.get("outcome"), "未标注")
            duration = episode.get("recorded_duration_sec")
            values = (episode.get("episode_number"), episode.get("mode"), episode.get("skill"), episode.get("task"),
                      episode.get("language_instruction"), outcome,
                      f"{duration:.1f} 秒" if duration is not None else "", when)
            for column, value in enumerate(values):
                item = QTableWidgetItem(str(value or ""))
                item.setToolTip(item.text())
                self.table.setItem(row, column, item)
            item = QTableWidgetItem(str(episode.get("path") or ""))
            item.setToolTip(item.text())
            self.table.setItem(row, 9, item)
            self._show_audit_cell(row, episode.get("path"))

    def _show_audit_cell(self, row, path):
        button = QPushButton()
        button.clicked.connect(lambda _checked=False, value=path: self.show_audit_result(value))
        self.table.setCellWidget(row, 8, button)
        self._render_audit_button(button, path)

    def _render_audit_button(self, button, path):
        if not path:
            button.setText("")
            button.setEnabled(False)
            return
        if path in self.audit_pending:
            button.setText("审核中…")
            button.setEnabled(False)
            button.setStyleSheet("")
            button.setToolTip("正在离线读取 bag、CAN 向量和抽样图像")
            return
        report = self.audit_results.get(path)
        if report is None:
            button.setText("审核")
            button.setEnabled(True)
            button.setStyleSheet("")
            button.setToolTip("点击离线检查本条 Episode 是否满足 π0.5 / ACT 数据要求；不修改录制数据")
            return
        button.setText("审核结果")
        button.setEnabled(True)
        button.setStyleSheet(f"color: white; background: {AUDIT_COLORS.get(report['verdict'], '')}")
        button.setToolTip(f"{report['verdict_text']}；点击查看审核详情")

    def show_audit_result(self, path):
        if self._closing or not path or path in self.audit_pending:
            return
        report = self.audit_results.get(path)
        if report is None:
            self.start_audit(path)
            return
        dialog = AuditResultDialog(path, report, self)
        result = dialog.exec_()
        dialog.deleteLater()
        if result == QDialog.Accepted:
            self.start_audit(path)

    def _refresh_audit_cells(self):
        for row in range(self.table.rowCount()):
            item = self.table.item(row, 9)
            button = self.table.cellWidget(row, 8)
            if item is not None and isinstance(button, QPushButton):
                self._render_audit_button(button, item.text())

    def start_audit(self, path):
        if self._closing or not path or path in self.audit_pending:
            return
        self.audit_pending[path] = self.audit_pool.submit(
            audit_saved_episode, Path(path), self.gripper_calibration_path, self.camera_profile_path,
            effort_action_source=self.config.get('effort_action_source'))
        self.message.setText(f"正在离线审核 {Path(path).name}…")
        self._refresh_audit_cells()

    def poll_audits(self):
        finished = False
        for path, future in list(self.audit_pending.items()):
            if not future.done():
                continue
            del self.audit_pending[path]
            try:
                report = future.result()
            except Exception as error:  # noqa: BLE001 - a UI timer must not crash on audit bugs
                report = failure_report(path, error)
            self.audit_results[path] = report
            name = Path(path).name
            self.message.setText(f"{name} 审核完成，请点击“审核结果”查看详情")
            finished = True
        if finished:
            self._refresh_audit_cells()

    def draw_frames(self):
        now = time.monotonic()
        snapshot = self.cameras.frame_snapshot()
        for kind, frames in enumerate(snapshot):
            images = self.images if kind == 0 else self.depth_images
            labels = self.camera_labels if kind == 0 else self.depth_labels
            for index, (message, sequence, received_at) in enumerate(frames):
                preview = self.completion_preview
                if (kind == 0 and self.state == 'stopped' and preview
                        and preview['key'] == completion_preview_key(self.last_metadata)
                        and self.cameras.topics[index] == preview['key'][1]):
                    size_key = (index, images[index].width(), images[index].height())
                    if preview.get('drawn_size') != size_key:
                        images[index].setPixmap(preview['pixmap'])
                        preview['drawn_size'] = size_key
                    labels[index].setText(f"{CAMERA_NAMES[index]}：已录制完成画面 · "
                                          f"Header 时刻 {preview['offset_sec']:.3f} s")
                    continue
                if kind == 1 and self.cameras.depth_topics[index] is None:
                    continue
                if kind == 1:
                    job = self.depth_jobs[index]
                    if job is not None and job.done():
                        self.depth_jobs[index] = None
                        try:
                            rgb = job.result()
                            pixmap = QPixmap.fromImage(QImage(rgb.data, rgb.shape[1], rgb.shape[0],
                                                              rgb.strides[0], QImage.Format_RGB888))
                            images[index].setPixmap(pixmap)
                        except (ValueError, cv2.error) as exc:
                            labels[index].setText(f"{CAMERA_NAMES[index]}：{exc}")
                    if (sequence != self.last_sequence[kind][index] and message is not None
                            and self.depth_jobs[index] is None and now - self.depth_draw_at[index] >= 0.2):
                        color_message, _, color_received_at = snapshot[0][index]
                        if now - color_received_at >= 0.25:
                            color_message = None
                        self.depth_jobs[index] = self.depth_pool.submit(render_depth, message, color_message, index)
                        self.depth_draw_at[index] = now
                        self.last_sequence[kind][index] = sequence
                    if now - received_at > 2 and received_at:
                        reason = "话题无发布者" if not self.cameras.node.count_publishers(self.cameras.depth_topics[index]) else "画面已过期"
                        labels[index].setText(f"{CAMERA_NAMES[index]}深度：{reason} · 最后帧龄 {now-received_at:.1f} s")
                    elif not received_at:
                        reason = "话题无发布者" if not self.cameras.node.count_publishers(self.cameras.depth_topics[index]) else "等待第一帧"
                        labels[index].setText(f"深度：{reason}")
                    continue
                if sequence != self.last_sequence[kind][index] and message is not None:
                    self.last_sequence[kind][index] = sequence
                    try:
                        pixmap = to_pixmap(message)
                        images[index].setPixmap(pixmap)
                        self.rendered[index] += 1
                        samples = self.display_latency_samples[index]
                        samples.append((now - received_at) * 1000)
                        if len(samples) > 300: del samples[:-300]
                    except (ValueError, cv2.error) as exc:
                        labels[index].setText(f"{CAMERA_NAMES[index]}：{exc}")
                if now - received_at > 2 and received_at:
                    reason = "话题无发布者" if not self.cameras.node.count_publishers(self.cameras.topics[index]) else "画面已过期"
                    labels[index].setText(f"{CAMERA_NAMES[index]}彩色：{reason} · 最后帧龄 {now-received_at:.1f} s")
                elif not received_at:
                    reason = "话题无发布者" if not self.cameras.node.count_publishers(self.cameras.topics[index]) else "等待第一帧"
                    labels[index].setText(reason)
        if now - self.fps_at >= 1:
            interval = now - self.fps_at
            self.display_fps = [round(count / interval, 1) for count in self.rendered]
            for kind, frames in enumerate(snapshot):
                for index, (_, _, received_at) in enumerate(frames):
                    if kind == 1 and self.cameras.depth_topics[index] is None:
                        continue
                    if received_at and now - received_at <= 2:
                        age_ms = round((now - received_at) * 1000)
                        if kind == 0:
                            self.camera_labels[index].setText(
                                f"{self.display_fps[index]:.1f} fps · 帧龄 {age_ms} ms")
                        else:
                            self.depth_labels[index].setText(f"深度：接收帧龄 {age_ms} ms · {self.cameras.depth_topics[index]}")
            for arm, row in self.cameras.joint_snapshot().items():
                if row["online"]:
                    values = "、".join(f"{v:.3f}" for v in row["position_rad"])
                    self.joint_labels[arm].setText(f"{arm} 从臂六关节 rad：{values} · 帧龄 {row['age_sec']:.2f} s")
                else:
                    self.joint_labels[arm].setText(f"{arm} 从臂：{row['error']}")
            self.rendered = [0] * 3
            self.fps_at = now

    def closeEvent(self, event):
        self._closing = True
        self.frames_timer.stop(); self.status_timer.stop(); self.list_timer.stop(); self.work_timer.stop()
        self.pool.shutdown(wait=False, cancel_futures=True)
        self.catalog_pool.shutdown(wait=False, cancel_futures=True)
        self.depth_pool.shutdown(wait=False, cancel_futures=True)
        self.audit_pool.shutdown(wait=False, cancel_futures=True)
        super().closeEvent(event)


def main():
    parser = argparse.ArgumentParser(description="本地 Episode 数据采集控制台")
    parser.add_argument("--config", required=True, help="录制器 JSON 配置文件")
    args = parser.parse_args()
    with open(args.config, encoding="utf-8") as stream:
        config = json.load(stream)
    if not any(os.environ.get(key) for key in
               ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE')):
        profile = str(Path(__file__).resolve().parents[2] / 'config/collection_fastdds.xml')
        os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = profile
        os.environ['FASTDDS_DEFAULT_PROFILES_FILE'] = profile
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    app = QApplication(sys.argv[:1])
    cameras = Cameras(config)

    def spin():
        try:
            rclpy.spin(cameras.node)
        except ExternalShutdownException:
            pass

    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    window = Console(config, cameras)
    window.showMaximized()
    try:
        return app.exec_()
    finally:
        rclpy.shutdown()
        thread.join(timeout=2)
        cameras.node.destroy_node()


if __name__ == "__main__":
    sys.exit(main())
