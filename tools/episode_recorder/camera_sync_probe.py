#!/usr/bin/env python3
"""只读监测现场 RGB 同步，不录制图像、不发送机械臂控制或相机设置。"""

import argparse
from collections import Counter
import json
import math
from pathlib import Path
import time

from camera_sync import CameraSyncMonitor, rgb_subscription_qos
from startup_readiness import header_ns


def main():
    parser = argparse.ArgumentParser(description='只读验证三路 RGB Header 同步质量')
    parser.add_argument('--config', type=Path, required=True, help='采集 JSON 配置')
    parser.add_argument('--seconds', type=float, default=120, help='观察时长，默认 120 秒')
    parser.add_argument('--output', type=Path, required=True, help='JSON 证据输出路径')
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds < 1:
        parser.error('--seconds 必须是不小于 1 的有限数值')
    config = json.loads(args.config.read_text())
    topics = [topic for topic in config.get('frame_topics', []) if topic.endswith('/color/image_raw')]
    if len(topics) < 2:
        parser.error('配置至少需要两路彩色图像')
    monitor = CameraSyncMonitor(topics, max_skew_ms=config.get('max_camera_skew_ms', 40),
                                startup_sec=config.get('camera_sync_startup_sec', 5.0))
    import rclpy
    from sensor_msgs.msg import Image
    rclpy.init()
    node = rclpy.create_node('piper_readonly_rgb_sync_probe')
    counts = Counter()

    def observe(topic, raw):
        counts[topic] += 1
        try:
            stamp = header_ns(raw)
            if not -10_000_000 <= time.time_ns() - stamp <= 500_000_000:
                raise ValueError('图像 Header 已过期或晚于主机时间')
            monitor.observe(topic, stamp)
        except ValueError:
            monitor.input_errors += 1

    discovery_deadline = time.monotonic() + 5
    while not all(node.get_publishers_info_by_topic(topic) for topic in topics):
        if time.monotonic() >= discovery_deadline:
            node.destroy_node()
            rclpy.shutdown()
            parser.error('相机发布者未就绪，请先启动配置中的全部相机')
        rclpy.spin_once(node, timeout_sec=.05)
    subscriptions = []
    for topic in topics:
        qos = rgb_subscription_qos(node, topic)
        monitor.subscription_reliability[topic] = qos.reliability.name
        subscriptions.append(node.create_subscription(
            Image, topic, lambda raw, topic=topic: observe(topic, raw), qos, raw=True))
    started = time.monotonic()
    next_report = started + 10
    try:
        while time.monotonic() - started < args.seconds:
            rclpy.spin_once(node, timeout_sec=.02)
            monitor.advance(time.time_ns())
            if time.monotonic() >= next_report:
                print(f'已观察 {time.monotonic() - started:.0f} 秒：'
                      f'{monitor.checked} 个网格，异常 {monitor.rejected} 个', flush=True)
                next_report += 10
    finally:
        result = {**monitor.summary(), 'observed_duration_sec': round(time.monotonic() - started, 3),
                  'received_frames': dict(counts), 'config': str(args.config.resolve()),
                  'probe_scope': '只读在线 Header 检查，未验证录制负载或完整训练资格'}
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()
    print(f'报告：{args.output}；异常 {monitor.rejected}/{monitor.checked}，Header 错误 {monitor.input_errors}')
    return 0 if monitor.checked and not monitor.rejected and not monitor.input_errors else 2


if __name__ == '__main__':
    raise SystemExit(main())
