#!/usr/bin/env python3
"""被动监控相机 RGB/CameraInfo 首帧、停流和低帧率；只报告，不重启或复位设备。"""
import argparse
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

ROOT = Path('/home/mips/piper_ros')
import sys
sys.path.insert(0, str(ROOT / 'tools/episode_recorder'))
from camera_stream_health import CameraStreamHealth, ROLES

DEFAULT_PROFILE = ROOT / 'config/camera_source_profile.pi05_runtime_20261213_v1.json'
DEFAULT_FPS = {'left_wrist': 15, 'right_wrist': 15, 'top': 30}


def load_topics(path):
    path = Path(path).resolve()
    data = json.loads(path.read_text())
    cameras = data.get('cameras')
    if not isinstance(cameras, dict) or any(role not in cameras for role in ROLES):
        raise ValueError('相机来源配置缺少 cameras 角色')
    topics = {}
    for role in ROLES:
        camera = cameras[role]
        if not isinstance(camera.get('rgb_topic'), str) or not isinstance(camera.get('info_topic'), str):
            raise ValueError(f'{role}：缺少 rgb_topic 或 info_topic')
        topics[role] = (camera['rgb_topic'], camera['info_topic'])
    fps = data.get('rgb_spec', {}).get('fps_by_role', DEFAULT_FPS)
    return topics, {role: fps.get(role, DEFAULT_FPS[role]) for role in ROLES}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', type=Path, default=DEFAULT_PROFILE)
    parser.add_argument('--roles', nargs='+', choices=ROLES, default=list(ROLES))
    parser.add_argument('--seconds', type=float, default=0,
                        help='监控时长；0 表示持续到 Ctrl-C')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--first-frame-timeout-s', type=float, default=8.)
    parser.add_argument('--stall-timeout-s', type=float, default=2.)
    parser.add_argument('--info-stall-timeout-s', type=float, default=2.)
    parser.add_argument('--min-fps-ratio', type=float, default=.5)
    args = parser.parse_args()
    if not (args.seconds == 0 or args.seconds > 0 and math.isfinite(args.seconds)):
        parser.error('seconds 必须为 0 或有限正数')
    for name in ('first_frame_timeout_s', 'stall_timeout_s', 'info_stall_timeout_s'):
        value = getattr(args, name)
        if not math.isfinite(value) or value <= 0:
            parser.error(f'{name} 必须为有限正数')
    if not 0 < args.min_fps_ratio <= 1:
        parser.error('min-fps-ratio 必须位于 0～1')
    roles = tuple(dict.fromkeys(args.roles))
    topics, expected_fps = load_topics(args.profile)
    health = CameraStreamHealth(roles, expected_fps,
        first_frame_timeout_s=args.first_frame_timeout_s,
        stall_timeout_s=args.stall_timeout_s,
        info_stall_timeout_s=args.info_stall_timeout_s,
        min_fps_ratio=args.min_fps_ratio)
    output = args.output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)

    def image_callback(role, msg):
        try:
            header_ns = int(msg.header.stamp.sec) * 10**9 + int(msg.header.stamp.nanosec)
            health.observe(role, 'image', header_ns=header_ns, received_monotonic=time.monotonic())
        except (ValueError, TypeError):
            pass

    def info_callback(role, msg):
        try:
            header_ns = int(msg.header.stamp.sec) * 10**9 + int(msg.header.stamp.nanosec)
            health.observe(role, 'info', header_ns=header_ns, received_monotonic=time.monotonic())
        except (ValueError, TypeError):
            pass

    rclpy.init()
    node = Node('piper_camera_watchdog', enable_rosout=False, start_parameter_services=False)
    subscriptions = []
    for role in roles:
        rgb_topic, info_topic = topics[role]
        subscriptions.append(node.create_subscription(
            Image, rgb_topic, lambda msg, r=role: image_callback(r, msg), qos_profile_sensor_data))
        subscriptions.append(node.create_subscription(
            CameraInfo, info_topic, lambda msg, r=role: info_callback(r, msg), qos_profile_sensor_data))

    def write(snapshot):
        temporary = output.with_suffix(output.suffix + '.tmp')
        temporary.write_text(json.dumps(snapshot, ensure_ascii=False, indent=2) + '\n')
        temporary.replace(output)

    deadline = None if not args.seconds else time.monotonic() + args.seconds
    last_state = None
    try:
        next_write = time.monotonic() + .5
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
            now = time.monotonic()
            if now >= next_write:
                snapshot = health.snapshot(now=now)
                write(snapshot)
                if snapshot['overall'] != last_state:
                    print(json.dumps({'overall': snapshot['overall'],
                                      'message': snapshot['message'],
                                      'fatal_roles': snapshot['fatal_roles'],
                                      'degraded_roles': snapshot['degraded_roles']},
                                     ensure_ascii=False), flush=True)
                    last_state = snapshot['overall']
                next_write = now + .5
            if deadline is not None and now >= deadline:
                break
    except KeyboardInterrupt:
        pass
    finally:
        snapshot = health.snapshot()
        write(snapshot)
        node.destroy_node()
        rclpy.shutdown()
    return 1 if health.fatal_roles() else 0


if __name__ == '__main__':
    raise SystemExit(main())
