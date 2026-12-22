#!/usr/bin/env python3
"""相机进程重启或重新枚举后，只读核对三路出帧并生成新的推理会话相机来源。

不操作 USB/CAN，不启动或重启相机。首次需操作员确认相机未移动；自动重启
可继承同装置已验收模板的安装确认。三路都须实际出帧，否则不生成新来源。
"""
import argparse
import datetime
import hashlib
import json
from pathlib import Path
import sys
import time
from zoneinfo import ZoneInfo

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

ROOT = Path('/home/mips/piper_ros')
sys.path.insert(0, str(ROOT / 'tools/episode_recorder'))
sys.path.insert(0, str(ROOT / 'tools/vla_contract'))
from camera_source_profile import check_info, info_dict, load_profile, verify_live  # noqa: E402

ROLES = ('left_wrist', 'right_wrist', 'top')
DEFAULT_BASE = ROOT / 'config/camera_source_profile.20261210_top30_v2.json'
DEFAULT_TEMPLATE = ROOT / 'config/camera_source_profile.pi05_runtime_20261213_v1.json'


def stamp():
    return datetime.datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--base-profile', type=Path, default=DEFAULT_BASE,
                        help='已验收的固定内参来源')
    parser.add_argument('--template-profile', type=Path, default=DEFAULT_TEMPLATE,
                        help='现有推理会话来源，用作 schema/资产模板')
    parser.add_argument('--output-profile', type=Path,
                        help='新推理会话来源；默认 config/camera_source_profile.pi05_runtime_<时间>_v1.json')
    parser.add_argument('--evidence-dir', type=Path,
                        help='证据目录；默认 .offline/camera_runtime_refresh_<时间>')
    parser.add_argument('--seconds', type=float, default=8.,
                        help='三路实际出帧观察秒数')
    confirmation = parser.add_mutually_exclusive_group()
    confirmation.add_argument('--confirm-installation', action='store_true',
                        help='操作员确认三台相机未被移动、安装位置不变')
    confirmation.add_argument('--inherit-installation-confirmation', action='store_true',
                              help='自动重启后沿用已验收模板的安装确认，设备、话题和固定内参须完全相同')
    args = parser.parse_args()
    if not args.confirm_installation and not args.inherit_installation_confirmation:
        print(json.dumps({'status': 'dry_run',
                          'message': '需要确认安装或继承已验收模板才生成新会话来源；本工具不会启动相机或操作 USB'},
                         ensure_ascii=False))
        return 3
    if not 5 <= args.seconds <= 30:
        parser.error('观察秒数须为 5～30')
    when = stamp()
    output = (args.output_profile or (ROOT / 'config' / f'camera_source_profile.pi05_runtime_{when}_v1.json')).resolve()
    if not output.is_relative_to(ROOT / 'config'):
        parser.error('输出来源必须位于 config/')
    if output.exists():
        parser.error('输出来源已存在，拒绝覆盖：' + str(output))
    evidence = (args.evidence_dir or (ROOT / '.offline' / f'camera_runtime_refresh_{when}')).resolve()
    evidence.mkdir(parents=True, exist_ok=False)
    base = load_profile(args.base_profile)
    template = json.loads(args.template_profile.read_text())
    inherited_confirmation = None
    if args.inherit_installation_confirmation:
        from restart_inference_cameras import validate_template
        from pi05_camera_startup import camera_basis
        checked_base, inherited_confirmation = validate_template(args.template_profile)
        if camera_basis(checked_base) != camera_basis(base):
            raise ValueError('继承安装确认时不能更换相机装置、话题或固定内参')

    rclpy.init()
    node = Node('pi05_camera_runtime_refresh', enable_rosout=False, start_parameter_services=False)
    subscriptions = []
    counts = {role: 0 for role in ROLES}
    infos = {}
    images = {}
    rejected = {}
    try:
        def info_callback(role, msg):
            try:
                actual = info_dict(msg)
                check_info(base, role, actual)
                if 0 <= time.time_ns() - actual['header_stamp_ns'] <= 500_000_000:
                    infos[role] = actual
            except ValueError as exc:
                rejected[role + ':info'] = str(exc)

        def image_callback(role, msg):
            try:
                ts = int(msg.header.stamp.sec) * 10**9 + int(msg.header.stamp.nanosec)
                if not 0 <= time.time_ns() - ts <= 150_000_000:
                    return
                if (msg.width, msg.height, msg.encoding, msg.header.frame_id) != (
                        640, 480, 'rgb8', base['cameras'][role]['frame_id']):
                    raise ValueError('图像规格不一致')
                if msg.step < 1920 or len(msg.data) < msg.step * 480:
                    raise ValueError('图像长度不足')
                images[role] = bytes(msg.data)
                counts[role] += 1
            except ValueError as exc:
                rejected[role + ':image'] = str(exc)

        for role in ROLES:
            subscriptions.append(node.create_subscription(
                CameraInfo, base['cameras'][role]['info_topic'],
                lambda msg, r=role: info_callback(r, msg), qos_profile_sensor_data))
            subscriptions.append(node.create_subscription(
                Image, base['cameras'][role]['rgb_topic'],
                lambda msg, r=role: image_callback(r, msg), qos_profile_sensor_data))
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.01)
        if rejected:
            raise ValueError('相机来源拒绝：' + json.dumps(rejected, ensure_ascii=False))
        missing = [role for role in ROLES if counts[role] < max(5, args.seconds * 5) or role not in infos]
        if missing:
            raise ValueError('三路未全部出帧：' + '、'.join(missing) + '；不生成新来源')
        identity = verify_live(node, base, timeout_sec=10)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    identity.update(operator_installation_unchanged=True, geometry_verified=False,
                    refresh_note='相机进程重启并重新枚举后，确认安装位置不变且三路实际出帧，重新生成来源')
    if inherited_confirmation is not None:
        identity.update(installation_confirmation=inherited_confirmation,
                        refresh_note='自动重启后重新验收设备、内参及发布者；安装确认沿用已验收模板，不声明新的几何核验')
    identity_path = evidence / 'runtime_identity.json'
    identity_path.write_text(json.dumps(identity, ensure_ascii=False, indent=2) + '\n')
    identity_sha = hashlib.sha256(identity_path.read_bytes()).hexdigest()

    cameras = {}
    for role in ROLES:
        camera = dict(base['cameras'][role])
        camera.pop('intrinsic_parameters', None)
        cameras[role] = camera
    runtime = dict(template)
    runtime.update({
        'schema_version': 'piper_pi05_runtime_camera_source/1',
        'version_id': f'pi05_runtime_camera_source_{when}',
        'status': 'verified_for_pi05_raw_rgb_session',
        'version_note': '相机进程重启并重新枚举后按当前发布者GID重新生成；内参仍为12月10日已验收快照，未放宽容差。',
        'cameras': cameras,
        'runtime_identity': {'path': str(identity_path.relative_to(ROOT)), 'sha256': identity_sha},
        'geometry_verified': False,
    })
    output.write_text(json.dumps(runtime, ensure_ascii=False, indent=2) + '\n')

    # 用生产加载器复核新文件，确保发布者 GID、内参与固定资产一致。
    from capture_pi05_live import local_profile
    local_profile(output)
    report = {
        'status': 'runtime_camera_profile_created',
        'profile': str(output),
        'profile_sha256': hashlib.sha256(output.read_bytes()).hexdigest(),
        'identity': str(identity_path),
        'identity_sha256': identity_sha,
        'frames': counts,
        'info_received': {role: role in infos for role in ROLES},
        'robot_commands': 0,
        'can_frames_sent': 0,
        'usb_reset': False,
        'camera_restart': False,
    }
    (evidence / 'result.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(report, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
