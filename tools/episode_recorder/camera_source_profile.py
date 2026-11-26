"""固定相机来源配置：复用已复核装置，自动检测设备与参数变化。"""

import hashlib
import json
import math
from pathlib import Path
import sqlite3
import time

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_PROFILE = ROOT / 'config/camera_source_profile.json'
ROLES = ('left_wrist', 'right_wrist', 'top')
INFO_KEYS = ('width', 'height', 'frame_id', 'distortion_model', 'd', 'k', 'r', 'p',
             'binning_x', 'binning_y', 'roi')
ALLOWED_SERVICES = ('orbbec_camera_msgs/srv/GetDeviceInfo', 'realsense2_camera_msgs/srv/DeviceInfo')


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def asset_path(value):
    path = Path(value).expanduser()
    return path.resolve() if path.is_absolute() else (ROOT / path).resolve()


def checked_asset(record):
    if not isinstance(record, dict) or not isinstance(record.get('path'), str):
        raise ValueError('固定相机配置缺少证据路径')
    path = asset_path(record['path'])
    if digest(path) != record.get('sha256'):
        raise ValueError(f'固定相机配置来源哈希不符：{path}')
    return path


def load_profile(path=DEFAULT_PROFILE):
    path = asset_path(path)
    raw = path.read_bytes()
    data = json.loads(raw)
    if (data.get('schema_version') != 'piper_fixed_camera_source/1'
            or data.get('status') != 'accepted_for_raw_rgb_joint_camera_source'
            or set(data.get('cameras', {})) != set(ROLES)
            or not data.get('version_id') or not data.get('installation_epoch_id')
            or not 0 <= data.get('intrinsic_absolute_tolerance', -1) <= 1e-6):
        raise ValueError('固定相机来源配置格式或验收状态无效')
    mapping = json.loads(checked_asset(data['camera_map']).read_text())
    snapshot = json.loads(checked_asset(data['intrinsics']).read_text())
    if snapshot.get('version_id') != data.get('calibration_version'):
        raise ValueError('固定相机配置的内参版本不一致')
    for source in data['evidence'].values():
        checked_asset(source)
    if not data.get('review_identity'):
        raise ValueError('固定相机参数尚未完成初次设备身份绑定')
    checked_asset(data['review_identity'])
    acceptance = json.loads(asset_path(data['evidence']['acceptance']['path']).read_text())
    if (acceptance.get('training_camera_evidence_ready') is not True
            or acceptance.get('installation_epoch_id') != data['installation_epoch_id']):
        raise ValueError('固定相机配置缺少已通过的身份、安装和内参来源复核')
    serials = set()
    topics = set()
    for role, camera in data['cameras'].items():
        if (camera.get('serial') != mapping[role]['serial']
                or camera.get('usb_serial') != mapping[role]['usb_serial']
                or camera['serial'] != snapshot['cameras'][role]['serial']
                or camera.get('device_service_type') not in ALLOWED_SERVICES
                or camera.get('mount_status') != 'reviewed_consistent_with_confirmed_installation'
                or camera['serial'] in serials):
            raise ValueError(f'{role}：固定相机角色、设备或安装状态无效')
        serials.add(camera['serial'])
        for key in ('rgb_topic', 'info_topic'):
            if camera[key] in topics:
                raise ValueError('固定相机配置话题重复')
            topics.add(camera[key])
        camera['intrinsic_parameters'] = snapshot['cameras'][role]
    return {**data, '_path': str(path), '_sha256': hashlib.sha256(raw).hexdigest()}


def info_dict(msg):
    return {'header_stamp_ns': msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
            'frame_id': msg.header.frame_id, 'width': msg.width, 'height': msg.height,
            'distortion_model': msg.distortion_model,
            **{key: [float(value) for value in getattr(msg, key)] for key in ('d', 'k', 'r', 'p')},
            'binning_x': msg.binning_x, 'binning_y': msg.binning_y,
            'roi': {key: getattr(msg.roi, key) for key in ('x_offset', 'y_offset', 'width', 'height', 'do_rectify')}}


def check_info(profile, role, actual):
    expected = profile['cameras'][role]['intrinsic_parameters']
    tolerance = profile['intrinsic_absolute_tolerance']
    for key in INFO_KEYS:
        left, right = actual.get(key), expected.get(key)
        if key in ('d', 'k', 'r', 'p'):
            same = (isinstance(left, list) and isinstance(right, list) and len(left) == len(right)
                    and all(type(a) in (float, int) and math.isfinite(a) and abs(a - b) <= tolerance
                            for a, b in zip(left, right)))
        else:
            same = left == right
        if not same:
            raise ValueError(f'{role}：{key} 与固定相机参数不一致，须复核配置变化')


def validate_identity(profile, identity):
    if not isinstance(identity, dict) or identity.get('profile_sha256') != profile['_sha256']:
        raise ValueError('相机在线核对未绑定固定参数文件')
    for role, camera in profile['cameras'].items():
        row = identity.get('cameras', {}).get(role, {})
        if row.get('serial') != camera['serial'] or row.get('usb_serial') != camera['usb_serial']:
            raise ValueError(f'{role}：实际设备序列号与固定参数不一致')
        check_info(profile, role, row.get('info', {}))
        for key in ('rgb_topic', 'info_topic'):
            endpoints = identity.get('publishers', {}).get(camera[key], [])
            if (len(endpoints) != 1 or not endpoints[0].get('gid')
                    or endpoints[0]['node_namespace'].rstrip('/') + '/' + endpoints[0]['node_name'] != camera['node']):
                raise ValueError(f'{role}：发布者身份不唯一或角色不符')


def verify_live(node, profile, timeout_sec=5):
    """Only read CameraInfo, USB identity and device-info services; do not save a new snapshot."""
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_service
    from sensor_msgs.msg import CameraInfo
    infos, clients, futures, subscriptions, publishers = {}, {}, {}, [], {}
    try:
        for role, camera in profile['cameras'].items():
            def observe(msg, side=role):
                row = info_dict(msg)
                if -10_000_000 <= time.time_ns() - row['header_stamp_ns'] <= 500_000_000:
                    infos[side] = row
            subscriptions.append(node.create_subscription(CameraInfo, camera['info_topic'], observe, qos_profile_sensor_data))
            service = get_service(camera['device_service_type'])
            clients[role] = (node.create_client(service, camera['device_service']), service)
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            for role, (client, service) in clients.items():
                if role not in futures and client.service_is_ready():
                    futures[role] = client.call_async(service.Request())
            rclpy.spin_once(node, timeout_sec=0.05)
            if len(infos) == 3 and len(futures) == 3 and all(f.done() for f in futures.values()):
                publishers = {
                    camera[key]: [{'node_name': p.node_name, 'node_namespace': p.node_namespace,
                                   'gid': bytes(p.endpoint_gid).hex()}
                                  for p in node.get_publishers_info_by_topic(camera[key])]
                    for camera in profile['cameras'].values() for key in ('rgb_topic', 'info_topic')}
                if all(publishers.values()):
                    break
        if (len(infos) != 3 or len(futures) != 3 or not all(f.done() for f in futures.values())
                or not publishers or not all(publishers.values())):
            raise ValueError('固定相机自动核对超时：等待三路新鲜 CameraInfo、设备信息和六路来源发布者')
        usb = []
        for entry in Path('/sys/bus/usb/devices').iterdir():
            try:
                usb.append((entry / 'serial').read_text().strip())
            except OSError:
                pass
        result = {'profile_sha256': profile['_sha256'], 'checked_at_unix_ns': time.time_ns(),
                  'cameras': {}, 'publishers': publishers}
        for role, camera in profile['cameras'].items():
            response = futures[role].result()
            if hasattr(response, 'info'):
                if not response.success:
                    raise ValueError(f'{role}：驱动设备信息读取失败')
                serial = response.info.serial_number
            else:
                serial = response.serial_number
            if usb.count(camera['usb_serial']) != 1:
                raise ValueError(f'{role}：USB 序列号未唯一在位')
            result['cameras'][role] = {'serial': serial, 'usb_serial': camera['usb_serial'], 'info': infos[role]}
        validate_identity(profile, result)
        return result
    finally:
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
        for client, _ in clients.values():
            node.destroy_client(client)


def episode_profile_acceptance(path, metadata, deserialize, profile_path=None):
    """Bind fixed rig evidence to the episode's actual publishers and recorded CameraInfo."""
    fields = metadata.get('task_metadata') or {}
    binding = fields.get('camera_source_profile')
    if not binding and not profile_path and not metadata.get('source_publishers_at_ready'):
        return None
    selected = profile_path or (binding.get('path') if isinstance(binding, dict) else None) or DEFAULT_PROFILE
    selected = asset_path(selected)
    if not selected.exists():
        if binding or profile_path:
            raise ValueError('绑定的固定相机参数文件不存在')
        return None
    candidate = json.loads(selected.read_text())
    if fields.get('calibration_version') != candidate.get('calibration_version'):
        if binding or profile_path:
            raise ValueError('Episode 内参版本与固定相机参数文件不一致')
        return None
    profile = load_profile(selected)
    if binding and binding.get('sha256') != profile['_sha256']:
        raise ValueError('Episode 绑定的固定相机参数文件已变化')
    intrinsic = (fields.get('collection_version_evidence') or {}).get('calibration_version', {})
    if intrinsic.get('sha256') != profile['intrinsics']['sha256']:
        raise ValueError('Episode 内参快照哈希与固定配置不一致')
    if binding:
        identity = binding.get('live_check')
        checked = identity.get('checked_at_unix_ns') if isinstance(identity, dict) else None
        started = metadata.get('started_at_unix_ns')
        if type(checked) is not int or type(started) is not int or not 0 <= started - checked <= 60_000_000_000:
            raise ValueError('Episode 相机身份核对不在开始录制前的有效时间窗内')
        identity_basis = 'episode_live_check'
    else:
        # Existing episodes can reuse this review only while the original DDS
        # publisher GIDs prove they came from the exact reviewed driver lifetime.
        if not profile.get('review_identity'):
            raise ValueError('固定相机参数尚未完成初次设备身份绑定')
        identity = json.loads(checked_asset(profile['review_identity']).read_text())
        # The reviewed identity is already hash-bound inside this profile;
        # avoid a circular hash between the profile and its evidence asset.
        identity['profile_sha256'] = profile['_sha256']
        identity_basis = 'reviewed_same_publishers'
    validate_identity(profile, identity)
    publishers = metadata.get('source_publishers_at_ready') or {}
    for topic, expected in identity['publishers'].items():
        if publishers.get(topic) != expected:
            raise ValueError(f'{topic}：Episode 发布者与已核对设备身份不一致')
    counts = {role: 0 for role in ROLES}
    by_topic = {camera['info_topic']: role for role, camera in profile['cameras'].items()}
    start = metadata.get('ready_at_unix_ns', metadata.get('started_at_unix_ns', 0))
    stop = metadata.get('raw_stopped_at_unix_ns', metadata.get('stopped_at_unix_ns', 0))
    for database in sorted((Path(path) / 'bag').glob('*.db3')):
        with sqlite3.connect(database.resolve().as_uri() + '?mode=ro&immutable=1', uri=True) as db:
            topics = {name: (tid, msgtype) for tid, name, msgtype in db.execute('SELECT id,name,type FROM topics')}
            for topic, role in by_topic.items():
                if topic not in topics or topics[topic][1] != 'sensor_msgs/msg/CameraInfo':
                    raise ValueError(f'{role}：Episode 缺少 CameraInfo 来源')
                for (raw,) in db.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp,id', (topics[topic][0],)):
                    info = info_dict(deserialize(raw, 'sensor_msgs/msg/CameraInfo'))
                    if start <= info['header_stamp_ns'] <= stop:
                        check_info(profile, role, info)
                        counts[role] += 1
    if not all(counts.values()):
        raise ValueError('Episode 录制区间内缺少固定参数对应的 CameraInfo')
    return {'scope': 'raw_rgb_joint_camera_source_only', 'profile_version': profile['version_id'],
            'path': profile['_path'], 'sha256': profile['_sha256'], 'identity_basis': identity_basis,
            'installation_epoch_id': profile['installation_epoch_id'], 'camera_info_counts': counts}
