"""停止后只读验证完成帧，复用转换器的对齐、切段和 16 步规则。"""

import heapq
from pathlib import Path
import sqlite3
import struct
from types import SimpleNamespace

TASK_COMPLETION_TOPIC = '/camera_top/D455/color/image_raw'


class RosSqliteReader:
    """Adapt stopped SQLite bags to the converter using native ROS decoding."""

    def __init__(self, path):
        self.path = Path(path)
        self.databases = []
        self.connections = []

    def __enter__(self):
        try:
            for index, path in enumerate(sorted(self.path.glob('*.db3'))):
                db = sqlite3.connect(path.resolve().as_uri() + '?mode=ro&immutable=1', uri=True)
                self.databases.append(db)
                for tid, topic, msgtype, serialization in db.execute(
                        'SELECT id,name,type,serialization_format FROM topics'):
                    self.connections.append(SimpleNamespace(
                        id=tid, database=index, topic=topic, msgtype=msgtype,
                        ext=SimpleNamespace(serialization_format=serialization)))
            return self
        except BaseException:
            self.__exit__(None, None, None)
            raise

    def messages(self, connections):
        def rows(index, db):
            lookup = {c.id: c for c in connections if c.database == index}
            if not lookup:
                return
            placeholders = ','.join('?' for _ in lookup)
            query = ('SELECT topic_id,timestamp,data FROM messages '
                     f'WHERE topic_id IN ({placeholders}) ORDER BY timestamp,id')
            for tid, timestamp, blob in db.execute(query, tuple(lookup)):
                yield lookup[tid], timestamp, blob
        yield from heapq.merge(*(rows(index, db) for index, db in enumerate(self.databases)),
                               key=lambda row: row[1])

    def __exit__(self, *_):
        for db in self.databases:
            db.close()


def native_deserializer():
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    types = {}
    def deserialize(blob, msgtype):
        if msgtype not in types:
            types[msgtype] = get_message(msgtype)
        return deserialize_message(blob, types[msgtype])
    return deserialize


def supports_source_validation(metadata):
    mode = metadata.get('task_metadata', {}).get('arm_mode')
    arms = ('left', 'right') if mode == 'BIMANUAL' else (mode.lower(),) if mode in ('LEFT', 'RIGHT') else ()
    action_source = metadata.get('task_metadata', {}).get('action_source', 'master_target')
    kinds = (('slave_feedback',) if action_source == 'follower_next_state'
             else ('master_target', 'slave_feedback'))
    raw_ready = metadata.get('task_metadata', {}).get('control_mode') != 'position_effort' or all(
        f'/piper_direct/{arm}/{kind}' in metadata.get('topics', [])
        for arm in arms for kind in (('master_target', 'slave_feedback')
            if metadata.get('task_metadata',{}).get('effort_action_source','command') == 'command'
            else ('slave_feedback',)))
    return raw_ready and metadata.get('mode') in ('skill', 'task') and bool(arms) and all(
                              f'/piper_vector/{arm}/{kind}' in metadata.get('topics', [])
                              for arm in arms for kind in kinds)


class CompletionValidationError(ValueError):
    """Keep failed candidate measurements inspectable without qualifying it."""

    def __init__(self, reason, details):
        super().__init__('完成帧来源校验未通过，须复核或重采：' + reason)
        self.details = details


def validate_completion(path, metadata, topic, boundary_ns, *, strictly_before=False, exact_ns=None,
                        max_camera_skew_ms=30, max_source_skew_ms=30,
                        reader_factory=RosSqliteReader, deserialize=None, candidate_topics=(),
                        reference_ns=None):
    from to_lerobot import (ALIGNMENT_POLICY, CAMERAS, CAN_ACTIONS, CAN_STATES, FOLLOWER_ALIGNMENT_POLICY,
                            read_episode, select_sft_frames, select_complete_task_frames,
                            completion_reference_ns)
    mode = metadata.get('task_metadata', {}).get('arm_mode')
    arms = ['left', 'right'] if mode == 'BIMANUAL' else [mode.lower()]
    action_source = metadata.get('task_metadata', {}).get('action_source', 'master_target')
    action_topics = CAN_STATES if action_source == 'follower_next_state' else CAN_ACTIONS
    task_mode = metadata.get('mode') == 'task'
    if task_mode and topic != TASK_COMPLETION_TOPIC:
        raise CompletionValidationError('完整任务完成帧必须绑定顶部彩色相机 Header', {})
    if task_mode and reference_ns is None and exact_ns is not None:
        binding = next((item for item in metadata.get('annotations', [])
                        if item.get('kind') == 'task_complete' and item.get('source_topic') == topic
                        and item.get('header_stamp_ns') == exact_ns), {})
        reference_ns = binding.get('alignment_reference_timestamp_ns',
                                   (binding.get('source_validation') or {}).get('alignment_reference_timestamp_ns'))
    search_exact_top = task_mode and exact_ns is not None and reference_ns is None
    topics = [topic]
    if candidate_topics and exact_ns is None:
        relevant = {CAMERAS['top_rgb'], *(CAMERAS[f'{arm}_wrist_rgb'] for arm in arms)}
        topics = sorted(set(candidate_topics) & relevant)
        if task_mode and TASK_COMPLETION_TOPIC not in topics:
            topics = []
        if not topics:
            raise CompletionValidationError('没有配置执行侧与顶部彩色相机话题', {})
    edge = exact_ns if exact_ns is not None else boundary_ns - int(strictly_before)
    first = exact_ns if exact_ns is not None else boundary_ns - 100_000_000
    if search_exact_top:
        topics = [CAMERAS['top_rgb'], *(CAMERAS[f'{arm}_wrist_rgb'] for arm in arms)]
        edge = min(exact_ns + int(max_camera_skew_ms * 1_000_000), metadata['stopped_at_unix_ns'])
    snapshot = {**metadata, 'state': 'saved'}
    if reference_ns is not None:
        binding = {'kind': 'task_complete', 'source_topic': topic, 'header_stamp_ns': exact_ns,
                   'alignment_reference_timestamp_ns': reference_ns}
        if not task_mode or topic != TASK_COMPLETION_TOPIC or exact_ns is None:
            raise CompletionValidationError('独立同步参考时刻仅适用于已绑定的顶部完整任务帧', {})
        completion_reference_ns(binding)
        snapshot['annotations'] = [item for item in metadata.get('annotations', [])
                                   if item.get('kind') != 'task_complete'] + [binding]
    validated, frames = read_episode(
        Path(path), arms, 10, 100_000_000, 2_000_000,
        input_format='can-vector', max_can_skew_ns=30_000_000,
        max_camera_gap_ns=100_000_000,
        max_camera_skew_ns=int(max_camera_skew_ms * 1_000_000),
        max_source_skew_ns=int(max_source_skew_ms * 1_000_000), extract_valid_segments=True,
        require_training_contract=False, extra_frame_topics=tuple(topics),
        action_source=action_source,
        _metadata_override=snapshot, _reader_factory=reader_factory,
        _deserialize=deserialize or native_deserializer(), _raw_signed_gripper=True,
        completion_header_range=(first, edge), _task_start_at_ready=task_mode)
    ready = metadata.get('ready_at_unix_ns', metadata['started_at_unix_ns'])
    candidates = sorted(((stamp, source_topic) for source_topic in topics
                         for stamp in validated['_camera_header_stamps'].get(source_topic, ())
                         if max(ready, first) <= stamp <= edge), reverse=True)
    errors = []
    failed_details = []
    for timestamp, topic in candidates:
        reference = reference_ns if reference_ns is not None else timestamp
        bundle = validated['_completion_proofs'].get((topic, timestamp))
        if search_exact_top and (not bundle or bundle['source_header_stamps_ns'].get(TASK_COMPLETION_TOPIC) != exact_ns):
            continue
        segment = next((s for s in validated['_quality']['segments']
                        if s['valid_start_ns'] <= reference <= s['valid_stop_ns']), None)
        before = [f for f in frames if segment is not None
                  and f['__segment_index__'] == segment['segment_index']
                  and f['__target_timestamp_ns__'] <= reference
                  and max((f.get('__action_source_header_ns__')
                           or f['__source_header_ns__'])[action_topics[arm]]
                          for arm in arms) <= reference]
        failed_details.append({'header_stamp_ns': timestamp, 'source_topic': topic,
                               'segment_index': segment['segment_index'] if segment else None,
                               'segment_frames': segment['frames'] if segment else 0,
                               'contiguous_frames': len(before),
                               'window_count': max(0, len(before) - 15),
                               'required_frames': 31 if task_mode else 16,
                               'gripper_value_space': 'raw_signed_m_pending_calibration'})
        if exact_ns is None:
            # Do not roll back across a source interruption to an earlier skill
            # phase merely because that earlier segment has enough frames.
            if not any(begin <= timestamp <= edge <= end
                       for begin, end in validated['_continuous_source_domains']):
                errors.append('候选完成帧与结束边界之间存在来源中断')
                continue
        try:
            select = select_complete_task_frames if task_mode else select_sft_frames
            marker = {'source_topic': topic, 'header_stamp_ns': timestamp}
            if reference_ns is not None:
                marker['alignment_reference_timestamp_ns'] = reference_ns
            _, coverage = select(validated, frames,
                                           {'completion_frame': marker},
                                           arms, 'can-vector')
        except ValueError as error:
            detail = validated.get('_completion_errors', {}).get((topic, timestamp))
            errors.append(detail or str(error))
            continue
        top_binding = task_mode and (bool(candidate_topics) or search_exact_top or reference_ns is not None)
        bound_stamp = bundle['source_header_stamps_ns'][TASK_COMPLETION_TOPIC] if top_binding else timestamp
        bound_reference = bundle['reference_timestamp_ns'] if top_binding else reference
        bound_boundary = max(boundary_ns, bound_reference) if search_exact_top else boundary_ns
        return {'header_stamp_ns': bound_stamp, 'source_topic': TASK_COMPLETION_TOPIC if top_binding else topic,
                **({'alignment_reference_timestamp_ns': bound_reference} if top_binding else {}),
                'alignment_policy': (FOLLOWER_ALIGNMENT_POLICY if action_source == 'follower_next_state'
                                     else ALIGNMENT_POLICY), 'fps': 10,
                'gripper_value_space': 'raw_signed_m_pending_calibration',
                'boundary_ns': bound_boundary, 'selected_lookback_ns': bound_boundary - bound_reference,
                **({'top_frame_lookback_ns': bound_boundary - bound_stamp} if top_binding else {}),
                'max_age_ms': 100,
                'max_camera_skew_ms': max_camera_skew_ms,
                'max_source_skew_ms': max_source_skew_ms,
                'selection_policy': ('latest_valid_top_camera_bundle_v2' if task_mode and candidate_topics
                                     else 'exact_top_camera_v1' if task_mode
                                     else 'latest_valid_causal_camera_bundle_v1' if candidate_topics
                                     else 'exact_or_single_camera_v1'),
                'camera_bundle': bundle,
                'segment_index': coverage['segment_index'],
                'contiguous_frames': coverage['annotated_frames'],
                'window_count': coverage['window_count']}
    reason = errors[0] if errors else '边界前 100 ms 内没有可用的实际相机 Header'
    raise CompletionValidationError(reason, failed_details[0] if failed_details else {})


def header_receive_ns(bag_dir, topic, header_ns):
    for path in sorted(Path(bag_dir).glob('*.db3')):
        with sqlite3.connect(path.resolve().as_uri() + '?mode=ro&immutable=1', uri=True) as db:
            for received, prefix in db.execute(
                    'SELECT messages.timestamp,substr(messages.data,1,12) FROM messages '
                    'JOIN topics ON topics.id=messages.topic_id WHERE topics.name=?', (topic,)):
                if len(prefix) >= 12 and prefix[:1] == b'\0' and prefix[1] in (0, 1):
                    sec, ns = struct.unpack_from('<iI' if prefix[1] == 1 else '>iI', prefix, 4)
                    if sec * 1_000_000_000 + ns == header_ns:
                        return received
    raise ValueError('完成帧 Header 未在实际图像中找到')


def recorded_image_preview(bag_dir, topic, header_ns, *, deserialize=None):
    """Read one exact recorded image on demand; never attach pixels to status."""
    import base64
    decode = deserialize or native_deserializer()
    received = header_receive_ns(bag_dir, topic, header_ns)
    for path in sorted(Path(bag_dir).glob('*.db3')):
        with sqlite3.connect(path.resolve().as_uri() + '?mode=ro&immutable=1', uri=True) as db:
            rows = db.execute(
                'SELECT topics.type,messages.data FROM messages JOIN topics '
                'ON topics.id=messages.topic_id WHERE topics.name=? AND messages.timestamp=?',
                (topic, received))
            for msgtype, raw in rows:
                if msgtype != 'sensor_msgs/msg/Image':
                    raise ValueError('完成帧必须为原始 Image')
                message = decode(raw, msgtype)
                if message.header.stamp.sec * 10**9 + message.header.stamp.nanosec != header_ns:
                    continue
                if (message.encoding != 'rgb8' or message.width <= 0 or message.height <= 0
                        or message.step < message.width * 3
                        or len(message.data) != message.step * message.height):
                    raise ValueError('完成图像不是有效的 rgb8 图像')
                return {'source_topic': topic, 'header_stamp_ns': header_ns,
                        'width': message.width, 'height': message.height,
                        'step': message.step, 'encoding': message.encoding,
                        'data_base64': base64.b64encode(bytes(message.data)).decode('ascii')}
    raise ValueError('找不到对应的已录制完成图像')
