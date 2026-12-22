#!/usr/bin/env python3
"""只读采集三路 RGB，保留原始 CAN 状态并派生模型位置坐标。"""
import argparse
from bisect import bisect_right
from collections import Counter,deque
import hashlib
import json
from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools/episode_recorder'))
from camera_sync import causal_rgb_candidates
from camera_source_profile import info_dict,check_info
from camera_stream_health import CameraStreamHealth
from pi05_chunk_guard import model_state_from_can_feedback,GRIPPER_COORDINATE_SCHEMA

PROMPT = '先用单臂抓起香蕉并放入盒中，再双臂翻过盒盖并扣上盒盖，最后双臂回位'
ROLES = ('top','left_wrist','right_wrist')
DEFAULT_CAMERA_PROFILE = ROOT/'config/camera_source_profile.20261119_top30_v3.json'
AGE_NS = 150_000_000
SKEW_NS = 40_000_000


def input_status(buffers, infos, received, rejected, now_ns=None):
    """保留当前缺失源和拒绝原因，供父进程在短启动超时前诊断。"""
    now_ns = time.time_ns() if now_ns is None else now_ns
    ages = {key:None if not values else (now_ns-values[-1][0])/1e6
            for key,values in buffers.items()}
    missing = [key for key,age in ages.items() if age is None]
    missing.extend(role+'_info' for role in ROLES if role not in infos)
    return {'updated_at_ns':now_ns,'received':dict(received),'rejected':dict(rejected),
            'buffers':{key:len(values) for key,values in buffers.items()},
            'latest_source_age_ms':ages,'missing_inputs':missing,
            'stale_inputs':[key for key,age in ages.items()
                            if age is not None and not 0<=age<=AGE_NS/1e6]}


def stamp(header):
    value = int(header.stamp.sec)*10**9+int(header.stamp.nanosec)
    if value<=0 or not 0<=header.stamp.nanosec<10**9:
        raise ValueError('无效 Header 时间')
    return value


def feedback_effort(msg, arm):
    """只接受与原始字节、接口及使能状态一致的 0x2A8 有符号反馈。"""
    if msg.can_id!=0x2A8:return None
    payload=bytes(msg.raw_data)
    if len(payload)!=8 or msg.header.frame_id!='can_'+arm:
        raise ValueError('原始夹爪反馈长度或接口归属无效')
    effort=int.from_bytes(payload[4:6],'big',signed=True)/1000
    position=int.from_bytes(payload[:4],'big',signed=True)*1e-6
    if (not np.isfinite(msg.gripper_effort_nm) or abs(effort-msg.gripper_effort_nm)>1e-9
            or not np.isfinite(msg.gripper_position_m) or abs(position-msg.gripper_position_m)>1e-9
            or msg.gripper_status!=payload[6] or payload[6]&0x3f or not payload[6]&0x40):
        raise ValueError('原始夹爪反馈字段、使能或故障状态无效')
    return stamp(msg.header),effort


def local_profile(path=DEFAULT_CAMERA_PROFILE):
    path = Path(path).resolve()
    if not path.is_relative_to(ROOT) or 'tjp' in str(path):
        raise ValueError('相机来源配置超出允许目录')
    profile = json.loads(path.read_text())
    if profile.get('schema_version') not in ('piper_fixed_camera_source/1','piper_pi05_runtime_camera_source/1'):
        raise ValueError('不支持的推理相机来源格式')
    runtime=profile.get('schema_version')=='piper_pi05_runtime_camera_source/1'
    for field in ('camera_map','intrinsics',*(('runtime_identity',) if runtime else ())):
        asset = (ROOT/profile[field]['path']).resolve()
        if not asset.is_relative_to(ROOT) or 'tjp' in str(asset):
            raise ValueError('相机静态资产超出允许目录')
        if hashlib.sha256(asset.read_bytes()).hexdigest()!=profile[field]['sha256']:
            raise ValueError('本地相机静态资产摘要不匹配')
    snapshot = json.loads((ROOT/profile['intrinsics']['path']).read_text())
    if snapshot['version_id']!=profile['calibration_version']:
        raise ValueError('相机来源与内参快照版本不一致')
    for role in ROLES:
        profile['cameras'][role]['intrinsic_parameters'] = snapshot['cameras'][role]
    if runtime:
        identity=json.loads((ROOT/profile['runtime_identity']['path']).read_text())
        if (profile.get('status')!='verified_for_pi05_raw_rgb_session'
                or identity.get('operator_installation_unchanged') is not True
                or identity.get('geometry_verified') is not False):
            raise ValueError('推理相机来源缺少当前装置复核')
        mapping=json.loads((ROOT/profile['camera_map']['path']).read_text())
        for role in ROLES:
            camera=profile['cameras'][role];actual=identity['cameras'][role]
            for key in ('serial','usb_serial'):
                if camera[key]!=actual[key] or camera[key]!=mapping[role][key]:
                    raise ValueError(role+'：推理相机身份与装置不一致')
            check_info(profile,role,actual['info'])
        profile['_runtime_publishers']=identity['publishers']
    profile['_path']=str(path)
    profile['_sha256']=hashlib.sha256(path.read_bytes()).hexdigest()
    return profile


def check_runtime_publishers(profile,actual):
    expected=profile.get('_runtime_publishers')
    if expected is not None and actual!=expected:
        raise ValueError('相机发布者与本次推理来源记录不一致：相机进程可能已重启，须重新只读核对')


def advance_stream_deadline(previous,now,period):
    """按采集起点推进固定节拍，超时则跳过错过的节拍，避免积压补采。"""
    if not all(np.isfinite(value) for value in (previous,now,period)) or period<=0:
        raise ValueError('观测流节拍参数无效')
    deadline=previous+period
    if deadline<=now:
        deadline+=(int((now-deadline)/period)+1)*period
    return deadline


def select_synchronized_input(buffers, efforts, now, control_mode):
    """选取同一因果时间窗，并立即保存与0x2A8源时间戳严格匹配的力矩。"""
    if any(not buffers[key] for key in (*ROLES, 'left', 'right')):
        return None
    indexes = {role:[value[0] for value in buffers[role]] for role in ROLES}
    for reference, indices, rgb_stamps in causal_rgb_candidates(indexes, ROLES, now, AGE_NS):
        chosen = {role:buffers[role][indices[role]] for role in ROLES}
        all_times = list(rgb_stamps.values())
        for arm in ('left', 'right'):
            index = bisect_right([value[0] for value in buffers[arm]], reference) - 1
            if index < 0:
                break
            chosen[arm] = buffers[arm][index]
            all_times.extend(chosen[arm][2]['source_can_stamps_ns'])
        else:
            aligned_efforts = None
            if control_mode == 'position_effort':
                try:
                    aligned_efforts = np.asarray([efforts[arm][chosen[arm][2]['source_can_stamps_ns'][3]]
                                                  for arm in ('left', 'right')], np.float32)
                except KeyError:
                    continue
            if max(all_times)-min(all_times) <= SKEW_NS and 0 <= now-min(all_times) <= AGE_NS:
                return reference, chosen, all_times, aligned_efforts
    return None


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image,CameraInfo
    from piper_msgs.msg import PiperArmVector, PiperDirectCanFrame
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--stream-seconds',type=float,default=0,help='持续只读采集秒数；0 表示仅采集一次')
    parser.add_argument('--stream-period-ms',type=float,default=100)
    parser.add_argument('--control-mode',choices=('position','position_effort'),default='position')
    parser.add_argument('--camera-source-profile',type=Path,default=DEFAULT_CAMERA_PROFILE)
    parser.add_argument('--first-frame-timeout-s',type=float,default=8.,
                        help='角色启动后等待 RGB 首帧的上限；超时只报告并退出，不重启相机')
    parser.add_argument('--stream-stall-timeout-s',type=float,default=2.,
                        help='RGB 已有帧后允许的最大接收间隔')
    parser.add_argument('--info-stall-timeout-s',type=float,default=2.,
                        help='CameraInfo 已有帧后允许的最大接收间隔')
    parser.add_argument('--min-fps-ratio',type=float,default=.5,
                        help='实测帧率低于期望帧率的该比例时标记为降级')
    args = parser.parse_args()
    if not np.isfinite(args.stream_seconds) or args.stream_seconds<0 or not 50<=args.stream_period_ms<=1000:
        parser.error('持续采集须为非负有限秒数，采集周期为 50～1000 ms')
    for name in ('first_frame_timeout_s','stream_stall_timeout_s','info_stall_timeout_s'):
        value = getattr(args, name)
        if not np.isfinite(value) or value<=0:
            parser.error(f'{name} 必须为有限正数')
    if not np.isfinite(args.min_fps_ratio) or not 0<args.min_fps_ratio<=1:
        parser.error('min_fps_ratio 必须位于 0～1')
    output = args.output_dir.resolve()
    if not output.is_relative_to(ROOT) or 'tjp' in str(output):
        raise ValueError('输出必须位于 piper_ros 内')
    output.mkdir(parents=True,exist_ok=False)
    profile = local_profile(args.camera_source_profile)
    expected_fps = profile.get('rgb_spec',{}).get('fps_by_role',
        {'top':30,'left_wrist':15,'right_wrist':15})
    health = CameraStreamHealth(ROLES,expected_fps,
        first_frame_timeout_s=args.first_frame_timeout_s,
        stall_timeout_s=args.stream_stall_timeout_s,
        info_stall_timeout_s=args.info_stall_timeout_s,
        min_fps_ratio=args.min_fps_ratio)
    buffers = {key:deque(maxlen=20 if key in ROLES else 100) for key in (*ROLES,'left','right')}
    efforts={arm:dict() for arm in ('left','right')}
    infos = {}
    received,rejected = Counter(),Counter()
    rclpy.init()
    node = Node('pi05_real_live_capture',enable_rosout=False,start_parameter_services=False)
    subscriptions = []
    def verify_publishers(timeout=4.,delay=.05):
        """启动发现可能短暂不完整；在超时窗口内重试到每路恰好一个固定发布者并通过来源 GID 复核。
        现场实测全新 DDS 参与者解析节点名或端点 GID 可能延迟数秒；等待期间继续自旋节点，
        避免周期复核时停止采集回调。失败时报告最后一次实际身份。"""
        expected={role:profile['cameras'][role]['node'] for role in ROLES}
        deadline=time.monotonic()+timeout
        seen={};runtime_error=None;runtime_diff=''
        while True:
            seen={role:[e.node_namespace.rstrip('/')+'/'+e.node_name
                       for e in node.get_publishers_info_by_topic(profile['cameras'][role]['rgb_topic'])]
                  for role in ROLES}
            if all(seen[role]==[expected[role]] for role in ROLES):
                if '_runtime_publishers' not in profile:return expected
                actual={}
                for camera in profile['cameras'].values():
                    for key in ('rgb_topic','info_topic'):
                        actual[camera[key]]=[{'node_name':e.node_name,'node_namespace':e.node_namespace,
                            'gid':bytes(e.endpoint_gid).hex()}
                            for e in node.get_publishers_info_by_topic(camera[key])]
                try:check_runtime_publishers(profile,actual)
                except ValueError as error:
                    runtime_error=error
                    runtime_diff='；'.join(
                        topic+': expected='+json.dumps(profile['_runtime_publishers'].get(topic),ensure_ascii=False)
                        +' actual='+json.dumps(actual.get(topic),ensure_ascii=False)
                        for topic in sorted(set(profile['_runtime_publishers'])|set(actual))
                        if profile['_runtime_publishers'].get(topic)!=actual.get(topic))[:1500]
                else:return expected
            else:
                runtime_error=None;runtime_diff=''
            if time.monotonic()>=deadline:break
            rclpy.spin_once(node,timeout_sec=delay)
        if runtime_error is not None:
            raise ValueError(str(runtime_error)+('：'+runtime_diff if runtime_diff else ''))
        raise ValueError('RGB 发布者身份不符：每路需要恰好一个固定节点，实际 '+json.dumps(seen,ensure_ascii=False))
    def image_callback(role,msg):
        received[role]+=1
        try:
            ts = stamp(msg.header)
            if not 0<=time.time_ns()-ts<=AGE_NS:
                return
            if (msg.width,msg.height,msg.encoding,msg.header.frame_id)!=(640,480,'rgb8',profile['cameras'][role]['frame_id']):
                raise ValueError('RGB 尺寸、编码或坐标系不匹配')
            if msg.step<1920 or len(msg.data)<msg.step*480:
                raise ValueError('RGB 数据长度不完整')
            image = np.ndarray((480,640,3),np.uint8,buffer=bytes(msg.data),strides=(msg.step,3,1)).copy()
            if buffers[role] and ts<=buffers[role][-1][0]:
                return
            health.observe(role,'image',header_ns=ts,received_monotonic=time.monotonic())
            buffers[role].append((ts,image,{'header_timestamp_ns':ts,'topic':profile['cameras'][role]['rgb_topic'],'frame_id':msg.header.frame_id}))
        except ValueError as exc:
            rejected[f'{role}:{exc}']+=1
    def state_callback(arm,msg):
        received[arm]+=1
        try:
            ts = stamp(msg.header)
            times = [int(t.sec)*10**9+int(t.nanosec) for t in msg.source_stamps]
            if not 0<=time.time_ns()-min(times)<=AGE_NS:
                return
            if (not msg.valid or not msg.gripper_mapping_verified or msg.time_inconsistent
                    or any(msg.missing) or any(msg.stale) or ts!=max(times)
                    or max(times)-min(times)>2_000_000
                    or msg.header.frame_id!=f'can_{arm}'
                    or msg.source_topic!=f'/piper_direct/{arm}/slave_feedback'
                    or list(msg.source_can_ids)!=[0x2A5,0x2A6,0x2A7,0x2A8]
                    or list(msg.joint_names)!=[f'joint{i}' for i in range(1,7)]+['gripper']):
                raise ValueError('从臂来源或完整性标记不匹配')
            vector = np.asarray(msg.position,np.float32)
            if vector.shape!=(7,) or not np.isfinite(vector).all():
                raise ValueError('从臂状态无效')
            if buffers[arm] and ts<=buffers[arm][-1][0]:
                return
            buffers[arm].append((ts,vector,{'header_timestamp_ns':ts,'source_can_stamps_ns':times,'topic':f'/piper_vector/{arm}/slave_feedback'}))
        except ValueError as exc:
            rejected[f'{arm}:{exc}']+=1
    def effort_callback(arm,msg):
        try:
            value=feedback_effort(msg,arm)
            if value is None:return
            ts,effort=value
            if not 0<=time.time_ns()-ts<=AGE_NS:return
            efforts[arm][ts]=effort
            while len(efforts[arm])>100:del efforts[arm][next(iter(efforts[arm]))]
        except ValueError as exc:
            rejected[f'{arm}_effort:{exc}']+=1
    def info_callback(role,msg):
        try:
            actual = info_dict(msg)
            check_info(profile,role,actual)
            if 0<=time.time_ns()-actual['header_stamp_ns']<=1_000_000_000:
                health.observe(role,'info',header_ns=actual['header_stamp_ns'],received_monotonic=time.monotonic())
                infos[role] = actual
        except ValueError as exc:
            rejected[f'{role}_info:{exc}']+=1
    selected = None
    try:
        for role in ROLES:
            camera = profile['cameras'][role]
            subscriptions.append(node.create_subscription(Image,camera['rgb_topic'],lambda msg,r=role:image_callback(r,msg),qos_profile_sensor_data))
            subscriptions.append(node.create_subscription(CameraInfo,camera['info_topic'],lambda msg,r=role:info_callback(r,msg),qos_profile_sensor_data))
        for arm in ('left','right'):
            subscriptions.append(node.create_subscription(PiperArmVector,f'/piper_vector/{arm}/slave_feedback',lambda msg,a=arm:state_callback(a,msg),qos_profile_sensor_data))
            if args.control_mode=='position_effort':
                subscriptions.append(node.create_subscription(PiperDirectCanFrame,f'/piper_direct/{arm}/slave_feedback',lambda msg,a=arm:effort_callback(a,msg),qos_profile_sensor_data))
        stream_end=time.monotonic()+args.stream_seconds
        sequence=0
        next_capture_at=None
        diagnostic_at=0.
        publishers=None;publisher_check_at=0
        while True:
            selected=None
            deadline = min(time.monotonic()+25,stream_end) if args.stream_seconds else time.monotonic()+25
            while time.monotonic()<deadline:
                rclpy.spin_once(node,timeout_sec=0.005)
                if time.monotonic()>=diagnostic_at:
                    diagnostic=input_status(buffers,infos,received,rejected)
                    stream_health=health.snapshot()
                    diagnostic.update(stream_health=stream_health,
                        stream_fatal_roles=stream_health['fatal_roles'],
                        stream_message=stream_health['message'])
                    temporary=output/'input_status.tmp.json'
                    temporary.write_text(json.dumps(diagnostic,ensure_ascii=False,indent=2)+'\n')
                    temporary.replace(output/'input_status.json')
                    diagnostic_at=time.monotonic()+.5
                    if stream_health['fatal_roles']:
                        raise RuntimeError('相机停流：'+stream_health['message'])
                if any(not buffers[key] for key in buffers) or len(infos)!=3:
                    continue
                if publishers is None or time.time_ns()-publisher_check_at>=5_000_000_000:
                    publishers=verify_publishers()
                    publisher_check_at=time.time_ns()
                    # 身份核对会spin回调并淘汰旧缓存；核对后必须重新选择新鲜输入。
                    continue
                selected = select_synchronized_input(buffers,efforts,time.time_ns(),args.control_mode)
                if selected:
                    break
            if not selected:
                raise RuntimeError('未收到新鲜同步输入：'+json.dumps(input_status(buffers,infos,received,rejected),ensure_ascii=False))
            reference,chosen,all_times,aligned_efforts = selected
            state = np.concatenate([chosen[arm][1] for arm in ('left','right')])
            if args.control_mode=='position_effort':
                state=np.concatenate([state,aligned_efforts])
            can_state=state.copy()
            state=model_state_from_can_feedback(can_state).astype(np.float32)
            saved = time.time_ns()
            captured_monotonic_ns=time.monotonic_ns()
            if next_capture_at is None:next_capture_at=captured_monotonic_ns/1e9
            reference_monotonic_ns=captured_monotonic_ns-(saved-reference)
            oldest_source_monotonic_ns=captured_monotonic_ns-(saved-min(all_times))
            arrays = {'state':state,'can_feedback_state':can_state,
                      'prompt':np.asarray(PROMPT),**{r+'_rgb':chosen[r][1] for r in ROLES}}
            target=output if not args.stream_seconds else output/f'frame_{sequence:06d}'
            if args.stream_seconds:target.mkdir()
            with (target/'observation.npz').open('xb') as stream:
                np.savez(stream,**arrays)
            report = {'status':'captured','control_mode':args.control_mode,
                      'camera_source_profile':{'path':profile['_path'],'sha256':profile['_sha256']},
                      'position_coordinate_schema':GRIPPER_COORDINATE_SCHEMA,
                      'can_feedback_state':can_state.tolist(),
                      'gripper_effort_source':('slave_feedback_0x2A8' if args.control_mode=='position_effort' else None),
                      'reference_timestamp_ns':reference,'captured_at_ns':saved,
                      'reference_monotonic_ns':reference_monotonic_ns,'captured_monotonic_ns':captured_monotonic_ns,
                      'oldest_source_monotonic_ns':oldest_source_monotonic_ns,
                      'sources':{r:v[2] for r,v in chosen.items()},'camera_info':infos,
                      'stream_health':health.snapshot(),
                      'oldest_source_timestamp_ns':min(all_times),'source_skew_ms':(max(all_times)-min(all_times))/1e6,
                      'oldest_source_age_ms':(saved-min(all_times))/1e6,'state':state.tolist(),'publishers':publishers,
                      'verification_scope':'仓库内固定相机参数及在线发布者核对；未读取仓库外历史验收记录',
                      'robot_commands':0,'control_publishers':0,'received':dict(received),'rejected':dict(rejected)}
            temporary = target/'capture.tmp.json'
            temporary.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
            temporary.replace(target/'capture.json')
            print(json.dumps({'output_dir':str(target),'source_skew_ms':report['source_skew_ms'],'age_ms':report['oldest_source_age_ms']},ensure_ascii=False),flush=True)
            if not args.stream_seconds:break
            pointer={'sequence':sequence,'directory':str(target),'capture_at_ns':saved,
                     'observation_sha256':hashlib.sha256((target/'observation.npz').read_bytes()).hexdigest()}
            temporary=output/'latest.tmp.json'
            temporary.write_text(json.dumps(pointer,ensure_ascii=False)+'\n');temporary.replace(output/'latest.json')
            sequence+=1
            until=advance_stream_deadline(next_capture_at,time.monotonic(),args.stream_period_ms/1000)
            next_capture_at=until
            while time.monotonic()<min(until,stream_end):rclpy.spin_once(node,timeout_sec=.005)
            if time.monotonic()>=stream_end:break
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':
    main()
