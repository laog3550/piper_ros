#!/usr/bin/env python3
"""只读采集一组新鲜三路 RGB 和双从臂原始状态，不访问仓库外的校验记录。"""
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

PROMPT = '先用单臂抓起香蕉并放入盒中，再双臂翻过盒盖并扣上盒盖，最后双臂回位'
ROLES = ('top','left_wrist','right_wrist')
AGE_NS = 150_000_000
SKEW_NS = 40_000_000


def stamp(header):
    value = int(header.stamp.sec)*10**9+int(header.stamp.nanosec)
    if value<=0 or not 0<=header.stamp.nanosec<10**9:
        raise ValueError('无效 Header 时间')
    return value


def local_profile():
    path = ROOT/'config/camera_source_profile.20261119_top30_v3.json'
    profile = json.loads(path.read_text())
    for field in ('camera_map','intrinsics'):
        asset = (ROOT/profile[field]['path']).resolve()
        if not asset.is_relative_to(ROOT) or 'tjp' in str(asset):
            raise ValueError('相机静态资产超出允许目录')
        if hashlib.sha256(asset.read_bytes()).hexdigest()!=profile[field]['sha256']:
            raise ValueError('本地相机静态资产摘要不匹配')
    snapshot = json.loads((ROOT/profile['intrinsics']['path']).read_text())
    for role in ROLES:
        profile['cameras'][role]['intrinsic_parameters'] = snapshot['cameras'][role]
    return profile


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image,CameraInfo
    from piper_msgs.msg import PiperArmVector
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--stream-seconds',type=float,default=0,help='持续只读采集秒数；0 表示仅采集一次')
    parser.add_argument('--stream-period-ms',type=float,default=100)
    args = parser.parse_args()
    if not np.isfinite(args.stream_seconds) or args.stream_seconds<0 or not 50<=args.stream_period_ms<=1000:
        parser.error('持续采集须为非负有限秒数，采集周期为 50～1000 ms')
    output = args.output_dir.resolve()
    if not output.is_relative_to(ROOT) or 'tjp' in str(output):
        raise ValueError('输出必须位于 piper_ros 内')
    output.mkdir(parents=True,exist_ok=False)
    profile = local_profile()
    buffers = {key:deque(maxlen=20 if key in ROLES else 100) for key in (*ROLES,'left','right')}
    infos = {}
    received,rejected = Counter(),Counter()
    rclpy.init()
    node = Node('pi05_real_live_capture',enable_rosout=False,start_parameter_services=False)
    subscriptions = []
    def verify_publishers(attempts=20,delay=.05):
        """启动发现可能短暂不完整；重试到每路恰好一个固定发布者，失败时报告实际身份。"""
        expected={role:profile['cameras'][role]['node'] for role in ROLES}
        seen={}
        for _ in range(attempts):
            seen={role:[e.node_namespace.rstrip('/')+'/'+e.node_name
                       for e in node.get_publishers_info_by_topic(profile['cameras'][role]['rgb_topic'])]
                  for role in ROLES}
            if all(seen[role]==[expected[role]] for role in ROLES):return expected
            time.sleep(delay)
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
    def info_callback(role,msg):
        try:
            actual = info_dict(msg)
            check_info(profile,role,actual)
            if 0<=time.time_ns()-actual['header_stamp_ns']<=1_000_000_000:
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
        stream_end=time.monotonic()+args.stream_seconds
        sequence=0
        publishers=None;publisher_check_at=0
        while True:
            selected=None
            deadline = min(time.monotonic()+25,stream_end) if args.stream_seconds else time.monotonic()+25
            while time.monotonic()<deadline:
                rclpy.spin_once(node,timeout_sec=0.005)
                if any(not buffers[key] for key in buffers) or len(infos)!=3:
                    continue
                now = time.time_ns()
                indexes = {r:[v[0] for v in buffers[r]] for r in ROLES}
                for reference,indices,rgb_stamps in causal_rgb_candidates(indexes,ROLES,now,AGE_NS):
                    chosen = {r:buffers[r][indices[r]] for r in ROLES}
                    all_times = list(rgb_stamps.values())
                    for arm in ('left','right'):
                        index = bisect_right([v[0] for v in buffers[arm]],reference)-1
                        if index<0:
                            break
                        chosen[arm] = buffers[arm][index]
                        all_times.extend(chosen[arm][2]['source_can_stamps_ns'])
                    else:
                        if max(all_times)-min(all_times)<=SKEW_NS and 0<=now-min(all_times)<=AGE_NS:
                            selected = reference,chosen,all_times
                            break
                if selected:
                    break
            if not selected:
                raise RuntimeError('未收到新鲜同步输入：'+json.dumps({'received':received,'rejected':rejected,'buffers':{k:len(v) for k,v in buffers.items()}},ensure_ascii=False))
            if publishers is None or time.time_ns()-publisher_check_at>=5_000_000_000:
                publishers=verify_publishers()
                publisher_check_at=time.time_ns()
            reference,chosen,all_times = selected
            state = np.concatenate([chosen[arm][1] for arm in ('left','right')])
            saved = time.time_ns()
            captured_monotonic_ns=time.monotonic_ns()
            reference_monotonic_ns=captured_monotonic_ns-(saved-reference)
            oldest_source_monotonic_ns=captured_monotonic_ns-(saved-min(all_times))
            arrays = {'state':state,'prompt':np.asarray(PROMPT),**{r+'_rgb':chosen[r][1] for r in ROLES}}
            target=output if not args.stream_seconds else output/f'frame_{sequence:06d}'
            if args.stream_seconds:target.mkdir()
            with (target/'observation.npz').open('xb') as stream:
                np.savez(stream,**arrays)
            report = {'status':'captured','reference_timestamp_ns':reference,'captured_at_ns':saved,
                      'reference_monotonic_ns':reference_monotonic_ns,'captured_monotonic_ns':captured_monotonic_ns,
                      'oldest_source_monotonic_ns':oldest_source_monotonic_ns,
                      'sources':{r:v[2] for r,v in chosen.items()},'camera_info':infos,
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
            until=time.monotonic()+args.stream_period_ms/1000
            while time.monotonic()<min(until,stream_end):rclpy.spin_once(node,timeout_sec=.005)
            if time.monotonic()>=stream_end:break
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
