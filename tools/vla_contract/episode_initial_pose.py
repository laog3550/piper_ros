#!/usr/bin/env python3
"""只读取原始完整任务 Episode，计算双臂首个有效反馈的平均初始位姿。"""
import argparse
import hashlib
import json
from pathlib import Path
from bisect import bisect_right
import math
import sqlite3
import struct

import numpy as np


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def mean_initial_states(states):
    array = np.asarray(states,dtype=np.float64)
    if array.ndim!=2 or array.shape[1]!=14 or len(array)!=10 or not np.isfinite(array).all():
        raise ValueError('必须提供十条有限的十四维双臂初始状态')
    joints = [0,1,2,3,4,5,7,8,9,10,11,12]
    if np.any(np.ptp(array[:,joints],axis=0)>np.pi):
        raise ValueError('初始关节跨越半周，不能直接作坐标算术平均')
    return array.mean(axis=0),array.std(axis=0,ddof=1)


def read_initial_sample(source):
    from rclpy.serialization import deserialize_message
    from piper_msgs.msg import PiperArmVector, PiperDirectCanFrame
    original = json.loads((source/'episode.json').read_text())
    if original['state']!='saved' or original['outcome']!='success':
        raise ValueError(f'{source.name} 不是已保存的成功 Episode')
    start = original.get('ready_at_unix_ns',original['started_at_unix_ns'])
    stop = original['stopped_at_unix_ns']
    databases = sorted((source/'bag').glob('*.db3'))
    if len(databases)!=1:
        raise ValueError('本入口要求单个只读 SQLite rosbag')
    db = sqlite3.connect(databases[0].as_uri()+'?mode=ro&immutable=1',uri=True)
    try:
        topics = {name:(tid,typ) for tid,name,typ in db.execute('SELECT id,name,type FROM topics')}
        streams = {}
        for arm in ('left','right'):
            topic = f'/piper_vector/{arm}/slave_feedback'
            tid,typ = topics[topic]
            if typ!='piper_msgs/msg/PiperArmVector':
                raise ValueError('从臂向量类型不符')
            rows = []
            for mid,receipt,payload in db.execute(
                    'SELECT id,timestamp,data FROM messages WHERE topic_id=? AND timestamp>=? AND timestamp<=? ORDER BY timestamp LIMIT 250',
                    (tid,start,min(stop,start+5_000_000_000))):
                msg = deserialize_message(payload,PiperArmVector)
                stamps = [int(s.sec)*10**9+int(s.nanosec) for s in msg.source_stamps]
                names = [f'joint{j}' for j in range(1,7)]+['gripper']
                if (msg.header.frame_id!=f'can_{arm}' or msg.source_topic!=f'/piper_direct/{arm}/slave_feedback'
                        or list(msg.source_can_ids)!=[0x2A5,0x2A6,0x2A7,0x2A8]
                        or list(msg.joint_names)!=names or not msg.valid or not msg.gripper_mapping_verified
                        or msg.time_inconsistent or any(msg.missing) or any(msg.stale)
                        or not start<=min(stamps)<=max(stamps)<=stop
                        or max(stamps)-min(stamps)>2_000_000):
                    continue
                position = np.asarray(msg.position,dtype=np.float64)
                if position.shape!=(7,) or not np.isfinite(position).all():
                    continue
                rows.append({'stamp_ns':max(stamps),'source_stamps_ns':stamps,'state':position.tolist(),
                             'message_id':mid,'receipt_ns':receipt})
            streams[arm] = sorted(rows,key=lambda r:r['stamp_ns'])
            if not rows:
                raise ValueError(f'{source.name}/{arm} 开头五秒没有合格反馈')
        reference = max(streams[a][0]['stamp_ns'] for a in streams)
        selected = {}
        for arm,rows in streams.items():
            index = bisect_right([r['stamp_ns'] for r in rows],reference)-1
            if index<0:
                raise ValueError('双臂初始反馈无法因果对齐')
            selected[arm] = rows[index]
        source_stamps = [t for r in selected.values() for t in r['source_stamps_ns']]
        if max(source_stamps)-min(source_stamps)>40_000_000:
            raise ValueError('双臂初始反馈时间差超过 40 ms')
        for arm,row in selected.items():
            topic = f'/piper_direct/{arm}/slave_feedback'
            tid,typ = topics[topic]
            if typ!='piper_msgs/msg/PiperDirectCanFrame':
                raise ValueError('原始 CAN 消息类型不符')
            wanted = dict(zip([0x2A5,0x2A6,0x2A7,0x2A8],row['source_stamps_ns']))
            found = {}
            for mid,payload in db.execute('SELECT id,data FROM messages WHERE topic_id=? AND timestamp BETWEEN ? AND ? ORDER BY timestamp',
                    (tid,min(wanted.values())-100_000_000,max(wanted.values())+100_000_000)):
                msg = deserialize_message(payload,PiperDirectCanFrame)
                stamp = int(msg.header.stamp.sec)*10**9+int(msg.header.stamp.nanosec)
                if wanted.get(msg.can_id)!=stamp:
                    continue
                raw = bytes(msg.raw_data)
                values = ([struct.unpack('>i',raw[:4])[0]*1e-6] if msg.can_id==0x2A8
                          else [v*math.pi/180000 for v in struct.unpack('>ii',raw)])
                found[msg.can_id] = {'message_id':mid,'raw_data':raw.hex(),'decoded':values,'stamp_ns':stamp}
            if set(found)!=set(wanted):
                raise ValueError('未能从 rosbag 找齐初始向量对应的原始 CAN 帧')
            decoded = [v for cid in sorted(found) for v in found[cid]['decoded']]
            if not np.allclose(decoded,row['state'],atol=1e-9,rtol=0):
                raise ValueError('从臂向量与原始 CAN 解码不一致')
            row['raw_can_evidence'] = found
        vector = selected['left']['state']+selected['right']['state']
        return {'episode':source.name,'source':str(source),'episode_id':original['episode_id'],
                'episode_metadata_sha256':sha256(source/'episode.json'),
                'bag':str(databases[0]),'bag_size':databases[0].stat().st_size,
                'bag_mtime_ns':databases[0].stat().st_mtime_ns,'reference_timestamp_ns':reference,
                'ready_at_unix_ns':start,'source_skew_ms':(max(source_stamps)-min(source_stamps))/1e6,
                'state':vector,'sources':selected}
    finally:
        db.close()


def calculate(episodes_root,selection_path):
    episodes_root,selection_path = Path(episodes_root).resolve(),Path(selection_path).resolve()
    if 'tjp' in str(episodes_root) or 'tjp' in str(selection_path):
        raise ValueError('拒绝访问包含 tjp 的路径')
    selection = json.loads(selection_path.read_text())
    names = [s['episode'] for s in selection['samples']]
    if len(names)!=10 or len(set(names))!=10:
        raise ValueError('需要十条独立的 Episode 名称')
    samples = []
    for name in names:
        source = (episodes_root/name).resolve()
        if source.parent!=episodes_root or 'tjp' in str(source):
            raise ValueError('Episode 路径超出允许目录')
        samples.append(read_initial_sample(source))
    mean,std = mean_initial_states([s['state'] for s in samples])
    result = {'schema_version':'piper_initial_pose/1','说明':'直接读取十条成功原始 Episode 的首个完整、新鲜、双臂对齐从臂反馈，逐一核对原始 CAN 后等权算术平均；未读取导出数据集或外部训练目录。',
              'selection':'same_10_episodes_revalidated_from_raw_bags','sample_count':10,
              'episodes_root':str(episodes_root),'selection_path':str(selection_path),
              'checkpoint_index':17999,'state_order':[f'{a}.{j}' for a in ('left','right') for j in [*[f'joint{i}' for i in range(1,7)],'gripper']],
              'joint_unit':'rad','gripper_unit':'m','gripper_space':'raw',
              'action_rate_hz':10,'state':mean.tolist(),'state_sample_std':std.tolist(),'samples':samples}
    for arm,offset in [('left',0),('right',7)]:
        result[arm] = {'joints_rad':mean[offset:offset+6].tolist(),
                       'joints_deg':np.rad2deg(mean[offset:offset+6]).tolist(),
                       'gripper_raw_m':float(mean[offset+6]),'gripper_raw_mm':float(mean[offset+6]*1000),
                       'joint_std_deg':np.rad2deg(std[offset:offset+6]).tolist()}
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--episodes-root',type=Path,required=True)
    parser.add_argument('--selection',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    result = calculate(args.episodes_root,args.selection)
    with args.output.open('x') as stream:
        json.dump(result,stream,ensure_ascii=False,indent=2)
        stream.write('\n')
    print(json.dumps({'output':str(args.output),'episodes':[s['episode'] for s in result['samples']],
                      'left':result['left'],'right':result['right']},ensure_ascii=False,indent=2))


if __name__=='__main__':
    main()
