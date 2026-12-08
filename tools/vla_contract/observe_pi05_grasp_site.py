#!/usr/bin/env python3
"""只收 CAN 帧，记录实际抓取或释放姿态；默认打印计划，--listen 才监听。"""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'src/piper'))
from piper.piper_feedback import decode_joint_angles, decode, commanding_can_ids

SCHEMA = 'piper_readonly_grasp_site/1'


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def reconstruct(frames):
    """从完整原始接收记录重新解码；允许遥操作指令存在，不发送任何回应。"""
    angles = {}; motors = {}; status = None; rows = []; counts = Counter()
    rejected = 0
    for frame in frames:
        cid = frame['id']; data = bytes.fromhex(frame['data']); t = frame['source_wall_ns']
        counts[cid] += 1
        if (frame.get('direction') != 'rx' or frame.get('error') or frame.get('extended')
                or frame.get('remote') or len(data) != 8
                or not -.005 <= frame['source_age_seconds'] <= .08):
            rejected += 1
            continue
        for joint, value in decode_joint_angles(cid, data).items():
            angles[joint] = (value, t)
        motor = decode(cid, data)
        if motor is not None:
            motors[motor.joint] = (motor.status_code, t)
        if cid == 0x2A1:
            status = (data.hex(), t)
        if cid != 0x2A8 or len(angles) != 6 or len(motors) != 6 or status is None:
            continue
        stamps = [v[1] for v in angles.values()]+[v[1] for v in motors.values()]+[status[1]]
        if any(not 0 <= t-s <= 80_000_000 for s in stamps):
            continue
        rows.append({'wall_ns':t, 'joints_deg':[angles[j][0] for j in range(1,7)],
                     'driver_status':[motors[j][0] for j in range(1,7)],
                     'arm_status':status[0], 'gripper_status':data[6],
                     'opening_mm':int.from_bytes(data[:4],'big',signed=True)/1000,
                     'effort_nm':int.from_bytes(data[4:6],'big',signed=True)/1000})
    return rows, {f'0x{k:03X}':v for k,v in sorted(counts.items())}, rejected


def summarize(rows):
    if len(rows) < 3 or rows[-1]['wall_ns']-rows[0]['wall_ns'] < 200_000_000:
        raise ValueError('完整且新鲜的同步反馈不足0.2秒')
    stamps = np.array([r['wall_ns'] for r in rows],dtype=np.int64)
    if np.any(np.diff(stamps) <= 0) or np.max(np.diff(stamps)) > 80_000_000:
        raise ValueError('同步反馈时间倒退或间断超过80ms')
    q = np.array([r['joints_deg'] for r in rows])
    p = np.array([r['opening_mm'] for r in rows]); e = np.array([r['effort_nm'] for r in rows])
    if not all(np.isfinite(v).all() for v in (q,p,e)):
        raise ValueError('反馈含非有限数值')
    healthy = all(r['driver_status']==[64]*6 and r['gripper_status']==64
                  and bytes.fromhex(r['arm_status'])[1]==0
                  and bytes.fromhex(r['arm_status'])[6:8]==bytes(2) for r in rows)
    return {'samples':len(rows), 'first_wall_ns':int(stamps[0]), 'last_wall_ns':int(stamps[-1]),
            'duration_seconds':float((stamps[-1]-stamps[0])/1e9),
            'joints_median_deg':np.median(q,axis=0).tolist(),
            'joints_span_deg':np.ptp(q,axis=0).tolist(),
            'opening_median_mm':float(np.median(p)), 'opening_span_mm':float(np.ptp(p)),
            'effort_median_nm':float(np.median(e)), 'effort_span_nm':float(np.ptp(e)),
            'healthy':healthy}


def load_capture(path):
    """来源摘要、解码结果和摘要均复算，不仅信任整理后的数值。"""
    path = Path(path).resolve(); record = json.loads(path.read_text())
    if (record.get('schema_version') != SCHEMA or record.get('status') != 'captured'
            or record.get('robot_commands') != 0 or record.get('side') not in ('left','right')):
        raise ValueError('需要完整的只读现场记录')
    proof=record['raw_frames']; raw=Path(proof['path'])
    if not raw.is_absolute() or digest(raw)!=proof['sha256']:
        raise ValueError('现场原始CAN记录摘要不一致')
    rows, counts, rejected=reconstruct(json.loads(line) for line in raw.read_text().splitlines())
    if rejected or counts!=record['rx_counts'] or summarize(rows)!=record['summary']:
        raise ValueError('现场摘要与原始CAN证据不一致')
    return record


def capture(bus, seconds, raw, clock=time):
    """此函数只调用recv；bus无需提供send接口。"""
    frames=[]; end=clock.monotonic()+seconds
    while clock.monotonic() < end:
        frame=bus.recv(timeout=min(.01,max(0.,end-clock.monotonic())))
        if frame is None:continue
        received=clock.time()
        row={'direction':'rx','id':frame.arbitration_id,'data':bytes(frame.data).hex(),
             'source_wall_ns':round(frame.timestamp*1e9),'source_age_seconds':received-frame.timestamp,
             'error':frame.is_error_frame,'extended':frame.is_extended_id,'remote':frame.is_remote_frame}
        frames.append(row); raw.write(json.dumps(row)+'\n')
    return frames


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--listen',action='store_true')
    parser.add_argument('--side',choices=('left','right'),default='left')
    parser.add_argument('--duration-seconds',type=float,default=3.)
    parser.add_argument('--site-id',required=True)
    parser.add_argument('--output-dir',type=Path,required=True)
    args=parser.parse_args()
    if not .5<=args.duration_seconds<=30 or not 1<=len(args.site_id.strip())<=120:
        parser.error('监听时长须为0.5～30秒，site-id须为1～120字符')
    if not args.listen:
        print(json.dumps({'下发指令':False,'将监听':'can_'+args.side,'时长秒':args.duration_seconds},ensure_ascii=False));return 0
    out=args.output_dir.resolve()
    if not out.is_relative_to(ROOT):parser.error('输出须位于项目内')
    out.mkdir(parents=True,exist_ok=False)
    record={'schema_version':SCHEMA,'status':'preparing','side':args.side,
            'site_id':args.site_id.strip(),'robot_commands':0}
    try:
        import can
        with can.Bus(interface='socketcan',channel='can_'+args.side,receive_own_messages=False) as bus:
            with (out/'frames.jsonl').open('x') as raw:
                frames=capture(bus,args.duration_seconds,raw)
        rows,counts,rejected=reconstruct(frames)
        if rejected:raise ValueError(f'发现{rejected}帧错误、过期或非标准数据，保留记录')
        record.update(status='captured',summary=summarize(rows),rx_counts=counts,
                      observed_command_ids=[f'0x{x:03X}' for x in commanding_can_ids(f['id'] for f in frames)],
                      raw_frames={'path':str(out/'frames.jsonl'),'sha256':digest(out/'frames.jsonl')})
    except Exception as exc:
        record.update(status='stopped',error=f'{type(exc).__name__}: {exc}')
    (out/'result.json').write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({'result':str(out/'result.json'),**record},ensure_ascii=False))
    return 0 if record['status']=='captured' else 1


if __name__=='__main__':raise SystemExit(main())
