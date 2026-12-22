#!/usr/bin/env python3
"""左臂 joint5 小幅越界的单向低速恢复；默认只预检，--send 后可接初始姿态回位。"""
import argparse
from collections import deque
from datetime import datetime
import fcntl
import json
import hashlib
import os
from pathlib import Path
import time
from zoneinfo import ZoneInfo

from pi05_return import ROOT,return_side,recover_arm,PEAK_SPEED_DEG_S
from piper_can_session import Session,Refused,recorder_idle
from piper.piper_can_writer import CanWriterLease
from piper.piper_feedback import JOINT_COMMAND_LIMITS_DEG,CORE_FEEDBACK_CAN_IDS,encode_limit_query
from piper.piper_two_can_align import encode_joint_targets


def last_command(path):
    targets={}
    for line in path.open():
        row=json.loads(line)
        if row['direction']=='tx' and row['id'] in (0x155,0x156,0x157):
            data=bytes.fromhex(row['data'])
            for n in (0,1):
                targets[1+(row['id']-0x155)*2+n]=int.from_bytes(data[n*4:n*4+4],'big',signed=True)/1000
    if set(targets)!=set(range(1,7)):raise Refused('来源日志没有完整末次六关节指令')
    return targets


class Joint5InwardSession(Session):
    # 只在本类的短时恢复阶段接受 joint5 最多 1° 起点越界；其他关节仍严格检查。
    limit_tolerance_deg=1.
    def __init__(self,port,directory):
        if port!='can_left':raise ValueError('本次恢复入口仅用于已确认身份的 can_left')
        super().__init__(port,directory)
        self.initial=None
        self.goal=None
        self.direction=None
        self.best_angle=None
        self.joint5_window=deque(maxlen=150)
        self.command_start=None
        self.command_speed_deg_s=.7

    def bounds(self,joint):
        low,high=JOINT_COMMAND_LIMITS_DEG[joint]
        if joint in self.limits:
            low=max(low,self.limits[joint]['min_angle_deg'])
            high=min(high,self.limits[joint]['max_angle_deg'])
        return low,high

    def process(self,frame):
        super().process(frame)
        if frame.arbitration_id==0x2A7:
            self.joint5_window.append(self.angles[5])
        if self.initial is not None:self.check_envelope()

    def check_envelope(self):
        for j,angle in self.angles.items():
            if j!=5 and abs(angle-self.initial[j])>1.:
                raise Refused(f'joint{j} 恢复阶段偏离原位超过 1°')
        angle=self.angles[5]
        inward=self.direction*(angle-self.initial[5])
        if not -.05<=inward<=6.:
            raise Refused('joint5 超过单向恢复的起点外侧 0.05° 或向内 6° 边界')
        if self.direction*(angle-self.best_angle)<-.15:
            raise Refused('joint5 恢复时向外反向移动超过 0.15°')
        if self.direction*(angle-self.best_angle)>0:self.best_angle=angle

    def check(self):
        super().check()
        for j,angle in self.angles.items():
            if j!=5 and not self.bounds(j)[0]<=angle<=self.bounds(j)[1]:
                raise Refused(f'joint{j} 越界，本入口仅恢复 joint5')
        if self.initial is not None:self.check_envelope()

    def plan(self,command_start):
        self.check()
        if len(self.limits)!=6:raise Refused('六关节驱动限位读回不完整')
        if any(self.counts[c]<20 for c in CORE_FEEDBACK_CAN_IDS):raise Refused('核心反馈不完整')
        if len(self.joint5_window)<50 or max(self.joint5_window)-min(self.joint5_window)>.05:
            raise Refused('joint5 起点不稳定，拒绝接管')
        low,high=self.bounds(5)
        angle=self.angles[5]
        if high<angle<=high+1.:direction=-1;stop=high-4.
        elif low-1.<=angle<low:direction=1;stop=low+4.
        else:raise Refused('joint5 不属于限位外 1° 以内的小幅越界')
        if set(command_start)!=set(self.angles):raise Refused('必须提供末次完整下发指令作为接管锚点')
        for j,value in command_start.items():
            anchor_limit=5. if j==5 else 4.
            if not self.bounds(j)[0]<=value<=self.bounds(j)[1] or abs(value-self.angles[j])>anchor_limit:
                raise Refused(f'joint{j} 末次指令越界或与当前反馈相差超过 {anchor_limit:g}°')
        goal=command_start[5]+direction*5.5
        if not low<=goal<=high or not low<=stop<=high:raise Refused('joint5 限位区间不足以设置恢复目标')
        self.initial=dict(self.angles)
        self.direction=direction;self.best_angle=angle
        self.command_start=dict(command_start)
        self.goal=dict(command_start);self.goal[5]=goal
        self.stop_feedback_deg=stop
        self.motion_ctrl_2_payload=Session.MOTION_CTRL_2_PAYLOAD
        return {'initial_deg':self.initial,'target_deg':self.goal,'joint5_bounds_deg':[low,high],
                'max_start_overshoot_deg':1.,'other_joint_drift_limit_deg':1.,
                'joint5_max_inward_travel_deg':6.,'command_speed_deg_s':self.command_speed_deg_s,
                'command_start_deg':self.command_start,'joint5_stop_feedback_deg':stop,
                'joint_control_mode':'high-follow','gripper_commanded':False,
                'motion_ctrl_2_payload':self.motion_ctrl_2_payload.hex(),'driver_limits':self.limits}

    def target(self,angles):
        if self.goal is None or set(angles)!=set(self.goal):raise Refused('缺少恢复接管锚点')
        previous=self.last_target or self.command_start
        for j,value in angles.items():
            if not self.bounds(j)[0]<=value<=self.bounds(j)[1]:raise Refused('恢复目标越界')
            if j!=5 and value!=self.command_start[j]:raise Refused('恢复时仅允许修改 joint5 目标')
        if (not 0<=self.direction*(angles[5]-previous[5])<=self.command_speed_deg_s*.04+.001
                or not 0<=self.direction*(angles[5]-self.command_start[5])<=5.5):
            raise Refused('joint5 指令反向、增量过大或超出恢复范围')
        self.check()
        self.send(0x151,self.motion_ctrl_2_payload)
        # 仅发送 joint5/6 所在帧；joint6 复用末次指令，其余关节与夹爪不发新目标。
        self.send(*encode_joint_targets(angles)[-1])
        self.last_target=dict(angles)

    def execute(self):
        self.check()
        self.send(0x151,self.motion_ctrl_2_payload)
        self.drain(.3);self.check()
        self.target(self.command_start);self.drain(.04)
        deadline=time.monotonic()+15.;stable_since=None;last=time.monotonic()
        while time.monotonic()<deadline:
            now=time.monotonic();dt=min(.04,max(.001,now-last));last=now
            target=dict(self.last_target)
            if stable_since is None:
                remaining=self.direction*(self.goal[5]-target[5])
                target[5]+=self.direction*min(remaining,self.command_speed_deg_s*dt)
            self.target(target);self.drain(.02);self.record('joint5 单向内收',target)
            if self.direction*(self.angles[5]-self.stop_feedback_deg)>=0:
                if stable_since is None:stable_since=time.monotonic()
                if time.monotonic()-stable_since>=.5:
                    self.limit_tolerance_deg=0.
                    self.check()
                    return {'passed':True,'final_deg':dict(self.angles),
                            'strict_limit_check_passed':True,'joint5_stable_seconds':.5,
                            'last_command_deg':dict(self.last_target)}
            else:stable_since=None
        raise Refused('joint5 单向恢复在 15 秒内未稳定到位')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--send',action='store_true',help='执行低速向内恢复')
    parser.add_argument('--return-initial',action='store_true',
        help=f'恢复通过后，以 {PEAK_SPEED_DEG_S:g}°/s 高跟随模式回到初始姿态')
    parser.add_argument('--source-frames',type=Path,required=True,
        help='左臂最后一次实际控制的原始 CAN 日志，读取末次目标作为连续接管锚点')
    args=parser.parse_args()
    if args.return_initial and not args.send:parser.error('--return-initial 需要 --send')
    output=args.output_dir.resolve()
    if not output.is_relative_to(ROOT/'.offline'):parser.error('日志须位于项目 .offline 内')
    output.mkdir(parents=True,exist_ok=False)
    result={'passed':False,'motion_requested':args.send,'return_requested':args.return_initial,
            'started_at':datetime.now(ZoneInfo('Asia/Shanghai')).isoformat()}
    session=None;lease=CanWriterLease('can_left');lock=None
    active=ROOT/'.offline/real17999/active_run.json'
    try:
        # 沿用推理互斥和急停进程登记；持有 CAN 写锁后才可发限位查询或运动帧。
        lock=(ROOT/'.offline/real17999/inference.lock').open('a')
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        recorder_idle()
        identity=Path('/sys/class/net/can_left/device').resolve()
        if identity.name!='1-13:1.0' or (identity.parent/'serial').read_text().strip()!='004B00395443570F20393433':
            raise Refused('can_left 设备路径或序列号与已确认左侧适配器不符')
        result['can_identity']={'path':str(identity),'serial':(identity.parent/'serial').read_text().strip()}
        lease.acquire()
        active.write_text(json.dumps({'initialization_pid':os.getpid(),'output_dir':str(output)}))
        source=args.source_frames.resolve()
        if not source.is_relative_to(ROOT/'.offline') or source.parent.name!='left':
            raise Refused('指令来源须为本项目左臂原始 CAN 日志')
        command_start=last_command(source)
        result['command_source']={'path':str(source),'sha256':hashlib.sha256(source.read_bytes()).hexdigest()}
        if args.send:result['recovery_steps']=recover_arm('can_left')
        session=Joint5InwardSession('can_left',output)
        session.drain(1.5);session.check()
        for j in range(1,7):session.send(0x472,encode_limit_query(j));session.drain(.05)
        result['plan']=session.plan(command_start)
        print(json.dumps({'阶段':'joint5 恢复计划',**result['plan']},ensure_ascii=False),flush=True)
        if args.send:result['recovery']=session.execute()
        else:result['status']='仅预检，未发送运动指令'
        result['passed']=bool(result.get('recovery',{}).get('passed'))
        result['last_deg']=dict(session.angles);result['tx_count']=dict(session.tx_count)
        (output/'trajectory.json').write_text(json.dumps(session.rows,ensure_ascii=False,indent=2)+'\n')
        session.bus.shutdown();session.log.close();session=None;lease.release()
        if args.return_initial and result['passed']:
            stamp=datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S')
            result['initial_return']=return_side('left','inference',stamp,
                takeover_target_deg=result['recovery']['last_command_deg'])
            result['initial_return_directory']=str(ROOT/'.offline/real17999'/f'return_inference_{stamp}_left')
            result['passed']=result['initial_return']['passed']
    except (Exception,KeyboardInterrupt) as exc:
        result.update(passed=False,error=f'{type(exc).__name__}: {exc}')
    finally:
        if session:
            result.update(last_deg=dict(session.angles),tx_count=dict(session.tx_count))
            session.bus.shutdown();session.log.close()
            (output/'trajectory.json').write_text(json.dumps(session.rows,ensure_ascii=False,indent=2)+'\n')
        lease.release()
        if lock:
            if active.exists() and json.loads(active.read_text()).get('initialization_pid')==os.getpid():active.unlink()
            lock.close()
        result['finished_at']=datetime.now(ZoneInfo('Asia/Shanghai')).isoformat()
        (output/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps(result,ensure_ascii=False,indent=2),flush=True)
    return 0 if result['passed'] or not args.send and 'error' not in result else 1


if __name__=='__main__':raise SystemExit(main())
