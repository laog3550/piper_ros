#!/usr/bin/env python3
"""空载夹爪响应标定：默认仅打印计划，--inspect 只读，--send 才执行。"""
import argparse
from datetime import datetime
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import sys
import time
from zoneinfo import ZoneInfo

import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/piper'))
from piper_can_session import GripperSession,Refused,recorder_idle
from piper.piper_can_writer import CanWriterLease

POSITIONS_MM=(0.,1.,3.,5.,3.,1.,0.)
EFFORTS_NM=(.20,.35,.50)
SPEED_MM_S=2.
POINT_SECONDS=1.
SETTLE_SECONDS=.3
MAX_JOINT_DRIFT_DEG=.5
PERIOD=.02


def plan(side='left'):
    return {'模式':'空载夹爪位置／力矩参数响应标定','执行侧':side,
        '位置序列_mm':list(POSITIONS_MM),'指令力矩序列_Nm':list(EFFORTS_NM),
        '速度_mm_s':SPEED_MM_S,'每点保持_s':POINT_SECONDS,'稳态统计忽略前_s':SETTLE_SECONDS,
        '最大关节漂移_deg':MAX_JOINT_DRIFT_DEG,
        '说明':'只允许发送 0x159；不发送关节目标、使能、模式切换、急停恢复或硬件零点设置。输出仅是采样证据，不自动改写运行配置或权重。'}


def payload(position_mm,effort_nm):
    if (not math.isfinite(position_mm) or not 0<=position_mm<=5 or
            not math.isfinite(effort_nm) or not .2<=effort_nm<=.5):
        raise ValueError('标定指令必须位于 0～5 mm、0.20～0.50 N·m')
    return (round(position_mm*1000).to_bytes(4,'big',signed=True)
        +round(effort_nm*1000).to_bytes(2,'big')+bytes((1,0)))


class CalibrationSession(GripperSession):
    def __init__(self,port,directory):
        super().__init__(port,directory)
        self.calibration_base=None
        self.stage=None
        self.stage_samples=[]

    def send(self,can_id,data):
        if can_id!=0x159 or len(data)!=8 or bytes(data[6:])!=bytes((1,0)):
            raise Refused('标定只允许原生夹爪目标，不允许其他控制帧')
        # 独立校验最终字节，防止调用方绕过标定范围。
        payload(int.from_bytes(data[:4],'big',signed=True)/1000,
                int.from_bytes(data[4:6],'big')/1000)
        super().send(can_id,data)

    def process(self,frame):
        super().process(frame)
        if frame.arbitration_id==0x2A8 and self.stage is not None:
            self.stage_samples.append({'stage':self.stage,'t':time.monotonic(),
                'position_mm':self.gripper*1000,'effort_nm':self.gripper_effort_nm})

    def check(self):
        super().check()
        if self.gripper_status is None or self.gripper_status&0x3f or not self.gripper_status&0x40:
            raise Refused('夹爪未使能或存在故障')
        if not -.001<=self.gripper<=.006:
            raise Refused(f'当前夹爪 {self.gripper*1000:.3f} mm 不在标定区域；请先手动回位')
        if self.calibration_base is not None:
            delta=max(abs(self.angles[j]-self.calibration_base[j]) for j in range(1,7))
            if delta>MAX_JOINT_DRIFT_DEG:
                raise Refused(f'标定期间关节漂移 {delta:.3f}° 超过 {MAX_JOINT_DRIFT_DEG}°')


def summarize(samples,stage,begin,side,position,effort):
    selected=[r for r in samples if r['stage']==stage and r['t']>=begin+SETTLE_SECONDS]
    if len(selected)<40:raise Refused('稳态夹爪反馈少于 40 帧，拒绝不完整标定')
    positions=np.asarray([r['position_mm'] for r in selected])
    forces=np.asarray([r['effort_nm'] for r in selected])
    return {'side':side,'stage':stage,'保持开始_monotonic_s':begin,'CAN目标_mm':position,'指令力矩_Nm':effort,
        '稳态帧数':len(selected),'反馈位置_mm':{'min':float(positions.min()),'median':float(np.median(positions)),'max':float(positions.max())},
        '反馈力矩_Nm':{'min':float(forces.min()),'median':float(np.median(forces)),'max':float(forces.max())}}


def run_grid(arms,sides,pump,clock=time,on_stage=None):
    """参数化传输与时钟，离线测试可以使用模拟机械系统。"""
    stages=[]
    for side in sides:
        arm=arms[side]
        current=arm.gripper*1000
        if not 0<=current<=5:raise Refused('开始标定时夹爪必须已位于 0～5 mm，拒绝跳变接管')
        for effort in EFFORTS_NM:
            for goal in POSITIONS_MM:
                stage=f'{side}_{effort:.2f}_{len(stages):02d}'
                arm.stage=stage;arm.stage_samples=[]
                # 从上一条已发送位置连续进入目标，不以反馈跳变重置指令限速。
                previous=clock.monotonic()
                while abs(goal-current)>1e-9:
                    pump(PERIOD)
                    now=clock.monotonic();dt=now-previous;previous=now
                    if not 0<dt<=.1:raise Refused('夹爪标定调度停顿超过 100 ms')
                    for session in arms.values():session.check()
                    step=max(-SPEED_MM_S*dt,min(SPEED_MM_S*dt,goal-current))
                    current+=step;arm.send(0x159,payload(current,effort))
                begin=clock.monotonic()
                while clock.monotonic()-begin<POINT_SECONDS:
                    for session in arms.values():session.check()
                    arm.send(0x159,payload(goal,effort));pump(PERIOD)
                row=summarize(arm.stage_samples,stage,begin,side,goal,effort)
                stages.append(row)
                if on_stage is not None:on_stage(row)
        arm.stage=None
    return stages


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--inspect',action='store_true',help='只读检查当前双臂，不下发目标')
    mode.add_argument('--send',action='store_true',help='执行计划中的空载夹爪采样')
    parser.add_argument('--empty-grippers',action='store_true',help='注明本次双侧为空载，无接触物')
    parser.add_argument('--side',choices=('left','right','both'),default='left')
    parser.add_argument('--output-dir',type=Path)
    args=parser.parse_args()
    if args.send and not args.empty_grippers:parser.error('空载标定须指定 --empty-grippers；有接触物时不能使用此计划')
    if not args.inspect and not args.send:
        print(json.dumps({'下发指令':False,'计划':plan(args.side)},ensure_ascii=False,indent=2));return 0
    stamp=datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S')
    out=(args.output_dir or ROOT/'.offline'/f'gripper_calibration_{stamp}').resolve()
    if not out.is_relative_to(ROOT) or 'tjp' in str(out):parser.error('输出目录须位于本项目内')
    out.mkdir(parents=True,exist_ok=False)
    arms={};leases=[];lock=None;registered=False
    active=ROOT/'.offline/real17999/active_run.json'
    result={'计划':plan(args.side),'passed':False,'mode':'inspect' if args.inspect else 'calibration',
        'empty_grippers':args.empty_grippers,'stages':[],'robot_commands':0}
    def interrupted(_sig,_frame):raise KeyboardInterrupt('标定已取消，不再发送新目标')
    def pump(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            received=False
            for arm in arms.values():
                for _ in range(64):
                    frame=arm.bus.recv(0)
                    if frame is None:break
                    received=True;arm.process(frame)
            if not received:time.sleep(min(.0005,max(0.,end-time.monotonic())))
    def save():
        temp=out/'result.tmp.json';temp.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        temp.replace(out/'result.json')
    try:
        if args.send:
            lock=(ROOT/'.offline/real17999/inference.lock').open('a')
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            recorder_idle()
            for side in ('left','right'):
                lease=CanWriterLease('can_'+side);lease.acquire();leases.append(lease)
            active.write_text(json.dumps({'kind':'gripper_calibration','controller_pid':os.getpid(),'output':str(out)})+'\n')
            registered=True
            signal.signal(signal.SIGINT,interrupted);signal.signal(signal.SIGTERM,interrupted)
        for side in ('left','right'):
            directory=out/side;directory.mkdir()
            arms[side]=CalibrationSession('can_'+side,directory)
        pump(.6)
        for arm in arms.values():arm.check();arm.calibration_base=dict(arm.angles)
        pump(.6)
        for arm in arms.values():arm.check()
        result['initial']={side:{'joints_deg':dict(arm.angles),'gripper_mm':arm.gripper*1000,
            'effort_nm':arm.gripper_effort_nm,'status':arm.status} for side,arm in arms.items()}
        if args.send:
            sides=('left','right') if args.side=='both' else (args.side,)
            def on_stage(row):
                result['stages'].append(row)
                (out/(row['stage']+'_samples.json')).write_text(
                    json.dumps(arms[row['side']].stage_samples,ensure_ascii=False)+'\n')
                save();print(json.dumps(row,ensure_ascii=False),flush=True)
            run_grid(arms,sides,pump,on_stage=on_stage)
        result['passed']=True
        result['status']='read_only_ready' if args.inspect else 'sampling_completed_requires_review'
        result['说明']='采样完成不代表模型力矩目标可达，也不自动验收闭环增益；未修改权重、归一化或硬件零点。'
    except (Exception,KeyboardInterrupt) as exc:
        result.update(status='stopped',error=f'{type(exc).__name__}: {exc}')
    finally:
        result['robot_commands']=sum(sum(a.tx_count.values()) for a in arms.values())
        result['tx_count']={side:dict(arm.tx_count) for side,arm in arms.items()}
        result['final']={side:{'joints_deg':dict(arm.angles),'gripper_mm':None if arm.gripper is None else arm.gripper*1000,
            'effort_nm':arm.gripper_effort_nm} for side,arm in arms.items()}
        for side,arm in arms.items():
            (out/f'{side}_samples.json').write_text(json.dumps(arm.stage_samples,ensure_ascii=False)+'\n')
            arm.bus.shutdown();arm.log.close()
        for lease in leases:lease.release()
        if registered and active.exists():
            try:
                if json.loads(active.read_text()).get('controller_pid')==os.getpid():active.unlink()
            except (ValueError,FileNotFoundError):pass
        if lock is not None:lock.close()
        save();print(json.dumps({'result':str(out/'result.json'),**result},ensure_ascii=False),flush=True)
    return 0 if result['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
