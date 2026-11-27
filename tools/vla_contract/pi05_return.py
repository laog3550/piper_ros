#!/usr/bin/env python3
"""模型推理结束或急停之后，把从臂回位到十条 Episode 的平均初始姿态。

两个入口：
  --after-inference  只回位；要求臂已使能、处于 CAN 控制模式、无故障
  --after-estop      先恢复（急停→0x150 02，失能→0x471 02，待机→0x151），再回位

单进程、单线程顺序执行，左右臂依次完成；不创建子进程或线程，不设时限。
关节验收 1°为硬性条件；夹爪偏差超过 0.3 mm 只告警、不阻断回位。
"""
import argparse
from datetime import datetime
import json
from pathlib import Path
import sys
import time
from zoneinfo import ZoneInfo

import can

ROOT=Path('/home/mips/piper_ros')
sys.path.insert(0,str(ROOT/'src/piper'))
from piper_can_session import Session,Refused
from piper.piper_can_writer import CanWriterLease
from piper.piper_feedback import (CORE_FEEDBACK_CAN_IDS,ARM_STATUS_CAN_ID,
                                  decode,decode_gripper,encode_limit_query)
from piper.piper_two_can_align import EMERGENCY_STOP_RECOVER,encode_motion_ctrl_1
from pi05_chunk_guard import gripper_command_counts

PEAK_SPEED_DEG_S=5.
GRIPPER_SPEED_MM_S=5.
MAX_DELTA_DEG=180.
LIMIT_TOLERANCE_DEG=.5
JOINT_TOLERANCE_DEG=1.
GRIPPER_TOLERANCE_MM=.3
# 夹爪回位：0 counts、1.0 N·m 压到闭合止点；set_zero 保持 0x00，不重设零点。
GRIPPER_HOME_EFFORT_RAW=1000
GRIPPER_HOME_SECONDS=.6
GRIPPER_EFFORT_RAW=500
FINAL_HOLD_SECONDS=2.
MOTION_CTRL_1_ID=0x150
MOTION_CTRL_2_ID=0x151
ENABLE_CAN_ID=0x471
ENABLE_PAYLOAD=bytes((7,2,0,0,0,0,0,0))
ARM_ESTOP=0x01
MOTOR_ENABLED=0x40
LISTEN_SECONDS=.8
RETRY_PAUSE_SECONDS=.1
ENABLE_ATTEMPTS=2


def read_state(bus,seconds=LISTEN_SECONDS):
    """Listen once and report ctrl mode, arm status and motor enable bits."""
    state={'ctrl':None,'arm_status':None,'err':None,'motors':{},'foreign':False}
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        frame=bus.recv(timeout=min(.02,max(0.,end-time.monotonic())))
        if frame is None:continue
        can_id,data=frame.arbitration_id,frame.data
        if 0x150<=can_id<=0x17F or can_id in (0x470,0x471):
            state['foreign']=True
        if can_id==ARM_STATUS_CAN_ID and len(data)>=8:
            state.update(ctrl=data[0],arm_status=data[1],
                         err=int.from_bytes(data[6:8],'big'))
        motor=decode(can_id,data)
        if motor:state['motors'][motor.joint]=motor.status_code
    return state


def _send(bus,can_id,payload):
    bus.send(can.Message(arbitration_id=can_id,data=payload,is_extended_id=False),timeout=.05)


def _enabled(state):
    return bool(state['motors']) and all(
        code==MOTOR_ENABLED for code in state['motors'].values())


def _state_problem(state):
    if state['ctrl'] is None:return '未读到机械臂状态帧'
    if state['foreign']:return '检测到其他指令源'
    if state['arm_status']!=0 or state['err']:
        return f'机械臂状态异常：status={state["arm_status"]} err={state["err"]:#06x}'
    if not _enabled(state):return '电机未使能'
    if state['ctrl']!=1:return f'不在 CAN 控制模式：ctrl={state["ctrl"]}'
    return None


def require_ready(port,listen_seconds=LISTEN_SECONDS):
    """推理结束后的只读检查：状态不对就提示改用 --after-estop。"""
    bus=can.Bus(interface='socketcan',channel=port,receive_own_messages=False)
    try:
        state=read_state(bus,listen_seconds)
    finally:
        bus.shutdown()
    problem=_state_problem(state)
    if problem:
        raise Refused(f'{problem}；急停或失能后请用 --after-estop')


def recover_arm(port,listen_seconds=LISTEN_SECONDS):
    """急停/失能/待机后的恢复；严格按先使能、再选模式的官方顺序。"""
    bus=can.Bus(interface='socketcan',channel=port,receive_own_messages=False)
    steps=[]
    try:
        state=read_state(bus,listen_seconds)
        if state['foreign']:
            raise Refused('检测到其他指令源，拒绝自动恢复')
        if state['ctrl'] is None or not state['motors']:
            raise Refused('反馈不完整，无法判断状态')
        if state['arm_status']==ARM_ESTOP:
            _send(bus,MOTION_CTRL_1_ID,encode_motion_ctrl_1(EMERGENCY_STOP_RECOVER))
            steps.append('0x150 恢复急停')
            state=read_state(bus,listen_seconds)
        if state['arm_status']!=0 or state['err']:
            raise Refused(f'机械臂状态异常：status={state["arm_status"]} err={state["err"]:#06x}')
        for attempt in range(1,ENABLE_ATTEMPTS+1):
            if _enabled(state):break
            _send(bus,ENABLE_CAN_ID,ENABLE_PAYLOAD)
            steps.append(f'0x471 使能（第 {attempt} 次）')
            time.sleep(RETRY_PAUSE_SECONDS)
            state=read_state(bus,listen_seconds)
        if not _enabled(state):
            detail='、'.join(f'joint{j}={code:#04x}' for j,code in sorted(state['motors'].items()))
            raise Refused(f'使能未确认：{detail}')
        if state['ctrl']!=1:
            _send(bus,MOTION_CTRL_2_ID,Session.MOTION_CTRL_2_PAYLOAD)
            steps.append('0x151 选择 CAN 控制模式（高跟随）')
            time.sleep(RETRY_PAUSE_SECONDS)
            state=read_state(bus,listen_seconds)
        if state['ctrl']!=1:
            raise Refused(f'CAN 控制模式未确认：ctrl={state["ctrl"]}')
        return steps
    finally:
        bus.shutdown()


class ReturnSession(Session):
    limit_tolerance_deg=LIMIT_TOLERANCE_DEG
    def __init__(self,port,directory,goal,gripper_goal,peak_speed_deg_s=PEAK_SPEED_DEG_S,
                 gripper_speed_m_s=GRIPPER_SPEED_MM_S/1000):
        super().__init__(port,directory)
        self.goal=goal
        self.initial=None
        self.gripper=None
        self.gripper_seen=0
        self.arm_index=0 if port=='can_left' else 1
        self.gripper_goal_opening_m=gripper_command_counts(gripper_goal,self.arm_index)*1e-6
        self.gripper_command_opening_m=None
        self.gripper_command_seen=None
        self.gripper_home_feedback_m=None
        self.peak_speed_deg_s=peak_speed_deg_s
        self.gripper_speed_m_s=gripper_speed_m_s
        self.max_target_step_deg=max(.1,.05*peak_speed_deg_s)
        self.max_tracking_error_deg=max(3.,.5*peak_speed_deg_s)
    def process(self,frame):
        super().process(frame)
        value=decode_gripper(frame.arbitration_id,frame.data)
        if value is not None:
            self.gripper=value
            self.gripper_seen=time.monotonic()-max(0.0,time.time()-frame.timestamp)
    def check(self):
        super().check()
        if self.gripper is None or time.monotonic()-self.gripper_seen>.08:
            raise Refused('夹爪反馈过期或缺失')
        if self.initial:
            for j,v in self.angles.items():
                low=min(self.initial[j],self.goal[j])-1.2
                high=max(self.initial[j],self.goal[j])+1.2
                if not low<=v<=high:raise Refused(f'joint{j} 偏离回位路径')
                if self.last_target and abs(v-self.last_target[j])>self.max_tracking_error_deg:
                    raise Refused(f'joint{j} 跟踪误差超过 {self.max_tracking_error_deg:.1f}°')
    def home_gripper(self):
        """压到闭合止点并读回；只发位置与力矩，不设置零点。"""
        end=time.monotonic()+GRIPPER_HOME_SECONDS
        payload=(0).to_bytes(4,'big',signed=True)
        payload+=GRIPPER_HOME_EFFORT_RAW.to_bytes(2,'big')+bytes((1,0))
        while time.monotonic()<end:
            self.send(0x159,payload)
            self.drain(.02)
        self.check()
        self.gripper_home_feedback_m=self.gripper
    def target(self,angles):
        clamped=dict(angles)
        for j,v in angles.items():
            low=self.limits[j]['min_angle_deg'];high=self.limits[j]['max_angle_deg']
            fixed=max(low,min(v,high))
            if fixed!=v:
                if abs(fixed-v)>self.limit_tolerance_deg:
                    raise Refused(f'joint{j} 目标超出读回限位 {abs(fixed-v):.3f}°')
                clamped[j]=fixed
        if self.last_target and max(abs(clamped[j]-self.last_target[j]) for j in clamped)>self.max_target_step_deg:
            raise Refused(f'指令增量超过 {self.max_target_step_deg:.2f}°')
        super().target(clamped)
        now=time.monotonic()
        if self.gripper_command_opening_m is None:
            self.gripper_command_opening_m=max(0.,min(.1,self.gripper))
            self.gripper_command_seen=now
        dt=min(.04,max(.001,now-self.gripper_command_seen))
        limit=self.gripper_speed_m_s*dt
        step=max(-limit,min(limit,self.gripper_goal_opening_m-self.gripper_command_opening_m))
        self.gripper_command_opening_m+=step
        self.gripper_command_seen=now
        counts=int(round(self.gripper_command_opening_m*1e6))
        self.send(0x159,counts.to_bytes(4,'big',signed=True)
                  +GRIPPER_EFFORT_RAW.to_bytes(2,'big')+bytes((1,0)))
    def settle(self,goal,attempts=3,gain=.8,tolerance=.15):
        """到位后按实测偏差累加命令量，消除高跟随的恒定静差。"""
        corrections=[]
        for attempt in range(1,attempts+1):
            error={j:goal[j]-self.angles[j] for j in goal}
            largest=max(abs(value) for value in error.values())
            if largest<=tolerance:break
            base=dict(self.last_target or goal)
            corrected={}
            for j in goal:
                low=self.limits[j]['min_angle_deg'];high=self.limits[j]['max_angle_deg']
                corrected[j]=max(low,min(high,base[j]+gain*error[j]))
            previous=self.duration
            self.duration=max(.4,1.875*largest/self.peak_speed_deg_s)
            self.ramp(base,corrected,f'静差修正 {attempt}')
            self.duration=previous
            self.hold(corrected,.8,f'静差修正保持 {attempt}')
            corrections.append({'attempt':attempt,'max_error_before_deg':round(largest,3),
                                'commanded_deg':corrected,
                                'error_before_deg':{j:round(v,3) for j,v in error.items()}})
        return corrections


def return_side(side,mode,stamp,*,root=ROOT,session_factory=None,recover=None,ready=None):
    """回位一侧：预检 → 使能 → 夹爪闭合 → 插值回位 → 验收。"""
    session_factory=session_factory or ReturnSession
    recover=recover or recover_arm
    ready=ready or require_ready
    port='can_'+side
    config=json.loads((root/'config/pi05_real_initial_pose_17999.json').read_text())
    goal=dict(enumerate(config[side]['joints_deg'],1))
    directory=root/'.offline/real17999'/f'return_{mode}_{stamp}_{side}'
    directory.mkdir(parents=True,exist_ok=True)
    result={'side':side,'mode':mode,'goal_deg':goal,
            'peak_speed_deg_s':PEAK_SPEED_DEG_S,'gripper_speed_mm_s':GRIPPER_SPEED_MM_S,
            'passed':False}
    lease=CanWriterLease(port);session=None
    try:
        if mode=='estop':
            result['recovery_steps']=recover(port)
        else:
            ready(port)
        lease.acquire()
        session=session_factory(port,directory,goal,config[side]['gripper_raw_m'])
        started=time.monotonic()
        session.drain(1.5);session.check()
        if any(session.counts[c]<20 for c in CORE_FEEDBACK_CAN_IDS):
            raise Refused('核心反馈缺失')
        for j in goal:
            session.send(0x472,encode_limit_query(j));session.drain(.05)
        if len(session.limits)!=6:raise Refused('限位读回不完整')
        session.motion_ctrl_2_payload=Session.MOTION_CTRL_2_PAYLOAD
        if session.gripper is None or not -.005<=session.gripper<=.105:
            raise Refused('夹爪反馈超出可核验数值范围')
        session.initial=dict(session.angles)
        delta=max(abs(session.initial[j]-goal[j]) for j in goal)
        if delta>MAX_DELTA_DEG:
            raise Refused(f'位移 {delta:.3f}° 超过 {MAX_DELTA_DEG}°')
        duration=max(3.,1.875*delta/PEAK_SPEED_DEG_S,
                     abs(session.gripper-session.gripper_goal_opening_m)*1000/GRIPPER_SPEED_MM_S)
        session.duration=duration
        result.update(initial_deg=session.initial,duration_s=round(duration,3),
                      joint_control_mode='high-follow',
                      motion_ctrl_2_payload=session.motion_ctrl_2_payload.hex(),
                      initial_gripper_mm=round(session.gripper*1000,3),
                      gripper_goal_mm=round(session.gripper_goal_opening_m*1000,3))
        print(json.dumps({'阶段':'回位预检','side':side,'位移_deg':round(delta,3),
                          '预计_s':round(duration,1),'模式':'high-follow'},ensure_ascii=False),flush=True)
        # 先单独选模式并留出生效时间：模式切换与第一组目标同时到达时，
        # 臂会退回待机（13:25:05 两臂均如此）。
        session.send(MOTION_CTRL_2_ID,session.motion_ctrl_2_payload)
        session.drain(.3)
        session.check()
        session.home_gripper()
        result['gripper_home_mm']=round(session.gripper_home_feedback_m*1000,3)
        session.hold(session.initial,.6,'原位接管')
        session.ramp(session.initial,goal,'回位')
        session.hold(goal,FINAL_HOLD_SECONDS,'保持')
        corrections=session.settle(goal)
        if corrections:
            result['settle_iterations']=corrections
            print(json.dumps({'阶段':'静差修正','side':side,'轮数':len(corrections),
                              '修正前最大误差_deg':corrections[0]['max_error_before_deg']},
                             ensure_ascii=False),flush=True)
        session.check()
        errors={j:session.angles[j]-goal[j] for j in goal}
        joint_max=max(abs(value) for value in errors.values())
        gripper_error_mm=abs(session.gripper-session.gripper_goal_opening_m)*1000
        joint_passed=joint_max<=JOINT_TOLERANCE_DEG
        gripper_passed=gripper_error_mm<=GRIPPER_TOLERANCE_MM
        result.update(final_deg=dict(session.angles),joint_error_deg=errors,
                      joint_max_error_deg=round(joint_max,3),joint_passed=joint_passed,
                      final_gripper_mm=round(session.gripper*1000,3),
                      gripper_error_mm=round(gripper_error_mm,3),
                      gripper_passed=gripper_passed,passed=joint_passed,
                      duration_actual_s=round(time.monotonic()-started,3))
        if not gripper_passed:
            result['warning']=(f'夹爪偏差 {gripper_error_mm:.3f} mm 超过 {GRIPPER_TOLERANCE_MM} mm；'
                               f'回位结果不受影响')
        result['结论']=('回位通过' if joint_passed else
                       f'回位未通过：关节最大误差 {joint_max:.3f}° 超过 {JOINT_TOLERANCE_DEG}°')
        if not gripper_passed:
            result['结论']+=f'；夹爪警告 {gripper_error_mm:.3f} mm'
    except (Exception,KeyboardInterrupt) as exc:
        result.update(passed=False,结论='回位中止',error=f'{type(exc).__name__}: {exc}')
    finally:
        if session:
            result.update(last_actual_deg=dict(session.angles),
                          last_target_deg=session.last_target,
                          tx_count=dict(session.tx_count))
            try:session.bus.shutdown()
            finally:session.log.close()
        lease.release()
        (directory/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
        print(json.dumps({'side':side,**{k:result[k] for k in
                          ('passed','结论','joint_max_error_deg','gripper_error_mm') if k in result}},
                         ensure_ascii=False),flush=True)
    return result


def run(mode,sides,stamp=None,*,root=ROOT,session_factory=None,recover=None,ready=None):
    stamp=stamp or datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S')
    results={}
    for side in sides:
        results[side]=return_side(side,mode,stamp,root=root,session_factory=session_factory,
                                  recover=recover,ready=ready)
    return results


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    group=parser.add_mutually_exclusive_group()
    group.add_argument('--after-inference',action='store_true',
                       help='模型推理结束后回位：只回位，状态不对时提示改用 --after-estop')
    group.add_argument('--after-estop',action='store_true',
                       help='急停后回位：先恢复急停/失能/待机，再回位')
    parser.add_argument('--side',choices=('both','left','right'),default='both')
    args=parser.parse_args()
    mode='estop' if args.after_estop else 'inference'
    sides=('left','right') if args.side=='both' else (args.side,)
    results=run(mode,sides)
    passed=all(results[side].get('passed') for side in sides)
    print(json.dumps({'mode':mode,'passed':passed,
                      '结果':{side:{k:results[side].get(k) for k in
                              ('passed','结论','joint_max_error_deg','gripper_error_mm','error')
                              if k in results[side]} for side in sides}},
                     ensure_ascii=False,indent=2),flush=True)
    return 0 if passed else 1


if __name__=='__main__':raise SystemExit(main())
