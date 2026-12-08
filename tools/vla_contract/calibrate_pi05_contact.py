#!/usr/bin/env python3
"""固定物体接触标定与有限行程松开准备：默认只打印计划，--send 才发送夹爪指令。"""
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

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'src/piper'))
from piper_can_session import GripperSession, Refused, recorder_idle
from piper.piper_can_writer import CanWriterLease
from pi05_gripper_contact import make_profile, derive_side
from pi05_chunk_guard import RAW_CLOSED


def payload(position_mm, effort_nm):
    if not math.isfinite(position_mm) or not 0 <= position_mm <= 100:
        raise ValueError('接触标定开口必须在0～100 mm')
    if not math.isfinite(effort_nm) or not 0 < effort_nm <= 1:
        raise ValueError('接触标定驱动参数必须大于0且不超过1 N·m')
    return round(position_mm*1000).to_bytes(4, 'big', signed=True)+round(effort_nm*1000).to_bytes(2, 'big')+bytes((1, 0))


class ContactSession(GripperSession):
    def __init__(self, port, directory):
        super().__init__(port, directory)
        self.port = port
        self.joint_base = None; self.samples = []; self.stage = None
        self.allowed = None; self.maximum_effort = None
        self.open_only = False; self.last_opening_counts = None

    def send(self, can_id, data):
        if can_id != 0x159 or len(data) != 8 or data[6:] != bytes((1, 0)) or self.allowed is None:
            raise Refused('接触标定仅允许已限定范围的0x159，不允许六关节、模式或零点指令')
        position = int.from_bytes(data[:4], 'big', signed=True)/1000
        effort = int.from_bytes(data[4:6], 'big')/1000
        payload(position, effort)
        if not self.allowed[0] - .001 <= position <= self.allowed[1] + .001 or effort != self.allowed[2]:
            raise Refused('接触标定最终字节超出本次行程或驱动参数')
        counts=int.from_bytes(data[:4],'big',signed=True)
        if getattr(self,'open_only',False) and self.last_opening_counts is not None and counts<self.last_opening_counts:
            raise Refused('松开准备只允许开口增大或保持，拒绝反向夹紧指令')
        super().send(can_id, data)
        if getattr(self,'open_only',False):self.last_opening_counts=counts

    def process(self, frame):
        super().process(frame)
        if frame.arbitration_id == 0x2A8 and self.stage is not None:
            self.samples.append({'stage': self.stage, 't': time.monotonic(),
                'position_mm': self.gripper*1000, 'effort_nm': self.gripper_effort_nm})

    def check(self):
        super().check()
        if self.gripper_status is None or self.gripper_status & 0x3f or not self.gripper_status & 0x40:
            raise Refused('夹爪未使能或存在故障')
        if not math.isfinite(self.gripper) or not math.isfinite(self.gripper_effort_nm):
            raise Refused(f'{getattr(self,"port","夹爪")} 原始开口或力矩反馈不是有限数值')
        # 非采样侧只监听，不把有符号编码器零点附近负值当作负开口指令。
        # 采样侧仍须在run_scan里通过0～100 mm起点检查，最终发送范围始终不变。
        if self.allowed is not None and not -.001 <= self.gripper <= .101:
            raise Refused(f'{getattr(self,"port","夹爪")} 采样侧原始开口反馈 '
                          f'{self.gripper*1000:.3f} mm 超出监测范围 -1～101 mm')
        if self.joint_base is not None and max(abs(self.angles[j]-self.joint_base[j]) for j in range(1, 7)) > .5:
            raise Refused('接触标定期间六关节漂移超过0.5°')
        if self.maximum_effort is not None and abs(self.gripper_effort_nm) > self.maximum_effort:
            raise Refused(f'{getattr(self,"port","夹爪")} 接触标定实测力矩 '
                          f'{self.gripper_effort_nm:.3f} N·m 超过本次上限 '
                          f'{self.maximum_effort:.3f} N·m，停止继续闭合')


def summarize(samples, begin, command_mm):
    selected = [r for r in samples if r['t'] >= begin + .3]
    if len(selected) < 40: raise Refused('接触保持点稳态反馈少于40帧')
    p = np.array([r['position_mm'] for r in selected]); e = np.array([r['effort_nm'] for r in selected])
    if not np.isfinite(p).all() or not np.isfinite(e).all(): raise Refused('接触反馈含非有限值')
    return {'command_mm': command_mm, 'samples': len(selected),
            'position_median_mm': float(np.median(p)), 'position_span_mm': float(np.ptp(p)),
            'effort_median_nm': float(np.median(e)), 'effort_span_nm': float(np.ptp(e))}


def run_scan(arm, arms, cfg, pump, on_stage, clock=time):
    """仅闭合指定夹爪；先在空隙保持，再逐点获取至少三个接触响应。"""
    start = arm.gripper * 1000
    if not math.isfinite(start) or not 0 < start <= 100:
        raise Refused(f'{cfg["side"]} 起始原始开口 {start:.3f} mm 不在允许发送的0～100 mm范围内；'
                      '须先由操作员调整到非零、尚未触物的开口')
    if (not math.isfinite(arm.gripper_effort_nm)
            or abs(arm.gripper_effort_nm) > cfg['max_measured_effort_nm']):
        raise Refused(f'{cfg["side"]} 起始实测力矩 {arm.gripper_effort_nm:.3f} N·m '
                      f'超过本次标定上限 {cfg["max_measured_effort_nm"]:.3f} N·m；'
                      '未发送指令，请先解除当前夹持或预紧，重新准备尚未触物的起点')
    minimum = max(0., start-cfg['max_close_mm'])
    arm.allowed = (minimum, start, cfg['command_effort_nm'])
    arm.maximum_effort = cfg['max_measured_effort_nm']
    current = start; stages = []; consecutive = 0
    for index in range(math.ceil((start-minimum)/.2)+1):
        goal = max(minimum, start-index*.2)
        arm.stage = index; arm.samples = []
        previous = clock.monotonic()
        while abs(current-goal) > 1e-9:
            pump(.02); now = clock.monotonic(); dt = now-previous; previous = now
            if not 0 < dt <= .1: raise Refused('接触标定调度中断超过100 ms')
            for session in arms.values(): session.check()
            current += max(-cfg['speed_mm_s']*dt, min(cfg['speed_mm_s']*dt, goal-current))
            arm.send(0x159, payload(current, cfg['command_effort_nm']))
        begin = clock.monotonic()
        while clock.monotonic()-begin < .8:
            for session in arms.values(): session.check()
            arm.send(0x159, payload(goal, cfg['command_effort_nm'])); pump(.02)
        row = summarize(arm.samples, begin, goal); stages.append(row); on_stage(row, list(arm.samples))
        if index:
            increase = cfg['closing_sign']*(row['effort_median_nm']-stages[0]['effort_median_nm'])
            consecutive = consecutive+1 if increase >= cfg['contact_delta_nm'] else 0
            requested=cfg.get('target_measured_effort_nm')
            target_covered=(requested is None or cfg['closing_sign']*row['effort_median_nm']>=cfg['closing_sign']*requested)
            if consecutive >= 3 and target_covered:
                record = {'schema_version': 'piper_contact_calibration/1', 'status': 'contact_sampling_completed',
                          'start_clear_confirmed': True, 'fixed_object_confirmed': True, 'parameters': cfg, 'stages': stages}
                derive_side(record)
                return stages
        if goal == minimum: break
    if cfg.get('target_measured_effort_nm') is not None and consecutive>=3:
        raise Refused('已建立接触，但在指定行程内未覆盖要求的实测负载目标；保留记录，不生成补偿配置')
    raise Refused('在指定闭合行程内未获得三个合格接触点；保留记录，不生成补偿配置')


def run_release(arm, arms, cfg, pump, on_stage, clock=time):
    """从实际开口单向缓慢张开，允许卸除已有预紧；不生成接触标定。"""
    for key,ceiling in [('release_mm',5.),('speed_mm_s',2.),('command_effort_nm',1.)]:
        value=cfg[key]
        if not math.isfinite(value) or not 0<value<=ceiling:raise Refused('松开准备参数超出范围：'+key)
    start=arm.gripper*1000
    if not math.isfinite(start) or not 0<=start<=100:
        raise Refused(f'{cfg["side"]} 松开起点 {start:.3f} mm 不在0～100 mm指令范围，未发送指令')
    goal=min(100.,start+cfg['release_mm'])
    arm.allowed=(start,goal,cfg['command_effort_nm'])
    arm.maximum_effort=None  # 卸载操作不使用“起始已受力则拒绝”的闭合标定条件。
    arm.open_only=True;arm.last_opening_counts=round(start*1000)
    arm.stage='release_preparation';arm.samples=[]
    current=start;previous=clock.monotonic()
    for session in arms.values():session.check()
    arm.send(0x159,payload(current,cfg['command_effort_nm']))
    while current<goal-1e-9:
        pump(.02);now=clock.monotonic();dt=now-previous;previous=now
        if not 0<dt<=.1:raise Refused('松开准备调度中断超过100 ms')
        for session in arms.values():session.check()
        current=min(goal,current+cfg['speed_mm_s']*dt)
        arm.send(0x159,payload(current,cfg['command_effort_nm']))
    begin=clock.monotonic()
    while clock.monotonic()-begin<.8:
        for session in arms.values():session.check()
        arm.send(0x159,payload(goal,cfg['command_effort_nm']));pump(.02)
    row=summarize(arm.samples,begin,goal);on_stage(row,list(arm.samples))
    return {'initial_command_mm':start,'final_command_mm':goal,
            'requested_opening_delta_mm':cfg['release_mm'],'commanded_opening_delta_mm':goal-start,
            'steady_feedback':row,'physical_clearance_verified':False,
            '说明':'仅完成指定开口增量，不自动确认已与香蕉分离；确认间隙后另行开始接触标定。'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--inspect', action='store_true', help='只读检查双臂状态')
    mode.add_argument('--send', action='store_true', help='执行接触标定或--release-mm指定的有限松开准备')
    mode.add_argument('--build-profile', type=Path, nargs='+', help='只读复核已有接触结果并生成单侧或双侧配置')
    parser.add_argument('--profile-output', type=Path)
    parser.add_argument('--side', choices=('left', 'right'), default='left')
    parser.add_argument('--closing-sign', type=int, choices=(-1, 1), default=-1)
    parser.add_argument('--fixed-object', action='store_true', help='标定时物体固定，松开时物体有支撑；手已离开夹爪工作区')
    parser.add_argument('--start-clear', action='store_true', help='确认起始开口尚未接触物体')
    parser.add_argument('--max-close-mm', type=float, help='从当前实际开口最多闭合多少mm，须显式提供')
    parser.add_argument('--release-mm', type=float, help='松开准备：从当前开口单向增大指定mm，最多5；配合--send才运动')
    parser.add_argument('--speed-mm-s', type=float, default=.5)
    parser.add_argument('--command-effort-nm', type=float, default=1.)
    parser.add_argument('--contact-delta-nm', type=float, default=.15)
    parser.add_argument('--max-measured-effort-nm', type=float, default=.8)
    parser.add_argument('--target-measured-effort-nm', type=float, help='持续采样至覆盖指定有符号实测负载目标；不能只取得三个低负载接触点')
    parser.add_argument('--max-position-correction-mm',type=float,default=3.,help='允许由实测证据生成的位置修正上限；默认3mm，硬质参考物目标覆盖模式最多5mm')
    parser.add_argument('--hard-reference-object',action='store_true',help='确认使用硬质假香蕉等固定硬质参考物，非真实软香蕉')
    parser.add_argument('--site-id',help='本次实际抓取部位的记录标识，不改变硬件零点或关节位置')
    parser.add_argument('--output-dir', type=Path)
    args = parser.parse_args()
    release_mode=args.release_mm is not None
    coverage=args.target_measured_effort_nm is not None
    if coverage and (release_mode or args.inspect or args.build_profile):
        parser.error('目标负载覆盖仅用于闭合采样或计划，不能与松开、只读检查或已有记录生成混用')
    extended=coverage and args.hard_reference_object
    if args.site_id is not None and (not args.site_id.strip() or len(args.site_id)>120):parser.error('site-id须为1～120个字符')
    if release_mode and (args.hard_reference_object or args.max_position_correction_mm!=3.):parser.error('松开准备不接受硬质参考物闭合扩展参数')
    if release_mode and (args.inspect or args.build_profile or args.start_clear or args.max_close_mm is not None):
        parser.error('--release-mm 不能与只读检查、配置生成或闭合标定参数混用')
    if release_mode and args.profile_output is not None:parser.error('松开准备不生成接触配置，不接受 --profile-output')
    if args.build_profile:
        if args.profile_output is None: parser.error('--build-profile 需要 --profile-output')
        profile = None
        for path in args.build_profile:
            candidate = make_profile(path)
            if profile is None: profile = candidate
            else:
                if set(profile['sides']) & set(candidate['sides']): parser.error('同一侧不能重复提供标定来源')
                profile['sides'].update(candidate['sides']); profile['evidence'].update(candidate['evidence'])
        with args.profile_output.open('x') as stream: stream.write(json.dumps(profile, ensure_ascii=False, indent=2)+'\n')
        print(str(args.profile_output)); return 0
    if args.profile_output is not None:
        if not args.send:parser.error('--profile-output 仅与 --send 或 --build-profile 一起使用')
        if args.profile_output.exists():parser.error('接触配置输出已存在，拒绝覆盖')
        if not args.profile_output.parent.is_dir():parser.error('接触配置输出的父目录不存在')
    if math.isfinite(args.command_effort_nm):
        args.command_effort_nm=round(args.command_effort_nm*1000)/1000
    numeric = {'speed_mm_s': (args.speed_mm_s, 0, 2), 'command_effort_nm': (args.command_effort_nm, 0, 1),
               'contact_delta_nm': (args.contact_delta_nm, .02, .5),
               'max_measured_effort_nm': (args.max_measured_effort_nm, 0, 1.1 if extended else 1.),
               'max_position_correction_mm':(args.max_position_correction_mm,0,5. if extended else 3.)}
    if args.max_close_mm is not None: numeric['max_close_mm'] = (args.max_close_mm, 0, 20)
    if release_mode:numeric['release_mm']=(args.release_mm,0,5)
    for key, (value, lower, upper) in numeric.items():
        if not math.isfinite(value) or not lower < value <= upper: parser.error(f'{key} 必须大于{lower}且不超过{upper}')
    if coverage and (not math.isfinite(args.target_measured_effort_nm)
                     or args.closing_sign*args.target_measured_effort_nm<=0
                     or abs(args.target_measured_effort_nm)>args.max_measured_effort_nm):
        parser.error('目标实测力矩须有限、与闭合符号一致，且不超过本次明确的实测停止上限')
    if args.send and release_mode and not args.fixed_object:
        parser.error('松开准备需要 --fixed-object，确认香蕉已有支撑或固定，手已离开夹爪')
    if args.send and not release_mode and (not args.start_clear or not args.fixed_object or args.max_close_mm is None):
        parser.error('--send 需要 --fixed-object、--start-clear 和显式 --max-close-mm')
    if args.contact_delta_nm >= args.max_measured_effort_nm: parser.error('接触增量须小于实测力矩上限')
    cfg = {key: getattr(args, key) for key in ('side', 'closing_sign', 'max_close_mm', 'speed_mm_s',
            'command_effort_nm', 'contact_delta_nm', 'max_measured_effort_nm')}
    if coverage:
        cfg.update(target_measured_effort_nm=args.target_measured_effort_nm,
                   hard_reference_object=args.hard_reference_object,
                   max_position_correction_mm=args.max_position_correction_mm)
    elif args.max_position_correction_mm != 3.:
        cfg['max_position_correction_mm']=args.max_position_correction_mm
    if args.site_id is not None:cfg['site_id']=args.site_id.strip()
    if release_mode:
        cfg={key:getattr(args,key) for key in ('side','release_mm','speed_mm_s','command_effort_nm')}
        cfg['operation']='release_preparation'
    if not args.send and not args.inspect:
        print(json.dumps({'下发指令': False, '计划': cfg,
            '说明': ('松开准备只从当前开口缓慢张开，不生成标定配置；先支撑或固定香蕉，手离开夹爪。'
                    if release_mode else '先把固定物体置于夹爪内并留小间隙；程序只从当前开口缓慢闭合，不移动机械臂，不设零点。')}, ensure_ascii=False, indent=2)); return 0
    stamp = datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S')
    out = (args.output_dir or ROOT/'.offline'/f'gripper_contact_{stamp}').resolve()
    if not out.is_relative_to(ROOT): parser.error('标定输出须位于本项目内')
    out.mkdir(parents=True, exist_ok=False)
    result = {'schema_version': 'piper_gripper_release_preparation/1' if release_mode else 'piper_contact_calibration/1', 'status': 'preparing', 'parameters': cfg,
              'start_clear_confirmed': args.start_clear, 'fixed_object_confirmed': args.fixed_object,
              'stages': [], 'robot_commands': 0}
    arms = {}; leases = []; lock = None; registered = False
    active = ROOT/'.offline/real17999/active_run.json'

    def save():
        temp = out/'result.tmp.json'; temp.write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n'); temp.replace(out/'result.json')

    def feedback_snapshot():
        values={}
        for side,arm in arms.items():
            position=None if arm.gripper is None else arm.gripper*1000
            effort=arm.gripper_effort_nm
            values[side]={'role':('release_preparation' if release_mode else 'sampling') if args.send and side==args.side else 'monitor_only',
                'raw_position_mm':position,'effort_nm':effort,'gripper_status':arm.gripper_status,
                'within_command_opening_range':position is not None and 0<=position<=100,
                'within_calibration_effort_limit':effort is not None and abs(effort)<=args.max_measured_effort_nm,
                'joints_deg':dict(arm.angles)}
        return values

    def pump(seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            received = False
            for arm in arms.values():
                for _ in range(64):
                    frame = arm.bus.recv(0)
                    if frame is None: break
                    received = True; arm.process(frame)
            if not received: time.sleep(min(.0005, max(0., end-time.monotonic())))

    def interrupted(_sig, _frame): raise KeyboardInterrupt('接触标定已取消')

    try:
        if args.send:
            lock = (ROOT/'.offline/real17999/inference.lock').open('a'); fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            recorder_idle()
            for side in ('left', 'right'):
                lease = CanWriterLease('can_'+side); lease.acquire(); leases.append(lease)
            active.write_text(json.dumps({'kind': 'gripper_contact_calibration', 'controller_pid': os.getpid(), 'output': str(out)})+'\n')
            registered = True
            signal.signal(signal.SIGINT, interrupted); signal.signal(signal.SIGTERM, interrupted)
        for side in ('left', 'right'):
            directory = out/side; directory.mkdir(); arms[side] = ContactSession('can_'+side, directory)
        pump(.8)
        result['preflight_feedback']=feedback_snapshot()
        selected=result['preflight_feedback'][args.side]
        result['selected_start_checks']={
            'positive_commandable_opening':selected['raw_position_mm'] is not None and 0<selected['raw_position_mm']<=100,
            'within_calibration_effort_limit':selected['within_calibration_effort_limit'],
            'calibration_effort_limit_applies':not release_mode,
            'physical_clearance_verified':False,
            '说明':'这里只核对数值起点；真实物体间隙仍由操作员确认。'}
        save()
        for arm in arms.values(): arm.check(); arm.joint_base = dict(arm.angles)
        result['initial'] = {side: {'position_mm': a.gripper*1000,
                                  'model_raw_position_mm':(a.gripper+RAW_CLOSED[('left','right').index(side)])*1000,
                                  'effort_nm': a.gripper_effort_nm,
                                  'joints_deg': a.joint_base} for side, a in arms.items()}
        save()
        if args.send:
            def on_stage(row, samples):
                result['stages'].append(row)
                (out/f'stage_{len(result["stages"])-1:03d}.json').write_text(json.dumps(samples, ensure_ascii=False)+'\n')
                save(); print(json.dumps(row, ensure_ascii=False), flush=True)
            if release_mode:
                result['release']=run_release(arms[args.side],arms,cfg,pump,on_stage)
                result['status']='release_preparation_completed'
            else:
                run_scan(arms[args.side], arms, cfg, pump, on_stage)
                result['status'] = 'contact_sampling_completed'
        else: result['status'] = 'read_only_ready'
    except (Exception, KeyboardInterrupt) as exc:
        result.update(status='stopped', error=f'{type(exc).__name__}: {exc}')
    finally:
        result['last_feedback']=feedback_snapshot()
        result['robot_commands'] = sum(sum(a.tx_count.values()) for a in arms.values())
        result['tx_count'] = {side: dict(a.tx_count) for side, a in arms.items()}
        result['说明'] = '结束或停止后不再发新目标；固件可能保持最后目标。未设置零点，未发送六关节或模式指令。'
        for arm in arms.values(): arm.bus.shutdown(); arm.log.close()
        for lease in leases: lease.release()
        if registered and active.exists():
            if json.loads(active.read_text()).get('controller_pid') == os.getpid(): active.unlink()
        if lock is not None: lock.close()
        save()
    if result['status'] == 'contact_sampling_completed':
        profile = make_profile(out/'result.json')
        profile_path=args.profile_output or out/'contact_profile.json'
        with profile_path.open('x') as stream:stream.write(json.dumps(profile, ensure_ascii=False, indent=2)+'\n')
        print(json.dumps({'contact_profile':str(profile_path.resolve())},ensure_ascii=False),flush=True)
    print(json.dumps({'result': str(out/'result.json'), **result}, ensure_ascii=False), flush=True)
    return 0 if result['status'] in ('read_only_ready', 'contact_sampling_completed','release_preparation_completed') else 1


if __name__ == '__main__': raise SystemExit(main())
