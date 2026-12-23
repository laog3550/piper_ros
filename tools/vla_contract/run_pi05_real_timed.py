#!/usr/bin/env python3
"""新 9999 的真机推理：异步生成动作块，持续刷新观测，运动时长可配置。"""
import argparse
from datetime import datetime
import fcntl,hashlib,io,json,math,os,shutil
from pathlib import Path
import shlex,signal,subprocess,threading,time,sys,secrets
from zoneinfo import ZoneInfo
import numpy as np
from load_checkpoint17999_policy import load_policy, runtime_control_spec, reset_policy_rng
from capture_pi05_live import PROMPT,DEFAULT_CAMERA_PROFILE,local_profile
from pi05_async_inference import AsyncChunkPipeline,PendingChunk,wait_for_acceptance,fresh_for_handoff
from pi05_chunk_guard import JOINTS,LOWER,UPPER,validate,ActionValidationError
from pi05_gripper_control import add_gripper_arguments,gripper_control_from_args
from pi05_grasp_flow import add_grasp_flow_arguments,grasp_flow_from_args
from pi05_recorder_gate import require_recorder_idle
from pi05_gpu_readiness import inspect_gpu
from pi05_camera_startup import (prepare_camera_startup,remember_camera_profile,
    camera_failure_reason,finalize_camera_startup)
from run_pi05_real_once import write
from pi05_timed_guard import DEFAULT,load_guard,persist,publish_request_if_fresh,project

ROOT=Path(__file__).resolve().parents[2]

def load_observation(path,expected_sha256):
    """摘要校验和解包复用同一份字节，避免三路 RGB 观测重复读盘。"""
    content=Path(path).read_bytes()
    if hashlib.sha256(content).hexdigest()!=expected_sha256:
        raise ValueError('真机观测文件摘要不匹配')
    with np.load(io.BytesIO(content),allow_pickle=False) as data:
        return {'state':data['state'],'images':{r:data[r] for r in ('top_rgb','left_wrist_rgb','right_wrist_rgb')},
                'prompt':str(data['prompt'].item())}


def observation_is_fresh(captured,*,now_ns,now_monotonic_ns):
    oldest=captured.get('oldest_source_monotonic_ns')
    age=(now_monotonic_ns-oldest if oldest is not None else now_ns-captured['oldest_source_timestamp_ns'])
    return 0<=age<=180_000_000


def infer_live_without_motion(out,policy,profile,stream,capture,guard,duration):
    """使用连续入口同一观测和时效规则，只写预测与静态边界投影，不创建CAN控制器。"""
    rows=[];last_sequence=-1;deadline=time.monotonic()+duration
    dim=runtime_control_spec(profile)['state_action_dim']
    while time.monotonic()<deadline:
        if capture.poll() is not None:raise RuntimeError('只读观测流提前退出')
        latest_path=stream/'latest.json'
        if not latest_path.exists():time.sleep(.002);continue
        latest=json.loads(latest_path.read_text())
        if latest['sequence']<=last_sequence:time.sleep(.002);continue
        last_sequence=latest['sequence'];directory=Path(latest['directory']).resolve()
        if not directory.is_relative_to(stream):raise ValueError('观测路径超出本次采集目录')
        captured=json.loads((directory/'capture.json').read_text())
        if not observation_is_fresh(captured,now_ns=time.time_ns(),now_monotonic_ns=time.monotonic_ns()):continue
        observation=load_observation(directory/'observation.npz',latest['observation_sha256'])
        if not observation_is_fresh(captured,now_ns=time.time_ns(),now_monotonic_ns=time.monotonic_ns()):continue
        began=time.perf_counter();started_ns=time.time_ns();prediction=policy.infer(observation)
        raw=np.asarray(prediction['actions'],dtype=np.float32).copy()
        if raw.shape!=(16,dim) or not np.isfinite(raw).all():raise ValueError('只读推理输出形状或数值无效')
        finished_ns=time.time_ns();finished_mono=time.monotonic_ns();elapsed=(time.perf_counter()-began)*1000
        violations=[]
        try:validate(raw,observation['state'])
        except ActionValidationError as error:violations=error.details
        effective,state,corrections=project(raw,observation['state'],np.tile(LOWER,2),np.tile(UPPER,2),
            guard['projection_margin_deg'],gripper_margin_mm=guard.get('gripper_projection_margin_mm'))
        path=out/'chunks'/f'readonly_{len(rows):04d}.npz'
        with path.open('xb') as handle:np.savez(handle,raw_actions=raw,actions=effective,observed_state=state)
        pending=PendingChunk(prediction={'actions':raw},observation=observation,
            observation_path=str(directory/'observation.npz'),captured=captured,frame_sequence=latest['sequence'],
            inference_started_ns=started_ns,inference_finished_ns=finished_ns,inference_ms=elapsed,
            inference_finished_monotonic_ns=finished_mono)
        now_ns=time.time_ns();now_mono=time.monotonic_ns()
        source_age=((now_mono-captured['oldest_source_monotonic_ns']) if 'oldest_source_monotonic_ns' in captured
                    else (now_ns-captured['oldest_source_timestamp_ns']))/1e6
        rows.append({'sequence':latest['sequence'],'inference_ms':elapsed,'source_age_ms':source_age,
                     'fresh_for_original_handoff':fresh_for_handoff(pending,now_ns,now_monotonic_ns=now_mono),
                     'raw_violation_count':len(violations),'projection_count':len(corrections),
                     'max_joint_projection_deg':max((r['correction_deg'] for r in corrections if 'correction_deg' in r),default=0.),
                     'projected_action_validation_passed':True,'actions_path':str(path)})
    fresh=sum(row['fresh_for_original_handoff'] for row in rows)
    result={'passed':bool(rows) and fresh>0,'status':'continuous_live_inference_without_motion_completed',
            'checkpoint':profile['checkpoint'],'checkpoint_index':profile['checkpoint_index'],
            'real_observation_inference_calls':len(rows),'fresh_chunks':fresh,'stale_chunks':len(rows)-fresh,
            'all_projected_actions_passed':bool(rows),'driver_limits_source':'static_contract_only_no_hardware_query',
            'samples':rows,'robot_commands':0,'motion_request_submitted':False,
            '说明':'复用连续观测、推理、时效检查和原动作投影；未创建CAN控制器。实际执行时控制器还会重新读取驱动限位。'}
    write(out/'result.json',result)
    return result


def read_grasp_progress(path,now_monotonic_ns=None):
    try:
        progress=json.loads(path.read_text())
        now=time.monotonic_ns() if now_monotonic_ns is None else now_monotonic_ns
        age=(now-progress['updated_monotonic_ns'])/1e6
        keys=('phase','message','progress','right_grasp','closing_intent_chunks','closing_intent_min_chunks','trim_active','release_feedback_verified','idle_arm_side','idle_arm_held','return_hold_phase','return_hold_side','transport_grip','support_hold','arm_sequence',
              'closing_takeover_ready','closing_start_command_mm','closing_min_command_mm',
              'command_can_mm','feedback_can_mm','feedback_effort_nm',
              'model_target_effort_nm','model_effort_overshoot_ignored','effective_effort_limit_nm',
              'flow_target_effort_nm','acquire_elapsed_seconds','acquire_remaining_seconds',
              'remaining_closure_mm','minimum_closure_seconds','closure_endpoint_reached',
              'stable_confirmed_seconds','stable_required_seconds',
              'release_confirmed','release_confirmation_seconds','release_required_seconds',
              'release_commit_remaining_seconds','release_latched_can_mm','release_latched_effort_nm',
              'acquire_motion_mode','preclose_contact_braking','preclose_elapsed_seconds','preclose_hold_target_nm',
              'pregrasp_motion_guard_active','pregrasp_motion_scale','pregrasp_height_projection',
              'pregrasp_hard_boundary_applied','pregrasp_joint_smoothing',
              'pregrasp_flange_height_mm','pregrasp_tool_height_mm','pregrasp_height_ceiling_mm')
        result={key:(round(progress[key],3) if type(progress[key]) is float else progress[key])
                for key in keys if key in progress}
        result.update(progress_age_ms=round(age,1),progress_stale=not 0<=age<=1000)
        if result['progress_stale']:result['message']='抓取状态暂未刷新，请查看控制器状态'
        return result
    except (OSError,ValueError,KeyError,TypeError):return None


def start_live_capture(stream,camera_profile,control_mode,env,log,stream_seconds=0):
    """只启动ROS订阅采集子进程；不启动相机驱动或复位设备。"""
    command='unset PYTHONPATH; source /opt/ros/humble/setup.bash && source /home/mips/piper_ros/install/setup.bash && exec /usr/bin/python3 '+shlex.quote(str(ROOT/'tools/vla_contract/capture_pi05_live.py'))+' --camera-source-profile '+shlex.quote(camera_profile['_path'])+' --control-mode '+shlex.quote(control_mode)+' --output-dir '+shlex.quote(str(stream))+' --stream-seconds '+f'{stream_seconds:g}'+' --stream-period-ms 100'
    cap_env=dict(env)
    for key in ('FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):
        cap_env[key]=str(ROOT/'config/collection_fastdds.xml')
    return subprocess.Popen(['bash','-c',command],cwd=ROOT,env=cap_env,stdin=subprocess.DEVNULL,
                            stdout=log,stderr=subprocess.STDOUT)


def wait_for_live_stream(capture,stream,log_path,timeout_seconds=10,*,ready_name='latest.json'):
    deadline=time.monotonic()+timeout_seconds
    while not (stream/ready_name).exists():
        if capture.poll() is not None:
            raise RuntimeError('真机观测流未启动：'+log_path.read_text()[-2000:].strip())
        if time.monotonic()>deadline:
            diagnostic=stream/'input_status.json'
            detail=diagnostic.read_text().strip() if diagnostic.exists() else '尚无输入诊断，查看 '+str(log_path)
            raise RuntimeError('等待真机观测超时：'+detail)
        time.sleep(.005)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--profile',type=Path,default=ROOT/'config/pi05_checkpoint9999_runtime.json')
    parser.add_argument('--duration-seconds',type=float,default=10)
    parser.add_argument('--guard-profile',type=Path,default=DEFAULT)
    parser.add_argument('--camera-source-profile',type=Path)
    parser.add_argument('--inference-only',action='store_true',help='连续读取真机观测并验证预测、时效和静态投影，不创建CAN执行器；相机仍按启动间隔自动重启')
    parser.add_argument('--keep-policy',action='store_true',
        help='成功结束后在当前终端保留 OpenPI 模型，须手动确认才开始下一轮；默认单次退出')
    add_gripper_arguments(parser)
    add_grasp_flow_arguments(parser)
    args=parser.parse_args()
    if not args.keep_policy:
        return run_once(parser,args)
    if not sys.stdin.isatty() or json.loads(args.profile.read_text()).get('backend','openpi')!='openpi':
        parser.error('保留模型仅支持交互终端中的 OpenPI')
    return run_sessions(parser,args)


def run_sessions(parser,args):
    """不监听外部请求；每轮退出采集、CAN 与推理线程后才允许手动创建新会话。"""
    cache=[]
    start=time.monotonic()
    wall=float(os.environ.get('PIPER_TIMED_WALL_SECONDS','inf'))
    original=args.output_dir
    while True:
        old_handlers={sig:signal.getsignal(sig) for sig in (signal.SIGINT,signal.SIGTERM)}
        try:
            code=run_once(parser,args,cache)
        finally:
            for sig,handler in old_handlers.items():signal.signal(sig,handler)
        if code or not cache:return code
        mode='仅推理' if args.inference_only else '真机运动'
        confirmation=f'{mode} {secrets.token_hex(3)}'
        try:
            reply=input(f'上一轮已结束。再次执行 {args.duration_seconds:g} 秒{mode}请输入「{confirmation}」，其他输入退出：')
        except (EOFError,KeyboardInterrupt):
            return 0
        if reply!=confirmation:return 0
        if wall-(time.monotonic()-start)<args.duration_seconds+90:
            print('剩余总时限不足，未启动下一轮。',flush=True)
            return 0
        args.output_dir=original.with_name(original.name+'_repeat_'+secrets.token_hex(5))


def run_once(parser,args,cache=None):
    gripper_control=gripper_control_from_args(parser,args)
    grasp_flow=grasp_flow_from_args(parser,args,gripper_control)
    camera_profile=local_profile(args.camera_source_profile or
        json.loads(args.profile.read_text()).get('camera_source_profile',DEFAULT_CAMERA_PROFILE))
    if not np.isfinite(args.duration_seconds) or args.duration_seconds<.1:
        parser.error('运动时长须为不小于 0.1 秒的有限数值')
    guard,guard_sha=load_guard(args.guard_profile)
    out=args.output_dir.resolve()
    if not out.is_relative_to(ROOT) or 'tjp' in str(out):raise ValueError('测试输出超出项目目录')
    out.mkdir(parents=True,exist_ok=False);(out/'chunks').mkdir()
    stream_seconds=float(math.ceil(args.duration_seconds)+20)
    # 观测流按 10 Hz 保存三路 RGB，实测约 2.7 MB/帧；预留 25% 余量并保留 1 GB 给动作与控制日志。
    estimated_bytes=stream_seconds*10*3_000_000*1.25
    free_bytes=shutil.disk_usage(out).free
    if free_bytes<estimated_bytes+1_000_000_000:
        raise ValueError(f'磁盘可用空间不足：预计观测流需要 {estimated_bytes/1e9:.1f} GB，当前仅 {free_bytes/1e9:.1f} GB')
    lock=(ROOT/'.offline/real17999/inference.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    active=ROOT/'.offline/real17999/active_run.json'
    started=time.monotonic();state={'started_at_unix_ns':time.time_ns()};mutex=threading.Lock();done=threading.Event()
    controller=None;capture=None;pipeline=None;logs=[];calls=0;submitted=0
    def event(phase,**kw):
        with mutex:
            state.update(phase=phase,elapsed_seconds=round(time.monotonic()-started,2),
                updated_at=datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(),**kw)
            write(out/'status.json',state)
            print(json.dumps({'phase':phase,**kw},ensure_ascii=False),flush=True)
    def heartbeat():
        while not done.wait(5):
            progress=read_grasp_progress(out/'controller/grasp_flow_state.json')
            with mutex:
                message={'heartbeat':True,'phase':state.get('phase'),
                         'elapsed_seconds':round(time.monotonic()-started,1),
                         'real_observation_inference_calls':calls,'submitted_chunks':submitted}
                if progress is not None and state.get('phase')=='executing_continuous_actions':
                    message['grasp_progress']=progress
                print(json.dumps(message,ensure_ascii=False),flush=True)
    thread=threading.Thread(target=heartbeat,daemon=True);thread.start()
    def interrupted(_sig,_frame):raise KeyboardInterrupt('限时测试已取消')
    signal.signal(signal.SIGTERM,interrupted);signal.signal(signal.SIGINT,interrupted)
    def stop(process):
        if process is not None and process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:process.wait(timeout=3)
            except subprocess.TimeoutExpired:process.kill();process.wait(timeout=3)
    def register():write(active,{'kind':'timed_infer','model_pid':os.getpid(),
        'controller_pid':None if controller is None else controller.pid,'output':str(out)})
    def check_gpu(stage):
        report=inspect_gpu()
        report['enforced_before_motion']=False
        write(out/f'gpu_{stage}.json',report)
        event('gpu_readiness',gpu_readiness=report)
        return report
    def finish_camera_timing(result,error=None):
        reason=None
        if not result.get('passed'):
            reason=camera_failure_reason(out,error or result.get('error'))
            if reason is None and state.get('phase')=='checking_camera_startup_interval' and isinstance(error,Exception):
                reason='相机启动检查失败：'+str(error)
        result.update(finalize_camera_startup(ROOT,out,reason))
        return result
    register()
    env=dict(os.environ)
    for key,value in list(env.items()):
        if 'tjp' in value:env.pop(key)
    try:
        event('checking_recorder')
        recorder_status=require_recorder_idle()
        check_gpu('startup')
        event('checking_camera_startup_interval')
        camera_profile,camera_startup=prepare_camera_startup(ROOT,camera_profile,out,env,
            started_at_ns=state['started_at_unix_ns'],inference_only=args.inference_only,
            explicit_profile=args.camera_source_profile is not None)
        event('camera_startup_ready',camera_startup=camera_startup)
        # 先用完整同步观测检查输入，避免相机停流时仍花约一分钟加载和预热模型。
        # 预检只保存一帧并退出；加载后的连续采集重新检查来源和时效，不复用旧观测。
        event('checking_live_inputs')
        preflight=out/'input_preflight'
        preflight_log_path=out/'input_preflight.log'
        preflight_log=preflight_log_path.open('x');logs.append(preflight_log)
        capture=start_live_capture(preflight,camera_profile,
            json.loads(args.profile.read_text()).get('control_mode','position'),env,preflight_log)
        wait_for_live_stream(capture,preflight,preflight_log_path,ready_name='capture.json')
        if capture.wait(timeout=3)!=0:
            raise RuntimeError('真机输入预检退出异常：'+preflight_log_path.read_text()[-2000:])
        capture=None
        checked=json.loads((preflight/'capture.json').read_text())
        remember_camera_profile(ROOT,camera_profile)
        event('live_inputs_ready',input_preflight={key:checked[key] for key in
            ('source_skew_ms','oldest_source_age_ms','received','rejected')})
        event('loading_checkpoint',checkpoint_index=json.loads(args.profile.read_text()).get('checkpoint_index'),duration_seconds=args.duration_seconds,
              gripper_control=gripper_control.metadata(),grasp_flow=None if grasp_flow is None else grasp_flow.metadata(),
              camera_source_profile={'path':camera_profile['_path'],'sha256':camera_profile['_sha256']},
              recorder_status=recorder_status)
        began=time.perf_counter()
        policy,profile=load_policy(args.profile,progress=event,**({'reuse':cache.pop()} if cache else {}))
        load_seconds=time.perf_counter()-began
        spec=runtime_control_spec(profile,None if getattr(args,'inference_only',False) or getattr(args,'warmup_only',False) else gripper_control)
        dim=spec['state_action_dim']
        event('warming_up',load_seconds=load_seconds,checkpoint_index=profile['checkpoint_index'],checkpoint=profile['checkpoint'])
        warm={'state':np.zeros(dim,np.float32),'images':{r:np.zeros((480,640,3),np.uint8)
            for r in ('top_rgb','left_wrist_rgb','right_wrist_rgb')},'prompt':PROMPT}
        began=time.perf_counter();prediction=policy.infer(warm);warm_seconds=time.perf_counter()-began
        if np.asarray(prediction['actions']).shape!=(16,dim) or not np.isfinite(prediction['actions']).all():
            raise ValueError('预热输出无效')
        del prediction;reset_policy_rng(policy,20261127)
        event('starting_live_stream',warmup_seconds=warm_seconds,stream_seconds=stream_seconds)
        stream=out/'live'
        cap_log=(out/'capture.log').open('x');logs.append(cap_log)
        capture=start_live_capture(stream,camera_profile,profile.get('control_mode','position'),env,cap_log,stream_seconds)
        wait_for_live_stream(capture,stream,out/'capture.log')
        if args.inference_only:
            result=infer_live_without_motion(out,policy,profile,stream,capture,guard,args.duration_seconds)
            finish_camera_timing(result)
            write(out/'result.json',result)
            event('completed_without_motion',result=str(out/'result.json'),
                  real_observation_inference_calls=result['real_observation_inference_calls'],
                  fresh_chunks=result['fresh_chunks'],robot_commands=0)
            if cache is not None and result['passed']:cache.append((policy,profile))
            return 0 if result['passed'] else 1
        # 加载后补充资源快照；仅记录，不按其他计算任务的占用拒绝。
        check_gpu('before_motion')
        ctrl_env=dict(env);ctrl_env['PYTHONPATH']=str(ROOT/'src/piper')+':'+str(ROOT/'tools/vla_contract')
        ctrl_log=(out/'controller.log').open('x');logs.append(ctrl_log)
        controller=subprocess.Popen(['/usr/bin/python3',str(ROOT/'tools/vla_contract/execute_pi05_timed.py'),
            '--output-dir',str(out/'controller'),'--profile',str(args.profile.resolve()),
            '--duration-seconds',str(args.duration_seconds),'--guard-profile',str(args.guard_profile.resolve()),
            *gripper_control.controller_args(),*([] if grasp_flow is None else grasp_flow.controller_args())],cwd=ROOT,env=ctrl_env,stdin=subprocess.DEVNULL,
            stdout=ctrl_log,stderr=subprocess.STDOUT)
        register();event('checking_robot_feedback')
        deadline=time.monotonic()+10
        while not (out/'controller/ready.json').exists():
            if controller.poll() is not None:raise RuntimeError('CAN 预备检查失败，查看 controller.log')
            if time.monotonic()>deadline:raise RuntimeError('CAN 预备检查超时')
            time.sleep(.005)
        ready=json.loads((out/'controller/ready.json').read_text())
        if ready['guard_sha256']!=guard_sha:raise ValueError('推理与控制器的门禁配置摘要不一致')
        if ready['gripper_control']!=gripper_control.metadata():raise ValueError('推理与控制器的夹爪力矩配置不一致')
        if ready.get('grasp_flow')!=(None if grasp_flow is None else grasp_flow.metadata()):
            raise ValueError('推理与控制器的抓取流程配置不一致')
        lower,upper=ready['joint_lower_rad'],ready['joint_upper_rad']
        token=ready['token'];profile_sha=hashlib.sha256(args.profile.read_bytes()).hexdigest()
        result_path=out/'controller/result.json'
        last_capture=-1;first_pose_checked=False;motion_deadline=None;stale_since=None
        def next_observation(stop_event):
            nonlocal last_capture,stale_since
            while not stop_event.is_set():
                if capture.poll() is not None:raise RuntimeError('执行期间真机观测流退出')
                latest_path=stream/'latest.json'
                if not latest_path.exists():
                    time.sleep(.002);continue
                latest=json.loads(latest_path.read_text())
                if latest['sequence']<=last_capture:
                    time.sleep(.002);continue
                directory=Path(latest['directory']).resolve()
                if not directory.is_relative_to(stream):raise ValueError('观测路径超出本次采集目录')
                observation_path=directory/'observation.npz'
                captured=json.loads((directory/'capture.json').read_text())
                flow_state=out/'controller/grasp_flow_state.json'
                if grasp_flow is not None and flow_state.exists():
                    barrier=json.loads(flow_state.read_text()).get('resume_after_monotonic_ns')
                    if barrier is not None and captured.get('oldest_source_monotonic_ns',-1)<=barrier:
                        time.sleep(.002);continue
                if not observation_is_fresh(captured,now_ns=time.time_ns(),now_monotonic_ns=time.monotonic_ns()):
                    if stale_since is None:stale_since=time.monotonic()
                    elif time.monotonic()-stale_since>2.:raise RuntimeError('等待新鲜真机观测超时')
                    time.sleep(.002);continue
                last_capture=latest['sequence']
                obs=load_observation(observation_path,latest['observation_sha256'])
                # 文件读取或解包期间也可能失去时效，过期观测不再占用一次 GPU 推理。
                if not observation_is_fresh(captured,now_ns=time.time_ns(),now_monotonic_ns=time.monotonic_ns()):
                    if stale_since is None:stale_since=time.monotonic()
                    elif time.monotonic()-stale_since>2.:raise RuntimeError('等待新鲜真机观测超时')
                    continue
                stale_since=None
                return {'observation':obs,'observation_path':str(observation_path),'captured':captured,
                        'frame_sequence':latest['sequence']}
            return None
        def still_usable(record):
            if capture.poll() is not None:raise RuntimeError('执行期间真机观测流退出')
            captured=record['captured']
            # 预取与接管交接可能交叉；进入 GPU 前按此刻的稳定确认时间重新核对。
            path=out/'controller/grasp_flow_state.json'
            if path.exists():
                barrier=json.loads(path.read_text()).get('resume_after_monotonic_ns')
                if barrier is not None and captured.get('oldest_source_monotonic_ns',-1)<=barrier:
                    return False
            return observation_is_fresh(captured,now_ns=time.time_ns(),now_monotonic_ns=time.monotonic_ns())

        def infer(record):
            nonlocal calls,first_pose_checked
            if not first_pose_checked:
                initial=json.loads((ROOT/'config/pi05_real_initial_pose_17999.json').read_text())
                if np.max(abs(record['observation']['state'][JOINTS]-np.asarray(initial['state'])[JOINTS]))>np.deg2rad(1):
                    raise ValueError('实际姿态偏离平均初始姿态超过 1°')
                first_pose_checked=True
            began=time.perf_counter();inference_started_ns=time.time_ns()
            prediction=policy.infer(record['observation'])
            actions=np.asarray(prediction['actions'],dtype=np.float32)
            if actions.shape!=(16,dim) or not np.isfinite(actions).all():raise ValueError(f'真机推理输出必须为有限的 16×{dim}')
            calls+=1
            # 立即拷到主机内存，避免交接线程读取时与下一次推理共享设备缓冲。
            prediction=dict(prediction,actions=actions.copy())
            inference_finished_ns=time.time_ns();inference_finished_monotonic_ns=time.monotonic_ns()
            inference_ms=(time.perf_counter()-began)*1000
            return PendingChunk(prediction=prediction,observation=record['observation'],
                observation_path=record['observation_path'],captured=record['captured'],
                frame_sequence=record['frame_sequence'],inference_started_ns=inference_started_ns,
                inference_finished_ns=inference_finished_ns,inference_ms=inference_ms,
                inference_finished_monotonic_ns=inference_finished_monotonic_ns)
        def publish(pending,sequence):
            nonlocal submitted
            if result_path.exists():raise RuntimeError('控制器已结束，不再提交动作块')
            if controller.poll() is not None:raise RuntimeError('控制器已退出，不再提交动作块')
            chunk=out/'chunks'/f'{sequence:06d}'
            if chunk.exists():chunk=out/'chunks'/f'{sequence:06d}_capture_{pending.frame_sequence:06d}'
            chunk.mkdir()
            actions,observed,path=persist(chunk,pending.prediction,pending.observation['state'],
                {'checkpoint':profile['checkpoint'],'observation':pending.observation_path,
                 'inference_ms':pending.inference_ms,'capture_sequence':pending.frame_sequence},
                guard,guard_sha,lower,upper)
            request={'sequence':sequence,'token':token,'guard_sha256':guard_sha,'checkpoint':profile['checkpoint'],
                'grasp_flow_sha256':None if grasp_flow is None else grasp_flow.sha,
                'profile_sha256':profile_sha,'actions_path':str(path),
                'actions_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
                'execution_mode':'bimanual','reference_timestamp_ns':pending.captured['reference_timestamp_ns'],
                'oldest_source_timestamp_ns':pending.captured['oldest_source_timestamp_ns'],
                'inference_started_ns':pending.inference_started_ns,'inference_finished_ns':pending.inference_finished_ns}
            for key in ('reference_monotonic_ns','captured_monotonic_ns','oldest_source_monotonic_ns'):
                if key in pending.captured:request[key]=pending.captured[key]
            if pending.inference_finished_monotonic_ns:
                request['inference_finished_monotonic_ns']=pending.inference_finished_monotonic_ns
            write(chunk/'request_evidence.json',{**request,'inference_ms':pending.inference_ms,
                'capture_sequence':pending.frame_sequence,'async_inference':True})
            if not publish_request_if_fresh(out/'controller/request.json',request,
                    is_fresh=lambda:fresh_for_handoff(pending,time.time_ns(),now_monotonic_ns=time.monotonic_ns())):
                write(chunk/'handoff_drop.json',{'sequence':sequence,'motion_request_submitted':False,
                    'reason':'动作文件或请求落盘后已超过交接时效，等待下一份新鲜推理结果'})
                return False
            submitted+=1
            return True
        def wait_accepted(sequence):
            def read_accepted():
                ack=out/'controller/accepted.json'
                return json.loads(ack.read_text()).get('sequence') if ack.exists() else None
            def read_rejected():
                path=out/'controller/rejected.json'
                return json.loads(path.read_text()) if path.exists() else None
            return wait_for_acceptance(sequence,read_accepted=read_accepted,
                read_rejected=read_rejected,should_stop=should_stop)
        def should_stop():
            nonlocal motion_deadline
            if result_path.exists():return True
            if controller.poll() is not None:return True
            if capture.poll() is not None:raise RuntimeError('执行期间真机观测流退出')
            start_path=out/'controller/started.json'
            if motion_deadline is None and start_path.exists():
                motion_deadline=json.loads(start_path.read_text())['deadline_monotonic']
                event('executing_continuous_actions',duration_seconds=args.duration_seconds)
            return motion_deadline is not None and time.monotonic()>=motion_deadline
        pipeline=AsyncChunkPipeline(next_observation=next_observation,infer=infer,publish=publish,
            wait_accepted=wait_accepted,should_stop=should_stop,
            prefetch_validator=still_usable if grasp_flow and grasp_flow.progress else None)
        event('live_inference_loop',duration_seconds=args.duration_seconds,async_inference=True,
              joint_interpolation=guard.get('joint_interpolation','linear'),
              chunk_transition_seconds=guard.get('chunk_transition_seconds',0.))
        pipeline.start()
        try:handed_off=pipeline.handoff()
        finally:pipeline.stop()
        try:controller.wait(timeout=10)
        except subprocess.TimeoutExpired:pass
        control=json.loads(result_path.read_text())
        result={'passed':bool(control.get('passed')),'status':control['status'],'checkpoint':profile['checkpoint'],
            'error':control.get('error'),'sequence_completed':control.get('sequence_completed'),'guard':guard,'guard_sha256':guard_sha,'requested_motion_seconds':args.duration_seconds,
            'stream_seconds':stream_seconds,
            'load_seconds':load_seconds,'warmup_seconds':warm_seconds,'async_inference':True,
            'chunk_transition_seconds':guard.get('chunk_transition_seconds',0.),
            'real_observation_inference_calls':calls,'submitted_chunks':submitted,'handed_off_chunks':handed_off,
            'dropped_stale_chunks':pipeline.dropped_stale_chunks,'controller':control,
            'rejected_stale_chunks':pipeline.rejected_stale_chunks,
            'async_pipeline':pipeline.statistics(),
            'output':str(out),'initial_pose_config':str(ROOT/'config/pi05_real_initial_pose_17999.json')}
        finish_camera_timing(result)
        write(out/'result.json',result);event('completed' if result['passed'] else 'stopped',result=str(out/'result.json'),
            motion_cycles=control['motion_cycles'],actual_motion=control.get('actual_motion'),error=control.get('error'))
        if (cache is not None and result['passed'] and control.get('sequence_completed') is True
                and pipeline.stopped()):
            cache.append((policy,profile))
        return 0 if result['passed'] else 1
    except BaseException as error:
        if pipeline is not None:pipeline.stop()
        controller_stop_requested=controller is not None and controller.poll() is None
        stop(controller)
        control_path=out/'controller/result.json'
        control=json.loads(control_path.read_text()) if control_path.exists() else None
        message=str(error)
        cleanup_interrupt=(controller_stop_requested and control is not None
                           and (control.get('error') or '').startswith('KeyboardInterrupt:'))
        if control is not None and control.get('error') and not cleanup_interrupt:
            message=f'{message}；控制器：{control["error"]}'
        result={'passed':False,'status':'stopped','error_type':type(error).__name__,'error':message,
            'controller_stop_requested_by_orchestrator':controller_stop_requested,
            'controller_interrupt_during_cleanup':cleanup_interrupt,
            'async_inference':True,'real_observation_inference_calls':calls,'submitted_chunks':submitted,
            'dropped_stale_chunks':None if pipeline is None else pipeline.dropped_stale_chunks,'controller':control}
        result['rejected_stale_chunks']=None if pipeline is None else pipeline.rejected_stale_chunks
        result['async_pipeline']=None if pipeline is None else pipeline.statistics()
        result['gpu_readiness']=state.get('gpu_readiness')
        finish_camera_timing(result,error)
        write(out/'result.json',result);event('stopped',error_type=type(error).__name__,error=message,result=str(out/'result.json'))
        return 1
    finally:
        if pipeline is not None:pipeline.stop()
        stop(controller);stop(capture)
        for log in logs:log.close()
        done.set();thread.join(timeout=.2)
        if active.exists() and json.loads(active.read_text()).get('model_pid')==os.getpid():active.unlink()
        lock.close()

if __name__=='__main__':raise SystemExit(main())
