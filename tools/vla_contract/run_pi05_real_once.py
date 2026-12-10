#!/usr/bin/env python3
"""加载指定权重并预热，采集实时观测，只执行一个限幅动作块。"""
import argparse
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import shlex
import subprocess
import signal
import fcntl
import threading
import time
from zoneinfo import ZoneInfo

import numpy as np

from load_checkpoint17999_policy import load_policy, runtime_control_spec, reset_policy_rng, policy_device
from capture_pi05_live import PROMPT,DEFAULT_CAMERA_PROFILE
from pi05_chunk_guard import validate,ActionValidationError,execution_actions,EXECUTION_MODES
from pi05_gripper_control import add_gripper_arguments,gripper_control_from_args

ROOT=Path(__file__).resolve().parents[2]


def write(path,value):
    tmp=path.with_suffix('.tmp.json');tmp.write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n');tmp.replace(path)


def capture_command(profile,target):
    """单次采集与连续入口使用同一运行配置中的相机来源。"""
    camera=Path(profile.get('camera_source_profile',DEFAULT_CAMERA_PROFILE)).resolve()
    return ('unset PYTHONPATH; source /opt/ros/humble/setup.bash && source /home/mips/piper_ros/install/setup.bash && exec /usr/bin/python3 '
            +shlex.quote(str(ROOT/'tools/vla_contract/capture_pi05_live.py'))
            +' --camera-source-profile '+shlex.quote(str(camera))
            +' --control-mode '+shlex.quote(profile.get('control_mode','position'))
            +' --output-dir '+shlex.quote(str(target)))


def persist_prediction(out,prediction,observed_state,metadata,execution_mode='bimanual'):
    """原始预测与执行目标分别保存；只有执行目标通过检查后才能创建请求。"""
    raw=np.asarray(prediction['actions'],np.float32)
    with (out/'raw_actions.npz').open('xb') as stream:
        np.savez(stream,actions=raw,observed_state=observed_state)
    raw_violations=[]
    try:validate(raw,observed_state)
    except ActionValidationError as error:raw_violations=error.details
    # 形状、非有限值在所有模式下均拒绝；只有未执行的右臂目标可以被保持目标替代。
    effective=execution_actions(raw,observed_state,execution_mode)
    actions_path=out/'actions.npz'
    with actions_path.open('xb') as stream:
        np.savez(stream,actions=effective,raw_actions=raw,observed_state=observed_state,
                 execution_mode=np.asarray(execution_mode))
    write(out/'action_processing.json',{'execution_mode':execution_mode,
          '说明':('只保留左臂预测；执行器将在下发前用自己的实测右臂状态再次锁定保持目标。'
                  if execution_mode=='left_hold_right' else '双臂均使用原始模型预测。'),
          'raw_actions_path':str(out/'raw_actions.npz'),'execution_actions_path':str(actions_path),
          'raw_prediction_violations':raw_violations,'raw_prediction_violation_count':len(raw_violations),
          'right_observed_state':np.asarray(observed_state)[7:14].tolist()})
    try:
        actions,observed=validate(effective,observed_state)
    except ValueError as error:
        details=getattr(error,'details',[])
        write(out/'action_rejection.json',{'status':'action_rejected','error':str(error),
              'violations':details,'violation_count':len(details),'actions_path':str(actions_path),
              'motion_request_submitted':False,'execution_mode':execution_mode,**metadata})
        raise
    return actions,observed,actions_path


def infer_without_motion(out,policy,profile,env,captures,load_seconds,warm_seconds):
    """仅订阅真机观测并推理，不创建 CAN 控制器或提交运动请求。"""
    dim=runtime_control_spec(profile)['state_action_dim']
    target=out/'observation'
    command=capture_command(profile,target)
    capture_env=dict(env)
    for key in ('FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):
        capture_env[key]=str(ROOT/'config/collection_fastdds.xml')
    with (out/'observation.log').open('x') as log:
        process=subprocess.Popen(['bash','-c',command],cwd=ROOT,env=capture_env,
            stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT)
        captures.append(process)
        if process.wait(timeout=35)!=0:raise RuntimeError('真机观测采集失败，查看 observation.log')
    captured=json.loads((target/'capture.json').read_text())
    with np.load(target/'observation.npz',allow_pickle=False) as data:
        obs={'state':data['state'],'images':{r:data[r] for r in ('top_rgb','left_wrist_rgb','right_wrist_rgb')},
             'prompt':str(data['prompt'].item())}
    started_ns=time.time_ns();began=time.perf_counter()
    prediction=policy.infer(obs)
    elapsed=time.perf_counter()-began;finished_ns=time.time_ns()
    actions=np.asarray(prediction['actions'],dtype=np.float32)
    if actions.shape!=(16,dim) or not np.isfinite(actions).all():raise ValueError(f'真机推理输出必须为有限的 16×{dim}')
    with (out/'raw_actions.npz').open('xb') as stream:
        np.savez(stream,actions=actions,observed_state=obs['state'])
    violations=[]
    try:validate(actions,obs['state'])
    except ActionValidationError as error:violations=error.details
    joints=[0,1,2,3,4,5,7,8,9,10,11,12]
    age_ms=(finished_ns-captured['oldest_source_timestamp_ns'])/1e6
    result={'passed':True,'status':'live_inference_without_motion_completed','checkpoint':profile['checkpoint'],
        '说明':'从真机三路相机和双臂反馈采集一组观测，仅完成一次推理；未创建 CAN 执行器。',
        'load_seconds':load_seconds,'warmup_seconds':warm_seconds,'inference_ms':elapsed*1000,
        'inference_started_ns':started_ns,'inference_finished_ns':finished_ns,
        'source_skew_ms':captured['source_skew_ms'],'source_age_at_inference_finish_ms':age_ms,
        'handoff_within_400ms':0<=age_ms<=400,'output_shape':list(actions.shape),
        'first_action_joint_delta_max_deg':float(np.rad2deg(np.max(abs(actions[0,joints]-obs['state'][joints])))),
        'action_validation_passed':not violations,'action_violations':violations,
        'robot_commands':0,'motion_request_submitted':False,'real_observation_inference_calls':1}
    write(out/'result.json',result)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--prepare-only',action='store_true',help='只验证权重并预热，不启动机械臂执行器')
    parser.add_argument('--inference-only',action='store_true',help='采集真机观测并推理一次，不创建执行器或下发动作')
    parser.add_argument('--profile',type=Path,default=ROOT/'config/pi05_checkpoint17999_runtime.json')
    parser.add_argument('--execution-mode',choices=EXECUTION_MODES,default='bimanual',
                        help='left_hold_right：左臂执行模型目标，右臂保持执行开始时的实际位姿和夹爪开口')
    add_gripper_arguments(parser)
    args=parser.parse_args()
    gripper_control=gripper_control_from_args(parser,args)
    if args.prepare_only and args.inference_only:parser.error('--prepare-only 与 --inference-only 不能同时使用')
    out=args.output_dir.resolve()
    if not out.is_relative_to(ROOT) or 'tjp' in str(out):raise ValueError('会话输出目录超出允许范围')
    out.mkdir(parents=True,exist_ok=False)
    state={};controller=None;captures=[];motion_request_submitted=False
    started=time.monotonic();phase_started=started
    progress_lock=threading.Lock();heartbeat_stop=threading.Event()
    active=ROOT/'.offline/real17999/active_run.json'
    lock=(ROOT/'.offline/real17999/inference.lock').open('a')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    def interrupted(_sig,_frame):raise KeyboardInterrupt('收到停止请求')
    signal.signal(signal.SIGTERM,interrupted)
    write(active,{'kind':'prepare' if args.prepare_only else 'infer','model_pid':os.getpid(),'controller_pid':None,'output':str(out)})
    messages={
        'loading_pinned_checkpoint17999':'开始校验并加载配置指定的 checkpoint；此阶段机械臂不会动作。',
        'checking_checkpoint_files':'正在逐文件校验权重摘要。',
        'loading_inference_libraries':'正在加载推理运行库。',
        'checking_gpu':'正在初始化 GPU。',
        'restoring_model_parameters':'正在把 checkpoint 参数恢复到 GPU。',
        'creating_model':'正在构建模型并绑定参数。',
        'creating_policy_transforms':'正在准备图像、语言和归一化变换。',
        'warming_up':'正在预热；此阶段机械臂不会动作。',
        'preparing_controller':'正在只读核对双臂 CAN 状态。',
        'capturing_fresh_observation':'正在等待新鲜相机和从臂状态。',
        'performing_live_inference':'正在生成动作块；通过检查后才会提交执行。',
        'action_rejected':'动作块未通过检查，未提交给机械臂执行器。',
        'executing_one_limited_action_chunk':'正在执行一个限幅动作块；执行模式已与控制器核对。',
        'completed':'单动作块执行完成；左右臂实际变化已保存。',
    }
    def event(phase,**values):
        nonlocal phase_started
        with progress_lock:
            if state.get('phase')!=phase:phase_started=time.monotonic()
            elapsed=round(time.monotonic()-started,1)
            message=messages.get(phase,phase)
            state.update(phase=phase,message=message,elapsed_seconds=elapsed,
                         updated_at=datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(),**values)
            write(out/'status.json',state)
            print(json.dumps({'phase':phase,'message':message,'elapsed_seconds':elapsed,**values},ensure_ascii=False),flush=True)
    def heartbeat():
        while not heartbeat_stop.wait(5):
            with progress_lock:
                print(json.dumps({'phase':state.get('phase'),'message':state.get('message'),
                                  'heartbeat':True,'elapsed_seconds':round(time.monotonic()-started,1),
                                  'phase_seconds':round(time.monotonic()-phase_started,1)},ensure_ascii=False),flush=True)
    progress_thread=threading.Thread(target=heartbeat,daemon=True)
    progress_thread.start()
    env=dict(os.environ)
    for key,value in list(env.items()):
        if 'tjp' in value:env.pop(key)
    try:
        event('loading_pinned_checkpoint17999',execution_mode=args.execution_mode,
              gripper_control=gripper_control.metadata())
        began=time.perf_counter();policy,profile=load_policy(args.profile,progress=event);load_seconds=time.perf_counter()-began
        spec=runtime_control_spec(profile,None if getattr(args,'inference_only',False) or getattr(args,'prepare_only',False) else gripper_control)
        dim=spec['state_action_dim']
        event('warming_up',load_seconds=load_seconds)
        warm={'state':np.zeros(dim,np.float32),'images':{r:np.zeros((480,640,3),np.uint8) for r in ('top_rgb','left_wrist_rgb','right_wrist_rgb')},'prompt':PROMPT}
        began=time.perf_counter();discard=policy.infer(warm);warm_seconds=time.perf_counter()-began
        if np.asarray(discard['actions']).shape!=(16,dim) or not np.isfinite(discard['actions']).all():raise ValueError('预热输出无效')
        del discard
        reset_policy_rng(policy,20261126)
        if args.prepare_only:
            result={'passed':True,'说明':'权重固定摘要、独立 GPU 环境与预热通过，未连接机械臂执行器。',
                    'checkpoint':profile['checkpoint'],'load_seconds':load_seconds,'warmup_seconds':warm_seconds,
                    'device':policy_device(policy),'robot_commands':0,'real_observation_inference_calls':0}
            write(out/'result.json',result);event('prepared',result=str(out/'result.json'))
            return 0
        if args.inference_only:
            event('capturing_and_inferring_without_motion',checkpoint=profile['checkpoint'])
            result=infer_without_motion(out,policy,profile,env,captures,load_seconds,warm_seconds)
            event('completed_without_motion',result=str(out/'result.json'),inference_ms=result['inference_ms'],
                  action_validation_passed=result['action_validation_passed'],robot_commands=0)
            return 0
        event('preparing_controller',warmup_seconds=warm_seconds)
        ctrl_env=dict(env);ctrl_env['PYTHONPATH']=str(ROOT/'src/piper')+':'+str(ROOT/'tools/vla_contract')
        controller_log=(out/'controller.log').open('x')
        controller=subprocess.Popen(['/usr/bin/python3',str(ROOT/'tools/vla_contract/execute_pi05_chunk.py'),
            '--output-dir',str(out/'controller'),'--execution-mode',args.execution_mode,'--profile',str(args.profile.resolve()),
            *gripper_control.controller_args()],cwd=ROOT,env=ctrl_env,stdin=subprocess.DEVNULL,stdout=controller_log,stderr=subprocess.STDOUT)
        write(active,{'kind':'infer','model_pid':os.getpid(),'controller_pid':controller.pid,'output':str(out)})
        ready=out/'controller/ready.json';deadline=time.monotonic()+10
        while not ready.exists():
            if controller.poll() is not None:raise RuntimeError('CAN 预备失败，查看 controller.log')
            if time.monotonic()>deadline:raise RuntimeError('CAN 预备超时')
            time.sleep(.005)
        readiness=json.loads(ready.read_text())
        if readiness['execution_mode']!=args.execution_mode:raise ValueError('控制器预备模式与推理模式不一致')
        if readiness['gripper_control']!=gripper_control.metadata():raise ValueError('推理与控制器的夹爪力矩配置不一致')
        token=readiness['token']
        def capture(name):
            target=out/name
            command=capture_command(profile,target)
            cap_env=dict(env)
            cap_env['FASTRTPS_DEFAULT_PROFILES_FILE']=str(ROOT/'config/collection_fastdds.xml')
            cap_env['FASTDDS_DEFAULT_PROFILES_FILE']=str(ROOT/'config/collection_fastdds.xml')
            with (out/(name+'.log')).open('x') as log:
                process=subprocess.Popen(['bash','-c',command],cwd=ROOT,env=cap_env,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT)
                captures.append(process)
                end=time.monotonic()+35
                while not (target/'capture.json').exists():
                    if process.poll() is not None:raise RuntimeError('实时采集失败，查看 '+name+'.log')
                    if time.monotonic()>end:
                        process.terminate();process.wait(timeout=3);raise RuntimeError('实时采集超时')
                    time.sleep(.002)
            return process,target,json.loads((target/'capture.json').read_text())
        event('capturing_fresh_observation')
        cap_process,cap_dir,captured=capture('observation')
        with np.load(cap_dir/'observation.npz',allow_pickle=False) as data:
            obs={'state':data['state'],'images':{r:data[r] for r in ('top_rgb','left_wrist_rgb','right_wrist_rgb')},'prompt':str(data['prompt'].item())}
        initial=json.loads((ROOT/'config/pi05_real_initial_pose_17999.json').read_text())
        joints=[0,1,2,3,4,5,7,8,9,10,11,12]
        if np.max(abs(obs['state'][joints]-np.asarray(initial['state'])[joints]))>np.deg2rad(1):raise ValueError('实际姿态偏离平均初始姿态超过 1°')
        event('performing_live_inference')
        infer_start=time.time_ns();began=time.perf_counter();prediction=policy.infer(obs);infer_seconds=time.perf_counter()-began;infer_end=time.time_ns()
        actions,observed,actions_path=persist_prediction(out,prediction,obs['state'],
            {'checkpoint':profile['checkpoint'],'inference_started_ns':infer_start,
             'inference_finished_ns':infer_end,'inference_ms':infer_seconds*1000,
             'observation':str(cap_dir/'observation.npz')},execution_mode=args.execution_mode)
        request={'token':token,'checkpoint':profile['checkpoint'],'actions_path':str(actions_path),
                 'profile_sha256':hashlib.sha256(args.profile.read_bytes()).hexdigest(),
                 'execution_mode':args.execution_mode,
                 'actions_sha256':hashlib.sha256(actions_path.read_bytes()).hexdigest(),
                 'reference_timestamp_ns':captured['reference_timestamp_ns'],
                 'oldest_source_timestamp_ns':captured['oldest_source_timestamp_ns'],
                 'inference_started_ns':infer_start,'inference_finished_ns':infer_end}
        write(out/'controller/request.json',request)
        motion_request_submitted=True
        event('executing_one_limited_action_chunk',inference_ms=infer_seconds*1000,
              source_age_at_inference_finish_ms=(infer_end-captured['oldest_source_timestamp_ns'])/1e6,
              effective_first_joint_delta_max_deg=float(np.rad2deg(np.max(abs(actions[0,joints]-observed[joints])))))
        cap_process.wait(timeout=10)
        controller.wait(timeout=10);controller_log.close()
        control=json.loads((out/'controller/result.json').read_text())
        after_process,after_dir,after=capture('after_execution');after_process.wait(timeout=10)
        effect_summary={side:{'实际最大关节变化_deg':max(value['max_abs_joint_delta_deg']),
                             '实际最大夹爪变化_mm':value['max_abs_gripper_delta_mm']}
                        for side,value in control.get('actual_motion',{}).items()}
        result={'checkpoint':profile['checkpoint'],'scope':'单个限幅动作块真机试运行','passed':control.get('passed',False),
                'synthetic_warmup_calls':1,'real_observation_inference_calls':1,'generated_actions':16,
                'load_seconds':load_seconds,'warmup_seconds':warm_seconds,'inference_ms':infer_seconds*1000,
                'initial_pose_config':str(ROOT/'config/pi05_real_initial_pose_17999.json'),
                'observation':str(cap_dir/'observation.npz'),'after_observation':str(after_dir/'observation.npz'),
                'actions':str(actions_path),'control_result':str(out/'controller/result.json'),'controller':control,
                'execution_mode':args.execution_mode,'raw_actions':str(out/'raw_actions.npz'),
                'effect_summary':effect_summary,
                'initial_actual_state':obs['state'].tolist(),'final_actual_state':after['state'],
                'limitations':['仅执行一个限幅动作块，不是完整任务成功率验收','过期预测点不补发，执行限幅可能改变原模型动作','本轮不访问含 tjp 的目录或仓库外训练、评估记录']}
        write(out/'result.json',result)
        event('completed' if result['passed'] else 'stopped',result=str(out/'result.json'),
              execution_mode=args.execution_mode,actual_motion=control.get('actual_motion'),
              right_hold=control.get('right_hold'),effect_summary=effect_summary)
        return 0 if result['passed'] else 1
    except BaseException as exc:
        details=getattr(exc,'details',[])
        report={'status':'action_rejected' if isinstance(exc,ActionValidationError) else 'failed',
                'error_type':type(exc).__name__,'error':str(exc),'violations':details,
                'motion_request_submitted':motion_request_submitted,'actions_saved':(out/'actions.npz').exists(),
                'raw_actions_saved':(out/'raw_actions.npz').exists()}
        write(out/'failure.json',report)
        event(report['status'],error_type=type(exc).__name__,error=str(exc),
              violation_count=len(details),violation_examples=details[:6],
              motion_request_submitted=motion_request_submitted,diagnostics=str(out/'failure.json'))
        if controller is not None and controller.poll() is None:
            controller.send_signal(signal.SIGINT)
            try:controller.wait(timeout=3)
            except subprocess.TimeoutExpired:
                controller.kill();controller.wait(timeout=3)
        if isinstance(exc,ActionValidationError):return 1
        raise
    finally:
        heartbeat_stop.set();progress_thread.join(timeout=.2)
        for process in captures:
            if process.poll() is None:
                process.terminate()
                try:process.wait(timeout=3)
                except subprocess.TimeoutExpired:process.kill();process.wait()
        if active.exists() and json.loads(active.read_text()).get('model_pid')==os.getpid():active.unlink()
        lock.close()


if __name__=='__main__':raise SystemExit(main())
