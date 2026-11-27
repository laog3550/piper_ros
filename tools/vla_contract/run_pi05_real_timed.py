#!/usr/bin/env python3
"""新 9999 的真机推理：异步生成动作块，持续刷新观测，运动时长可配置。"""
import argparse
from datetime import datetime
import fcntl,hashlib,json,math,os,shutil
from pathlib import Path
import shlex,signal,subprocess,threading,time
from zoneinfo import ZoneInfo
import numpy as np
from load_checkpoint17999_policy import load_policy
from capture_pi05_live import PROMPT
from pi05_async_inference import AsyncChunkPipeline,PendingChunk
from pi05_chunk_guard import JOINTS
from run_pi05_real_once import write
from pi05_timed_guard import DEFAULT,load_guard,persist

ROOT=Path(__file__).resolve().parents[2]

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--profile',type=Path,default=ROOT/'config/pi05_checkpoint9999_runtime.json')
    parser.add_argument('--duration-seconds',type=float,default=10)
    parser.add_argument('--guard-profile',type=Path,default=DEFAULT)
    args=parser.parse_args()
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
    started=time.monotonic();state={};mutex=threading.Lock();done=threading.Event()
    controller=None;capture=None;pipeline=None;logs=[];calls=0;submitted=0
    def event(phase,**kw):
        with mutex:
            state.update(phase=phase,elapsed_seconds=round(time.monotonic()-started,2),
                updated_at=datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(),**kw)
            write(out/'status.json',state)
            print(json.dumps({'phase':phase,**kw},ensure_ascii=False),flush=True)
    def heartbeat():
        while not done.wait(5):
            with mutex:print(json.dumps({'heartbeat':True,'phase':state.get('phase'),
                'elapsed_seconds':round(time.monotonic()-started,1)},ensure_ascii=False),flush=True)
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
    register()
    env=dict(os.environ)
    for key,value in list(env.items()):
        if 'tjp' in value:env.pop(key)
    try:
        event('loading_checkpoint',checkpoint_index=9999,duration_seconds=args.duration_seconds)
        began=time.perf_counter();policy,profile=load_policy(args.profile,progress=event);load_seconds=time.perf_counter()-began
        import jax
        event('warming_up',load_seconds=load_seconds)
        warm={'state':np.zeros(14,np.float32),'images':{r:np.zeros((480,640,3),np.uint8)
            for r in ('top_rgb','left_wrist_rgb','right_wrist_rgb')},'prompt':PROMPT}
        began=time.perf_counter();prediction=policy.infer(warm);warm_seconds=time.perf_counter()-began
        if np.asarray(prediction['actions']).shape!=(16,14) or not np.isfinite(prediction['actions']).all():
            raise ValueError('预热输出无效')
        del prediction;policy._rng=jax.random.key(20261127)
        event('starting_live_stream',warmup_seconds=warm_seconds,stream_seconds=stream_seconds)
        stream=out/'live'
        command='unset PYTHONPATH; source /opt/ros/humble/setup.bash && source /home/mips/piper_ros/install/setup.bash && exec /usr/bin/python3 '+shlex.quote(str(ROOT/'tools/vla_contract/capture_pi05_live.py'))+' --output-dir '+shlex.quote(str(stream))+' --stream-seconds '+f'{stream_seconds:g}'+' --stream-period-ms 100'
        cap_env=dict(env)
        for key in ('FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):
            cap_env[key]=str(ROOT/'config/collection_fastdds.xml')
        cap_log=(out/'capture.log').open('x');logs.append(cap_log)
        capture=subprocess.Popen(['bash','-c',command],cwd=ROOT,env=cap_env,stdin=subprocess.DEVNULL,
            stdout=cap_log,stderr=subprocess.STDOUT)
        deadline=time.monotonic()+10
        while not (stream/'latest.json').exists():
            if capture.poll() is not None:
                detail=(out/'capture.log').read_text()[-800:].strip()
                raise RuntimeError('真机观测流未启动：'+detail)
            if time.monotonic()>deadline:raise RuntimeError('等待真机观测超时')
            time.sleep(.005)
        ctrl_env=dict(env);ctrl_env['PYTHONPATH']=str(ROOT/'src/piper')+':'+str(ROOT/'tools/vla_contract')
        ctrl_log=(out/'controller.log').open('x');logs.append(ctrl_log)
        controller=subprocess.Popen(['/usr/bin/python3',str(ROOT/'tools/vla_contract/execute_pi05_timed.py'),
            '--output-dir',str(out/'controller'),'--profile',str(args.profile.resolve()),
            '--duration-seconds',str(args.duration_seconds),'--guard-profile',str(args.guard_profile.resolve())],cwd=ROOT,env=ctrl_env,stdin=subprocess.DEVNULL,
            stdout=ctrl_log,stderr=subprocess.STDOUT)
        register();event('checking_robot_feedback')
        deadline=time.monotonic()+10
        while not (out/'controller/ready.json').exists():
            if controller.poll() is not None:raise RuntimeError('CAN 预备检查失败，查看 controller.log')
            if time.monotonic()>deadline:raise RuntimeError('CAN 预备检查超时')
            time.sleep(.005)
        ready=json.loads((out/'controller/ready.json').read_text())
        if ready['guard_sha256']!=guard_sha:raise ValueError('推理与控制器的门禁配置摘要不一致')
        lower,upper=ready['joint_lower_rad'],ready['joint_upper_rad']
        token=ready['token'];profile_sha=hashlib.sha256(args.profile.read_bytes()).hexdigest()
        result_path=out/'controller/result.json'
        last_capture=-1;first_pose_checked=False;motion_deadline=None;stale_since=None
        def next_observation(stop_event):
            nonlocal last_capture,first_pose_checked,stale_since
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
                oldest_monotonic=captured.get('oldest_source_monotonic_ns')
                if oldest_monotonic is not None:
                    source_age_ns=time.monotonic_ns()-oldest_monotonic
                else:
                    source_age_ns=time.time_ns()-captured['oldest_source_timestamp_ns']
                if not 0<=source_age_ns<=180_000_000:
                    if stale_since is None:stale_since=time.monotonic()
                    elif time.monotonic()-stale_since>2.:raise RuntimeError('等待新鲜真机观测超时')
                    time.sleep(.002);continue
                stale_since=None
                if hashlib.sha256(observation_path.read_bytes()).hexdigest()!=latest['observation_sha256']:
                    raise ValueError('真机观测文件摘要不匹配')
                last_capture=latest['sequence']
                with np.load(observation_path,allow_pickle=False) as data:
                    obs={'state':data['state'],'images':{r:data[r] for r in ('top_rgb','left_wrist_rgb','right_wrist_rgb')},
                        'prompt':str(data['prompt'].item())}
                if not first_pose_checked:
                    initial=json.loads((ROOT/'config/pi05_real_initial_pose_17999.json').read_text())
                    if np.max(abs(obs['state'][JOINTS]-np.asarray(initial['state'])[JOINTS]))>np.deg2rad(1):
                        raise ValueError('实际姿态偏离平均初始姿态超过 1°')
                    first_pose_checked=True
                return {'observation':obs,'observation_path':str(observation_path),'captured':captured,
                        'frame_sequence':latest['sequence']}
            return None
        def infer(record):
            nonlocal calls
            began=time.perf_counter();inference_started_ns=time.time_ns()
            prediction=policy.infer(record['observation'])
            inference_finished_ns=time.time_ns();inference_finished_monotonic_ns=time.monotonic_ns()
            inference_ms=(time.perf_counter()-began)*1000
            actions=np.asarray(prediction['actions'],dtype=np.float32)
            if actions.shape!=(16,14) or not np.isfinite(actions).all():raise ValueError('真机推理输出必须为有限的 16×14')
            calls+=1
            # 立即拷到主机内存，避免交接线程读取时与下一次推理共享设备缓冲。
            prediction=dict(prediction,actions=actions.copy())
            return PendingChunk(prediction=prediction,observation=record['observation'],
                observation_path=record['observation_path'],captured=record['captured'],
                frame_sequence=record['frame_sequence'],inference_started_ns=inference_started_ns,
                inference_finished_ns=inference_finished_ns,inference_ms=inference_ms,
                inference_finished_monotonic_ns=inference_finished_monotonic_ns)
        def publish(pending,sequence):
            nonlocal submitted
            if result_path.exists():raise RuntimeError('控制器已结束，不再提交动作块')
            if controller.poll() is not None:raise RuntimeError('控制器已退出，不再提交动作块')
            chunk=out/'chunks'/f'{sequence:06d}';chunk.mkdir()
            actions,observed,path=persist(chunk,pending.prediction,pending.observation['state'],
                {'checkpoint':profile['checkpoint'],'observation':pending.observation_path,
                 'inference_ms':pending.inference_ms,'capture_sequence':pending.frame_sequence},
                guard,guard_sha,lower,upper)
            request={'sequence':sequence,'token':token,'guard_sha256':guard_sha,'checkpoint':profile['checkpoint'],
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
            write(out/'controller/request.json',request);submitted+=1
        def wait_accepted(sequence):
            end=time.monotonic()+.2
            while time.monotonic()<end:
                ack=out/'controller/accepted.json'
                if ack.exists() and json.loads(ack.read_text()).get('sequence')==sequence:return True
                if result_path.exists():return False
                if controller.poll() is not None:return False
                time.sleep(.001)
            return result_path.exists() or controller.poll() is not None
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
            wait_accepted=wait_accepted,should_stop=should_stop)
        event('live_inference_loop',duration_seconds=args.duration_seconds,async_inference=True,
              chunk_transition_seconds=guard.get('chunk_transition_seconds',0.))
        pipeline.start()
        try:handed_off=pipeline.handoff()
        finally:pipeline.stop()
        try:controller.wait(timeout=10)
        except subprocess.TimeoutExpired:pass
        control=json.loads(result_path.read_text())
        result={'passed':bool(control.get('passed')),'status':control['status'],'checkpoint':profile['checkpoint'],
            'error':control.get('error'),'guard':guard,'guard_sha256':guard_sha,'requested_motion_seconds':args.duration_seconds,
            'stream_seconds':stream_seconds,
            'load_seconds':load_seconds,'warmup_seconds':warm_seconds,'async_inference':True,
            'chunk_transition_seconds':guard.get('chunk_transition_seconds',0.),
            'real_observation_inference_calls':calls,'submitted_chunks':submitted,'handed_off_chunks':handed_off,
            'dropped_stale_chunks':pipeline.dropped_stale_chunks,'controller':control,
            'output':str(out),'initial_pose_config':str(ROOT/'config/pi05_real_initial_pose_17999.json')}
        write(out/'result.json',result);event('completed' if result['passed'] else 'stopped',result=str(out/'result.json'),
            motion_cycles=control['motion_cycles'],actual_motion=control.get('actual_motion'),error=control.get('error'))
        return 0 if result['passed'] else 1
    except BaseException as error:
        if pipeline is not None:pipeline.stop()
        stop(controller)
        control_path=out/'controller/result.json'
        control=json.loads(control_path.read_text()) if control_path.exists() else None
        message=str(error)
        if control is not None and control.get('error'):
            message=f'{message}；控制器：{control["error"]}'
        result={'passed':False,'status':'stopped','error_type':type(error).__name__,'error':message,
            'async_inference':True,'real_observation_inference_calls':calls,'submitted_chunks':submitted,
            'dropped_stale_chunks':None if pipeline is None else pipeline.dropped_stale_chunks,'controller':control}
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
