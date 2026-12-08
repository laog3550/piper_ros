#!/usr/bin/env python3
"""将训练进度同步到流程状态；不修改训练进程、权重或原始进度。"""
import argparse
import fcntl
import json
from pathlib import Path
import os
import tempfile
import time

PROGRESS_FIELDS=('global_step','new_updates','target_new_updates','loss','elapsed_seconds')
STATUS_FIELDS=(*PROGRESS_FIELDS,'target_global_step','new_updates_percent',
               'training_status','progress_updated_at_unix_ns','progress_file')


def running(pid):
    if not isinstance(pid,int):return False
    try:
        stat=Path(f'/proc/{pid}/stat').read_text()
        return stat[stat.rfind(')')+2:].split()[0]!='Z'
    except (FileNotFoundError,ProcessLookupError):return False


def sync_once(job_path,progress_path):
    """保留流程字段，仅合并与本次训练 PID 对应的进度。"""
    job_path=Path(job_path);progress_path=Path(progress_path)
    try:
        progress=json.loads(progress_path.read_text())
        job=json.loads(job_path.read_text())
    except FileNotFoundError:return False
    if progress.get('pid')!=job.get('training_pid') or progress.get('pid') is None:return False
    fields={key:progress[key] for key in PROGRESS_FIELDS if key in progress}
    fields.update(training_status=progress.get('status'),progress_file=str(progress_path),
        progress_updated_at_unix_ns=progress_path.stat().st_mtime_ns)
    if all(type(progress.get(k)) is int for k in ('global_step','new_updates','target_new_updates')):
        fields['target_global_step']=progress['global_step']-progress['new_updates']+progress['target_new_updates']
        if progress['target_new_updates']>0:
            fields['new_updates_percent']=round(progress['new_updates']/progress['target_new_updates']*100,2)
    # 再读一次保留父流程刚写入的结束状态、错误和检查点信息。
    current=json.loads(job_path.read_text())
    if current.get('training_pid')!=progress['pid']:return False
    previous=dict(current)
    if (not running(current.get('pipeline_pid')) and not running(progress['pid'])
            and progress.get('status') in ('completed','failed')):
        current['phase']=progress['status']
        for key in ('final_checkpoint','error'):
            if key in progress:current[key]=progress[key]
    if current==previous and all(current.get(key)==value for key,value in fields.items()):return False
    current.update(fields,updated_at_unix_ns=time.time_ns())
    temporary=None
    try:
        with tempfile.NamedTemporaryFile('w',dir=job_path.parent,prefix=job_path.name+'.progress.',
                                         suffix='.tmp',delete=False) as stream:
            temporary=Path(stream.name)
            stream.write(json.dumps(current,ensure_ascii=False,indent=2)+'\n')
        temporary.replace(job_path)
    finally:
        if temporary is not None:temporary.unlink(missing_ok=True)
    return True


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--job-status',type=Path,required=True)
    parser.add_argument('--progress',type=Path,required=True)
    parser.add_argument('--interval',type=float,default=2.)
    args=parser.parse_args()
    if not 0<args.interval<=60:parser.error('同步间隔须为0～60秒之间的正数')
    lock_path=args.job_status.with_suffix('.progress.lock')
    with lock_path.open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        while True:
            sync_once(args.job_status,args.progress)
            state=json.loads(args.job_status.read_text())
            if state.get('phase') in ('completed','failed'):break
            if not running(state.get('pipeline_pid')) and not running(state.get('training_pid')):break
            time.sleep(args.interval)


if __name__=='__main__':main()
