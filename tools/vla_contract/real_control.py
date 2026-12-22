#!/usr/bin/env python3
"""停止本项目的控制/回位进程，并向两条 CAN 总线发送快速急停。"""
import argparse
import json
import os
from pathlib import Path
import signal
import time

ROOT=Path(__file__).resolve().parents[2]
ACTIVE=ROOT/'.offline/real17999/active_run.json'
MARKERS=('tools/vla_contract/execute_pi05_chunk.py','tools/vla_contract/run_pi05_real_once.py',
         'tools/vla_contract/execute_pi05_timed.py','tools/vla_contract/run_pi05_real_timed.py',
         'tools/vla_contract/pi05_return.py','tools/vla_contract/calibrate_pi05_gripper.py',
         'tools/vla_contract/recover_pi05_joint5_limit.py',
         'tools/vla_contract/calibrate_pi05_contact.py',
         'tools/vla_contract/real_control.py')


def stop_owned_processes():
    """Kill the project's own control processes by pid file, never by name."""
    stopped=[]
    if not ACTIVE.exists():return stopped
    try:record=json.loads(ACTIVE.read_text())
    except FileNotFoundError:return stopped
    for key in ('controller_pid','model_pid','handler_pid','initialization_pid'):
        pid=record.get(key)
        if not isinstance(pid,int) or pid<=1 or pid==os.getpid():continue
        try:
            command=Path(f'/proc/{pid}/cmdline').read_bytes().replace(b'\x00',b' ').decode()
            if str(ROOT) not in command or not any(marker in command for marker in MARKERS):
                continue
            os.kill(pid,signal.SIGKILL);stopped.append(pid)
        except (ProcessLookupError,FileNotFoundError):
            pass
    if ACTIVE.exists():ACTIVE.unlink()
    return stopped


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dry-run',action='store_true')
    args=parser.parse_args()
    if args.dry_run:
        print('干跑：停止本项目控制/回位进程后，向 can_left、can_right 发送 '
              '0x150 01 00 00 00 00 00 00 00；不自动恢复。')
        return 0
    stopped=stop_owned_processes()
    import can
    results={};buses={}
    for port in ('can_left','can_right'):
        try:
            buses[port]=can.Bus(interface='socketcan',channel=port,receive_own_messages=False)
        except (OSError,can.CanError) as exc:
            results[port]=f'发送失败：{exc}'
    try:
        for _ in range(3):
            for port,bus in buses.items():
                try:
                    bus.send(can.Message(arbitration_id=0x150,
                                         data=bytes((1,0,0,0,0,0,0,0)),
                                         is_extended_id=False),timeout=.05)
                    if port not in results:
                        results[port]='快速急停帧已发送；尚需以设备实际停止状态确认'
                except (OSError,can.CanError) as exc:
                    results[port]=f'发送失败：{exc}'
            time.sleep(.01)
    finally:
        for bus in buses.values():bus.shutdown()
    record={'mode':'estop','stopped_pids':stopped,'ports':results,
            '说明':'软件急停依赖 CAN 通信；未发送恢复、使能、失能或零点指令。'}
    (ROOT/'.offline/real17999/last_estop.json').write_text(
        json.dumps(record,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(record,ensure_ascii=False,indent=2))
    return 1 if any('失败' in value for value in results.values()) else 0


if __name__=='__main__':raise SystemExit(main())
