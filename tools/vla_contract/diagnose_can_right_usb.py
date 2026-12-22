#!/usr/bin/env python3
"""纯观察右侧USB回传与SocketCAN收包；不重开接口、不发送CAN帧。"""
import argparse
import collections
import datetime
import json
import os
from pathlib import Path
import select
import signal
import socket
import subprocess
import threading
import time
from zoneinfo import ZoneInfo

ROOT=Path('/home/mips/piper_ros')
INTERFACE='can_right'
PORT='1-4:1.0'
SERIAL='004C003B5443570F20393433'
IP='/usr/sbin/ip'


def usb_event(line,bus,device):
    """仅接收目标设备的usbmon文本事件，忽略同USB总线的其他设备。"""
    parts=line.split()
    if len(parts)<5:return None
    address=parts[3].split(':')
    if len(address)!=4 or not address[1].isdigit() or not address[2].isdigit():return None
    if (int(address[1]),int(address[2]))!=(bus,device):return None
    if len(address[0])!=2 or parts[2] not in ('S','C','E'):return None
    size=int(parts[5]) if len(parts)>5 and parts[5].isdigit() else 0
    return {'phase':parts[2],'kind':address[0][0],'direction':address[0][1],
            'endpoint':address[3],'status':parts[4],'bytes':size}


def summarize_usb(counts):
    result=collections.Counter()
    for (phase,kind,direction,status,size),count in counts.items():
        if kind=='B' and direction=='i':
            if phase=='S':result['bulk_in_submitted']+=count
            if phase=='C' and status=='0':
                result['bulk_in_completed_ok']+=count
                if size>0:result['bulk_in_completed_with_payload']+=count
            elif phase in ('C','E') and status not in ('0','-2','-104','-108'):
                result['bulk_in_unexpected_errors']+=count
        if kind=='C' and phase=='C' and status=='0':result['control_completed_ok']+=count
    return dict(result)


def link():
    return json.loads(subprocess.check_output([IP,'-json','-details','-statistics','link','show',INTERFACE],text=True,timeout=5))[0]


def verify_identity(device,serial=SERIAL):
    if device.name!=PORT or (device.parent/'serial').read_text().strip()!=serial:
        raise RuntimeError('右侧接口USB端口或序列号不匹配，拒绝操作')


def receive_frames(receiver,seconds):
    """只接收现有套接字报文，不能发送报文或修改接口。"""
    frames=collections.Counter()
    deadline=time.monotonic()+seconds
    while time.monotonic()<deadline:
        try:raw=receiver.recv(72)
        except socket.timeout:continue
        frames[f'0x{int.from_bytes(raw[:4],"little")&0x1FFFFFFF:03X}']+=1
    return frames


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds',type=float,default=5)
    args=parser.parse_args()
    if not 2<=args.seconds<=20:parser.error('采样时间须为2～20秒')
    if os.geteuid()!=0:parser.error('usbmon需要管理员读取权限，请使用sudo；脚本不发送CAN报文')
    device=(Path('/sys/class/net')/INTERFACE/'device').resolve()
    verify_identity(device)
    before=link();info=before['linkinfo']['info_data']
    if 'UP' not in before['flags'] or info.get('bittiming',{}).get('bitrate')!=1000000 or info.get('ctrlmode'):
        raise RuntimeError('此诊断仅观察已UP、1Mbps、正常模式的接口；软件重置只允许 sudo systemctl restart piper-can-up')
    bus=int((device.parent/'busnum').read_text());number=int((device.parent/'devnum').read_text())
    now=lambda:datetime.datetime.now(ZoneInfo('Asia/Shanghai')).isoformat()
    report={'started_at':now(),'interface':INTERFACE,'usb_port':PORT,'serial':SERIAL,
            'before':before,'can_frames_sent_by_script':0,'motion_commands_sent':0,
            'observation_only':True,'interface_changed_by_script':False,'reset_performed':False,
            '说明':'纯观察现有usbmon与SocketCAN接收，不重开接口、不复位、不操作USB端点、不使能。观察窗口前已提交的USB请求可能没有新事件，不能据此判断未提交请求。'}
    counts=collections.Counter();events=collections.deque(maxlen=256);frames=collections.Counter();errors=[]
    stop=threading.Event();monitor=None;thread=None
    def interrupted(signum,frame):raise KeyboardInterrupt('诊断被中断')
    signal.signal(signal.SIGTERM,interrupted)
    try:
        subprocess.run(['/usr/sbin/modprobe','usbmon'],check=True,capture_output=True,text=True,timeout=5)
        monitor=os.open(f'/sys/kernel/debug/usb/usbmon/{bus}u',os.O_RDONLY|os.O_NONBLOCK)
        def collect():
            tail=''
            try:
                while not stop.is_set():
                    if not select.select([monitor],[],[],.1)[0]:continue
                    try:data=os.read(monitor,65536).decode(errors='replace')
                    except BlockingIOError:continue
                    if not data:continue
                    lines=(tail+data).split('\n');tail=lines.pop()
                    for row in lines:
                        event=usb_event(row,bus,number)
                        if event is None:continue
                        counts[tuple(event[k] for k in ('phase','kind','direction','status','bytes'))]+=1
                        events.append(row[:500])
            except Exception as exc:errors.append(str(exc))
        thread=threading.Thread(target=collect,daemon=True);thread.start()
        with socket.socket(socket.PF_CAN,socket.SOCK_RAW,socket.CAN_RAW) as receiver:
            receiver.bind((INTERFACE,));receiver.settimeout(.1)
            frames=receive_frames(receiver,args.seconds)
        report['status']='diagnostic_completed'
    except BaseException as exc:
        report.update(status='diagnostic_failed',error=f'{type(exc).__name__}: {exc}')
    finally:
        try:
            after=link()
            report['after']=after
            report['interface_unchanged']=after['ifindex']==before['ifindex'] and after['flags']==before['flags']
            report['bittiming_unchanged']=after['linkinfo']['info_data'].get('bittiming')==info.get('bittiming')
            report['ctrlmode_unchanged']=after['linkinfo']['info_data'].get('ctrlmode')==info.get('ctrlmode')
        except Exception as exc:report['observation_error']=str(exc)
        stop.set()
        if thread is not None:thread.join(timeout=2)
        if monitor is not None:os.close(monitor)
    report.update(finished_at=now(),usb_summary=summarize_usb(counts),usb_event_counts={' '.join(map(str,k)):v for k,v in counts.items()},
                  recent_target_usb_events=list(events),monitor_errors=errors,can_received_frames=sum(frames.values()),can_ids=dict(frames))
    if report.get('status')=='diagnostic_completed' and (errors or report.get('observation_error')):
        report['status']='diagnostic_failed'
    output=ROOT/'.offline'/('can_right_usb_diagnostic_'+datetime.datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S')+'.json')
    with output.open('x') as stream:stream.write(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    os.chmod(output,0o644)
    print(json.dumps({'status':report['status'],'can_received_frames':report['can_received_frames'],'usb_summary':report['usb_summary'],
                      'observation_only':True,'reset_performed':False,'interface_unchanged':report.get('interface_unchanged'),
                      'bittiming_unchanged':report.get('bittiming_unchanged'),
                      'error':report.get('error'),'observation_error':report.get('observation_error'),'report':str(output),
                      'motion_commands_sent':0},ensure_ascii=False,indent=2))
    return 0 if report['status']=='diagnostic_completed' else 1


if __name__=='__main__':raise SystemExit(main())
