"""复核硬质参考物的重复静态响应；原失败记录保持不变，不导入CAN。"""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np

SCHEMA='piper_repeatable_contact_calibration/1'
FIXED_OPENING_ERROR='ValueError: 接触期间物体或开口仍明显移动，不接受为固定接触标定'


def proof(path):
    path=Path(path).resolve()
    return {'path':str(path),'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}


def checked(ref):
    path=Path(ref['path'])
    if not path.is_absolute() or proof(path)['sha256']!=ref['sha256']:
        raise ValueError('重复响应原始来源摘要不一致')
    return path


def compare(records):
    if len(records)!=2:raise ValueError('重复响应核验必须恰有两次独立采样')
    curves=[]
    for r in records:
        if (r.get('schema_version')!='piper_contact_calibration/1'
                or not r.get('start_clear_confirmed') or not r.get('fixed_object_confirmed')
                or not (r.get('status')=='contact_sampling_completed'
                        or (r.get('status')=='stopped' and r.get('error')==FIXED_OPENING_ERROR))):
            raise ValueError('仅能复核完整采样，不能使用超限、超时、故障或被中断的记录')
        cfg=r['parameters'];stages=r['stages']
        if cfg.get('hard_reference_object') is not True or not cfg.get('site_id') or cfg.get('target_measured_effort_nm') is None:
            raise ValueError('重复静态响应只用于明确部位的硬质参考物目标覆盖采样')
        for s in stages:
            for key in ('position_median_mm','position_span_mm','effort_median_nm','effort_span_nm','command_mm'):
                if type(s.get(key)) not in (int,float) or not math.isfinite(s[key]):raise ValueError('保持点数值无效')
            if not 0<=s['position_span_mm']<=.2 or not 0<=s['effort_span_nm']<=.1:
                raise ValueError('同一负载保持点内部不稳定，不接受重复响应标定')
        base=stages[0]['effort_median_nm'];sign=cfg['closing_sign']
        contact=[s for s in stages[1:] if sign*(s['effort_median_nm']-base)>=cfg['contact_delta_nm']]
        if len(contact)<3:raise ValueError('重复采样接触点不足')
        for a,b in zip(contact,contact[1:]):
            shrink=a['position_median_mm']-b['position_median_mm']
            if shrink<-.101 or shrink>a['command_mm']-b['command_mm']+.101:
                raise ValueError('接触开口变化与小步闭合不一致，不能作为静态顺应响应')
        curves.append(sorted(contact,key=lambda s:s['command_mm']))
    for key in ('side','closing_sign','site_id','command_effort_nm','speed_mm_s','target_measured_effort_nm','max_measured_effort_nm'):
        if records[0]['parameters'][key]!=records[1]['parameters'][key]:raise ValueError('两次采样对象、部位或控制范围不一致')
    lo=max(c[0]['command_mm'] for c in curves);hi=min(c[-1]['command_mm'] for c in curves)
    if hi-lo<.4:raise ValueError('两次接触采样公共指令范围不足0.4mm')
    grid=np.linspace(lo,hi,101);result={'common_command_range_mm':[lo,hi],'comparison_points':101}
    for key,limit in (('position_median_mm',.2),('effort_median_nm',.08)):
        vals=[np.interp(grid,[s['command_mm'] for s in c],[s[key] for s in c]) for c in curves]
        error=float(np.max(np.abs(vals[0]-vals[1])))
        if error>limit+1e-9:raise ValueError('同一指令下重复响应差异过大：'+key)
        result[key+'_repeat_max_error']=error
    result['within_stage_max_opening_span_mm']=max(s['position_span_mm'] for r in records for s in r['stages'])
    result['within_stage_max_effort_span_nm']=max(s['effort_span_nm'] for r in records for s in r['stages'])
    return result


def verify_repeatable_record(record):
    if (record.get('schema_version')!=SCHEMA or record.get('status')!='repeatable_static_response_verified'
            or record.get('fixed_object_confirmed') is not True or record.get('visual_no_gross_motion_reviewed') is not True):
        raise ValueError('重复静态响应缺少实际限位及视频复核')
    sources=record['source_records']
    if len(sources)!=2 or checked(sources[0]['result'])==checked(sources[1]['result']):
        raise ValueError('需要两次不同的原始采样')
    records=[]
    for source in sources:
        r=json.loads(checked(source['result']).read_text())
        side=r['parameters']['side'];raw=checked(source['raw_frames'])
        if raw!=Path(source['result']['path']).parent/side/'frames.jsonl':raise ValueError('原始CAN与采样来源不一致')
        tx=0;peak=0.
        for line in raw.read_text().splitlines():
            f=json.loads(line);b=bytes.fromhex(f['data'])
            if f.get('direction')=='tx':
                tx+=1
                if f['id']!=0x159 or len(b)!=8 or b[6:]!=bytes((1,0)):raise ValueError('采样包含非夹爪指令')
            elif f['id']==0x2A8:
                if len(b)!=8:raise ValueError('夹爪反馈长度不符')
                peak=max(peak,abs(int.from_bytes(b[4:6],'big',signed=True)/1000))
        if tx!=r['robot_commands'] or peak>r['parameters']['max_measured_effort_nm']+1e-9:
            raise ValueError('采样指令数量或原始实测力矩范围不一致')
        stage_refs=source['stage_samples']
        if len(stage_refs)!=len(r['stages']):raise ValueError('缺少逐阶段原始采样')
        stage_times=[]
        for index,(stage,ref) in enumerate(zip(r['stages'],stage_refs)):
            path=checked(ref)
            if path!=Path(source['result']['path']).parent/f'stage_{index:03d}.json':raise ValueError('阶段采样来源不一致')
            samples=json.loads(path.read_text());n=stage['samples']
            if type(n) is not int or n<40 or len(samples)<n:raise ValueError('阶段稳态采样不足')
            tail=samples[-n:]
            for field,median,span in (('position_mm','position_median_mm','position_span_mm'),('effort_nm','effort_median_nm','effort_span_nm')):
                values=np.array([s[field] for s in tail],dtype=float)
                if not np.isfinite(values).all() or abs(float(np.median(values))-stage[median])>1e-9 or abs(float(np.ptp(values))-stage[span])>1e-9:
                    raise ValueError('保持点摘要与逐阶段原始采样不一致')
            stage_times.extend(s['t'] for s in samples)
        r['_sample_time_range']=[min(stage_times),max(stage_times)]
        records.append(r)
    video=record['video_evidence']
    vr=json.loads(checked(video['result']).read_text())
    checked(video['timestamps'])
    for ref in video['videos']:checked(ref)
    if vr.get('robot_commands')!=0 or vr.get('errors') or min(vr['frames'].values())<10:
        raise ValueError('复核视频不完整')
    times=[json.loads(line) for line in Path(video['timestamps']['path']).read_text().splitlines()]
    for role in ('left_wrist','top'):
        stamps=sorted(t['received_monotonic_ns']/1e9 for t in times if t['role']==role)
        begin,end=records[1]['_sample_time_range']
        if not stamps or stamps[0]>begin or stamps[-1]<end or max(np.diff(stamps),default=0)>.4:
            raise ValueError('视频未连续覆盖本次采样过程')
    expected=compare(records)
    actual=record.get('comparison',{})
    if (set(actual)!=set(expected) or any(not np.allclose(actual[k],v,rtol=0,atol=1e-9) for k,v in expected.items())
            or record.get('parameters')!=records[1]['parameters']):
        raise ValueError('重复响应摘要与来源不一致')
    # 保留全部原窗口、负载、速度、修正限幅；只区分跨负载静态变化与同点内漂移。
    from pi05_gripper_contact import _derive_values
    for r in records:_derive_values(r['parameters'],r['stages'],load_dependent=True)
    return records[1]


def response_curve(record):
    """调用方先复核完整来源；只导出严格递增负载包络，不外推。"""
    primary=json.loads(checked(record['source_records'][1]['result']).read_text())
    cfg=primary['parameters'];sign=cfg['closing_sign'];base=primary['stages'][0]['effort_median_nm']
    curve=[];peak=-math.inf
    for s in primary['stages'][1:]:
        load=sign*s['effort_median_nm']
        if sign*(s['effort_median_nm']-base)>=cfg['contact_delta_nm'] and load>peak:
            curve.append({'command_mm':s['command_mm'],'effort_nm':s['effort_median_nm'],
                          'opening_mm':s['position_median_mm']});peak=load
    return curve


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--sources',nargs=2,type=Path,required=True)
    p.add_argument('--video-dir',type=Path,required=True)
    p.add_argument('--fixed-object-confirmed',action='store_true')
    p.add_argument('--visual-no-gross-motion-reviewed',action='store_true')
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--profile-output',type=Path,required=True)
    a=p.parse_args()
    try:
        if a.output.exists() or a.profile_output.exists():raise ValueError('输出必须为新文件')
        records=[json.loads(path.read_text()) for path in a.sources]
        r={'schema_version':SCHEMA,'status':'repeatable_static_response_verified',
           'fixed_object_confirmed':a.fixed_object_confirmed,'visual_no_gross_motion_reviewed':a.visual_no_gross_motion_reviewed,
           'parameters':records[1]['parameters'],
           'source_records':[{'result':proof(path),'raw_frames':proof(path.resolve().parent/record['parameters']['side']/'frames.jsonl'),
                              'stage_samples':[proof(path.resolve().parent/f'stage_{i:03d}.json') for i in range(len(record['stages']))]}
                             for path,record in zip(a.sources,records)],
           'video_evidence':{'result':proof(a.video_dir/'result.json'),'timestamps':proof(a.video_dir/'timestamps.jsonl'),
                             'videos':[proof(a.video_dir/(role+'.avi')) for role in ('left_wrist','right_wrist','top')]},
           'comparison':compare(records),'geometry_verified':False,'grasp_success_verified':False,
           'review_method':'操作员确认限位与间隙；多阶段视频画面复核未见明显位移，不能排除微小滑移或证明几何精度。',
           '说明':'原始两次采样因跨负载开口跨度被旧判据拒绝，状态原样保留。本记录另按保持点稳定、跨次重复性和限位/视频复核验收。允许已测的负载相关开口变化，不证明几何精度或无微小滑移；运行时仍逐周期确认稳定。'}
        verify_repeatable_record(r)
        a.output.write_text(json.dumps(r,ensure_ascii=False,indent=2)+'\n')
        from pi05_gripper_contact import make_profile
        profile=make_profile(a.output)
        profile['说明']='硬质假香蕉实际部位的重复静态负载响应标定，来源与视频均绑定摘要；不证明物体识别、几何精度或抓取成功。'
        with a.profile_output.open('x') as f:f.write(json.dumps(profile,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps({'calibration':str(a.output.resolve()),'profile':str(a.profile_output.resolve()),'robot_commands':0},ensure_ascii=False))
    except (ValueError,OSError,KeyError,TypeError) as exc:p.error(str(exc))


if __name__=='__main__':main()
