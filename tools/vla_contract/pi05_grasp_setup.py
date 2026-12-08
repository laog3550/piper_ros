"""实际部位接触标定与放置释放证据的离线核验；不连接机械臂。"""
import argparse
import json
import math
from pathlib import Path

import numpy as np

from observe_pi05_grasp_site import load_capture, digest
from pi05_gripper_contact import load_profile

SCHEMA='piper_grasp_site_verification/3'


def proof(path):
    path=Path(path).resolve()
    return {'path':str(path),'sha256':digest(path)}


def bound_path(ref):
    path=Path(ref['path'])
    if not path.is_absolute() or digest(path)!=ref['sha256']:
        raise ValueError('现场核验来源摘要不一致')
    return path


def derive_release(before, after, contact, cfg):
    side=cfg['side'];site=cfg['site_id'];target=cfg['required_target_nm']
    if not site or before['site_id']!=site or after['site_id']!=site or before['side']!=side or after['side']!=side:
        raise ValueError('释放前后记录的侧或现场标识不一致')
    if cfg.get('release_mode')!='air_drop_into_box':
        raise ValueError('本任务应核验盒口上方空中开爪下落，不能替换成支撑后放置')
    if cfg.get('release_pose_over_box_confirmed') is not True or cfg.get('object_landed_in_container_confirmed') is not True:
        raise ValueError('空中释放核验需要确认释放前物体悬空位于盒口上方，开爪后落入盒内')
    gate=cfg.get('release_gate','joint_region')
    if gate not in ('model_intent','joint_region'):raise ValueError('释放门槛类型无效')
    if gate=='joint_region':
        margin=cfg['zone_margin_deg'];opening_delta=cfg['release_opening_delta_mm']
        if (type(margin) not in (int,float) or not math.isfinite(margin) or not .1<=margin<=2.
                or type(opening_delta) not in (int,float) or not math.isfinite(opening_delta) or not .5<=opening_delta<=20.):
            raise ValueError('实际释放区域余量须为0.1～2°，开口增量须为0.5～20mm')
    v=contact['sides'][side];sign=v['closing_sign']
    if (type(target) not in (int,float) or not math.isfinite(target)
            or not v['contact_delta_nm']<=sign*(target-v['baseline_effort_nm'])<=v['max_effort_delta_nm']+1e-9):
        raise ValueError('实际接触标定尚未覆盖本次模型夹持目标')
    source=json.loads(bound_path(contact['evidence'][side]).read_text())
    if source['parameters'].get('site_id')!=site:
        raise ValueError('接触标定不是本次实际抓取部位的记录')
    a,b=before['summary'],after['summary']
    if (not a['healthy'] or not b['healthy'] or min(a['duration_seconds'],b['duration_seconds'])<.5
            or a['opening_span_mm']>.2):
        raise ValueError('需要健康的新鲜反馈，以及释放前稳定的夹持开口')
    if gate=='joint_region' and (max(a['joints_span_deg']+b['joints_span_deg'])>.5 or b['opening_span_mm']>.2):
        raise ValueError('关节区域模式要求释放前后关节及开口稳定')
    gap=(b['first_wall_ns']-a['last_wall_ns'])/1e9
    if not 0<gap<=600:
        raise ValueError('释放前后采样顺序不正确或间隔超过10分钟')
    qa,qb=np.array(a['joints_median_deg']),np.array(b['joints_median_deg'])
    if gate=='joint_region' and np.any(np.abs(qb-qa)+np.array(b['joints_span_deg'])/2>margin):
        raise ValueError('释放后姿态已离开本次空中释放位置，不能合成释放区域')
    before_load=sign*(a['effort_median_nm']-v['baseline_effort_nm'])
    after_load=sign*(b['effort_median_nm']-v['baseline_effort_nm'])
    if before_load<v['contact_delta_nm'] or after_load+b['effort_span_nm']/2>=v['contact_delta_nm']:
        raise ValueError('释放前须确认接触负载，释放后须确认负载消退')
    if gate=='joint_region' and b['opening_median_mm']-a['opening_median_mm']<opening_delta:
        raise ValueError('释放后实际开口增量不足')
    result={'actual_opening_delta_mm':b['opening_median_mm']-a['opening_median_mm'],
            'before_closed_effort_delta_nm':before_load,'after_closed_effort_delta_nm':after_load,
            'max_pose_drift_deg':float(np.max(np.abs(qb-qa))),
            'perception_verified':False,
            '说明':('仅核验夹持负载消退和操作员确认的空中落盒结果；关节姿态、最终开口及开口差不作为成功条件，不代表自动视觉识别。'
                  if gate=='model_intent' else 'CAN核验空中释放姿态、开口及负载变化；释放前悬空对准盒口、开爪后物体落入盒内由操作员确认，不要求物体先有支撑，不代表自动视觉识别。')}
    if gate=='joint_region':
        result['release_joint_bounds_rad']={'lower':np.deg2rad(qa-margin).tolist(),'upper':np.deg2rad(qa+margin).tolist()}
    return result


def verify_record(record):
    if record.get('schema_version') not in (SCHEMA,'piper_grasp_site_verification/2') or record.get('status')!='verified':
        raise ValueError('需要完整的实际部位及释放核验记录')
    if record['schema_version'].endswith('/2') and record['parameters'].get('release_gate','joint_region')!='joint_region':
        raise ValueError('旧现场核验版本不能改变释放门槛类型')
    contact_path=bound_path(record['contact_profile']);contact,sha=load_profile(contact_path)
    before=load_capture(bound_path(record['before']));after=load_capture(bound_path(record['after']))
    expected=derive_release(before,after,contact,record['parameters'])
    if record['verification']!=expected:
        raise ValueError('释放区域或核验结果与现场原始证据不一致')
    return record,contact,sha


def validate_flow_evidence(settings,contact_sha):
    """新生成的现场配置每次加载都复算来源；保留旧测试与配置格式的兼容性。"""
    ref=settings.get('site_verification')
    if ref is None:
        if settings.get('require_site_verification') is True:
            raise ValueError('抓取流程缺少实际部位及释放核验证据')
        return
    record,_,sha=verify_record(json.loads(bound_path(ref).read_text()))
    cfg=record['parameters']
    gate=cfg.get('release_gate','joint_region')
    if (sha!=contact_sha or settings['side']!=cfg['side']
            or settings.get('site_id')!=cfg['site_id']
            or settings.get('release_mode')!=cfg['release_mode']
            or settings.get('release_gate','joint_region')!=gate):
        raise ValueError('抓取流程与实际部位或释放区域证据不一致')
    if gate=='joint_region' and (settings['release_joint_bounds_rad']!=record['verification']['release_joint_bounds_rad']
                               or settings['release_opening_delta_mm']!=cfg['release_opening_delta_mm']):
        raise ValueError('抓取流程与释放区域证据不一致')


def write_new(path, value):
    with Path(path).open('x') as stream:stream.write(json.dumps(value,ensure_ascii=False,indent=2)+'\n')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest='action',required=True)
    verify=sub.add_parser('verify-release',help='核验现场释放前后只读记录')
    for name in ('before','after','contact-profile','output'):verify.add_argument('--'+name,type=Path,required=True)
    verify.add_argument('--side',choices=('left','right'),default='left')
    verify.add_argument('--site-id',required=True)
    verify.add_argument('--required-target-nm',type=float,default=-1.04)
    verify.add_argument('--zone-margin-deg',type=float,default=2.)
    verify.add_argument('--release-opening-delta-mm',type=float,default=3.)
    verify.add_argument('--release-gate',choices=('model_intent','joint_region'),default='model_intent',help='默认只核验夹爪及落盒结果；joint_region保留原关节区域模式')
    verify.add_argument('--release-pose-over-box',action='store_true',help='确认物体在盒口上方悬空，尚未开爪')
    verify.add_argument('--object-landed-in-container',action='store_true',help='确认空中开爪后物体落入盒内')
    build=sub.add_parser('build-flow',help='由通过的现场核验生成新配置，不覆盖旧文件')
    for name in ('verification','template','output'):build.add_argument('--'+name,type=Path,required=True)
    args=parser.parse_args()
    try:
        if args.action=='verify-release':
            contact,sha=load_profile(args.contact_profile)
            cfg={'side':args.side,'site_id':args.site_id,'required_target_nm':args.required_target_nm,
                 'release_gate':args.release_gate,
                 'release_mode':'air_drop_into_box','release_pose_over_box_confirmed':args.release_pose_over_box,
                 'object_landed_in_container_confirmed':args.object_landed_in_container}
            if args.release_gate=='joint_region':
                cfg.update(zone_margin_deg=args.zone_margin_deg,release_opening_delta_mm=args.release_opening_delta_mm)
            result={'schema_version':SCHEMA,'status':'verified','parameters':cfg,
                    'before':proof(args.before),'after':proof(args.after),'contact_profile':proof(args.contact_profile),
                    'verification':derive_release(load_capture(args.before),load_capture(args.after),contact,cfg)}
        else:
            record,contact,sha=verify_record(json.loads(args.verification.read_text()))
            cfg=record['parameters'];result=json.loads(args.template.read_text())
            result.update(reviewed=True,side=cfg['side'],site_id=cfg['site_id'],require_site_verification=True,
                          release_mode=cfg['release_mode'],
                          site_verification=proof(args.verification),contact_profile_sha256=sha,
                          release_gate=cfg.get('release_gate','joint_region'))
            if result['release_gate']=='joint_region':
                result.update(release_joint_bounds_rad=record['verification']['release_joint_bounds_rad'],
                              release_opening_delta_mm=cfg['release_opening_delta_mm'])
            else:
                for key in ('release_joint_bounds_rad','release_opening_delta_mm','deployment_readiness','site_release_verified'):
                    result.pop(key,None)
            result.pop('release_zone_evidence',None)
            result['说明']=('以夹爪稳定搬运和模型开爪意图管理首次抓取；现场空中落盒已人工确认，不要求示教关节姿态或固定释放开口。开爪时机及落点由原模型决定，不代表自动视觉落盒判定。'
                           if result['release_gate']=='model_intent' else '绑定实际部位接触标定与空中释放前后记录，使用已核验的局部关节释放区域。')
            from pi05_grasp_flow import validate_settings
            validate_settings(result,contact);validate_flow_evidence(result,sha)
        write_new(args.output,result)
        print(json.dumps({'output':str(args.output.resolve()),'status':'verified','robot_commands':0},ensure_ascii=False))
    except (ValueError,OSError,KeyError,TypeError) as exc:parser.error(str(exc))
    return 0


if __name__=='__main__':raise SystemExit(main())
