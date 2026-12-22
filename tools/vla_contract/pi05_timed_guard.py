"""限时测试的数据集门禁；最终目标仍在静态契约与驱动读回限位交集内。"""
import hashlib,json
from pathlib import Path
import numpy as np
from pi05_chunk_guard import (LOWER,UPPER,JOINTS,GRIPPERS,RAW_CLOSED,ActionValidationError,numeric_chunk,
                             execution_actions,validate)
from pi05_action_interpolation import INTERPOLATION_METHODS

ROOT=Path(__file__).resolve().parents[2]
DEFAULT=ROOT/'config/pi05_timed_guard.v4.json'

def dataset_guard_values(statistics,joint_velocity_scale=1.):
    """位置容差使用最大速度乘时间窗口；缩放只作用于关节速度上限，其余派生阈值保持数据集极值。"""
    if statistics.get('schema_version')!='piper_motion_statistics/1':
        raise ValueError('数据集运动统计版本错误')
    if type(joint_velocity_scale) not in (int,float) or not np.isfinite(joint_velocity_scale) or not 0<joint_velocity_scale<=1:
        raise ValueError('关节速度缩放必须位于 0～1')
    period=statistics.get('sampling_period_s')
    names=('joint_velocity_deg_s','gripper_velocity_mm_s','joint_excursion_deg','gripper_excursion_mm')
    maxima=statistics.get('maxima',{})
    values=[period,*[maxima.get(key) for key in names]]
    if any(type(value) not in (int,float) or not np.isfinite(value) or value<=0 for value in values):
        raise ValueError('数据集运动统计必须包含有限正数')
    if period>1:raise ValueError('数据集采样间隔超过 1 秒')
    return {**{key:maxima[key] for key in names},
        'joint_velocity_deg_s':maxima['joint_velocity_deg_s']*joint_velocity_scale,
        'projection_margin_deg':maxima['joint_velocity_deg_s']*period,
        'gripper_projection_margin_mm':maxima['gripper_velocity_mm_s']*period,
        'state_deviation_deg':maxima['joint_velocity_deg_s']*.4,
        'tracking_deviation_deg':maxima['joint_velocity_deg_s']*.08}

def load_guard(path=DEFAULT):
    path=Path(path).resolve()
    if not path.is_relative_to(ROOT):raise ValueError('限时门禁配置超出项目目录')
    content=path.read_bytes();guard=json.loads(content)
    version=guard.get('schema_version')
    if version=='piper_timed_guard/2':
        if 'gripper_projection_margin_mm' in guard or 'tracking_deviation_deg' in guard:
            raise ValueError('数据集派生门禁必须使用 v3 或 v4 配置及绑定统计')
        ceilings={'joint_velocity_deg_s':10.,'joint_excursion_deg':15.,
                  'gripper_velocity_mm_s':10.,'gripper_excursion_mm':10.,
                  'projection_margin_deg':3.,'state_deviation_deg':3.}
        for key,ceiling in ceilings.items():
            value=guard.get(key)
            if type(value) not in (int,float) or not np.isfinite(value) or not 0<value<=ceiling:
                raise ValueError(f'限时门禁 {key} 必须大于 0 且不超过 {ceiling}')
    elif version=='piper_timed_guard/3':
        source=guard['motion_statistics']
        stats_path=(ROOT/source['path']).resolve()
        if not stats_path.is_relative_to(ROOT/'config'):raise ValueError('数据集运动统计必须位于 config 内')
        stats_bytes=stats_path.read_bytes()
        if hashlib.sha256(stats_bytes).hexdigest()!=source['sha256']:raise ValueError('数据集运动统计摘要不匹配')
        for key,expected in dataset_guard_values(json.loads(stats_bytes)).items():
            if type(guard.get(key)) not in (int,float) or guard[key]!=expected:
                raise ValueError(f'限时门禁 {key} 与绑定的数据集统计不一致')
    elif version=='piper_timed_guard/4':
        scale=guard.get('joint_velocity_scale')
        if type(scale) not in (int,float) or not np.isfinite(scale) or not 0<scale<=1:
            raise ValueError('v4 关节速度缩放必须位于 0～1')
        transition=guard.get('chunk_transition_seconds')
        if type(transition) not in (int,float) or not np.isfinite(transition) or not 0<transition<=.5:
            raise ValueError('v4 跨动作块过渡时间必须大于 0 且不超过 0.5 秒')
        for key in ('command_limit_margin_deg','feedback_limit_tolerance_deg'):
            value=guard.get(key)
            if type(value) not in (int,float) or not np.isfinite(value) or not 0<=value<=.5:
                raise ValueError(f'v4 {key} 必须位于 0～0.5°')
        margins=guard.get('joint_limit_margins_deg')
        if margins is not None:
            base=guard['command_limit_margin_deg']
            if (not isinstance(margins,list) or len(margins)!=6 or
                    any(type(v) not in (int,float) or not np.isfinite(v) or not base<=v<=5 for v in margins)):
                raise ValueError('v4 joint_limit_margins_deg 必须为六个不小于基本余量且不超过 5° 的有限数值')
        tolerances=guard.get('joint_feedback_limit_tolerances_deg')
        if tolerances is not None:
            base=guard['feedback_limit_tolerance_deg']
            if (not isinstance(tolerances,list) or len(tolerances)!=6 or
                    any(type(v) not in (int,float) or not np.isfinite(v) or not base<=v<=3 for v in tolerances)):
                raise ValueError('v4 joint_feedback_limit_tolerances_deg 必须为六个不小于基本容差且不超过 3° 的有限数值')
        source=guard['motion_statistics']
        stats_path=(ROOT/source['path']).resolve()
        if not stats_path.is_relative_to(ROOT/'config'):raise ValueError('数据集运动统计必须位于 config 内')
        stats_bytes=stats_path.read_bytes()
        if hashlib.sha256(stats_bytes).hexdigest()!=source['sha256']:raise ValueError('数据集运动统计摘要不匹配')
        for key,expected in dataset_guard_values(json.loads(stats_bytes),scale).items():
            if type(guard.get(key)) not in (int,float) or guard[key]!=expected:
                raise ValueError(f'限时门禁 {key} 与绑定的数据集统计不一致')
    else:raise ValueError('限时门禁配置版本错误')
    if guard.get('joint_interpolation','linear') not in INTERPOLATION_METHODS:
        raise ValueError('未知关节插值方式')
    return guard,hashlib.sha256(content).hexdigest()

def state_deviation_limit_deg(guard,source_age_s):
    if guard['schema_version']=='piper_timed_guard/2':return guard['state_deviation_deg']
    if not np.isfinite(source_age_s) or not 0<=source_age_s<=.4:
        raise ValueError('观测年龄必须位于 0～400 ms')
    return min(guard['state_deviation_deg'],guard['joint_velocity_deg_s']*source_age_s)

def effective_limits(driver_lower,driver_upper):
    lower=np.asarray(driver_lower,dtype=float);upper=np.asarray(driver_upper,dtype=float)
    if lower.shape!=(12,) or upper.shape!=(12,) or not np.isfinite(lower).all() or not np.isfinite(upper).all():
        raise ValueError('必须提供驱动读回的双臂 12 维有限限位')
    lower=np.maximum(lower,np.tile(LOWER,2));upper=np.minimum(upper,np.tile(UPPER,2))
    if np.any(lower>upper):raise ValueError('静态契约与驱动限位没有有效交集')
    return lower,upper

def project(raw,state,driver_lower,driver_upper,margin_deg,mode='bimanual',*,gripper_margin_mm=None):
    if not np.isfinite(margin_deg) or margin_deg<=0:raise ValueError('关节越界投影容差须为有限正数')
    if gripper_margin_mm is None and margin_deg>3:raise ValueError('旧版关节越界投影容差不得超过 3°')
    if gripper_margin_mm is not None and (not np.isfinite(gripper_margin_mm) or gripper_margin_mm<=0):
        raise ValueError('夹爪越界投影容差须为有限正数，单位 mm')
    raw,state=numeric_chunk(raw,state)
    effective=execution_actions(raw,state,mode)
    lower,upper=effective_limits(driver_lower,driver_upper)
    values=effective[:,JOINTS]
    bounded=np.clip(values,lower,upper)
    corrections=[]
    for step,dimension in np.argwhere(values!=bounded):
        arm='left' if dimension<6 else 'right';joint=dimension%6+1
        corrections.append({'kind':'joint_limit_projection','arm':arm,'joint':f'joint{joint}',
            'step_index':int(step),'step_number':int(step)+1,'raw_target_deg':float(np.rad2deg(values[step,dimension])),
            'projected_target_deg':float(np.rad2deg(bounded[step,dimension])),
            'correction_deg':float(np.rad2deg(abs(values[step,dimension]-bounded[step,dimension])))})
    fatal=[r for r in corrections if r['correction_deg']>margin_deg+1e-10]
    if fatal:raise ActionValidationError(f'原始预测偏离驱动限位超过 {margin_deg:g}°，拒绝整块动作（共 {len(fatal)} 项）',fatal)
    effective[:,JOINTS]=bounded
    if gripper_margin_mm is not None:
        values=effective[:,GRIPPERS]
        bounded=np.clip(values,RAW_CLOSED,RAW_CLOSED+.1)
        gripper_corrections=[]
        for step,arm_index in np.argwhere(values!=bounded):
            gripper_corrections.append({'kind':'gripper_limit_projection','arm':('left','right')[arm_index],
                'step_index':int(step),'step_number':int(step)+1,
                'raw_target_mm':float(values[step,arm_index]*1000),
                'projected_target_mm':float(bounded[step,arm_index]*1000),
                'correction_mm':float(abs(values[step,arm_index]-bounded[step,arm_index])*1000)})
        fatal=[r for r in gripper_corrections if r['correction_mm']>gripper_margin_mm+1e-10]
        if fatal:raise ActionValidationError(f'原始夹爪预测偏离可指令范围超过 {gripper_margin_mm:g} mm，拒绝整块动作（共 {len(fatal)} 项）',fatal)
        effective[:,GRIPPERS]=bounded
        corrections.extend(gripper_corrections)
    validate(effective,state)
    return effective,state,corrections

def validate_packet(raw,effective,state,driver_lower,driver_upper,margin_deg,mode='bimanual',*,gripper_margin_mm=None):
    expected,state,corrections=project(raw,state,driver_lower,driver_upper,margin_deg,mode,gripper_margin_mm=gripper_margin_mm)
    actual,_=numeric_chunk(effective,state)
    if not np.array_equal(actual,expected):raise ValueError('执行目标与驱动限位投影结果不一致')
    return actual,state,corrections

def publish_request_if_fresh(path,request,*,is_fresh):
    """临时文件写完后再检查时效；过期请求不能替换执行器正在读取的请求。"""
    path=Path(path);temporary=path.with_suffix('.tmp.json')
    temporary.write_text(json.dumps(request,ensure_ascii=False,indent=2)+'\n')
    if not is_fresh():
        temporary.unlink()
        return False
    temporary.replace(path)
    return True


def persist(out,prediction,observed,metadata,guard,guard_sha,driver_lower,driver_upper):
    out=Path(out);raw=np.asarray(prediction['actions'],dtype=np.float32)
    def write(name,value):(out/name).write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n')
    with (out/'raw_actions.npz').open('xb') as stream:np.savez(stream,actions=raw,observed_state=observed)
    try:effective,state,corrections=project(raw,observed,driver_lower,driver_upper,guard['projection_margin_deg'],
                                         gripper_margin_mm=guard.get('gripper_projection_margin_mm'))
    except (ValueError,ActionValidationError) as error:
        write('action_rejection.json',{'status':'action_rejected','error':str(error),
            'violations':getattr(error,'details',[]),'motion_request_submitted':False,**metadata})
        raise
    path=out/'actions.npz'
    with path.open('xb') as stream:np.savez(stream,actions=effective,raw_actions=raw,observed_state=state,
        execution_mode=np.asarray('bimanual'),guard_sha256=np.asarray(guard_sha))
    write('action_processing.json',{'说明':'保留原始预测；将门禁许可范围内的关节及夹爪越界目标投影回可指令边界。',
        'guard_sha256':guard_sha,'projection_count':len(corrections),'projections':corrections,**metadata})
    return effective,state,path
