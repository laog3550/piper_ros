"""单动作块试运行的纯数值限幅与时效检查；不连接 ROS 或 CAN。"""
import numpy as np


JOINTS=np.array([0,1,2,3,4,5,7,8,9,10,11,12])
GRIPPERS=np.array([6,13])
LOWER=np.array([-150,-2,-170,-100,-70,-180],dtype=float)*np.pi/180
UPPER=np.array([150,180,2,100,70,180],dtype=float)*np.pi/180
RAW_CLOSED=np.array([-.0018,-.0011])
EXECUTION_MODES=('bimanual','left_hold_right')


class ActionValidationError(ValueError):
    """保留动作越界的关节、步骤及单位，供拒绝报告使用。"""
    def __init__(self,message,details):
        super().__init__(message)
        self.details=details


def numeric_chunk(actions,state):
    actions,state=np.asarray(actions,dtype=float),np.asarray(state,dtype=float)
    if actions.shape!=(16,14) or state.shape!=(14,) or not np.isfinite(actions).all() or not np.isfinite(state).all():
        raise ValueError('动作块必须为有限的 16×14，状态必须为有限的十四维')
    return actions,state


def execution_actions(raw_actions,state,mode):
    """保留左臂原始预测；保持模式下右臂七维固定为传入的实际状态。"""
    if mode not in EXECUTION_MODES:raise ValueError('未知执行模式')
    raw_actions,state=numeric_chunk(raw_actions,state)
    effective=raw_actions.copy()
    if mode=='left_hold_right':effective[:,7:14]=state[7:14]
    return effective


def validate_execution_packet(raw_actions,effective_actions,state,mode):
    """执行器独立重建阶段约束，拒绝混入模型右臂目标或改写左臂预测的文件。"""
    expected=execution_actions(raw_actions,state,mode)
    effective,state=numeric_chunk(effective_actions,state)
    if not np.array_equal(effective,expected):raise ValueError('执行目标与原始预测、执行模式或保持状态不一致')
    return validate(effective,state)


def validate(actions,state):
    actions,state=numeric_chunk(actions,state)
    violations=[]
    for arm,offset in (('left',0),('right',7)):
        values=actions[:,offset:offset+6]
        for step,joint in np.argwhere((values<LOWER)|(values>UPPER)):
            target=float(np.rad2deg(values[step,joint]))
            lower=float(np.rad2deg(LOWER[joint]));upper=float(np.rad2deg(UPPER[joint]))
            violations.append({'kind':'joint_limit','arm':arm,'joint':f'joint{joint+1}',
                               'step_index':int(step),'step_number':int(step)+1,
                               'target_deg':target,'lower_deg':lower,'upper_deg':upper,
                               'excess_deg':max(lower-target,target-upper)})
    if violations:
        examples='；'.join(f"第{v['step_number']}步 {v['arm']}.{v['joint']}={v['target_deg']:.6f}°，允许 [{v['lower_deg']:g}°, {v['upper_deg']:g}°]" for v in violations[:6])
        raise ActionValidationError(f'模型原始关节目标超出驱动可指令范围（共 {len(violations)} 项）：{examples}',violations)
    for step,arm_index in np.argwhere((actions[:,GRIPPERS]<-.005)|(actions[:,GRIPPERS]>.105)):
        violations.append({'kind':'gripper_range','arm':('left','right')[arm_index],
                           'step_index':int(step),'step_number':int(step)+1,
                           'target_raw_mm':float(actions[step,GRIPPERS[arm_index]]*1000),
                           'lower_raw_mm':-5.0,'upper_raw_mm':105.0})
    if violations:
        examples='；'.join(f"第{v['step_number']}步 {v['arm']}.gripper={v['target_raw_mm']:.6f} mm" for v in violations[:6])
        raise ActionValidationError(f'模型原始夹爪目标明显超出数据数值空间（共 {len(violations)} 项）：{examples}',violations)
    return actions,state


def desired_at(actions,state,elapsed_s):
    if not 0<=elapsed_s<1.6:
        raise ValueError('动作块尚未开始或已经过期')
    index=int(elapsed_s/.1)
    fraction=elapsed_s/.1-index
    before=state if index==0 else actions[index-1]
    return before+(actions[index]-before)*fraction


def transition_target(desired,offset,progress):
    """新动作块接入时，把切换瞬间的位置偏置按二次平滑权重衰减到零。"""
    desired=np.asarray(desired,dtype=float);offset=np.asarray(offset,dtype=float)
    if desired.shape!=(14,) or offset.shape!=(14,) or not np.isfinite(desired).all() or not np.isfinite(offset).all():
        raise ValueError('过渡目标与偏置必须为有限的十四维')
    if not np.isfinite(progress) or not 0<=progress<=1:
        raise ValueError('过渡进度必须位于 0～1')
    return desired+offset*(1-progress)**2


class Limiter:
    """关节目标速度最多 3°/s、偏移最多 5°；夹爪最多 2 mm/s、偏移最多 2 mm。"""
    def __init__(self,state,*,joint_velocity_deg_s=3.,joint_excursion_deg=5.,
                 gripper_velocity_mm_s=2.,gripper_excursion_mm=2.,limit_margin_deg=0.):
        self.initial=np.asarray(state,dtype=float).copy()
        if self.initial.shape!=(14,) or not np.isfinite(self.initial).all():
            raise ValueError('初始状态无效')
        if not np.isfinite(limit_margin_deg) or not 0<=limit_margin_deg<=.5:
            raise ValueError('关节指令限位余量必须位于 0～0.5°')
        self.limit_margin=np.deg2rad(limit_margin_deg)
        if np.any(LOWER+self.limit_margin>=UPPER-self.limit_margin):
            raise ValueError('关节指令限位余量过大')
        self.position=self.initial.copy()
        for offset in (0,7):
            self.position[offset:offset+6]=np.clip(self.position[offset:offset+6],
                LOWER+self.limit_margin,UPPER-self.limit_margin)
        settings=np.asarray([joint_velocity_deg_s,joint_excursion_deg,
                             gripper_velocity_mm_s,gripper_excursion_mm],dtype=float)
        if not np.isfinite(settings).all() or np.any(settings<=0):raise ValueError('限幅参数必须为有限正数')
        self.radius=np.full(14,np.deg2rad(joint_excursion_deg));self.radius[GRIPPERS]=gripper_excursion_mm/1000
        self.velocity=np.full(14,np.deg2rad(joint_velocity_deg_s));self.velocity[GRIPPERS]=gripper_velocity_mm_s/1000
        self.velocity_limited=0
        self.excursion_limited=0
        self.gripper_closed_clipped=0

    def step(self,desired,dt):
        desired=np.asarray(desired,dtype=float)
        if desired.shape!=(14,) or not np.isfinite(desired).all() or not 0<dt<=.04:
            raise ValueError('期望目标或控制周期无效')
        radius=self.radius
        bounded=np.clip(desired,self.initial-radius,self.initial+radius)
        self.excursion_limited+=int(np.any(abs(bounded-desired)>1e-12))
        physical=np.maximum(bounded[GRIPPERS],RAW_CLOSED)
        self.gripper_closed_clipped+=int(np.any(physical!=bounded[GRIPPERS]))
        bounded[GRIPPERS]=physical
        velocity=self.velocity
        delta=bounded-self.position
        step=np.clip(delta,-velocity*dt,velocity*dt)
        self.velocity_limited+=int(np.any(abs(step-delta)>1e-12))
        self.position+=step
        for offset in (0,7):
            self.position[offset:offset+6]=np.clip(self.position[offset:offset+6],
                LOWER+self.limit_margin,UPPER-self.limit_margin)
        return self.position.copy()


def gripper_command_counts(raw,arm_index):
    if not np.isfinite(raw) or arm_index not in (0,1):
        raise ValueError('夹爪参数无效')
    return int(round(float(np.clip(raw-RAW_CLOSED[arm_index],0,.1))*1e6))
