"""单动作块试运行的纯数值限幅与时效检查；不连接 ROS 或 CAN。"""
import numpy as np


JOINTS=np.array([0,1,2,3,4,5,7,8,9,10,11,12])
GRIPPERS=np.array([6,13])
LOWER=np.array([-150,-2,-170,-100,-70,-180],dtype=float)*np.pi/180
UPPER=np.array([150,180,2,100,70,180],dtype=float)*np.pi/180
RAW_CLOSED=np.array([-.0018,-.0011])
GRIPPER_COORDINATE_SCHEMA='piper_model_raw_can_opening/1'
EXECUTION_MODES=('bimanual','left_hold_right')


class ActionValidationError(ValueError):
    """保留动作越界的关节、步骤及单位，供拒绝报告使用。"""
    def __init__(self,message,details):
        super().__init__(message)
        self.details=details


def numeric_chunk(actions,state):
    actions,state=np.asarray(actions,dtype=float),np.asarray(state,dtype=float)
    if state.shape not in ((14,),(16,)) or actions.shape!=(16,state.size) or not np.isfinite(actions).all() or not np.isfinite(state).all():
        raise ValueError('动作块必须为有限的 16×14 或 16×16，状态维度须一致')
    if state.size==16 and (np.any(actions[:,14:] < -32.768) or np.any(actions[:,14:] > 32.767)):
        raise ValueError('从臂实测力矩目标超出有符号反馈协议范围')
    return actions,state


def execution_actions(raw_actions,state,mode):
    """保留左臂原始预测；保持模式下右臂七维固定为传入的实际状态。"""
    if mode not in EXECUTION_MODES:raise ValueError('未知执行模式')
    raw_actions,state=numeric_chunk(raw_actions,state)
    effective=raw_actions.copy()
    if mode=='left_hold_right':
        effective[:,7:14]=state[7:14]
        if state.size==16:effective[:,15]=state[15]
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
    if desired.shape not in ((14,),(16,)) or offset.shape!=desired.shape or not np.isfinite(desired).all() or not np.isfinite(offset).all():
        raise ValueError('过渡目标与偏置必须为同形的有限十四维或十六维向量')
    if not np.isfinite(progress) or not 0<=progress<=1:
        raise ValueError('过渡进度必须位于 0～1')
    return desired+offset*(1-progress)**2


class Limiter:
    """关节目标速度最多 3°/s、偏移最多 5°；夹爪最多 2 mm/s、偏移最多 2 mm。"""
    def __init__(self,state,*,joint_velocity_deg_s=3.,joint_excursion_deg=5.,
                 gripper_velocity_mm_s=2.,gripper_excursion_mm=2.,limit_margin_deg=0.,
                 joint_limit_margins_deg=None,driver_lower=None,driver_upper=None):
        self.initial=np.asarray(state,dtype=float).copy()
        if self.initial.shape not in ((14,),(16,)) or not np.isfinite(self.initial).all():
            raise ValueError('初始状态无效')
        if not np.isfinite(limit_margin_deg) or not 0<=limit_margin_deg<=.5:
            raise ValueError('关节指令限位余量必须位于 0～0.5°')
        self.limit_margin=np.deg2rad(limit_margin_deg)
        margins=np.full(6,limit_margin_deg) if joint_limit_margins_deg is None else np.asarray(joint_limit_margins_deg,dtype=float)
        if (margins.shape!=(6,) or not np.isfinite(margins).all() or
                np.any(margins<limit_margin_deg) or np.any(margins>5)):
            raise ValueError('各关节内侧余量须为六个不小于基本余量且不超过 5° 的有限数值')
        lower=np.tile(LOWER,2);upper=np.tile(UPPER,2)
        if driver_lower is not None or driver_upper is not None:
            driver_lower=np.asarray(driver_lower,dtype=float);driver_upper=np.asarray(driver_upper,dtype=float)
            if (driver_lower.shape!=(12,) or driver_upper.shape!=(12,) or
                    not np.isfinite(driver_lower).all() or not np.isfinite(driver_upper).all()):
                raise ValueError('驱动上下限须同时提供双臂十二维有限弧度值')
            lower=np.maximum(lower,driver_lower);upper=np.minimum(upper,driver_upper)
        self.command_lower=lower+np.tile(np.deg2rad(margins),2)
        self.command_upper=upper-np.tile(np.deg2rad(margins),2)
        if np.any(self.command_lower>=self.command_upper):
            raise ValueError('关节指令限位余量过大')
        self.position=self.initial.copy()
        self.position[JOINTS]=np.clip(self.position[JOINTS],self.command_lower,self.command_upper)
        # 反馈可能略低于标定闭合零点；起始指令须与 step 的闭合边界一致。
        # 保留 initial 中的原始反馈，两种 raw 值编码出的 CAN 开口均为 0。
        self.position[GRIPPERS]=np.maximum(self.position[GRIPPERS],RAW_CLOSED)
        settings=np.asarray([joint_velocity_deg_s,joint_excursion_deg,
                             gripper_velocity_mm_s,gripper_excursion_mm],dtype=float)
        if not np.isfinite(settings).all() or np.any(settings<=0):raise ValueError('限幅参数必须为有限正数')
        self.radius=np.full(self.initial.size,np.deg2rad(joint_excursion_deg));self.radius[GRIPPERS]=gripper_excursion_mm/1000
        self.velocity=np.full(self.initial.size,np.deg2rad(joint_velocity_deg_s));self.velocity[GRIPPERS]=gripper_velocity_mm_s/1000
        if self.initial.size==16:
            self.radius[14:]=np.inf
            self.velocity[14:]=1.  # 力矩目标限速 1 N·m/s，与位置门禁独立。
        self.velocity_limited=0
        self.excursion_limited=0
        self.gripper_closed_clipped=0

    def step(self,desired,dt):
        desired=np.asarray(desired,dtype=float)
        if desired.shape!=self.initial.shape or not np.isfinite(desired).all() or not 0<dt<=.04:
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
        self.position[JOINTS]=np.clip(self.position[JOINTS],self.command_lower,self.command_upper)
        return self.position.copy()


def gripper_command_counts(raw,arm_index):
    if not np.isfinite(raw) or arm_index not in (0,1):
        raise ValueError('夹爪参数无效')
    return int(round(float(np.clip(raw-RAW_CLOSED[arm_index],0,.1))*1e6))


def model_state_from_can_feedback(state):
    """把运行时 CAN 开口换算为模型 raw 位置；关节和有符号力矩保持原值。"""
    state=np.asarray(state,dtype=float)
    if state.shape not in ((14,),(16,)) or not np.isfinite(state).all():
        raise ValueError('运行时 CAN 状态须为有限的十四维或十六维向量')
    model=state.copy()
    model[GRIPPERS]+=RAW_CLOSED
    return model
