"""并行预夹持的末端高度门禁；纯数值计算，不连接 ROS 或 CAN。"""
import hashlib
import json
import math
from pathlib import Path

import numpy as np

ROOT=Path(__file__).resolve().parents[2]
MODEL='piper_mdh_offset_2deg_v1'
TOOL_OFFSET_MM=135.8
REACH_MM=907.56


def digest(path):
    result=hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda:stream.read(1024*1024),b''):result.update(block)
    return result.hexdigest()


def flange_transform(joints):
    """复用本机 SDK 的带2°偏置 MDH，返回基座系毫米位姿矩阵。"""
    joints=np.asarray(joints,dtype=float)
    if joints.shape!=(6,) or not np.isfinite(joints).all():raise ValueError('正解需要六维有限弧度')
    matrix=np.eye(4)
    for q,alpha,a,theta,d in zip(joints,[0,-math.pi/2,0,math.pi/2,-math.pi/2,math.pi/2],
            [0,0,285.03,-21.98,0,0],np.deg2rad([0,-172.22,-102.78,0,0,0]),[123,0,0,250.75,0,91]):
        ca,sa=math.cos(alpha),math.sin(alpha);ct,st=math.cos(q+theta),math.sin(q+theta)
        matrix=matrix@np.array([[ct,-st,0,a],[st*ca,ct*ca,-sa,-sa*d],
                               [st*sa,ct*sa,ca,ca*d],[0,0,0,1.]])
    return matrix


def heights(joints):
    matrix=flange_transform(joints)
    return np.array([matrix[2,3],matrix[2,3]+TOOL_OFFSET_MM*matrix[2,2]])


def checked_evidence(binding,side):
    if not isinstance(binding,dict):raise ValueError('并行夹持缺少正解来源核验')
    def asset(record):
        path=(ROOT/record['path']).resolve()
        if not path.is_relative_to(ROOT) or digest(path)!=record['sha256']:
            raise ValueError('并行夹持正解来源摘要不匹配')
        return path
    data=json.loads(asset(binding).read_text())
    if (data.get('schema_version')!='piper_pregrasp_kinematics_review/1' or data.get('model')!=MODEL
            or data.get('passed') is not True or data.get('robot_commands')!=0
            or data.get('tool_offset_mm')!=TOOL_OFFSET_MM):
        raise ValueError('并行夹持正解核验格式或状态无效')
    if asset(data['implementation'])!=Path(__file__).resolve():raise ValueError('正解核验未绑定当前实现')
    asset(data['gripper_geometry'])
    row=data['sides'][side]
    if row['samples']<100 or not 0<=row['max_xyz_error_mm']<=.1:
        raise ValueError('正解与原始 CAN 末端位姿的对照不足')
    asset(row['raw_can'])
    return data


def validate_parameters(parameters):
    if not isinstance(parameters,dict):raise ValueError('并行夹持运动参数缺失')
    limits={'contact_confirm_seconds':(.1,.5),'contact_opening_span_mm':(.1,.5),
            'max_unverified_lift_mm':(.1,1.),'brake_distance_mm':(1.,20.),
            'joint_acceleration_deg_s2':(10.,360.)}
    for name,(lower,upper) in limits.items():
        value=parameters.get(name)
        if type(value) not in (int,float) or not math.isfinite(value) or not lower<=value<=upper:
            raise ValueError('并行夹持运动参数无效：'+name)


class PregraspMotionGuard:
    """在未夹稳时限制相对最低指令高度，门禁前后对关节速度作连续过渡。"""
    def __init__(self,parameters,side):
        validate_parameters(parameters)
        self.parameters=dict(parameters);self.arm=('left','right').index(side)
        self.offset=self.arm*7
        self.floor=None;self.velocity=np.zeros(6);self.smoothing=False
        self.record={}

    def _safe_path(self,start,end,ceiling):
        # 对关节线段的高度二阶导数使用链长上界，避免只查端点漏过中途抬升。
        delta=end-start
        # 基座偏航及末端绕自身Z轴转动不改变这两个轴线上点的高度。
        curvature=REACH_MM*float(np.sum(abs(delta[1:5])))**2
        def segment(a,b,za,zb,depth):
            if np.any(za>ceiling+1e-8) or np.any(zb>ceiling+1e-8):return False
            if np.all(np.maximum(za,zb)+curvature*(b-a)**2/8<=ceiling+1e-8):return True
            if depth>=12:return False
            middle=(a+b)/2;zm=heights(start+delta*middle)
            return segment(a,middle,za,zm,depth+1) and segment(middle,b,zm,zb,depth+1)
        return segment(0.,1.,heights(start),heights(end),0)

    def apply(self,proposed,previous,dt,*,guarding,joint_lower,joint_upper):
        proposed,previous=np.asarray(proposed,dtype=float),np.asarray(previous,dtype=float)
        lower,upper=np.asarray(joint_lower,dtype=float),np.asarray(joint_upper,dtype=float)
        if (proposed.shape!=(16,) or previous.shape!=(16,) or lower.shape!=(6,) or upper.shape!=(6,)
                or not all(np.isfinite(x).all() for x in (proposed,previous,lower,upper))
                or np.any(lower>=upper) or not math.isfinite(dt) or not 0<dt<=.04):
            raise ValueError('并行夹持门禁需要有限状态、关节限位及有效周期')
        indices=slice(self.offset,self.offset+6);start=previous[indices];goal=proposed[indices]
        previous_heights=heights(start);scale=1.;projection=False
        controlled_transition=guarding or self.smoothing
        if guarding:
            if self.floor is None:self.floor=previous_heights.copy()
            self.floor=np.minimum(self.floor,previous_heights)
            ceiling=self.floor+self.parameters['max_unverified_lift_mm']
            change=heights(goal)-previous_heights
            rising=change>1e-9
            if np.any(rising):
                margin=np.maximum(0.,ceiling-previous_heights)
                scale=min(1.,float(np.min(margin[rising]/self.parameters['brake_distance_mm'])))
            scaled=start+(goal-start)*scale
            scaled[[0,5]]=goal[[0,5]]
            goal=scaled
            self.smoothing=True
        else:
            ceiling=None;self.floor=None
        velocity=(goal-start)/dt
        if self.smoothing:
            acceleration=math.radians(self.parameters['joint_acceleration_deg_s2'])
            velocity=np.clip(velocity,self.velocity-acceleration*dt,self.velocity+acceleration*dt)
            # 同时保留调用者的逐轴速度上限；安全边界优先于过渡平滑。
            cap=np.maximum(abs((proposed[indices]-start)/dt),abs(self.velocity))
            velocity=np.clip(velocity,-cap,cap)
            candidate=np.clip(start+velocity*dt,lower,upper)
            if not guarding and np.max(abs(velocity-(goal-start)/dt))<1e-9:self.smoothing=False
        else:candidate=goal.copy()
        if guarding and not self._safe_path(start,candidate,ceiling):
            left,right=0.,1.
            for _ in range(18):
                fraction=(left+right)/2
                if self._safe_path(start,start+(candidate-start)*fraction,ceiling):left=fraction
                else:right=fraction
            neutral=candidate[[0,5]].copy()
            candidate=start+(candidate-start)*left;candidate[[0,5]]=neutral;projection=True
            if not self._safe_path(start,candidate,ceiling):
                candidate=start.copy();candidate[[0,5]]=neutral
        output=proposed.copy();output[indices]=candidate
        actual_velocity=(candidate-start)/dt
        acceleration_limited=bool(controlled_transition and np.any(abs(actual_velocity-self.velocity)>
            math.radians(self.parameters['joint_acceleration_deg_s2'])*dt+1e-8))
        self.velocity=actual_velocity
        self.record={'pregrasp_motion_guard_active':guarding,'pregrasp_motion_scale':scale,
            'pregrasp_height_projection':projection,'pregrasp_hard_boundary_applied':acceleration_limited,
            'pregrasp_joint_smoothing':self.smoothing,
            'pregrasp_flange_height_mm':float(heights(candidate)[0]),
            'pregrasp_tool_height_mm':float(heights(candidate)[1]),
            'pregrasp_height_ceiling_mm':None if ceiling is None else ceiling.tolist()}
        return output
