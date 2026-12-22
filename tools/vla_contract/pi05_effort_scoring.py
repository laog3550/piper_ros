"""位置、夹爪开口和有符号实测力矩分别评分，不混合单位或补齐维度。"""
import numpy as np

JOINTS=np.array([0,1,2,3,4,5,7,8,9,10,11,12])
GRIPPERS=np.array([6,13])
EFFORTS=np.array([14,15])


def positions(predicted,target,state):
    p,t,s=map(lambda x:np.asarray(x,dtype=np.float64),(predicted,target,state))
    if p.shape!=t.shape or p.shape[1:]!=(16,14) or s.shape!=(len(p),14):raise ValueError('位置评分形状错误')
    if not all(np.isfinite(x).all() for x in (p,t,s)):raise ValueError('位置预测或标签含非有限值')
    e=p-t;j=e[...,JOINTS];g=e[...,GRIPPERS]*1000
    first_from_state=abs(p[:,0,JOINTS]-s[:,JOINTS])
    movement=np.sqrt(np.mean((t[...,JOINTS]-s[:,None,JOINTS])**2,axis=(1,2)))
    result={'samples':len(p),'joint_rmse_rad':float(np.sqrt(np.mean(j*j))),
        'joint_rmse_deg':float(np.rad2deg(np.sqrt(np.mean(j*j)))),
        'joint_mae_rad':float(np.mean(abs(j))),'joint_abs_error_p95_rad':float(np.percentile(abs(j),95)),
        'joint_abs_error_p99_rad':float(np.percentile(abs(j),99)),
        'joint_abs_error_max_rad':float(np.max(abs(j))),
        'gripper_mae_mm':float(np.mean(abs(g))),'gripper_rmse_mm':float(np.sqrt(np.mean(g*g))),
        'gripper_abs_error_p95_mm':float(np.percentile(abs(g),95)),
        'gripper_abs_error_p99_mm':float(np.percentile(abs(g),99)),
        'gripper_abs_error_max_mm':float(np.max(abs(g))),
        'first_action_joint_rmse_rad':float(np.sqrt(np.mean(j[:,0]**2))),
        'first_action_gripper_mae_mm':float(np.mean(abs(g[:,0]))),
        'left_joint_rmse_rad':float(np.sqrt(np.mean(e[...,:6]**2))),
        'right_joint_rmse_rad':float(np.sqrt(np.mean(e[...,7:13]**2))),
        'left_gripper_mae_mm':float(np.mean(abs(g[...,0]))),
        'right_gripper_mae_mm':float(np.mean(abs(g[...,1]))),
        'per_joint_rmse_rad':np.sqrt(np.mean(j*j,axis=(0,1))).tolist(),
        'horizon_joint_rmse_rad':np.sqrt(np.mean(j*j,axis=(0,2))).tolist(),
        'horizon_gripper_mae_mm':np.mean(abs(g),axis=(0,2)).tolist(),
        'predicted_joint_step_p95_rad':float(np.percentile(abs(np.diff(p[...,JOINTS],axis=1)),95)),
        'target_joint_step_p95_rad':float(np.percentile(abs(np.diff(t[...,JOINTS],axis=1)),95)),
        'predicted_gripper_range_mm':[[float(p[...,i].min()*1000),float(p[...,i].max()*1000)] for i in GRIPPERS],
        'first_from_state_joint_p95_rad':float(np.percentile(first_from_state,95)),
        'first_from_state_joint_p99_rad':float(np.percentile(first_from_state,99)),
        'first_from_state_joint_p999_rad':float(np.percentile(first_from_state,99.9)),
        'first_from_state_joint_max_rad':float(np.max(first_from_state)),
        # These fixed thresholds describe outliers; they are not actuator limits.
        'first_from_state_joint_gt_0_5rad_windows':int(np.any(first_from_state>.5,axis=1).sum()),
        'first_from_state_joint_gt_1rad_windows':int(np.any(first_from_state>1.,axis=1).sum()),
        'target_first_from_state_joint_p95_rad':float(np.percentile(abs(t[:,0,JOINTS]-s[:,JOINTS]),95))}
    for name,selected in [('low_motion_quartile',movement<=np.quantile(movement,.25)),
                           ('high_motion_quartile',movement>=np.quantile(movement,.75))]:
        result[name]={'samples':int(selected.sum()),'joint_rmse_rad':float(np.sqrt(np.mean(j[selected]**2))),
                      'gripper_mae_mm':float(np.mean(abs(g[selected])))}
    return result


def efforts(predicted,target,mask,state,sign_threshold=.05):
    p,t=np.asarray(predicted,np.float64),np.asarray(target,np.float64)
    m=np.asarray(mask,bool);s=np.asarray(state,np.float64)
    if p.shape!=t.shape or p.shape!=m.shape or p.shape[1:]!=(16,2) or s.shape!=(len(p),2):
        raise ValueError('力矩评分形状错误')
    if not np.isfinite(p).all() or not np.isfinite(t[m]).all():raise ValueError('有效力矩预测或标签含非有限值')
    error=np.where(m,p-t,0.)
    def summary(selected):
        values=error[selected]
        if not len(values):return {'valid_entries':0,'mae_nm':None,'rmse_nm':None,'abs_error_p95_nm':None}
        return {'valid_entries':int(len(values)),'mae_nm':float(np.mean(abs(values))),
                'rmse_nm':float(np.sqrt(np.mean(values*values))),
                'abs_error_p95_nm':float(np.percentile(abs(values),95))}
    result=summary(m)
    result['left']=summary(m & np.broadcast_to(np.array([True,False]),m.shape))
    result['right']=summary(m & np.broadcast_to(np.array([False,True]),m.shape))
    first=np.zeros(m.shape,bool);first[:,0]=True
    result['first_action']=summary(m & first)
    result['horizon_mae_nm']=[summary(m & np.broadcast_to((np.arange(16)==h)[None,:,None],m.shape))['mae_nm'] for h in range(16)]
    selected=m & (abs(t)>=sign_threshold)
    correct=(np.sign(p)==np.sign(t)) & (abs(p)>=sign_threshold)
    result['signed_direction']={'threshold_nm':sign_threshold,'valid_entries':int(selected.sum()),
                               'accuracy':float(correct[selected].mean()) if selected.any() else None}
    result['higher_magnitude']=summary(m & (abs(t)>=.2))
    result['near_zero_target_predicted_abs_mean_nm']=float(np.mean(abs(p[m & (abs(t)<sign_threshold)]))) if np.any(m & (abs(t)<sign_threshold)) else None
    change=np.max(np.where(m,abs(t-s[:,None,:]),0.),axis=(1,2))
    result['changing_effort_windows']={'threshold_nm':.1,'windows':int((change>=.1).sum()),
        **summary(m & (change>=.1)[:,None,None])}
    result['predicted_range_nm']=[[float(p[...,i].min()),float(p[...,i].max())] for i in range(2)]
    result['target_valid_range_nm']=[[float(t[...,i][m[...,i]].min()),float(t[...,i][m[...,i]].max())] if m[...,i].any() else None for i in range(2)]
    result['protocol_range_violation_fraction']=float(np.mean((p< -32.768)|(p>32.767)))
    return result


def score(predicted,target,state,mask):
    p,t,s=np.asarray(predicted),np.asarray(target),np.asarray(state)
    m=np.asarray(mask)
    if p.shape!=t.shape or p.shape!=m.shape or p.shape[1:]!=(16,16) or s.shape!=(len(p),16):raise ValueError('有效动作必须为16×16')
    if not np.isin(m,(0,1)).all() or not m[...,:14].all():raise ValueError('位置掩码须有效，力矩掩码仅可为0/1')
    return {**positions(p[...,:14],t[...,:14],s[:,:14]),
            'effort':efforts(p[...,14:],t[...,14:],m[...,14:],s[:,14:])}


def bootstrap_episode_difference(model,baseline,seed=20261128,repeats=4000):
    model,baseline=np.asarray(model,float),np.asarray(baseline,float)
    selected=np.isfinite(model)&np.isfinite(baseline);model,baseline=model[selected],baseline[selected]
    rng=np.random.default_rng(seed)
    if not len(model):return None
    indices=rng.integers(0,len(model),size=(repeats,len(model)))
    effect=(baseline[indices]-model[indices]).mean(1)
    return {'unit':'N·m','resampling_unit':'episode','episodes':len(model),'repeats':repeats,
            'mean_baseline_minus_model_nm':float(np.mean(baseline-model)),
            'percentile_95_interval_nm':np.quantile(effect,[.025,.975]).tolist()}
