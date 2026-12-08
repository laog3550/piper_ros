"""夹爪位置与力矩的只读统计；所有分组仅供诊断，不参与动作门禁。"""
import math
from collections import Counter
import numpy as np


def summarize_coordination(trajectory, metadata):
    """分别统计同周期的位置误差与实测力矩误差，不推断接触或抓取成功。"""
    report = {
        '说明': '位置与反馈均使用 CAN 开口坐标，力矩保留符号；统计不参与停机，不代表抓取成功。',
        'sample_alignment': '反馈采样早于本周期下发，含运动与通信延迟，不是新指令执行后的测量值',
        'position_group_mm': 1.,
        'position_group_usage': '仅按开口误差不超过 1 mm 分组，检查位置接近目标时的力矩差异',
        'sides': {},
    }
    caps = metadata['effort_nm']
    for index, side in enumerate(('left', 'right')):
        records = [row['gripper_command'][index] for row in trajectory if row.get('gripper_command')]
        measured = [row for row in records if 'target_measured_effort_nm' in row]
        if not measured:
            report['sides'][side] = {'samples': 0, 'available': False}
            continue
        keys = ('position_m', 'actual_position_m', 'target_measured_effort_nm',
                'actual_measured_effort_nm', 'effort_nm')
        values = np.asarray([[row[key] for key in keys] for row in measured], dtype=float)
        if not np.isfinite(values).all() or not math.isfinite(caps[index]):
            raise ValueError('夹爪协同统计遇到非有限数值')
        position_error = abs(values[:, 0]-values[:, 1])*1000
        torque_error = abs(values[:, 2]-values[:, 3])
        near = position_error <= report['position_group_mm']+1e-9
        report['sides'][side] = {
            'available': True,
            'samples': len(measured),
            'position_error_mae_mm': float(np.mean(position_error)),
            'position_error_p95_mm': float(np.quantile(position_error, .95)),
            'target_effort_median_nm': float(np.median(values[:, 2])),
            'feedback_effort_median_nm': float(np.median(values[:, 3])),
            'effort_error_mae_nm': float(np.mean(torque_error)),
            'effort_error_median_nm': float(np.median(torque_error)),
            'effort_error_p95_nm': float(np.quantile(torque_error, .95)),
            'command_effort_min_nm': float(np.min(values[:, 4])),
            'command_effort_max_nm': float(np.max(values[:, 4])),
            'command_effort_cap_nm': caps[index],
            'command_cap_fraction': float(np.mean(values[:, 4] >= caps[index]-.0005)),
            'position_near_goal': {
                'samples': int(near.sum()),
                'fraction': float(np.mean(near)),
                'effort_error_mae_nm': float(np.mean(torque_error[near])) if near.any() else None,
            },
        }
        contact=[r for r in measured if 'contact_phase' in r]
        if contact:
            corrections=np.asarray([r['position_correction_mm'] for r in contact])
            report['sides'][side]['contact_assist']={
                'phase_cycles':dict(Counter(r['contact_phase'] for r in contact)),
                'position_correction_range_mm':[float(corrections.min()),float(corrections.max())],
                'calibrated_target_saturated_cycles':sum(bool(r.get('assist_target_saturated')) for r in contact),
                '说明':'holding只表示标定范围内的力矩与开口代理条件稳定，不证明抓住物体。'}
    return report
