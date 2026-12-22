"""修复候选的纯离线统计门禁；通过不代表可直接执行实机动作。"""
import numpy as np

JOINTS = np.array([0, 1, 2, 3, 4, 5, 7, 8, 9, 10, 11, 12])


def train_continuity_limits(state, action, margin=1.25):
    state, action = np.asarray(state, float), np.asarray(action, float)
    if state.shape != action.shape or state.ndim != 2 or state.shape[1] != 16 or not len(state):
        raise ValueError('训练来源状态与下一状态动作必须同形且为N×16')
    if not np.isfinite(state).all() or not np.isfinite(action).all() or not np.isfinite(margin) or margin < 1:
        raise ValueError('统计来源必须有限，连续性余量不得小于1')
    return np.max(abs(action[:, JOINTS] - state[:, JOINTS]), axis=0) * margin + 1e-6


def continuity_diagnostics(predicted, state, limits):
    p, s, limits = np.asarray(predicted, float), np.asarray(state, float), np.asarray(limits, float)
    if (p.ndim != 3 or p.shape[1:] != (16, 16) or s.shape != (len(p), 16)
            or limits.shape != (12,) or np.any(limits <= 0)
            or not all(np.isfinite(x).all() for x in (p, s, limits))):
        raise ValueError('连续性诊断需要有限的预测、状态及12个正阈值')
    delta = abs(p[:, 0, JOINTS] - s[:, JOINTS])
    flags = np.any(delta > limits, axis=1)
    return {'windows': len(p), 'train_envelope_exceeding_windows': int(flags.sum()),
            'exceeding_window_offsets': np.flatnonzero(flags).tolist(),
            'max_train_envelope_ratio': float(np.max(delta / limits)),
            'max_first_joint_from_state_rad': float(delta.max()),
            'windows_jump_gt_0_5rad': int(np.any(delta > .5, axis=1).sum()),
            'limits_rad': limits.tolist(),
            '说明': '阈值为63条train逐关节最大真实下一状态变化的1.25倍，只筛查统计异常，不是执行器安全认证。'}


def validation_gate(metrics, baseline, continuity, regression_limit=.05):
    keys = ('joint_rmse_rad', 'gripper_mae_mm', 'first_action_joint_rmse_rad', 'first_action_gripper_mae_mm')
    checks = {'无超过训练连续性包络的窗口': continuity['train_envelope_exceeding_windows'] == 0,
              '无大于0.5rad的首动作跳变': continuity['windows_jump_gt_0_5rad'] == 0}
    for key in keys:
        x, ref = metrics[key], baseline[key]
        checks[key + '_退化不超过5%'] = bool(np.isfinite(x) and x <= ref * (1 + regression_limit))
    x, ref = metrics['effort']['mae_nm'], baseline['effort']['mae_nm']
    checks['effort_mae_nm_退化不超过5%'] = bool(x is not None and np.isfinite(x) and x <= ref * (1 + regression_limit))
    return {'passed': all(checks.values()), 'checks': checks, 'regression_limit': regression_limit,
            '说明': '通过只允许继续完整离线测试，不授予机械臂执行权限。'}
