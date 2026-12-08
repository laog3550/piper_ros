"""分开检查有符号力矩幅值、闭合过程和位置保持过程。"""
import numpy as np


def effort_diagnostics(predicted, target, state, mask):
    p, t, s = (np.asarray(x, np.float64) for x in (predicted, target, state))
    m = np.asarray(mask, bool)
    if p.shape != t.shape or p.shape != m.shape or p.shape[1:] != (16, 16) or s.shape != (len(p), 16):
        raise ValueError('诊断要求完整16维动作窗口')
    result = {}
    for side, pos, force in (('left', 6, 14), ('right', 13, 15)):
        prediction, truth, valid = p[..., force], t[..., force], m[..., force]
        previous = np.concatenate((s[:, None, pos], t[:, :-1, pos]), axis=1)
        delta = t[..., pos] - previous
        first = np.zeros_like(valid); first[:, 0] = True

        def summary(selection):
            take = valid & selection
            x, y = prediction[take], truth[take]
            if not len(x):
                return {'entries': 0}
            error = x - y
            strong = np.abs(y) >= .05
            return {
                'entries': int(len(x)), 'mae_nm': float(np.mean(abs(error))),
                'rmse_nm': float(np.sqrt(np.mean(error ** 2))),
                'bias_nm': float(error.mean()), 'abs_error_p95_nm': float(np.percentile(abs(error), 95)),
                'predicted_quantiles_nm': np.quantile(x, [0, .01, .5, .99, 1]).tolist(),
                'target_quantiles_nm': np.quantile(y, [0, .01, .5, .99, 1]).tolist(),
                'mean_predicted_abs_nm': float(np.mean(abs(x))), 'mean_target_abs_nm': float(np.mean(abs(y))),
                'strong_target_entries': int(strong.sum()),
                'signed_accuracy_at_005': float(np.mean((np.sign(x[strong]) == np.sign(y[strong])) & (abs(x[strong]) >= .05))) if strong.any() else None,
                'strong_target_predicted_below_half_fraction': float(np.mean(abs(x[strong]) < .5 * abs(y[strong]))) if strong.any() else None,
                'correlation': float(np.corrcoef(x, y)[0, 1]) if len(x) > 1 and x.std() > 1e-12 and y.std() > 1e-12 else None,
            }

        closing_force = truth <= -.05  # 本机左右闭合符号均已确认为 -1。
        result[side] = {
            'all': summary(np.ones_like(valid)), 'first_action': summary(first),
            'target_abs_at_least_02': summary(abs(truth) >= .2),
            'target_closing_force': summary(closing_force),
            'closing_position_proxy': summary(delta < -.0005),
            'holding_position_with_closing_force_proxy': summary((abs(delta) <= .0005) & closing_force),
            'opening_position_proxy': summary(delta > .0005),
        }
    result['definitions'] = {
        'closing_signs': [-1, -1], 'strong_target_threshold_nm': .05,
        'position_threshold_m_per_100ms': .0005,
        '说明': '阶段由示教开口变化及有符号实测力矩定义，只是离线代理分组，不能证明接触物体或成功夹持。重叠窗口会重复计数。',
    }
    return result
