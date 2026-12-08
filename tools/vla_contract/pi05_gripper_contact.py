"""由接触标定约束的夹爪位置补偿；不导入 CAN，不改变模型力矩目标。"""
import hashlib
import json
import math
from pathlib import Path

from pi05_chunk_guard import RAW_CLOSED, GRIPPER_COORDINATE_SCHEMA


SCHEMA = 'piper_gripper_contact_assist/1'


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def derive_side(record):
    """仅从完整的空隙起步、固定物体接触采样建立辅助控制范围。"""
    if record.get('schema_version') == 'piper_repeatable_contact_calibration/1':
        from pi05_contact_repeatability import verify_repeatable_record
        primary = verify_repeatable_record(record)
        return _derive_values(primary['parameters'], primary['stages'], load_dependent=True)
    if (record.get('schema_version') != 'piper_contact_calibration/1'
            or record.get('status') != 'contact_sampling_completed'
            or not record.get('start_clear_confirmed') or not record.get('fixed_object_confirmed')):
        raise ValueError('位置补偿需要完整的固定物体接触标定，不能使用旧空载记录')
    return _derive_values(record['parameters'], record['stages'])


def _derive_values(cfg, stages, *, load_dependent=False):
    requested=cfg.get('target_measured_effort_nm')
    extended=requested is not None and cfg.get('hard_reference_object') is True
    for key, ceiling in (('speed_mm_s', 2.), ('command_effort_nm', 1.), ('max_close_mm', 20.),
                         ('contact_delta_nm', .5), ('max_measured_effort_nm', 1.1 if extended else 1.)):
        value=cfg.get(key)
        if type(value) not in (int,float) or not math.isfinite(value) or not 0 < value <= ceiling:
            raise ValueError('接触标定参数无效：'+key)
    for stage in stages:
        for key in ('command_mm','position_median_mm','effort_median_nm','effort_span_nm'):
            value=stage.get(key)
            if type(value) not in (int,float) or not math.isfinite(value):
                raise ValueError('接触保持点含非有限数值')
        if not 0 <= stage['command_mm'] <= 100 or stage['effort_span_nm'] < 0:
            raise ValueError('接触保持点范围无效')
    sign = cfg['closing_sign']
    if sign not in (-1, 1) or cfg['side'] not in ('left', 'right'):
        raise ValueError('接触标定侧或闭合符号无效')
    correction=cfg.get('max_position_correction_mm',3.)
    if type(correction) not in (int,float) or not math.isfinite(correction) or not 0<correction<=(5. if extended else 3.):
        raise ValueError('接触标定位置修正权限无效')
    if requested is not None:
        if (type(requested) not in (int,float) or not math.isfinite(requested) or sign*requested<=0
                or abs(requested)>cfg['max_measured_effort_nm']):
            raise ValueError('接触标定目标负载及停止范围不一致')
    if len(stages) < 4 or any(s['samples'] < 40 for s in stages):
        raise ValueError('接触标定保持点或稳态反馈不足')
    baseline = stages[0]['effort_median_nm']
    noise = stages[0]['effort_span_nm']
    delta = cfg['contact_delta_nm']
    if noise >= delta / 2:
        raise ValueError('空隙起步力矩噪声过大，不能确认接触增量')
    contact = [s for s in stages[1:] if sign * (s['effort_median_nm'] - baseline) >= delta]
    if len(contact) < 3:
        raise ValueError('需要至少三个有持续力矩增量的接触保持点')
    if min(s['position_median_mm'] for s in contact) <= 1.:
        raise ValueError('接触点过于接近机械闭合端，不能把空夹爪硬限位当作物体接触')
    if any(a['command_mm'] <= b['command_mm'] for a, b in zip(contact, contact[1:])):
        raise ValueError('接触保持点必须逐步闭合')
    rise = sign * (contact[-1]['effort_median_nm'] - contact[0]['effort_median_nm'])
    travel = contact[0]['command_mm'] - contact[-1]['command_mm']
    if travel <= 0 or rise <= max(.02, noise * 2):
        raise ValueError('未测得增加闭合位置能提高闭合力矩，不生成补偿配置')
    if any(sign*(b['effort_median_nm']-a['effort_median_nm']) < -max(.02,noise*2)
           for a,b in zip(contact,contact[1:])):
        raise ValueError('闭合接触响应明显非单调，不能据此建立位置补偿')
    if not load_dependent and max(s['position_median_mm'] for s in contact) - min(s['position_median_mm'] for s in contact) > .5:
        raise ValueError('接触期间物体或开口仍明显移动，不接受为固定接触标定')
    minimum = contact[-1]['command_mm']; maximum = stages[0]['command_mm']
    if not 0 <= minimum < maximum <= 100 or maximum - minimum > 20:
        raise ValueError('接触标定开口范围无效')
    if maximum-minimum > cfg['max_close_mm']+.001:
        raise ValueError('接触保持点超出声明的闭合行程')
    if any(abs(s['effort_median_nm']) > cfg['max_measured_effort_nm'] for s in stages):
        raise ValueError('接触保持点已超过本次实测力矩上限')
    speed = cfg['speed_mm_s']
    cap = cfg['command_effort_nm']
    if not 0 < speed <= 2 or not 0 < cap <= 1:
        raise ValueError('接触标定速度或驱动参数超出本方案范围')
    maximum_effort = max(sign * (s['effort_median_nm'] - baseline) for s in contact)
    if requested is not None and maximum_effort+1e-9 < sign*(requested-baseline):
        raise ValueError('接触结果尚未覆盖要求的实测负载目标，不能生成配置')
    return {
        'closing_sign': sign, 'command_effort_nm': cap,
        'baseline_effort_nm': baseline, 'contact_delta_nm': delta,
        'deadband_nm': max(.02, noise * 2),
        'max_effort_delta_nm': maximum_effort,
        'min_command_mm': minimum, 'max_command_mm': maximum,
        'contact_opening_mm': contact[0]['position_median_mm'],
        'max_correction_mm': min(correction, maximum - minimum),
        'speed_mm_s': speed,
        'gain_mm_s_per_nm': .5 * speed / max(delta, maximum_effort),
        'contact_settle_seconds': .3,
    }


def make_profile(result_path):
    path = Path(result_path).resolve()
    record = json.loads(path.read_text())
    side = record['parameters']['side']
    values = derive_side(record)
    profile = {'schema_version': SCHEMA, 'position_coordinate_schema': GRIPPER_COORDINATE_SCHEMA,
            'model_closed_reference_m': RAW_CLOSED.tolist(),
            'sides': {side: values},
            'evidence': {side: {'path': str(path), 'sha256': digest(path)}},
            '说明': '辅助位置调节只在实测接触开口范围内生效；不修改模型力矩目标，不代表物体识别或抓取成功。'}
    if record.get('schema_version') == 'piper_repeatable_contact_calibration/1':
        from pi05_contact_repeatability import response_curve
        profile['response_curves']={side:response_curve(record)}
    return profile


def load_profile(path, expected_sha=None):
    path = Path(path).resolve(); content = path.read_bytes()
    sha = hashlib.sha256(content).hexdigest()
    if expected_sha is not None and sha != expected_sha:
        raise ValueError('推理进程与控制器的接触配置摘要不一致')
    profile = json.loads(content)
    if (profile.get('schema_version') != SCHEMA
            or profile.get('position_coordinate_schema') != GRIPPER_COORDINATE_SCHEMA
            or profile.get('model_closed_reference_m') != RAW_CLOSED.tolist()):
        raise ValueError('接触配置版本或开口坐标与执行器不一致')
    sides = profile.get('sides', {})
    if not sides or set(sides) - {'left', 'right'} or set(sides) != set(profile.get('evidence', {})):
        raise ValueError('接触配置须逐侧绑定标定来源')
    curves={}
    for side, values in sides.items():
        proof = profile['evidence'][side]; source = Path(proof['path'])
        if not source.is_absolute() or digest(source) != proof['sha256']:
            raise ValueError('接触标定来源摘要不一致')
        record = json.loads(source.read_text())
        if record['parameters']['side'] != side or values != derive_side(record):
            raise ValueError('接触配置参数与实测标定不一致')
        if any(type(v) not in (int, float) or not math.isfinite(v) for v in values.values()):
            raise ValueError('接触配置含非有限数值')
        if record.get('schema_version') == 'piper_repeatable_contact_calibration/1':
            from pi05_contact_repeatability import response_curve
            curves[side]=response_curve(record)
    if profile.get('response_curves',{})!=curves:
        raise ValueError('预紧响应曲线与实测来源不一致')
    return profile, sha


class ContactPositionAssist:
    """在已测开口区间内，通过有界位置修正建立和保持接触。"""
    def __init__(self, profile):
        self.profile = profile
        self.offsets = [0., 0.]
        self.previous = [None, None]
        self.contact_since = [None, None]
        self.speed_limit_mm_s = None
        self.disabled = set()
        self.excursion_bounds = None

    def configure(self, *, speed_limit_mm_s, initial_can_positions, excursion_mm, disabled=()):
        if (not math.isfinite(speed_limit_mm_s) or speed_limit_mm_s <= 0
                or not math.isfinite(excursion_mm) or excursion_mm <= 0
                or len(initial_can_positions)!=2 or not all(math.isfinite(x) for x in initial_can_positions)
                or set(disabled)-{0,1}):
            raise ValueError('位置补偿缺少执行器夹爪速度限位')
        self.speed_limit_mm_s = speed_limit_mm_s
        self.disabled = set(disabled)
        self.previous = [max(0., min(100., round(float(x)*1e6)/1000)) for x in initial_can_positions]
        self.excursion_bounds = [(max(0., x - excursion_mm), min(100., x + excursion_mm)) for x in self.previous]

    def step(self, base_m, arm, actual_m, target_nm, actual_nm, dt, now):
        if self.speed_limit_mm_s is None:
            raise ValueError('位置补偿必须先绑定执行器速度与位移范围')
        base_count=round(float(base_m)*1e6);actual_count=round(float(actual_m)*1e6)
        base=base_count/1000;actual=actual_count/1000
        side = ('left', 'right')[arm]; values = self.profile['sides'].get(side)
        if values is None or arm in self.disabled:
            self.previous[arm] = base
            return base_m, {'contact_phase': 'disabled', 'position_correction_mm': 0.}
        v = values; sign = v['closing_sign']
        # 标定JSON里的42.699999999999996与CAN的42700µm是同一边界。
        # 使用计数比较资格，避免量化后的上一目标42.7被浮点误差挡在区间外。
        minimum_count=round(v['min_command_mm']*1000)
        maximum_count=round(v['max_command_mm']*1000)
        correction_count=round(v['max_correction_mm']*1000)
        minimum=minimum_count/1000;maximum=maximum_count/1000;correction_limit=correction_count/1000
        previous_count=round(self.previous[arm]*1000)
        wanted = sign * (float(target_nm) - v['baseline_effort_nm'])
        measured = sign * (float(actual_nm) - v['baseline_effort_nm'])
        inside = (minimum_count <= base_count <= maximum_count
                  and minimum_count <= actual_count <= maximum_count
                  and minimum_count <= previous_count <= maximum_count
                  and abs(base_count-actual_count) <= correction_count)
        eligible = inside and wanted >= v['contact_delta_nm']
        target = min(wanted, v['max_effort_delta_nm'])
        error = target - measured
        old = self.offsets[arm]
        if eligible:
            # 位置目标稍微张开但仍要求闭合力矩时，最多补回已标定的接触开口余量。
            anchor = min(correction_limit, max(0., base - actual)) if error > v['deadband_nm'] else 0.
            rate = max(-v['speed_mm_s'], min(v['speed_mm_s'], v['gain_mm_s_per_nm'] * error))
            if abs(error) <= v['deadband_nm']: rate = 0.
            offset = max(0., min(correction_limit, max(old, anchor) + rate * dt))
            goal = max(minimum, base - offset)
            phase = 'approach'
            if measured >= v['contact_delta_nm'] and abs(error) <= v['deadband_nm']:
                if self.contact_since[arm] is None: self.contact_since[arm] = now
                phase = 'holding' if now - self.contact_since[arm] >= v['contact_settle_seconds'] else 'contact'
                if wanted > v['max_effort_delta_nm']: phase = 'bounded_contact'
            else:
                self.contact_since[arm] = None
            if goal <= minimum + 1e-9 and error > v['deadband_nm']: phase = 'bounded_no_contact' if measured < v['contact_delta_nm'] else 'bounded_contact'
        else:
            # 释放意图或离开标定窗口时立即取消辅助压力；交接只保留原执行速度限制。
            offset = 0.
            goal = base
            phase = 'releasing' if old > 0 else 'inactive'
            self.contact_since[arm] = None
        # 取速度、整次位移和 0～100 mm 指令范围的交集，补偿不得绕过原有限幅。
        radius = min(self.speed_limit_mm_s,v['speed_mm_s']) * dt if eligible else self.speed_limit_mm_s*dt
        lower = max(0., base - correction_limit, self.previous[arm] - radius, self.excursion_bounds[arm][0])
        upper = min(100., base + correction_limit,
                    self.previous[arm] + radius, self.excursion_bounds[arm][1])
        if eligible:
            lower = max(lower, minimum);upper=min(upper,maximum)
        if lower > upper + 1e-6:
            raise ValueError('接触补偿与原执行限幅无有效交集，拒绝跳变')
        final = max(lower, min(upper, goal))
        continuous_final = final
        # 在 CAN 的 1 µm 分辨率上验证边界。
        counts = max(math.ceil(lower * 1000 - 1e-6), min(math.floor(upper * 1000 + 1e-6), round(final * 1000)))
        if counts / 1000 < lower - 1e-6 or counts / 1000 > upper + 1e-6:
            raise ValueError('接触补偿区间小于 CAN 分辨率')
        final = counts / 1000
        # 保留小于1µm的积分余量，否则小误差会被每次CAN量化抹掉而永久停住。
        self.offsets[arm] = max(0., base - continuous_final); self.previous[arm] = final
        return final / 1000, {
            'contact_phase': phase, 'position_correction_mm': base - final,
            'base_can_position_m': base_m, 'assist_target_delta_nm': target,
            'assist_measured_delta_nm': measured, 'assist_error_nm': error,
            'assist_target_saturated': wanted > v['max_effort_delta_nm'],
            'contact_eligible': eligible,
            '说明': '接触状态为开口和实测力矩代理判断，不是视觉抓取成功确认。',
        }
