"""夹爪位置与力矩的只读统计；所有分组仅供诊断，不参与动作门禁。"""
import math
from collections import Counter, deque
import numpy as np


def right_box_opening(trajectory):
    """只读检查首次抓盒开爪。按反馈源时间计窗，比较上一周期已发指令。"""
    gap_mm, span_mm, window_ns = 20., .5, 300_000_000
    report = {
        '说明': '仅诊断右爪首次张开时的大偏差停滞，不判定机械故障，不调整驱动。',
        'min_gap_mm': gap_mm, 'max_span_mm': span_mm, 'window_s': window_ns / 1e9,
        'schema_version':'piper_right_box_opening/2', 'arm_opening_mm':5.,
        'peak_feedback_mm':None, 'first_model_close_s':None, 'first_contact_monitor_s':None,
        'samples':0, 'opening_start_cycles':0, 'first_stall': None, 'first_open_command': None,
        'first_open_feedback_s': None,
    }
    previous = last_source = None
    window = deque()
    for row in trajectory:
        flow = row.get('grasp_flow') or {}
        if (flow.get('arm_sequence') or {}).get('phase') != 'right_lift':
            if report['samples']:
                break
            continue
        grip = flow.get('transport_grip') or {}
        if grip.get('phase') not in (None, 'await_open', 'await_contact'):
            break
        commands, feedbacks = row.get('gripper_command') or [], row.get('gripper_feedback') or []
        if len(commands) < 2 or len(feedbacks) < 2:
            window.clear()
            previous = last_source = None
            continue
        command, feedback = commands[1], feedbacks[1]
        source = feedback.get('source_monotonic_ns')
        if not isinstance(source, int) or feedback.get('status') != 0x40 or command.get('feedback_control_frozen'):
            previous = last_source = None
            window.clear()
            continue
        now = row['motion_elapsed_s']
        opening = feedback['position_m'] * 1000
        target = command['position_m'] * 1000
        if last_source is not None and not 0 < source - last_source <= 100_000_000:
            window.clear()
            previous = None
        last_source = source
        report['samples'] += 1
        report['peak_feedback_mm'] = max(report['peak_feedback_mm'] or 0.,opening)
        report['opening_start_cycles'] += int(bool(command.get('opening_start_control')))
        if report['first_model_close_s'] is None and (flow.get('right_grasp') or {}).get('model_closing_intent'):
            report['first_model_close_s'] = now
        if report['first_contact_monitor_s'] is None and grip.get('contact_monitoring'):
            report['first_contact_monitor_s'] = now
        if target >= report['arm_opening_mm'] and report['first_open_command'] is None:
            report['first_open_command'] = dict(time_s=now, command_mm=target,
                feedback_mm=opening, drive_nm=command['effort_nm'])
        if opening >= report['arm_opening_mm'] and report['first_open_feedback_s'] is None:
            report['first_open_feedback_s'] = now
        if previous is None or min(previous, target) - opening < gap_mm:
            window.clear()
        elif report['first_stall'] is None:
            window.append((source, now, opening))
            while len(window) > 1 and source - window[1][0] >= window_ns:
                window.popleft()
            if source - window[0][0] >= window_ns:
                positions = [sample[2] for sample in window]
                if max(positions) - min(positions) <= span_mm + 1e-9:
                    report['first_stall'] = dict(start_s=window[0][1], detected_s=now,
                        previous_command_mm=previous, feedback_mm=opening,
                        drive_nm=command['effort_nm'], feedback_nm=feedback['effort_nm'])
        previous = target
    return report if report['samples'] else None


def summarize_coordination(trajectory, metadata):
    """分别统计同周期的位置误差与实测力矩误差，不推断接触或抓取成功。"""
    report = {
        '说明': '位置与反馈均使用 CAN 开口坐标，力矩保留符号；统计不参与停机，不代表抓取成功。',
        'sample_alignment': '反馈采样早于本周期下发，含运动与通信延迟，不是新指令执行后的测量值',
        'position_group_mm': 1.,
        'position_group_usage': '仅按开口误差不超过 1 mm 分组，检查位置接近目标时的力矩差异',
        'sides': {},
    }
    report['schema_version']='piper_gripper_coordination/2'
    events={}
    for row in trajectory:
        flow=row.get('grasp_flow') or {}
        grip=flow.get('transport_grip') or {}
        phase=grip.get('phase')
        if phase in ('settling','holding','released_hold','post_release_follow','post_release_parked','empty_closing','empty_closed'):
            events.setdefault(phase,row['motion_elapsed_s'])
        if flow.get('phase')=='preclosing' and 'left_preclose' not in events:
            events['left_preclose']=row['motion_elapsed_s']
            events['left_intent_chunks']=flow.get('closing_intent_chunks')
        if (flow.get('arm_sequence') or {}).get('phase')=='left_settle':
            events.setdefault('left_settle',row['motion_elapsed_s'])
    if events:
        report['task_events']=events
        if 'empty_closing' in events and 'released_hold' in events:
            report['release_to_empty_close_s']=events['empty_closing']-events['released_hold']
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
    opening = right_box_opening(trajectory)
    if opening is not None:
        report['right_box_opening'] = opening
    return report
