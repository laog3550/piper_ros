"""采集、转换与模型共用的位置/夹爪力矩字段契约；不依赖 ROS 安装。"""
CONTROL_MODES = ('position', 'position_effort')
CONFIRMED_LAST_FRAME_POLICY = 'user_confirmed_last_top_frame_in_contiguous_segment/1'
EFFORT_SOURCES = ('follower_next_state', 'command')
EFFORT_ACTION_SPACE = 'absolute_joint_position_gripper_effort'


def recorded_effort_source(fields):
    return fields.get('effort_action_source',
                      'command' if fields.get('gripper_effort', {}).get('action_source') == 'master_target_0x159'
                      else 'follower_next_state')


def control_spec(mode='position', arms=('left', 'right'), effort_action_source='follower_next_state'):
    if mode not in CONTROL_MODES:
        raise ValueError('control_mode 必须为 position 或 position_effort')
    if tuple(arms) not in (('left',), ('right',), ('left', 'right')):
        raise ValueError('执行臂须为 left、right 或按 left/right 排列的双臂')
    if effort_action_source not in EFFORT_SOURCES:
        raise ValueError('effort_action_source 必须为 follower_next_state 或 command')
    measured = effort_action_source == 'follower_next_state'
    names = [f'{arm}.{joint}' for arm in arms
             for joint in (*[f'joint{i}' for i in range(1, 7)], 'gripper')]
    if mode == 'position_effort':
        names += [f'{arm}.gripper_effort' for arm in arms]
    return {'control_mode': mode, 'action_space': (EFFORT_ACTION_SPACE if mode == 'position_effort'
                                                  else 'absolute_joint_position_7'),
            'state_action_dim': len(names), 'feature_names': names,
            **({'effort_action_source': effort_action_source,
                'gripper_effort': {'schema_version': 'piper_gripper_effort/2' if measured else 'piper_gripper_effort/1', 'unit': 'N·m',
                                   'action_source': 'follower_next_state_0x2A8' if measured else 'master_target_0x159',
                                   'state_source': 'slave_feedback_0x2A8',
                                   'layout': 'positions_then_efforts',
                                   'semantics': 'desired_measured_effort_nm' if measured else 'command_effort_nm',
                                   'range_nm': [-32.768, 32.767] if measured else [0., 5.]},
                'action_mask': {'schema_version': 'piper_action_mask/1',
                                'unknown_placeholder': 0., 'normalization': 'valid_entries_only',
                                'loss': 'per_step_valid_dimension_mean',
                                'effort_policy': ('next_enabled_feedback' if measured else
                                                  'latched_command_with_continuous_enabled_feedback')}}
               if mode == 'position_effort' else {})}
