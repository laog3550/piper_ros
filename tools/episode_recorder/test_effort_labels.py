"""力矩保持、未知前缀和使能/连续性失效的数值回归。"""
from gripper_effort_labels import EffortLabels


def timeline(commands, feedback=None):
    return EffortLabels(commands, feedback or [(t, 0x40) for t in range(0, 3001, 5)], 100)


def test_sparse_command_is_held_with_continuous_enabled_feedback():
    labels = timeline([(20, 1., True)])
    assert labels.at(10)[1]['valid'] is False
    assert labels.at(2000)[0] == 1.
    assert labels.at(2000)[1]['held_ns'] == 1980
    assert labels.at(3200)[1]['valid'] is False


def test_disablement_and_invalid_commands_clear_anchor_until_new_command():
    labels = timeline([(20, 1., True), (50, 0., False), (100, .5, True)])
    assert labels.at(40)[1]['valid']
    assert not labels.at(80)[1]['valid']
    assert labels.at(200)[0] == .5
    labels = timeline([(20, 1., True), (100, .7, True)], [(0, 0x40), (40, 0), (50, 0x40), (100, 0x40)])
    assert not labels.at(60)[1]['valid']
    assert labels.at(110)[0] == .7


def test_feedback_gap_fault_and_homing_change_require_new_anchor():
    for index, feedback in enumerate(([(0, 0x40), (30, 0x40), (500, 0x40), (550, 0x40)],
                     [(0, 0x40), (30, 0x41), (40, 0x40), (550, 0x40)],
                     [(0, 0x40), (30, 0xc0), (40, 0xc0), (550, 0xc0)])):
        labels = timeline([(10, 1., True), (540, .6, True)], feedback)
        assert not labels.at(505)[1]['valid']
        # 新命令也不能掩盖该命令之后才被观测到的长反馈中断。
        assert labels.at(555)[1]['valid'] == (index == 0)
