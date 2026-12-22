"""不连接硬件：双臂交替执行、示教到位交接和末段回位门禁。"""
import copy
import json
from pathlib import Path
import unittest

import numpy as np

from pi05_arm_sequence import ArmSequence, ROLES, load_settings
from pi05_pregrasp_motion import flange_transform


def production_settings():
    path = Path(__file__).resolve().parents[2] / 'config/pi05_grasp_flow_banana_box.gripper.v1.json'
    return json.loads(path.read_text())


def synthetic_config():
    cfg = production_settings()['arm_sequence']
    for key in ('entry_mode', 'release_retreat_mm', 'kinematics_evidence'):
        cfg['place_handoff_settle'].pop(key, None)  # 保留旧参考入口回归，退出入口另有独立用例。
    refs = {}
    for role, angle in zip(ROLES, (.3, .5, .7, .9, 1., 1.1, 0., 0.)):
        refs[role] = [{'episode_id': 'train-example', 'joint_pose_rad': [angle, 0., 0., 0., 0., 0.]}]
    return {'settings': cfg, 'references': refs}


class SequenceTests(unittest.TestCase):
    def setUp(self):
        self.config = synthetic_config()
        self.command = np.zeros(16)
        self.actual = self.command.copy()
        self.seq = ArmSequence(self.config, self.command, np.full(12, -1.2), np.full(12, 1.2))
        self.now = 0.
        self.sequence = 0
        self.banana = 'released'
        self.contact = False

    def tick(self, *, model=None, fresh=True, follow=True, released=None, handoff_model=None, desired_model=None,
             empty_closed=False):
        self.now += .02
        if fresh:
            self.sequence += 1
        if model is None:
            # 两臂和夹爪都不断抖动的预测；静止由执行层负责。
            model = np.ones(16) * (.1 if self.sequence % 2 else -.1)
            if type(self.seq.active_arm) is int:
                arm = self.seq.active_arm
                model[arm * 7:arm * 7 + 6] = 0.
                baseline = {'left_banana': 0., 'left_retract': 0., 'right_lift': .4,
                            'left_lid': .7, 'right_place': .9, 'left_settle': 1., 'right_final': 1.1}.get(self.seq.phase, 0.)
                noise = .05 if self.seq.phase in ('left_banana', 'left_retract', 'right_lift') else .005
                model[arm * 7] = baseline + (noise if self.sequence % 2 else -noise)
                next_goal = {'left_lid': .9, 'right_place': 1., 'left_settle': 1.1}.get(self.seq.phase)
                if next_goal is not None:
                    model[(1-arm)*7:(1-arm)*7+6] = 0.
                    model[(1-arm)*7] = next_goal
        event = self.seq.update(now=self.now, actual=self.actual, command=self.command,
            model=model, sequence=self.sequence, banana_phase=self.banana, transport_active=self.contact,
            transport_released=not self.contact if released is None else released,handoff_model=handoff_model,
            transport_empty_closed=empty_closed,
            right_end_pose=np.r_[flange_transform(self.actual[7:13])[:3, 3], 0., 0., 0.])
        desired = self.seq.guide(model if desired_model is None else desired_model, self.command, .02)
        self.command = self.seq.apply(desired)
        if follow:
            self.actual = self.command.copy()
        return event

    def advance(self, phase, steps=600):
        for _ in range(steps):
            if self.seq.phase == 'right_place':self.contact = False
            self.tick()
            if self.seq.phase == phase:
                return
        self.fail('未进入阶段：' + phase + '；' + str(self.seq.record()))

    def test_only_active_arm_and_its_gripper_can_change(self):
        self.banana = 'holding'
        for _ in range(50):
            self.tick()
            np.testing.assert_array_equal(self.command[self.seq.indices(1)], np.zeros(8))
        self.assertEqual(self.seq.phase, 'left_banana')
        self.assertTrue(self.seq.frozen(1))

    def test_noisy_model_does_not_prevent_demonstrated_goal_and_handoff(self):
        self.advance('right_lift')
        left = self.command[self.seq.indices(0)].copy()
        self.contact = True
        # 给出大致搬运位置，之后近场收敛不再追逐模型目标。
        self.command[7] = self.actual[7] = .4
        self.advance('left_lid')
        self.assertAlmostEqual(self.command[7], .5)
        right = self.command[self.seq.indices(1)].copy()
        self.assertFalse(self.seq.allows_gripper_release)
        self.command[0] = self.actual[0] = .65
        for _ in range(600):
            self.tick()
            if self.seq.phase == 'right_place':
                break
            np.testing.assert_array_equal(self.command[self.seq.indices(1)], right)
        self.assertEqual(self.seq.phase, 'right_place')
        self.assertAlmostEqual(self.command[0], .7, delta=.006)
        self.assertTrue(self.seq.allows_gripper_release)
        self.assertAlmostEqual(left[0], .3)

    def test_box_contact_is_required_before_lift_handoff(self):
        self.advance('right_lift')
        self.command[7] = self.actual[7] = .5
        for _ in range(100):
            self.tick()
        self.assertEqual(self.seq.phase, 'right_lift')
        self.assertIsNone(self.seq.goal)
        self.assertFalse(self.seq.allows_gripper_release)

    def test_unconfirmed_contact_pause_cannot_select_a_transport_goal(self):
        self.advance('right_lift')
        actual=self.command.copy();actual[7]=.5
        for _ in range(40):
            self.now+=.02;self.sequence+=1
            self.seq.update(now=self.now,actual=actual,command=actual,model=actual,
                sequence=self.sequence,banana_phase='released',transport_active=True,transport_confirmed=False)
        self.assertIsNone(self.seq.goal)
        self.assertEqual(self.seq.record()['waiting_for'],'right_gripper_contact')
        self.assertIsNone(self.seq.record()['nearest_reference_error'])

    def test_far_reference_does_not_move_arm_or_latch_arbitrary_pose(self):
        self.tick()
        self.actual[0] = self.command[0] = -1.
        for _ in range(60):
            self.tick(follow=False)
        self.assertIsNone(self.seq.goal)
        self.assertEqual(self.seq.phase, 'left_retract')

    def test_goal_requires_actual_arrival_and_stability(self):
        self.tick()
        self.actual[0] = .2
        for _ in range(160):
            self.tick(follow=False)
        self.assertIsNotNone(self.seq.goal)
        self.assertEqual(self.seq.phase, 'left_retract')
        self.assertAlmostEqual(self.command[0], .3)

    def test_reference_projection_never_relaxes_command_limits(self):
        self.seq.upper[0] = .25
        self.advance('right_lift')
        self.assertAlmostEqual(self.command[0], .25)

    def test_near_goal_discrete_braking_keeps_guide_speed_and_acceleration_bounded(self):
        velocities = []
        for _ in range(200):
            previous = self.command.copy()
            self.tick()
            if self.seq.goal is not None:
                velocities.append((self.command[0] - previous[0]) / .02)
            if self.seq.phase == 'right_lift':
                break
        self.assertGreater(len(velocities), 20)
        self.assertLessEqual(np.max(abs(np.rad2deg(velocities))), self.seq.cfg['guide_velocity_deg_s'] + 1e-8)
        self.assertLessEqual(np.max(abs(np.rad2deg(np.diff(velocities)))) / .02,
                             self.seq.cfg['guide_acceleration_deg_s2'] + 1e-8)

    def test_distinct_reference_is_selected_without_averaging(self):
        row = copy.deepcopy(self.config['references']['left_wait'][0])
        row.update(episode_id='different-example', joint_pose_rad=[-.3, 0., 0., 0., 0., 0.])
        self.seq.refs['left_wait'].append(row)
        self.advance('right_lift')
        self.assertAlmostEqual(abs(self.command[0]), .3)

    def final_stage(self):
        self.advance('right_lift')
        self.contact = True
        self.command[7] = self.actual[7] = .4
        self.advance('left_lid')
        self.command[0] = self.actual[0] = .65
        self.advance('right_final')
        self.contact = False
        self.command[7] = self.actual[7] = 1.1
        for _ in range(250):
            self.tick()
            if self.seq.final_ready:
                return
        self.fail('末段放置参考未到位')

    def test_both_return_requires_final_pose_no_contact_and_multiple_fresh_chunks(self):
        self.final_stage()
        before = self.command.copy()
        for _ in range(50):
            self.tick(model=np.zeros(16), fresh=False)
        self.assertEqual(self.seq.phase, 'right_final')
        np.testing.assert_array_equal(self.command, before)
        self.contact = True
        for _ in range(30):
            self.tick(model=np.zeros(16))
        self.assertEqual(self.seq.phase, 'right_final')
        self.contact = False
        for _ in range(35):
            self.tick(model=np.zeros(16))
        self.assertEqual(self.seq.phase, 'both_return')
        self.assertFalse(self.seq.holds)
        for _ in range(40):
            self.tick(model=np.zeros(16))
        self.assertEqual(self.seq.phase, 'returned')
        self.assertEqual(set(self.seq.holds), {0, 1})

    def test_feedback_gap_and_sequence_rollback_are_refused(self):
        self.tick()
        self.now += .2
        with self.assertRaisesRegex(ValueError, '反馈周期中断'):
            self.tick()
        self.setUp()
        self.tick()
        self.sequence = -1
        with self.assertRaises(ValueError):
            self.tick()

    def test_phase_timeout_does_not_silently_let_both_arms_move(self):
        self.tick()
        self.seq.phase_at = -100.
        with self.assertRaisesRegex(ValueError, '阶段超时'):
            self.tick()
        self.assertTrue(self.seq.frozen(1))

    def test_actual_inactive_arm_drift_stops_without_unfreezing(self):
        self.banana = 'holding'
        for _ in range(40):
            self.tick()
        self.actual[7] = np.deg2rad(4.)
        with self.assertRaisesRegex(ValueError, '实测持续漂移'):
            for _ in range(20):
                self.tick(follow=False)
        self.assertTrue(self.seq.frozen(1))

    def test_production_config_is_bound_only_to_14_training_demonstrations(self):
        cfg = load_settings(production_settings())
        self.assertEqual({len(rows) for rows in cfg['references'].values()}, {14})
        settings = production_settings()
        settings['arm_sequence']['references']['sha256'] = '0' * 64
        with self.assertRaisesRegex(ValueError, '摘要不一致'):
            load_settings(settings)

    def test_lid_path_is_not_replaced_even_after_raised_reference_seen(self):
        self.seq._change('left_lid', 0, 0., self.command)
        self.seq.goal_role = 'left_raised'
        self.seq.goal = np.array([.7, 0., 0., 0., 0., 0.])
        model = np.ones(16) * .8
        guided = self.seq.guide(model, self.command, .02)
        np.testing.assert_array_equal(guided[:7], model[:7])
        np.testing.assert_array_equal(guided[self.seq.indices(1)], self.command[self.seq.indices(1)])
        self.assertEqual(self.seq.record()['trajectory_source'], 'model')

    def test_low_posture_cannot_skip_lid_raise_or_replace_model_path(self):
        # 旧的闭盖后left_post不能被当成抬盖参考。
        self.command[0] = self.actual[0] = 1.
        self.command[7] = self.actual[7] = .5
        self.seq.actual = self.actual.copy()
        self.seq._change('left_lid', 0, 0., self.command)
        for _ in range(80):
            model = self.command.copy();model[7] = .9
            self.tick(model=model)
        self.assertEqual(self.seq.phase, 'left_lid')
        self.assertIsNone(self.seq.goal)
        self.assertFalse(self.seq.allows_gripper_release)

    def test_handoff_needs_fresh_other_intent_and_finished_active_motion(self):
        self.command[0] = self.actual[0] = .7
        self.command[7] = self.actual[7] = .5
        self.seq.actual = self.actual.copy()
        self.seq._change('left_lid', 0, 0., self.command)
        for _ in range(100):
            model = self.command.copy();model[7] = .9
            self.tick(model=model, fresh=False)
        self.assertEqual(self.seq.phase, 'left_lid')
        for _ in range(50):
            model = self.command.copy();model[7] = .9;model[0] = 1.1
            self.tick(model=model, follow=False)
        self.assertEqual(self.seq.phase, 'left_lid')
        self.command[0] = self.actual[0] = .7
        for _ in range(60):
            model = self.command.copy();model[7] = .9
            self.tick(model=model)
            if self.seq.phase == 'right_place':break
        self.assertEqual(self.seq.phase, 'right_place')

    def test_right_place_cannot_handoff_until_gripper_unloads(self):
        self.command[0] = self.actual[0] = .7
        self.command[7] = self.actual[7] = .9
        self.seq.actual = self.actual.copy()
        self.seq._change('right_place', 1, 0., self.command)
        self.contact = True
        for _ in range(70):self.tick()
        self.assertEqual(self.seq.phase, 'right_place')
        self.contact = False
        self.advance('left_settle')

    def test_invalid_handoff_regions_and_quorums_are_rejected(self):
        for change in ({'handoff_region_deg':[9.] * 6}, {'handoff_min_chunks':1}, {'handoff_remaining_deg':99.}):
            settings = production_settings();settings['arm_sequence'].update(change)
            with self.assertRaises(ValueError):load_settings(settings)

    def test_handoff_selects_an_all_axis_eligible_reference_over_lower_rms(self):
        low_rms = {'episode_id':'outside-one-axis', 'joint_pose_rad':np.deg2rad([8.,0.,0.,0.,0.,0.]).tolist()}
        inside = {'episode_id':'inside-all-axes', 'joint_pose_rad':np.deg2rad([4.] * 6).tolist()}
        self.seq.refs['left_raised'] = [low_rms, inside]
        selected = self.seq._candidate('left_raised', np.zeros(16), np.zeros(16))[-1]
        self.assertEqual(selected['episode_id'], 'inside-all-axes')

    def prepare_boundary_lid(self, enabled=True):
        self.seq.cfg['lid_handoff_settle']['enabled'] = enabled
        self.command[0] = self.actual[0] = .7 + np.deg2rad(4.8)
        self.command[7] = self.actual[7] = .5
        self.seq.actual = self.actual.copy()
        self.seq._change('left_lid', 0, 0., self.command)
        self.now = 1.

    def boundary_model(self, step):
        model = np.zeros(16)
        model[0] = .7 + np.deg2rad(4.8 if (step // 7) % 2 == 0 else 5.2)
        model[7] = .9
        model[6], model[14] = (.02, -.4) if step % 2 else (.06, -.1)
        return model

    def pending_lid(self):
        self.prepare_boundary_lid()
        for i in range(80):
            previous = self.command.copy()
            self.tick(model=self.boundary_model(i), fresh=i % 7 == 0)
            if self.seq.pending_handoff_at is not None:
                np.testing.assert_array_equal(self.command, previous)
                return self.command.copy()
        self.fail('已满足托盖预确认却未锁存')

    def test_boundary_jitter_is_latched_before_final_settle_then_right_is_released(self):
        # 旧实现每0.14秒越过5°边界，永远凑不满0.5秒；新实现先锁存，再确认。
        self.prepare_boundary_lid(enabled=False)
        for i in range(100):self.tick(model=self.boundary_model(i), fresh=i % 7 == 0)
        self.assertEqual(self.seq.phase, 'left_lid')
        self.setUp()
        target = self.pending_lid()
        record = self.seq.record()
        self.assertEqual(record['trajectory_source'], 'handoff_hold')
        self.assertIsNone(record['active_arm'])
        self.assertEqual(record['held_arms'], ['left', 'right'])
        self.assertFalse(self.seq.allows_gripper_release)
        self.assertGreater(abs(target[0] - .7), np.deg2rad(4.))
        started = self.seq.pending_handoff_at
        for i in range(100):
            self.tick(model=self.boundary_model(i), fresh=i % 7 == 0)
            np.testing.assert_array_equal(self.command[self.seq.indices(0)], target[self.seq.indices(0)])
            if self.seq.phase == 'right_place':break
            np.testing.assert_array_equal(self.command[self.seq.indices(1)], target[self.seq.indices(1)])
        self.assertEqual(self.seq.phase, 'right_place')
        self.assertGreaterEqual(self.now - started, .5)
        self.assertTrue(self.seq.allows_gripper_release)

    def test_pending_hold_does_not_handoff_on_one_reused_model_block(self):
        target = self.pending_lid()
        for i in range(50):
            self.tick(model=self.boundary_model(i), fresh=False)
            np.testing.assert_array_equal(self.command, target)
        self.assertEqual(self.seq.phase, 'left_lid')
        self.assertIsNotNone(self.seq.pending_handoff_at)

    def test_lost_right_intent_times_out_with_both_arms_held(self):
        target = self.pending_lid()
        with self.assertRaisesRegex(ValueError, '托盖已锁存'):
            for _ in range(170):self.tick(model=target.copy())
        np.testing.assert_array_equal(self.command, target)
        self.assertEqual(set(self.seq.holds), {0, 1})
        self.assertFalse(self.seq.allows_gripper_release)

    def test_pending_hold_still_refuses_real_feedback_drift(self):
        target = self.pending_lid()
        self.actual[0] = target[0] + np.deg2rad(4.)
        with self.assertRaisesRegex(ValueError, '实测持续漂移'):
            for _ in range(25):self.tick(model=self.boundary_model(0), follow=False)
        self.assertEqual(set(self.seq.holds), {0, 1})

    def test_invalid_lid_hold_settings_are_refused(self):
        for change in ({'entry_min_chunks':1}, {'exit_margin_deg':5.}, {'settle_seconds':3.}, {'typo':1},
                       {'entry_region_deg':[9.]*6}, {'entry_region_deg':[8.]}, {'next_arm_intent_source':'unknown'}):
            settings = production_settings()
            settings['arm_sequence']['lid_handoff_settle'].update(change)
            with self.assertRaises(ValueError):load_settings(settings)

    def test_lid_hold_refuses_a_last_command_not_yet_reached_by_feedback(self):
        self.prepare_boundary_lid()
        self.actual[0] = .7 - np.deg2rad(3.)
        self.command[0] = .7 + np.deg2rad(3.)
        for _ in range(80):
            model = self.command.copy();model[7] = .9
            self.tick(model=model, follow=False)
        self.assertIsNone(self.seq.pending_handoff_at)
        self.assertFalse(self.seq.frozen(0))

    def prepare_placed_box(self):
        self.command[0] = self.actual[0] = .7
        self.command[7] = self.actual[7] = .9 + np.deg2rad(7.8)
        self.seq.actual = self.actual.copy()
        self.seq._change('right_place', 1, 0., self.command)
        self.now = 1.

    def prepare_natural_place(self, retreat=True):
        self.config['settings']['place_handoff_settle'] = production_settings()['arm_sequence']['place_handoff_settle']
        self.seq = ArmSequence(self.config, self.command, np.full(12, -3.), np.full(12, 3.))
        self.command[0] = self.actual[0] = .7
        self.command[7:13] = self.actual[7:13] = np.deg2rad([28.515, 123.289, -102.480, 12.076, 58.217, -50.624])
        self.seq.actual = self.actual.copy();self.seq._change('right_place', 1, 0., self.command)
        self.now = 1.
        self.tick(model=self.command.copy(), released=True)
        if retreat:
            self.command[7:13] = self.actual[7:13] = np.deg2rad([6.8, 105.7, -91.3, 4.4, 65., -25.8])

    def test_release_retreat_latches_natural_pose_without_historical_joint_match_and_waits_for_empty_close(self):
        self.prepare_natural_place()
        for i in range(80):
            model = self.command.copy();model[0] = 1.
            model[7] += np.deg2rad(.1 if i % 2 else -.1)
            self.tick(model=model, fresh=i % 7 == 0, released=True)
            if self.seq.pending_handoff_at is not None:break
        self.assertIsNotNone(self.seq.pending_handoff_at)
        target = self.command.copy()
        self.assertTrue(self.seq.allows_empty_close)
        self.assertTrue(self.seq.frozen(1));self.assertFalse(self.seq.gripper_frozen(1))
        self.assertIsNone(self.seq.goal_source)
        for i in range(40):
            model = self.command.copy();model[0] = 1.;model[7:13] += .01
            self.tick(model=model, released=True)
            np.testing.assert_array_equal(self.command[7:13], target[7:13])
        self.assertEqual(self.seq.phase, 'right_place')
        self.assertEqual(self.seq.waiting_for, 'right_empty_close')
        self.command[13], self.command[15] = -.0011 + .0008, -.04
        self.actual = self.command.copy()
        model = self.command.copy();model[0] = 1.
        self.tick(model=model, released=True, empty_closed=True)
        self.assertEqual(self.seq.phase, 'left_settle')
        self.assertTrue(self.seq.gripper_frozen(1))
        right = self.command[self.seq.indices(1)].copy()
        self.tick(model=model, released=True, empty_closed=True)
        np.testing.assert_array_equal(self.command[self.seq.indices(1)], right)

    def test_natural_place_requires_actual_release_retreat_and_next_intent(self):
        self.prepare_natural_place(retreat=False)
        for _ in range(35):
            model = self.command.copy();model[0] = 1.
            self.tick(model=model, released=False)
        self.assertEqual(self.seq.waiting_for, 'right_gripper_unload')
        for _ in range(35):
            model = self.command.copy();model[0] = 1.
            self.tick(model=model, released=True)
        self.assertEqual(self.seq.waiting_for, 'right_release_retreat')
        self.assertFalse(self.seq.allows_empty_close)
        self.prepare_natural_place()
        for _ in range(35):self.tick(model=self.command.copy(), released=True)
        self.assertIsNone(self.seq.pending_handoff_at)
        for i in range(35):
            model = self.command.copy();model[0] = 1.
            self.tick(model=model, fresh=False, released=True)
        self.assertIsNone(self.seq.pending_handoff_at)

    def test_natural_place_refuses_missing_end_pose_and_lost_clearance(self):
        self.prepare_natural_place()
        with self.assertRaisesRegex(ValueError, '正解与新鲜右臂末端反馈'):
            self.seq.update(now=self.now+.02, actual=self.actual, command=self.command,
                model=self.command, sequence=self.sequence+1, banana_phase='released',
                transport_active=False, transport_released=True)
        self.prepare_natural_place()
        for i in range(60):
            model=self.command.copy();model[0]=1.
            self.tick(model=model, released=True, fresh=i%7==0)
            if self.seq.pending_handoff_at is not None:break
        self.assertIsNotNone(self.seq.pending_handoff_at)
        self.actual[7:13]=np.deg2rad([28.515,123.289,-102.480,12.076,58.217,-50.624])
        with self.assertRaisesRegex(ValueError,'退出距离不足'):
            self.tick(model=self.command.copy(),released=True,follow=False)

    def test_retreat_guard_blocks_inward_model_target_and_allows_outward(self):
        self.prepare_natural_place()
        for i in range(60):
            model=self.command.copy();model[0]=1.
            self.tick(model=model,released=True,fresh=i%7==0)
            if self.seq.pending_handoff_at is not None:break
        self.assertTrue(self.seq.natural_place_goal)
        held=self.command[7:13].copy()
        inward=self.command.copy();inward[0]=1.
        inward[7:13]=np.deg2rad([28.515,123.289,-102.480,12.076,58.217,-50.624])
        guarded=self.seq.guard_retreat(inward,self.command)
        np.testing.assert_array_equal(guarded[7:13],held)
        outward=self.command.copy();outward[7]-=np.deg2rad(11.5)
        allowed=self.seq.guard_retreat(outward,self.command)
        np.testing.assert_array_equal(allowed[7:13],outward[7:13])

    def test_natural_place_configuration_requires_kinematics_and_empty_close(self):
        for field, value in [('release_retreat_mm', 99.), ('kinematics_evidence', {}),
                             ('verify_tracking_after_hold', False), ('entry_mode', 'unknown')]:
            settings=production_settings();settings['arm_sequence']['place_handoff_settle'][field]=value
            with self.assertRaises(ValueError):load_settings(settings)
        settings=production_settings();settings['transport_grip']['post_release_hold']['empty_close']['enabled']=False
        with self.assertRaises(ValueError):load_settings(settings)

    def place_model(self, step):
        model = self.command.copy()
        model[0] = 1.
        model[7] = .9 + np.deg2rad(7.8 if (step // 7) % 2 == 0 else 8.2)
        model[13], model[15] = (.02, -.4) if step % 2 else (.06, -.1)
        return model

    def pending_place(self):
        self.prepare_placed_box()
        for i in range(80):
            before = self.command.copy()
            self.tick(model=self.place_model(i), fresh=i % 7 == 0)
            if self.seq.pending_handoff_at is not None:
                np.testing.assert_array_equal(self.command, before)
                return before
        self.fail('放盒后未进入保持确认')

    def test_placed_box_handoff_latches_right_then_resumes_left_only(self):
        target = self.pending_place()
        self.assertEqual(self.seq.record()['held_arms'], ['left', 'right'])
        self.assertFalse(self.seq.allows_gripper_release)
        started = self.now
        for i in range(100):
            self.tick(model=self.place_model(i), fresh=i % 7 == 0)
            np.testing.assert_array_equal(self.command[self.seq.indices(1)], target[self.seq.indices(1)])
            if self.seq.phase == 'left_settle':break
            np.testing.assert_array_equal(self.command, target)
        self.assertEqual(self.seq.phase, 'left_settle')
        self.assertGreaterEqual(self.now-started, .5)
        self.assertEqual(self.seq.record()['held_arms'], ['right'])
        self.tick(model=self.place_model(1))
        self.assertGreater(self.command[0], target[0])

    def test_no_place_handoff_without_completed_release_even_if_not_gripping(self):
        self.prepare_placed_box()
        for i in range(80):self.tick(model=self.place_model(i), released=False)
        self.assertIsNone(self.seq.pending_handoff_at)
        self.assertEqual(self.seq.record()['waiting_for'], 'right_gripper_unload')
        self.assertEqual(self.seq.phase, 'right_place')

    def test_place_hold_needs_new_left_intent_and_refuses_loaded_feedback(self):
        target = self.pending_place()
        for i in range(40):self.tick(model=self.place_model(i), fresh=False)
        self.assertEqual(self.seq.phase, 'right_place')
        with self.assertRaisesRegex(ValueError, '右爪未保持卸载'):
            self.tick(model=self.place_model(0), released=False)
        np.testing.assert_array_equal(self.command, target)
        self.assertEqual(set(self.seq.holds), {0, 1})

    def test_place_hold_times_out_if_left_intent_disappears(self):
        target = self.pending_place()
        with self.assertRaisesRegex(ValueError, '右臂放盒已锁存'):
            for _ in range(170):self.tick(model=target.copy())
        np.testing.assert_array_equal(self.command, target)

    def test_place_hold_refuses_drift_and_distant_or_still_moving_targets(self):
        target = self.pending_place()
        self.actual[7] += np.deg2rad(4.)
        with self.assertRaisesRegex(ValueError, '实测持续漂移'):
            for i in range(25):self.tick(model=self.place_model(i), follow=False)
        self.assertEqual(set(self.seq.holds), {0, 1})
        self.setUp();self.prepare_placed_box()
        self.command[7] = self.actual[7] = .9 + np.deg2rad(9.)
        for _ in range(80):
            model=self.command.copy();model[0]=1.
            self.tick(model=model)
        self.assertIsNone(self.seq.pending_handoff_at)
        self.setUp();self.prepare_placed_box()
        for _ in range(80):
            model=self.command.copy();model[0]=1.;model[7]+=.2
            self.tick(model=model, follow=False)
        self.assertIsNone(self.seq.pending_handoff_at)

    def test_invalid_place_hold_region_or_source_settings_are_refused(self):
        for change in ({'entry_region_deg':[9.]*6}, {'entry_region_deg':[8.]}, {'entry_min_chunks':1},
                       {'enabled':1}, {'settle_span_deg':4.}, {'next_arm_intent_source':'unknown'}, {'typo':1}):
            settings=production_settings();settings['arm_sequence']['place_handoff_settle'].update(change)
            with self.assertRaises(ValueError):load_settings(settings)

    def test_placed_box_uses_late_left_intent_but_keeps_short_right_completion_check(self):
        self.prepare_placed_box()
        target=None
        for i in range(100):
            short=self.command.copy();short[0]=.7+np.deg2rad(4.)
            long=short.copy();long[0]=1.;long[7]+=.4
            self.tick(model=long,handoff_model=short,desired_model=short,fresh=i%7==0)
            if self.seq.pending_handoff_at is not None:
                target=self.command.copy();break
        self.assertIsNotNone(target)
        metrics=self.seq.record()['handoff_metrics']
        self.assertEqual(metrics['next_arm_intent_source'],'chunk_end')
        self.assertGreater(metrics['next_arm_intent_deg'],8.)
        self.assertLess(metrics['active_remaining_deg'],1.)
        for i in range(100):
            short=self.command.copy();short[0]=.7+np.deg2rad(4.)
            long=short.copy();long[0]=1.;long[7]+=.4
            self.tick(model=long,handoff_model=short,desired_model=short,fresh=i%7==0)
            np.testing.assert_array_equal(self.command[self.seq.indices(1)],target[self.seq.indices(1)])
            if self.seq.phase=='left_settle':break
        self.assertEqual(self.seq.phase,'left_settle')

    def test_late_left_intent_does_not_override_unfinished_short_right_motion(self):
        self.prepare_placed_box()
        for _ in range(80):
            short=self.command.copy();short[7]+=.2
            long=self.command.copy();long[0]=1.
            self.tick(model=long,handoff_model=short,desired_model=self.command.copy(),follow=False)
        self.assertIsNone(self.seq.pending_handoff_at)
        self.assertGreater(self.seq.record()['handoff_metrics']['active_remaining_deg'],8.)

    def test_legacy_short_horizon_still_cannot_count_late_left_intent(self):
        self.prepare_placed_box()
        self.seq.cfg['place_handoff_settle']['next_arm_intent_source']='short_horizon'
        for _ in range(80):
            short=self.command.copy();short[0]=.7+np.deg2rad(4.)
            long=short.copy();long[0]=1.
            self.tick(model=long,handoff_model=short,desired_model=self.command.copy())
        self.assertIsNone(self.seq.pending_handoff_at)
        self.assertLess(self.seq.record()['handoff_metrics']['next_arm_intent_deg'],8.)

    def prepare_post_hold(self):
        self.command[0]=self.actual[0]=1.+np.deg2rad(7.8)
        self.command[7]=self.actual[7]=.9
        self.seq.actual=self.actual.copy()
        self.seq._change('left_settle',0,0.,self.command)
        self.now=1.

    def post_model(self, step):
        model=self.command.copy()
        model[0]=1.+np.deg2rad(7.8 if (step//7)%2==0 else 8.2)
        model[7]=1.1
        model[6],model[14]=(.02,-.4) if step%2 else (.06,-.1)
        return model

    def pending_post(self):
        self.prepare_post_hold()
        for i in range(100):
            old=self.command.copy()
            self.tick(model=self.post_model(i),fresh=i%7==0)
            if self.seq.pending_handoff_at is not None:
                np.testing.assert_array_equal(self.command,old)
                return old
        self.fail('左臂回落后未锁存')

    def test_post_settle_latches_left_then_hands_off_to_right_without_jitter(self):
        target=self.pending_post()
        self.assertEqual(self.seq.record()['held_arms'],['left','right'])
        for i in range(100):
            self.tick(model=self.post_model(i),fresh=i%7==0)
            np.testing.assert_array_equal(self.command[self.seq.indices(0)],target[self.seq.indices(0)])
            if self.seq.phase=='right_final':break
            np.testing.assert_array_equal(self.command,target)
        self.assertEqual(self.seq.phase,'right_final')
        self.assertEqual(self.seq.record()['held_arms'],['left'])

    def test_post_hold_requires_new_right_intent_and_stops_on_drift(self):
        target=self.pending_post()
        for i in range(40):self.tick(model=self.post_model(i),fresh=False)
        self.assertEqual(self.seq.phase,'left_settle')
        self.actual[0]=target[0]+np.deg2rad(4.)
        with self.assertRaisesRegex(ValueError,'实测持续漂移'):
            for i in range(25):self.tick(model=self.post_model(i),follow=False)
        np.testing.assert_array_equal(self.command,target)

    def test_post_stage_cannot_freeze_a_large_unfinished_left_move(self):
        self.prepare_post_hold()
        for _ in range(80):
            model=self.command.copy();model[0]+=.2;model[7]=1.1
            self.tick(model=model,desired_model=self.command.copy(),follow=False)
        self.assertIsNone(self.seq.pending_handoff_at)

    def pending_final(self):
        self.command[0]=self.actual[0]=1.
        self.command[7]=self.actual[7]=1.1-np.deg2rad(7.8)
        self.seq.actual=self.actual.copy()
        self.seq._change('right_final',1,0.,self.command)
        self.now=1.
        for i in range(100):
            model=self.command.copy();model[7]=1.1-np.deg2rad(7.8 if (i//7)%2==0 else 8.2)
            old=self.command.copy()
            self.tick(model=model,fresh=i%7==0)
            if self.seq.pending_handoff_at is not None:
                np.testing.assert_array_equal(self.command,old)
                return old
        self.fail('末段停留未锁存')

    def test_final_hold_confirms_static_pose_but_keeps_independent_both_return_gate(self):
        target=self.pending_final()
        for i in range(100):
            self.tick(model=target.copy(),fresh=i%7==0)
            np.testing.assert_array_equal(self.command,target)
            if self.seq.final_ready:break
        self.assertTrue(self.seq.final_ready)
        self.assertEqual(self.seq.phase,'right_final')
        self.assertIsNone(self.seq.record()['active_arm'])
        self.assertEqual(self.seq.record()['held_arms'],['left','right'])
        self.assertFalse(self.seq.allows_gripper_release)
        for _ in range(40):self.tick(model=np.zeros(16),fresh=False)
        self.assertEqual(self.seq.phase,'right_final')
        for _ in range(35):self.tick(model=np.zeros(16))
        self.assertIn(self.seq.phase,('both_return','returned'))

    def test_final_hold_refuses_new_contact_or_old_block_only_confirmation(self):
        target=self.pending_final()
        for _ in range(40):self.tick(model=target.copy(),fresh=False)
        self.assertFalse(self.seq.final_ready)
        self.contact=True
        with self.assertRaisesRegex(ValueError,'右爪重新形成夹持'):
            self.tick(model=target.copy())
        np.testing.assert_array_equal(self.command,target)
        self.assertEqual(set(self.seq.holds),{0,1})

    def test_remaining_hold_configs_do_not_accept_large_regions_or_invalid_versions(self):
        for key in ['post_handoff_settle','final_handoff_settle']:
            for change in [{'entry_region_deg':[9.]*6},{'schema_version':'piper_place_handoff_settle/1'},
                           {'entry_min_chunks':1},{'settle_seconds':.1},{'unknown':True}]:
                settings=production_settings();settings['arm_sequence'][key].update(change)
                with self.subTest(key=key,change=change),self.assertRaises(ValueError):load_settings(settings)

    def lid_late_prediction_tick(self, step, *, unfinished=False):
        short=self.command.copy()
        short[0]=.7+np.deg2rad(7.8 if (step//7)%2==0 else 8.2)
        if unfinished:short[0]=self.command[0]+np.deg2rad(10.)
        short[7]=.5+np.deg2rad(4.)
        long=short.copy();long[7]=.9
        return self.tick(model=long,handoff_model=short,desired_model=short,
                         fresh=step%7==0,follow=not unfinished)

    def test_lid_offset_and_late_right_intent_use_the_same_hold_sequence(self):
        self.prepare_boundary_lid()
        self.command[0]=self.actual[0]=.7+np.deg2rad(7.8)
        self.contact=True
        self.seq.cfg['lid_handoff_settle'].pop('entry_region_deg')
        self.seq.cfg['lid_handoff_settle'].pop('next_arm_intent_source')
        for i in range(100):self.lid_late_prediction_tick(i)
        self.assertIsNone(self.seq.pending_handoff_at)
        self.assertEqual(self.seq.phase,'left_lid')
        self.setUp();self.prepare_boundary_lid()
        self.command[0]=self.actual[0]=.7+np.deg2rad(7.8)
        self.contact=True
        target=None
        for i in range(100):
            old=self.command.copy()
            self.lid_late_prediction_tick(i)
            if self.seq.pending_handoff_at is not None:
                np.testing.assert_array_equal(self.command,old)
                target=old;break
        self.assertIsNotNone(target)
        self.assertEqual(self.seq.record()['handoff_metrics']['next_arm_intent_source'],'chunk_end')
        for i in range(100):
            self.lid_late_prediction_tick(i)
            np.testing.assert_array_equal(self.command[self.seq.indices(0)],target[self.seq.indices(0)])
            if self.seq.phase=='right_place':break
        self.assertEqual(self.seq.phase,'right_place')
        self.assertTrue(self.seq.allows_gripper_release)

    def test_late_right_intent_cannot_lock_unfinished_left_lid_motion(self):
        self.prepare_boundary_lid()
        self.command[0]=self.actual[0]=.7+np.deg2rad(7.8)
        self.contact=True
        for i in range(100):self.lid_late_prediction_tick(i,unfinished=True)
        self.assertIsNone(self.seq.pending_handoff_at)
        self.assertEqual(self.seq.phase,'left_lid')

    def test_released_place_can_pause_before_precise_tracking_but_must_verify_it_afterward(self):
        self.prepare_placed_box()
        target=None
        for i in range(100):
            self.actual[12]=self.command[12]-np.deg2rad(2.5)
            step=i%16
            model=self.command.copy();model[12]=np.deg2rad(.5*(step if step<=8 else 16-step));model[0]=1.
            self.tick(model=model,follow=False)
            if self.seq.pending_handoff_at is not None:
                target=self.command.copy();break
        self.assertIsNotNone(target)
        # 实测稳定但仍落后2.5°时，不能放行；暂停后仍需原2°跟随门槛。
        for _ in range(35):
            model=target.copy();model[0]=1.
            self.tick(model=model,follow=False)
            np.testing.assert_array_equal(self.command,target)
        self.assertEqual(self.seq.phase,'right_place')
        self.assertEqual(self.seq.record()['waiting_for'],'held_feedback_tracking')
        self.actual=target.copy()
        for _ in range(45):
            model=target.copy();model[0]=1.
            self.tick(model=model)
            if self.seq.phase=='left_settle':break
        self.assertEqual(self.seq.phase,'left_settle')

    def test_post_release_pause_does_not_accept_excessive_tracking_or_activity(self):
        self.prepare_placed_box()
        self.actual[7]=self.command[7]-np.deg2rad(3.5)
        for _ in range(60):
            model=self.command.copy();model[0]=1.
            self.tick(model=model,follow=False)
        self.assertIsNone(self.seq.pending_handoff_at)
        self.setUp();self.prepare_placed_box()
        for i in range(80):
            self.actual[12]=np.deg2rad(2. if i%2 else -2.)
            model=self.command.copy();model[0]=1.
            self.tick(model=model,follow=False)
        self.assertIsNone(self.seq.pending_handoff_at)



if __name__ == '__main__':
    unittest.main()
