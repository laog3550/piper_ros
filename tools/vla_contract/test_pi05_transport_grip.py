"""无硬件验证搬运保持、正常放下、失稳停机及实际CAN夹爪载荷。"""
import json
from pathlib import Path
import unittest

import numpy as np

from pi05_chunk_guard import RAW_CLOSED
from pi05_chunk_guard import Limiter, gripper_command_counts
from pi05_gripper_control import MeasuredEffortControl
from pi05_transport_grip import ApproachSettleGate, TransportGripHold, TransportGripRefused, validate_settings


def settings(**changes):
    path = Path(__file__).resolve().parents[2] / 'config/pi05_grasp_flow_banana_box.gripper.v1.json'
    value = json.loads(path.read_text())['transport_grip']
    return {**value, **changes}


def state(opening_mm=9., effort=-.4):
    value = np.zeros(16)
    value[13] = RAW_CLOSED[1] + opening_mm / 1000
    value[15] = effort
    return value


def feedback(opening_mm=10., effort=-.4, status=64):
    return [{}, {'position_m': opening_mm / 1000, 'effort_nm': effort, 'status': status}]


class TransportGripTests(unittest.TestCase):
    def setUp(self):
        config = settings()
        config['post_release_hold']['empty_close'].pop('target_source', None)
        self.hold = TransportGripHold(config, closing_sign=-1)
        self.now = 0.
        self.sequence = 0

    def tick(self, *, command=None, model=None, fb=None, advance_sequence=True, allow_release=True, acquisition=True,
             hold_release=False, close_release=False, model_close_target=None):
        self.now += .02
        if advance_sequence:
            self.sequence += 1
        return self.hold.update(now=self.now, command=state() if command is None else command,
                                feedback=feedback() if fb is None else fb,
                                model=state() if model is None else model, sequence=self.sequence,
                                allow_release=allow_release,allow_acquisition_hold=acquisition,
                                hold_after_release=hold_release,close_after_release=close_release,
                                model_close_target=model_close_target)

    def latch(self):
        self.tick(command=state(40., .1), model=state(40., .1), fb=feedback(40., .1))
        for _ in range(30):
            if self.tick() == 'locked':
                return
        self.fail('持续真实接触未锁存')

    def mature(self):
        for _ in range(55):
            self.tick()

    def test_never_latches_empty_closed_gripper_or_opening_effort(self):
        for _ in range(60):
            self.tick(fb=feedback(.8, -.4))
        self.assertFalse(self.hold.active)
        self.tick(command=state(40.), model=state(40.), fb=feedback(40.))
        for _ in range(60):
            self.tick(fb=feedback(10., .4))
        self.assertFalse(self.hold.active)

    def test_brief_or_unstable_contact_does_not_latch(self):
        self.tick(command=state(40.), model=state(40.), fb=feedback(40.))
        for index in range(100):
            self.tick(fb=feedback(10. if index % 2 else 11.))
        self.assertFalse(self.hold.active)
        for index in range(60):
            self.tick(fb=feedback(10., -.4 if index % 10 else 0.))
        self.assertFalse(self.hold.active)

    def test_hold_changes_only_right_gripper_and_freezes_encoded_payload(self):
        self.latch()
        control = MeasuredEffortControl([1., 1.], [-1, -1])
        control.command(state()[13], 1, target_effort_nm=-.4, actual_effort_nm=-.3,
                        actual_position_m=.010, status=64, now=self.now)
        old_output, old_error = control.outputs[1], control.errors[1]
        payloads = []
        for index in range(60):
            proposed = state(70. if index % 2 else 0., -.8 if index % 2 else .5)
            proposed[:13] = np.arange(13) * .01 + index * .001
            self.tick(model=proposed)
            applied = self.hold.apply(proposed)
            np.testing.assert_array_equal(applied[:13], proposed[:13])
            self.assertEqual(applied[14], proposed[14])
            np.testing.assert_array_equal(applied[[13, 15]], state()[[13, 15]])
            payload, record = control.command(applied[13], 1, target_effort_nm=applied[15],
                actual_effort_nm=-.3 if index % 2 else -.7, actual_position_m=.010,
                status=64, now=self.now, freeze=self.hold.active)
            payloads.append(payload)
            self.assertLessEqual(record['effort_nm'], 1.)
        self.assertEqual(len(set(payloads)), 1)
        self.assertEqual(control.outputs[1], old_output)
        self.assertEqual(control.errors[1], old_error)

    def test_release_needs_opening_and_unload_duration_and_new_chunks(self):
        self.latch(); self.mature()
        for _ in range(30):
            self.tick(model=state(30., -.4))
        self.assertTrue(self.hold.active)
        for _ in range(20):
            self.tick(model=state(30., .1))
        self.tick(model=state())
        self.assertTrue(self.hold.active)
        for _ in range(40):
            self.tick(model=state(30., .1), advance_sequence=False)
        self.assertTrue(self.hold.active)
        event = None
        for _ in range(4):
            event = self.tick(model=state(30., .1))
            if event == 'release_committed':
                break
        self.assertEqual(event, 'release_committed')
        self.assertFalse(self.hold.active)

    def test_pose_handoff_blocks_early_release_and_requires_new_confirmation(self):
        self.latch();self.mature()
        for _ in range(60):self.tick(model=state(30., .1), allow_release=False)
        self.assertTrue(self.hold.active)
        self.assertEqual(self.hold.record()['release_confirmed_chunks'], 0)
        for _ in range(10):self.tick(model=state(30., .1), allow_release=True)
        self.assertTrue(self.hold.active)
        for _ in range(20):
            if self.tick(model=state(30., .1)) == 'release_committed':break
        self.assertEqual(self.hold.phase, 'releasing')

    def test_release_commits_model_opening_while_joints_keep_moving_then_rearms(self):
        self.latch(); self.mature()
        model = state(30., .1)
        model[7:13] = .3
        for _ in range(30):
            event = self.tick(model=model)
            if event == 'release_committed':
                break
        self.assertEqual(event, 'release_committed')
        for _ in range(10):
            self.tick(model=state())
            proposed = state()
            proposed[7:13] = .8
            applied = self.hold.apply(proposed)
            np.testing.assert_array_equal(applied[7:13], proposed[7:13])
            np.testing.assert_array_equal(applied[[13, 15]], model[[13, 15]])
        for _ in range(10):
            self.tick(fb=feedback(30., .1))
        self.assertIn(self.hold.phase, ('await_open', 'await_contact'))
        for _ in range(30):
            event = self.tick()
            if event == 'locked':
                break
        self.assertEqual(event, 'locked')

    def test_slip_stops_and_keeps_last_target_instead_of_releasing(self):
        self.latch()
        with self.assertRaisesRegex(TransportGripRefused, '接触持续失稳'):
            for _ in range(20):
                self.tick(fb=feedback(14., 0.))
        self.assertTrue(self.hold.active)
        self.assertEqual(self.hold.phase, 'fault')
        self.assertEqual(self.hold.apply(state(60., .1))[13], state()[13])

    def test_loaded_contraction_continues_without_pause_target_change_or_new_inference_block(self):
        self.latch();locked_at=self.hold.locked_at;target=self.hold.target.copy()
        control=MeasuredEffortControl([1.,1.],[-1,-1]);control.outputs[1]=.698
        payloads=[]
        for i in range(65):
            event=self.tick(command=target,fb=feedback(6.8,-.73),advance_sequence=False)
            self.assertIsNone(event)
            self.assertEqual(self.hold.phase,'holding');self.assertTrue(self.hold.confirmed)
            self.assertFalse(self.hold.joints_held)
            proposed=state(80.,.3);proposed[7:13]=i*.001
            applied=self.hold.apply(proposed)
            np.testing.assert_array_equal(applied[7:13],proposed[7:13])
            np.testing.assert_array_equal(applied[self.hold.indices],target[self.hold.indices])
            payload,_=control.command(applied[13],1,target_effort_nm=applied[15],actual_effort_nm=-.73,
                actual_position_m=.0068,status=64,now=self.now,freeze=self.hold.active)
            payloads.append(payload)
        self.assertTrue(self.hold.contraction_accepted)
        self.assertEqual(self.hold.minimum_held_opening_mm,6.8)
        self.assertEqual(self.hold.locked_at,locked_at)
        self.assertEqual(len(set(payloads)),1)
        json.dumps(self.hold.record())

    def test_after_contraction_opening_back_out_or_contact_loss_still_stops(self):
        for case,opening,effort in [('opens',9.2,-.73),('lost',6.8,0.),('weak',6.8,-.1),('empty',1.5,-.73)]:
            self.setUp();self.latch();target=self.hold.target.copy()
            self.tick(command=target,fb=feedback(6.8,-.73))
            with self.subTest(case=case),self.assertRaisesRegex(TransportGripRefused,'接触持续失稳'):
                for _ in range(20):self.tick(command=target,fb=feedback(opening,effort))
            self.assertTrue(self.hold.active)
            np.testing.assert_array_equal(self.hold.target,target)

    def test_legacy_contraction_mode_keeps_original_absolute_width_protection(self):
        self.hold=TransportGripHold(settings(contraction_mode='strict_width'),closing_sign=-1)
        self.latch()
        with self.assertRaisesRegex(TransportGripRefused,'接触持续失稳'):
            for _ in range(20):self.tick(fb=feedback(6.8,-.73))
        with self.assertRaises(ValueError):validate_settings(settings(contraction_mode='unknown'))

    def test_hold_timeout_never_opens(self):
        self.hold = TransportGripHold(settings(max_hold_seconds=10.), closing_sign=-1)
        self.latch()
        with self.assertRaisesRegex(TransportGripRefused, '保持超时'):
            for _ in range(510):
                self.tick()
        self.assertTrue(self.hold.active)

    def test_fault_feedback_invalid_values_and_time_are_rejected(self):
        for fb in [feedback(status=0), feedback(status=65), feedback(effort=float('nan'))]:
            with self.subTest(fb=fb):
                self.setUp()
                with self.assertRaises(TransportGripRefused):
                    self.tick(fb=fb)
        self.setUp(); self.tick()
        self.now += .2
        with self.assertRaises(TransportGripRefused):
            self.tick()
        for value in [np.zeros(14), state(effort=float('nan'))]:
            self.setUp()
            with self.assertRaises(TransportGripRefused):
                self.tick(model=value)

    def test_settings_and_two_dimensional_apply(self):
        for change in [{'typo': 1}, {'enabled': 1}, {'side': 'left'},
                       {'release_min_chunks': 1}, {'release_effort_nm': .1, 'contact_effort_nm': .05}]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                validate_settings(settings(**change))
        self.latch()
        desired = np.tile(state(60., .5), (16, 1))
        applied = self.hold.apply(desired)
        np.testing.assert_array_equal(applied[:, [13, 15]], np.tile(state()[[13, 15]], (16, 1)))
        self.assertIn('右夹爪', self.hold.metadata()['说明'])
        json.dumps(self.hold.record())

    def source_tick(self, opening=10., effort=-.4, *, source=None, command=None, model=None, acquisition=True):
        fb = feedback(opening, effort)
        fb[1]['source_monotonic_ns'] = round((self.now + .02 - .005) * 1e9) if source is None else source
        return self.tick(command=state() if command is None else command, model=model, fb=fb,
                         allow_release=False,acquisition=acquisition)

    def acquire_candidate(self):
        self.source_tick(40., .1, command=state(40., .1), model=state(40., .1))
        for i in range(10):
            event = self.source_tick(10. if i % 2 else 10.6)
            if event == 'contact_candidate':return
        self.fail('连续独立强接触未进入暂停验证')

    def test_acquisition_pauses_right_joints_but_does_not_claim_confirmed_grip(self):
        self.acquire_candidate()
        self.assertEqual(self.hold.phase, 'settling')
        self.assertTrue(self.hold.active)
        self.assertFalse(self.hold.confirmed)
        target = self.hold.target.copy()
        for i in range(23):
            self.source_tick(10. if i % 2 else 10.6, model=state(60., .1))
            proposed = np.ones(16) * .7
            applied = self.hold.apply(proposed)
            np.testing.assert_array_equal(applied[self.hold.all_indices], target[self.hold.all_indices])
            np.testing.assert_array_equal(applied[:7], proposed[:7])
        self.assertFalse(self.hold.confirmed)  # 0.6 mm波动仍不能通过原0.4 mm门槛。
        for _ in range(30):
            if self.source_tick(10.) == 'locked':break
        self.assertTrue(self.hold.confirmed)
        self.assertFalse(self.hold.joints_held)
        proposed = np.ones(16) * .6
        np.testing.assert_array_equal(self.hold.apply(proposed)[7:13], proposed[7:13])

    def test_candidate_needs_distinct_source_feedback_and_rejects_expired_source(self):
        self.source_tick(40., .1, command=state(40., .1), model=state(40., .1))
        source = round((self.now + .02 - .005) * 1e9)
        for _ in range(3):self.source_tick(source=source)
        self.assertNotEqual(self.hold.phase, 'settling')
        with self.assertRaisesRegex(TransportGripRefused, '反馈源时间戳'):
            for _ in range(3):self.source_tick(source=source)

    def test_candidate_excludes_empty_or_large_opening_contact(self):
        self.source_tick(40., .1, command=state(40., .1), model=state(40., .1))
        for _ in range(6):self.source_tick(63.5, -.4, command=state(62.5), model=state(62.5))
        self.assertNotEqual(self.hold.phase, 'settling')
        for _ in range(20):self.source_tick(.8, -.4, command=state(0.))
        self.assertFalse(self.hold.active)

    def test_unconfirmed_contact_loss_never_releases_joints_or_claw(self):
        self.acquire_candidate()
        with self.assertRaisesRegex(TransportGripRefused, '接触预确认后负载或开口失稳'):
            for _ in range(25):self.source_tick(10., 0.)
        self.assertEqual(self.hold.phase, 'fault')
        self.assertFalse(self.hold.confirmed)
        self.assertTrue(self.hold.joints_held)
        np.testing.assert_array_equal(self.hold.apply(np.ones(16))[self.hold.all_indices],
                                      self.hold.target[self.hold.all_indices])

    def test_unstable_acquisition_times_out_without_weakening_stable_requirement(self):
        self.acquire_candidate()
        with self.assertRaisesRegex(TransportGripRefused, '仍未满足正式夹稳条件'):
            for i in range(90):self.source_tick(10. if i % 2 else 10.6)
        self.assertFalse(self.hold.confirmed)
        self.assertTrue(self.hold.joints_held)

    def test_later_task_phases_can_keep_original_grip_confirmation_without_arm_pause(self):
        self.source_tick(40., .1, command=state(40., .1), model=state(40., .1), acquisition=False)
        for _ in range(25):
            self.source_tick(acquisition=False)
            self.assertFalse(self.hold.joints_held)
        self.assertTrue(self.hold.confirmed)

    def test_acquisition_settings_cannot_bypass_feedback_or_stability_guards(self):
        for change in [{'min_source_samples': 2}, {'effort_nm': .1},
                       {'max_closing_gap_mm': 3.}, {'settle_timeout_seconds': .4},
                       {'enabled': 1}, {'unknown': 1}]:
            acquire = {**settings()['acquisition_hold'], **change}
            with self.subTest(change=change), self.assertRaises(ValueError):
                validate_settings(settings(acquisition_hold=acquire))

    def test_release_completion_requires_release_event_finished_window_and_actual_unload(self):
        self.assertFalse(self.hold.release_completed)
        self.latch();self.mature()
        for _ in range(30):
            if self.tick(model=state(30., .1)) == 'release_committed':break
        self.assertEqual(self.hold.phase,'releasing')
        self.assertFalse(self.hold.release_completed)
        for _ in range(20):self.tick(fb=feedback(30., -.4))
        self.assertFalse(self.hold.active)
        self.assertFalse(self.hold.release_completed)
        self.tick(fb=feedback(30., .1))
        self.assertTrue(self.hold.release_completed)
        self.tick(fb=feedback(30., .2))
        self.assertFalse(self.hold.release_completed)

    def test_release_window_and_low_load_without_actual_opening_are_not_completed_release(self):
        self.latch();self.mature()
        for _ in range(30):
            if self.tick(model=state(30., .1)) == 'release_committed':break
        for _ in range(25):self.tick(fb=feedback(10., .1))
        self.assertFalse(self.hold.active)
        self.assertFalse(self.hold.release_completed)
        self.assertFalse(self.hold.record()['release_opening_observed'])
        self.tick(fb=feedback(30., .1))
        self.assertTrue(self.hold.release_completed)

    def test_formal_contact_respects_configured_maximum_opening(self):
        self.hold=TransportGripHold(settings(max_contact_opening_mm=12.),closing_sign=-1)
        self.now=0.;self.sequence=0
        self.tick(command=state(40.,.1),model=state(40.,.1),fb=feedback(40.,.1))
        for _ in range(60):
            self.tick(command=state(3.,.2),model=state(3.,.2),fb=feedback(26.6,-.55))
        self.assertEqual(self.hold.phase,'await_contact')
        self.assertFalse(self.hold.confirmed)
        self.setUp()
        self.hold=TransportGripHold(settings(max_contact_opening_mm=12.),closing_sign=-1)
        self.now=0.;self.sequence=0
        self.latch()
        self.assertEqual(self.hold.phase,'holding')
        self.assertLessEqual(self.hold.lock_opening_mm,12.)

    def test_max_contact_opening_validation_is_bounded(self):
        for value in [2.,0.,120.,float('nan'),'x']:
            with self.subTest(value=value),self.assertRaises(ValueError):
                validate_settings(settings(max_contact_opening_mm=value))

    def test_after_observed_release_empty_closed_motor_load_is_not_box_contact(self):
        self.latch();self.mature()
        for _ in range(30):
            if self.tick(model=state(30., .1))=='release_committed':break
        for _ in range(20):self.tick(fb=feedback(30., .1))
        self.assertTrue(self.hold.release_completed)
        for load in [-.3,.3,-.55]:
            self.tick(fb=feedback(.8,load))
            self.assertTrue(self.hold.release_completed)
            self.assertTrue(self.hold.record()['empty_closed_after_release'])
            self.assertFalse(self.hold.active)
        self.tick(fb=feedback(5.,-.4))
        self.assertFalse(self.hold.release_completed)
        self.assertFalse(self.hold.record()['empty_closed_after_release'])

    def test_empty_closed_without_release_history_does_not_claim_release(self):
        for _ in range(30):self.tick(fb=feedback(.8,-.4))
        self.assertFalse(self.hold.release_completed)
        self.assertFalse(self.hold.empty_closed_after_release)

    def open_hold(self, *, clear=True):
        self.latch();self.mature()
        for _ in range(30):
            if self.tick(model=state(30.,.1),hold_release=True)=='release_committed':break
        for _ in range(25):
            event=self.tick(command=state(30.,.1),model=state(.7,-.3),
                fb=feedback(30.,.1) if clear else feedback(10.,-.4),hold_release=True)
            if event=='released_held':return state(30.,.1)
            if not clear and event=='release_finishing':return state(30.,.1)
        self.fail('释放窗口结束后未保持已发指令')

    def test_release_hold_freezes_open_payload_without_regrasp_or_joint_override(self):
        target=self.open_hold()
        control=MeasuredEffortControl([1.,1.],[-1,-1])
        control.command(target[13],1,target_effort_nm=.1,actual_effort_nm=.1,
                        actual_position_m=.030,status=64,now=self.now)
        payloads=[]
        for i in range(60):
            self.tick(command=target,model=state(.7,-.3),fb=feedback(30.,.05),hold_release=True)
            proposed=state(.7,-.3);proposed[7:13]=i*.01
            applied=self.hold.apply(proposed)
            np.testing.assert_array_equal(applied[7:13],proposed[7:13])
            np.testing.assert_array_equal(applied[[13,15]],target[[13,15]])
            payload,_=control.command(applied[13],1,target_effort_nm=applied[15],actual_effort_nm=.05,
                actual_position_m=.030,status=64,now=self.now,freeze=self.hold.active)
            payloads.append(payload)
            self.assertTrue(self.hold.release_completed)
            self.assertFalse(self.hold.blocks_handoff)
            self.assertFalse(self.hold.confirmed)
        self.assertEqual(self.hold.phase,'released_hold')
        self.assertEqual(len(set(payloads)),1)

    def test_release_hold_needs_actual_open_and_unload_then_monitors_loss(self):
        target=self.open_hold(clear=False)
        with self.assertRaisesRegex(TransportGripRefused,'仍未实测释放'):
            for _ in range(90):
                self.tick(command=target,fb=feedback(10.,-.4),hold_release=True)
        np.testing.assert_array_equal(self.hold.apply(state())[self.hold.indices],target[self.hold.indices])
        self.setUp();target=self.open_hold()
        for _ in range(3):self.tick(command=target,fb=feedback(30.,.05),hold_release=True)
        with self.assertRaisesRegex(TransportGripRefused,'实测负载或位置持续异常'):
            for _ in range(20):self.tick(command=target,fb=feedback(2.,-.25),hold_release=True)
        self.assertTrue(self.hold.blocks_handoff)

    def test_release_hold_resumes_for_next_right_task_and_can_regrasp_normally(self):
        target=self.open_hold()
        self.tick(command=target,fb=feedback(30.,.1),hold_release=True)
        self.assertEqual(self.tick(command=target,fb=feedback(30.,.1)), 'release_hold_resumed')
        self.assertFalse(self.hold.active)
        for _ in range(30):
            if self.tick(fb=feedback(10.,-.4))=='locked':break
        self.assertTrue(self.hold.confirmed)
        self.assertTrue(self.hold.blocks_handoff)

    def test_release_hold_settings_are_bounded(self):
        for change in [{'enabled':1},{'unload_timeout_seconds':0.},{'unknown':1}]:
            cfg={**settings()['post_release_hold'],**change}
            with self.assertRaises(ValueError):validate_settings(settings(post_release_hold=cfg))

    def close_tick(self, command, *, opening=None, effort=-.05, fresh=True, close=True):
        opening=gripper_command_counts(command[13],1)/1000 if opening is None else opening
        fb=feedback(opening,effort)
        fb[1]['source_monotonic_ns']=round((self.now+.019 if fresh else self.now-.2)*1e9)
        return self.tick(command=command,model=state(80.,-.8),fb=fb,hold_release=True,close_release=close)

    def test_empty_close_is_bounded_then_holds_closed_without_regrasp(self):
        target=self.open_hold()
        limiter=Limiter(target,joint_excursion_deg=180.,gripper_velocity_mm_s=150.,gripper_excursion_mm=100.)
        control=MeasuredEffortControl([1.,1.],[-1,-1])
        payloads=[];last_opening=30.;verified=False
        for i in range(100):
            command=limiter.position.copy()
            self.close_tick(command)
            desired=self.hold.apply(state(90. if i%2 else .1,-.8))
            applied=limiter.step(desired,.02)
            if self.hold.active:applied=self.hold.apply(applied);limiter.position[:]=applied
            opening=gripper_command_counts(applied[13],1)/1000
            self.assertLessEqual(opening,last_opening+1e-8)
            self.assertLessEqual(last_opening-opening,1.001)
            last_opening=opening
            payload,record=control.command(applied[13],1,target_effort_nm=applied[15],actual_effort_nm=-.05,
                actual_position_m=max(.0008,opening/1000),status=64,now=self.now,
                freeze=self.hold.active,effort_cap_nm=self.hold.empty_effort_cap_nm)
            self.assertLessEqual(int.from_bytes(payload[4:6],'big'),200)
            self.assertTrue(self.hold.release_completed);self.assertFalse(self.hold.confirmed)
            self.assertFalse(self.hold.blocks_handoff)
            if self.hold.empty_closed:
                verified=True;payloads.append(payload)
                self.assertAlmostEqual(opening,.8)
                self.assertTrue(record['support_hold_frozen'])
        self.assertTrue(verified);self.assertGreater(len(payloads),3);self.assertEqual(len(set(payloads)),1)
        json.dumps(self.hold.record())
        self.assertEqual(self.tick(command=limiter.position,fb=feedback(.8,-.05)),'release_hold_resumed')
        self.assertFalse(self.hold.active);self.assertIsNone(self.hold.empty_effort_cap_nm)

    def test_model_empty_close_latches_horizon_target_and_ignores_open_refresh_or_moving_load(self):
        self.hold=TransportGripHold(settings(),closing_sign=-1);self.now=0.;self.sequence=0
        target=self.open_hold()
        close_target=state(60.,-.05);close_target[13]=.0014+RAW_CLOSED[1];close_target[15]=-.2
        close_target=close_target[self.hold.indices]
        event=None
        for _ in range(30):
            command=state(30.,.1)
            fb=feedback(30.,.05);fb[1]['source_monotonic_ns']=round((self.now+.019)*1e9)
            event=self.tick(command=command,model=state(30.,.1),fb=fb,hold_release=True,close_release=True,
                            model_close_target=close_target)
            if event=='empty_close_started':break
        self.assertEqual(event,'empty_close_started')
        limiter=Limiter(state(30.,.1),joint_excursion_deg=180.,gripper_velocity_mm_s=150.,gripper_excursion_mm=100.)
        last=30.;closed=False
        for _ in range(200):
            command=limiter.position.copy()
            opening=gripper_command_counts(command[13],1)/1000
            effort=-.18 if opening>=2. else -.05
            fb=feedback(opening,effort);fb[1]['source_monotonic_ns']=round((self.now+.019)*1e9)
            # 后续块把近端目标刷新为张开60 mm，但锁存的闭爪目标必须保持。
            self.tick(command=command,model=state(60.,-.05),fb=fb,hold_release=True,close_release=True,
                      model_close_target=state(60.,-.05)[self.hold.indices])
            applied=limiter.step(self.hold.apply(state(60.,-.05)),.02)
            if self.hold.active:applied=self.hold.apply(applied);limiter.position[:]=applied
            position=gripper_command_counts(applied[13],1)/1000
            self.assertLessEqual(position,last+1e-9);last=position
            if self.hold.empty_closed:closed=True;break
        self.assertTrue(closed)
        record=self.hold.record()
        self.assertAlmostEqual(record['empty_close_target_opening_mm'],1.4)
        self.assertAlmostEqual(record['empty_close_target_effort_nm'],-.2)

    def test_empty_close_refuses_contact_lost_clearance_stale_feedback_or_missing_release(self):
        with self.assertRaisesRegex(TransportGripRefused,'尚未实测释放'):
            self.tick(close_release=True)
        for fault,reason in [('contact','空爪闭合带载停滞'),('clearance','退出或关节保持条件消失'),
                             ('stale','时间戳')]:
            self.setUp();command=self.open_hold();self.close_tick(command,effort=.1)
            with self.subTest(fault=fault),self.assertRaisesRegex(TransportGripRefused,reason):
                for _ in range(20):
                    self.close_tick(state(9.,-.04),opening=10.,effort=-.3 if fault=='contact' else -.05,
                                    fresh=fault!='stale',close=fault!='clearance')
            self.assertFalse(self.hold.confirmed)

    def test_empty_close_lag_bounds_lead_and_still_refuses_stall(self):
        command=self.open_hold()
        self.close_tick(command,effort=.1)
        with self.assertRaisesRegex(TransportGripRefused,'带载停滞'):
            for _ in range(24):
                desired=self.hold.apply(command)
                mm=gripper_command_counts(desired[13],1)/1000
                self.assertGreaterEqual(mm,30.-self.hold.settings['post_release_hold']['empty_close']['speed_mm_s']*.1)
                self.assertLessEqual(mm,gripper_command_counts(command[13],1)/1000)
                command=desired
                self.close_tick(command,opening=30.,effort=-.209)
        self.assertFalse(self.hold.empty_closed)

    def test_empty_close_needs_actual_unloaded_closed_feedback_and_times_out(self):
        for opening,effort in [(30.,-.05),(.8,-.3)]:
            self.setUp();command=self.open_hold();self.close_tick(command,effort=.1)
            with self.subTest(opening=opening,effort=effort),self.assertRaisesRegex(TransportGripRefused,'空爪闭合未实测完成'):
                for _ in range(160):self.close_tick(state(.8,-.04),opening=opening,effort=effort)
            self.assertFalse(self.hold.empty_closed)

    def test_empty_close_settings_cannot_raise_cap_or_call_a_loaded_gap_empty(self):
        for change in [{'effort_cap_nm':.5},{'opening_mm':2.},{'speed_mm_s':150.},{'timeout_seconds':10.},
                       {'target_source':'unknown'},{'typo':1}]:
            cfg=settings();cfg['post_release_hold']['empty_close'].update(change)
            with self.subTest(change=change),self.assertRaises(ValueError):validate_settings(cfg)

    def test_release_finishes_rate_limited_effort_and_monotonic_opening_before_freezing(self):
        self.latch();self.mature()
        for _ in range(30):
            if self.tick(model=state(20.814,.254),hold_release=True)=='release_committed':break
        limiter=Limiter(state(9.,-.4),joint_excursion_deg=180.,gripper_velocity_mm_s=150.,gripper_excursion_mm=100.)
        initial=self.now;seen_finishing=False;frozen=False;last_opening=0.
        for i in range(100):
            command=limiter.position.copy()
            actual=max(0.,gripper_command_counts(command[13],1)/1000-1.2)
            model=state(50. if i<8 or i%2 else 1.,.02 if i<8 or i%2 else -.4)
            event=self.tick(command=command,model=model,fb=feedback(actual,.305),hold_release=True)
            if self.hold.phase=='release_finishing':
                seen_finishing=True
                self.assertFalse(self.hold.active)
                self.assertTrue(self.hold.blocks_handoff)
                if command[15]<0:self.assertFalse(self.hold.release_command_ready)
            goal_mm=gripper_command_counts(self.hold.release_goal[13],1)/1000
            self.assertGreaterEqual(goal_mm,last_opening);last_opening=goal_mm
            desired=self.hold.apply(model)
            applied=limiter.step(desired,.02)
            if event=='released_held':
                frozen=True
                self.assertTrue(self.hold.release_command_ready)
                self.assertTrue(self.hold.release_completed)
                self.assertGreater(command[15],.25)
                np.testing.assert_array_equal(self.hold.target,command)
                self.assertGreater(self.now-initial,.5)
                break
        self.assertTrue(seen_finishing)
        self.assertTrue(frozen)
        self.assertEqual(last_opening,50.)
        self.assertEqual(self.hold.release_goal[15],.254)
        json.dumps(self.hold.record())

    def test_opening_effort_is_not_clamping_but_persistent_closing_load_still_stops(self):
        target=self.open_hold()
        for _ in range(25):
            self.tick(command=target,fb=feedback(30.,.305),hold_release=True)
            self.assertTrue(self.hold.release_completed)
        with self.assertRaisesRegex(TransportGripRefused,'实测负载或位置持续异常'):
            for _ in range(20):self.tick(command=target,fb=feedback(30.,-.305),hold_release=True)


class ApproachGateTests(unittest.TestCase):
    @staticmethod
    def tick(gate, now, *, joint_deg=0., command_open=75., desired_open=70., active=True):
        actual=np.zeros(16);actual[7:13]=np.deg2rad([joint_deg]*6)
        command=np.zeros(16);command[13]=RAW_CLOSED[1]+command_open/1000
        desired=np.zeros(16);desired[7:13]=np.deg2rad([joint_deg]*6)
        desired[13]=RAW_CLOSED[1]+desired_open/1000
        return gate.update(now=now,actual=actual,command=command,desired=desired,active=active)

    def test_blocks_closing_while_right_arm_moves_then_releases_after_settling(self):
        gate=ApproachSettleGate(window_seconds=.3,speed_deg_s=4.,max_wait_seconds=2.,min_open_mm=5.)
        self.assertTrue(self.tick(gate,0.,joint_deg=0.,command_open=40.,desired_open=60.))
        for i in range(1,25):
            self.assertFalse(self.tick(gate,i*.02,joint_deg=i*1.,command_open=75.,desired_open=70.))
        self.assertTrue(gate.record()['blocked'])
        allowed=False
        for i in range(25,70):
            if self.tick(gate,i*.02,joint_deg=24.,command_open=75.,desired_open=70.):
                allowed=True;break
        self.assertTrue(allowed)
        self.assertTrue(gate.record()['released'])
        self.assertTrue(self.tick(gate,70*.02,joint_deg=90.,command_open=75.,desired_open=70.))

    def test_maximum_wait_releases_when_model_keeps_moving(self):
        gate=ApproachSettleGate(window_seconds=.3,speed_deg_s=4.,max_wait_seconds=2.,min_open_mm=5.)
        released_at=None
        for i in range(130):
            if self.tick(gate,i*.02,joint_deg=2.*i,command_open=75.,desired_open=70.):
                released_at=i*.02;break
        self.assertIsNotNone(released_at)
        self.assertGreater(released_at,1.8);self.assertLessEqual(released_at,2.1)

    def test_closed_gripper_noise_and_inactive_reset_do_not_block(self):
        gate=ApproachSettleGate(min_open_mm=5.)
        for i in range(10):
            self.assertTrue(self.tick(gate,i*.02,joint_deg=i*.5,command_open=1.5,desired_open=.5))
        gate.update(now=.22,actual=np.zeros(16),command=np.zeros(16),desired=np.zeros(16),active=False)
        self.assertFalse(gate.record()['blocked']);self.assertFalse(gate.record()['released'])


if __name__ == '__main__':
    unittest.main()
