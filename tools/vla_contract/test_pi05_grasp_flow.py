"""抓取阶段、标定边界、保持和重新推理门禁的离线验证。"""
import argparse
import copy
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from pi05_chunk_guard import RAW_CLOSED
from pi05_grasp_flow import (SCHEMA, GraspFlow, GraspFlowRefused, add_grasp_flow_arguments,
                            grasp_flow_from_args, validate_settings)
from pi05_gripper_contact import derive_side, make_profile
from pi05_gripper_control import MeasuredEffortControl
from test_pi05_gripper_contact import calibration_record
from test_pi05_pregrasp_motion import parameters as parallel_parameters
from pi05_pregrasp_motion import flange_transform


def settings():
    return {'schema_version': SCHEMA, 'reviewed': True, 'side': 'left',
            'task_phase': 'banana_first_pick_and_place', 'approach_mm': 1., 'open_margin_mm': 1.,
            'stable_seconds': .3, 'stable_opening_span_mm': .2, 'acquire_timeout_seconds': 25.,
            'resume_timeout_seconds': 1., 'release_opening_delta_mm': 2., 'release_confirm_seconds': .2,
            'release_joint_bounds_rad': {'lower': [.5,-.1,-.1,-.1,-.1,-.1],
                                         'upper': [.7,.1,.1,.1,.1,.1]}}


class FlowTests(unittest.TestCase):
    def closing_flow(self,curve=False,retain_latched=False,parallel=False):
        cfg=settings();cfg.update(acquire_gate='closing_intent',closing_intent_travel_mm=5.,
                                  closing_intent_confirm_seconds=.1,release_gate='model_intent')
        cfg.pop('approach_mm');cfg.pop('open_margin_mm')
        cfg['retain_latched_effort_on_model_overshoot']=retain_latched
        if parallel:cfg.update(acquire_motion_mode='parallel_guarded',parallel_motion=parallel_parameters())
        calibration={'sides':{'left':derive_side(calibration_record())}}
        if curve:calibration['response_curves']={'left':[
            {'command_mm':44.,'effort_nm':-.2},{'command_mm':43.8,'effort_nm':-.3},
            {'command_mm':43.6,'effort_nm':-.4}]}
        flow=GraspFlow(cfg,calibration)
        flow.configure(initial_can_positions=[.075,.02],excursion_mm=100.,speed_limit_mm_s=452.)
        return flow

    def test_parallel_closes_with_model_then_brakes_on_confirmed_contact(self):
        flow=self.closing_flow(parallel=True);self.start_closing(flow)
        self.assertEqual(flow.phase,'preclosing');self.assertFalse(flow.blocks_motion)
        self.assertTrue(flow.packet_is_usable({},flow.last_now))
        out,_=self.call(flow,gap=48.,goal=44.2,previous=48.,force=0.,target=-.4,model_joint=.2)
        self.assertAlmostEqual((out[6]-RAW_CLOSED[0])*1000,44.2)
        self.assertEqual(out[0],.2)
        previous=44.2
        for i in range(4):
            out,record=self.call(flow,gap=44.1,goal=previous-.01,previous=previous,force=-.2,target=-.4,model_joint=.3)
            command=(out[6]-RAW_CLOSED[0])*1000
            self.assertLessEqual(abs(command-previous),.010001)
            self.assertFalse(record['preclose_contact_braking'])
            self.assertEqual(flow.phase,'preclosing');self.assertEqual(out[0],.3)
            previous=command
        for _ in range(5):
            out,_=self.call(flow,gap=44.1,goal=43.6,previous=previous,force=-.2,target=-.4)
            previous=(out[6]-RAW_CLOSED[0])*1000
            if flow.phase=='acquiring':break
        self.assertEqual(flow.phase,'acquiring');self.assertFalse(flow.blocks_motion)
        self.assertTrue(flow.preclose_braking)
        self.assertTrue(flow.packet_is_usable({},flow.last_now))
        for _ in range(18):
            out,_=self.call(flow,gap=44.1,goal=44.2,previous=previous,force=-.4,target=-.4)
            previous=(out[6]-RAW_CLOSED[0])*1000
        self.assertEqual(flow.phase,'await_fresh');self.assertFalse(flow.blocks_motion)
        self.assertFalse(flow.packet_is_usable({'oldest_source_monotonic_ns':flow.resume_after_ns},flow.last_now))
        self.assertTrue(flow.packet_is_usable({'oldest_source_monotonic_ns':flow.resume_after_ns+1},flow.last_now))
        self.assertEqual(flow.phase,'holding')

    def test_parallel_contact_needs_persistence_and_full_model_hold_intent(self):
        flow=self.closing_flow(parallel=True);self.start_closing(flow,target=-.3)
        for i in range(20):
            self.call(flow,gap=44.1+(i%2)*.3,goal=44.2,previous=44.2,force=-.2,target=-.3)
            self.assertEqual(flow.phase,'preclosing')
        for _ in range(10):self.call(flow,gap=44.1,goal=44.2,previous=44.2,force=-.2,target=-.3)
        self.assertEqual(flow.phase,'preclosing')
        for _ in range(7):self.call(flow,gap=44.1,goal=44.2,previous=44.2,force=-.2,target=-.4)
        self.assertEqual(flow.phase,'acquiring')

    def test_parallel_does_not_treat_moving_friction_as_confirmed_contact(self):
        flow=self.closing_flow(parallel=True);self.start_closing(flow)
        previous=55.
        for i in range(10):
            out,record=self.call(flow,gap=60.-i,goal=previous-.1,previous=previous,force=-.2,target=-.4)
            self.assertEqual(flow.phase,'preclosing')
            self.assertFalse(record['preclose_contact_braking'])
            previous=(out[6]-RAW_CLOSED[0])*1000

    def test_parallel_latches_first_confirmed_hold_target_before_contact_without_delayed_target_jump(self):
        flow=self.closing_flow(parallel=True,retain_latched=True);self.start_closing(flow,target=-.39)
        for _ in range(7):self.call(flow,gap=70.,goal=50.,previous=48.,force=0.,target=-.39)
        self.assertEqual(flow.phase,'preclosing')
        self.assertAlmostEqual(flow.preclose_model_effort,-.39)
        for _ in range(7):
            output,record=self.call(flow,gap=70.,goal=50.,previous=48.,force=0.,target=-.5)
            self.assertAlmostEqual(output[14],-.39)
            self.assertTrue(record['model_effort_overshoot_ignored'])
        for _ in range(7):self.call(flow,gap=44.1,goal=44.2,previous=44.2,force=-.2,target=-.4)
        self.assertEqual(flow.phase,'acquiring');self.assertAlmostEqual(flow.target_nm,-.39)

    def test_parallel_preload_survives_feedback_position_bias_but_yields_to_persistent_open_request(self):
        flow=self.closing_flow(parallel=True);out,_=self.start_closing(flow)
        previous=(out[6]-RAW_CLOSED[0])*1000
        for i in range(30):
            out,_=self.call(flow,gap=48.,goal=50.,previous=previous,force=0.,target=(0. if i%6==0 else -.4))
            command=(out[6]-RAW_CLOSED[0])*1000
            self.assertLessEqual(command,previous+1e-9)
            previous=command
        self.assertEqual(flow.phase,'preclosing')
        for _ in range(12):
            out,_=self.call(flow,gap=48.,goal=63.,previous=previous,force=0.,target=0.)
            if flow.phase=='await_closing':break
        self.assertEqual(flow.phase,'await_closing')
        self.assertAlmostEqual((out[6]-RAW_CLOSED[0])*1000,63.)

    def test_parallel_still_refuses_overload_fault_protocol_and_unverified_motion_model(self):
        for change,reason in [({'force':-.43},'实际闭合负载超过'),({'status':0},'失能或故障'),
                              ({'target':-40.},'有符号协议范围')]:
            flow=self.closing_flow(parallel=True);self.start_closing(flow)
            with self.subTest(change=change),self.assertRaisesRegex(GraspFlowRefused,reason):self.call(flow,**change)
        flow=self.closing_flow(parallel=True)
        with self.assertRaisesRegex(GraspFlowRefused,'尚未完成在线正解'):
            flow.guard_command(np.zeros(16),np.zeros(16),.02,joint_lower=np.full(6,-3.),joint_upper=np.full(6,3.))
        pose=np.r_[flange_transform(np.zeros(6))[:3,3],0.,0.,0.]
        self.assertLess(flow.verify_motion_kinematics(np.zeros(6),pose)['max_xyz_error_mm'],1e-9)
        with self.assertRaisesRegex(GraspFlowRefused,'正解与驱动'):
            flow.verify_motion_kinematics(np.zeros(6),pose+np.array([5.,0,0,0,0,0]))
        self.assertFalse(flow.kinematics_verified)

    def test_parallel_preclose_timeout_and_legacy_mode_validation(self):
        flow=self.closing_flow(parallel=True);flow.settings['acquire_timeout_seconds']=.5
        self.start_closing(flow)
        with self.assertRaisesRegex(GraspFlowRefused,'并行闭合未在期限'):
            for _ in range(30):self.call(flow,gap=70.,goal=50.,previous=48.,force=0.,target=-.4)
        cfg=settings();cfg.update(acquire_motion_mode='parallel_guarded',parallel_motion=parallel_parameters())
        with self.assertRaisesRegex(ValueError,'只能用于闭合意图'):
            validate_settings(cfg,{'sides':{'left':derive_side(calibration_record())}})

    def test_closed_start_prediction_spike_waits_without_preclose_or_position_jump(self):
        flow=self.closing_flow(parallel=True)
        self.call(flow,gap=.3,goal=6.763,previous=.3,force=0.,target=0.)
        for _ in range(12):
            output,record=self.call(flow,gap=6.3,goal=.745,previous=7.235,force=0.,target=-.4)
            self.assertEqual(flow.phase,'await_closing')
            self.assertFalse(record['closing_takeover_ready'])
            self.assertEqual(record['closing_start_command_mm'],7.235)
            self.assertEqual(record['closing_min_command_mm'],43.6)
            self.assertIn('等待模型张开',record['message'])
            self.assertIsNone(flow.model_peak_mm)
            self.assertIsNone(flow.closing_since)
            self.assertAlmostEqual((output[6]-RAW_CLOSED[0])*1000,.745)
        self.assertEqual(flow.transitions,[])

    def test_closed_start_recovers_on_later_model_open_and_new_closing_intent(self):
        for parallel in (False,True):
            with self.subTest(parallel=parallel):
                flow=self.closing_flow(parallel=parallel)
                self.call(flow,gap=.3,goal=75.,previous=.3,force=0.,target=0.)
                # 上一个不可接管周期的峰值不能跨越张开过程触发陈旧的闭合意图。
                for _ in range(12):
                    self.call(flow,gap=47.2,goal=50.,previous=50.,force=0.,target=-.4)
                    self.assertEqual(flow.phase,'await_closing')
                self.start_closing(flow)
                self.assertEqual(flow.phase,'preclosing' if parallel else 'acquiring')

    def test_unusable_previous_command_cancels_partly_confirmed_closing_intent(self):
        flow=self.closing_flow(parallel=True)
        self.call(flow,gap=75.,goal=75.,previous=75.,force=0.,target=0.)
        for _ in range(4):self.call(flow,gap=50.,goal=50.,previous=50.,force=0.,target=-.4)
        self.assertIsNotNone(flow.closing_since)
        self.call(flow,gap=5.,goal=.7,previous=7.,force=0.,target=-.4)
        self.assertIsNone(flow.closing_since)
        self.assertIsNone(flow.model_peak_mm)
        for _ in range(10):self.call(flow,gap=50.,goal=50.,previous=50.,force=0.,target=-.4)
        self.assertEqual(flow.phase,'await_closing')

    def test_entry_allows_verified_endpoint_without_an_actual_opening_window(self):
        flow=self.closing_flow(parallel=True)
        self.call(flow,gap=3.,goal=75.,previous=43.6,force=0.,target=0.)
        for _ in range(6):
            output,record=self.call(flow,gap=3.,goal=50.,previous=43.6,force=0.,target=-.4)
        self.assertEqual(flow.phase,'preclosing')
        self.assertTrue(record['closing_takeover_ready'])
        self.assertAlmostEqual((output[6]-RAW_CLOSED[0])*1000,43.6)
        self.assertFalse(record['absolute_opening_gate_applied'])

    def test_preclose_still_refuses_out_of_range_command_after_valid_entry(self):
        flow=self.closing_flow(parallel=True);self.start_closing(flow)
        with self.assertRaisesRegex(GraspFlowRefused,'上一条指令 7.235 mm，闭合终点 43.600 mm'):
            self.call(flow,gap=6.3,goal=.745,previous=7.235,force=0.,target=-.4)

    def start_closing(self,flow,**changes):
        self.call(flow,gap=75.,goal=75.,previous=75.,force=0.,target=0.)
        values=dict(gap=47.2,goal=50.,previous=44.8,force=0.,target=-.4)
        values.update(changes)
        for _ in range(6):output,record=self.call(flow,**values)
        return output,record

    def test_closing_position_takes_over_without_model_or_actual_opening_window(self):
        flow=self.closing_flow()
        output,record=self.start_closing(flow)
        self.assertEqual(flow.phase,'acquiring')
        self.assertTrue(record['blocks_motion'])
        self.assertFalse(record['absolute_opening_gate_applied'])
        self.assertGreater(record['model_raw_position_m']-RAW_CLOSED[0],.046)
        self.assertLess((output[6]-RAW_CLOSED[0])*1000,44.8)
        self.assertAlmostEqual(record['calibrated_preload_goal_mm'],43.6)
        self.assertEqual(output[0],0.)
        self.assertIn('双臂保持',record['message'])
        self.assertEqual(record['feedback_can_mm'],47.2)
        self.assertGreater(record['minimum_closure_seconds'],0.)
        self.assertFalse(record['closure_endpoint_reached'])

    def test_timeout_reports_endpoint_and_actual_load_instead_of_only_generic_reason(self):
        flow=self.closing_flow();flow.settings['acquire_timeout_seconds']=.5
        self.start_closing(flow,gap=43.9,previous=43.6)
        with self.assertRaises(GraspFlowRefused) as failure:
            for _ in range(30):
                _,record=self.call(flow,gap=43.9,goal=50.,previous=43.6,force=0.,target=-.4)
                self.assertIn('控制仍在运行',record['message'])
                self.assertTrue(record['closure_endpoint_reached'])
                self.assertEqual(record['remaining_closure_mm'],0.)
        self.assertIn('已到闭合终点',str(failure.exception))
        self.assertIn('43.600 mm',str(failure.exception))
        self.assertIn('0.000/-0.400 N·m',str(failure.exception))

    def test_closing_intent_requires_travel_persistence_and_grip_load(self):
        flow=self.closing_flow()
        for i in range(30):
            self.call(flow,gap=.3,goal=(i%2)*2.,previous=0.,force=-.4,target=-.4)
            self.assertEqual(flow.phase,'await_closing')
        self.call(flow,gap=75.,goal=75.,previous=75.,force=0.,target=0.)
        for _ in range(20):
            self.call(flow,gap=55.,goal=50.,previous=50.,force=0.,target=-.3)
            self.assertEqual(flow.phase,'await_closing')
        for i in range(3):self.call(flow,gap=55.,goal=50.,previous=50.,force=0.,target=-.4)
        self.call(flow,gap=55.,goal=50.,previous=50.,force=0.,target=0.)
        for _ in range(3):self.call(flow,gap=55.,goal=50.,previous=50.,force=0.,target=-.4)
        self.assertEqual(flow.phase,'await_closing')

    def test_wide_start_still_closes_at_same_speed_and_never_beyond_verified_endpoint(self):
        flow=self.closing_flow();output,_=self.start_closing(flow,gap=70.,previous=48.)
        previous=(output[6]-RAW_CLOSED[0])*1000
        for _ in range(600):
            output,_=self.call(flow,gap=70.,goal=50.,previous=previous,force=0.,target=-.4)
            position=(output[6]-RAW_CLOSED[0])*1000
            self.assertGreaterEqual(position+1e-9,43.6)
            self.assertLessEqual(abs(position-previous),.010001)
            previous=position
        self.assertAlmostEqual(previous,43.6)
        self.assertEqual(flow.phase,'acquiring')

    def test_contact_stability_is_not_an_absolute_opening_value(self):
        flow=self.closing_flow();output,_=self.start_closing(flow)
        position=(output[6]-RAW_CLOSED[0])*1000
        for _ in range(17):
            output,_=self.call(flow,gap=47.2,goal=50.,previous=position,force=-.4,target=-.4)
            position=(output[6]-RAW_CLOSED[0])*1000
        self.assertEqual(flow.phase,'await_fresh')
        self.assertFalse(flow.packet_is_usable({'oldest_source_monotonic_ns':flow.resume_after_ns},flow.last_now))
        self.assertTrue(flow.packet_is_usable({'oldest_source_monotonic_ns':flow.resume_after_ns+1},flow.last_now))
        for _ in range(15):self.call(flow,gap=47.2,goal=63.,previous=position,force=-.4,target=0.)
        self.assertEqual(flow.phase,'released')

    def test_small_prediction_overshoot_uses_explicit_measured_cap(self):
        flow=self.closing_flow(curve=True)
        output,record=self.start_closing(flow,target=-.41)
        self.assertAlmostEqual(output[14],-.4)
        self.assertEqual(record['model_target_effort_nm'],-.41)
        self.assertEqual(record['latched_model_effort_nm'],-.41)
        self.assertAlmostEqual(record['calibrated_preload_goal_mm'],43.6)
        with self.assertRaisesRegex(GraspFlowRefused,'模型闭合负载目标超出'):
            self.call(flow,gap=47.,goal=50.,previous=44.79,force=-.3,target=-.5)

    def latched_holding_flow(self):
        flow=self.closing_flow(curve=True,retain_latched=True)
        output,_=self.start_closing(flow)
        position=(output[6]-RAW_CLOSED[0])*1000
        for _ in range(17):self.call(flow,gap=47.2,goal=50.,previous=position,force=-.4,target=-.4)
        self.assertEqual(flow.phase,'await_fresh')
        flow.packet_is_usable({'oldest_source_monotonic_ns':flow.resume_after_ns+1},flow.last_now)
        return flow,position

    def test_unused_model_overshoot_never_increases_latched_load_or_closure(self):
        flow,position=self.latched_holding_flow()
        for requested in (-.425,-.5,-2.,-32.768,float(np.float32(-32.768))):
            output,record=self.call(flow,gap=47.2,goal=50.,previous=position,force=-.4,target=requested)
            self.assertEqual(flow.phase,'holding')
            self.assertAlmostEqual(output[14],-.4)
            self.assertAlmostEqual((output[6]-RAW_CLOSED[0])*1000,position)
            self.assertEqual(record['model_target_effort_nm'],requested)
            self.assertTrue(record['model_effort_overshoot_ignored'])
            self.assertAlmostEqual(record['effective_effort_limit_nm'],-.4)

    def test_retaining_target_does_not_remove_actual_overload_or_contact_loss_checks(self):
        flow,position=self.latched_holding_flow()
        with self.assertRaisesRegex(GraspFlowRefused,'实际闭合负载超过'):
            self.call(flow,gap=47.2,goal=50.,previous=position,force=-.43,target=-.5)
        flow,position=self.latched_holding_flow();barrier=flow.resume_after_ns
        output,_=self.call(flow,gap=47.2,goal=50.,previous=position,force=0.,target=-.5)
        self.assertEqual(flow.phase,'acquiring');self.assertTrue(flow.blocks_motion)
        self.assertIsNone(flow.resume_after_ns)
        self.assertFalse(flow.packet_is_usable({'oldest_source_monotonic_ns':barrier+1},flow.last_now))
        self.assertAlmostEqual(output[14],-.4)

    def test_retention_does_not_accept_unverified_entry_or_invalid_protocol_output(self):
        flow=self.closing_flow(retain_latched=True)
        with self.assertRaisesRegex(GraspFlowRefused,'拒绝接管'):self.start_closing(flow,target=-.5)
        flow,position=self.latched_holding_flow()
        with self.assertRaisesRegex(GraspFlowRefused,'有符号协议范围'):
            self.call(flow,gap=47.2,goal=50.,previous=position,force=-.4,target=-40.)

    def test_retention_setting_cannot_bypass_legacy_gate_or_use_non_boolean_value(self):
        calibration={'sides':{'left':derive_side(calibration_record())}}
        cfg=settings();cfg['retain_latched_effort_on_model_overshoot']=True
        with self.assertRaises(ValueError):validate_settings(cfg,calibration)
        cfg.update(acquire_gate='closing_intent',closing_intent_travel_mm=5.,closing_intent_confirm_seconds=.1)
        cfg['retain_latched_effort_on_model_overshoot']='true'
        with self.assertRaises(ValueError):validate_settings(cfg,calibration)

    def test_no_opening_gate_does_not_remove_actual_overload_or_timeouts(self):
        flow=self.closing_flow();self.start_closing(flow)
        with self.assertRaisesRegex(GraspFlowRefused,'实际闭合负载超过'):
            self.call(flow,gap=70.,goal=50.,previous=44.79,force=-.43,target=-.4)
        flow=self.closing_flow();flow.settings['acquire_timeout_seconds']=.5
        self.start_closing(flow)
        with self.assertRaisesRegex(GraspFlowRefused,'未建立稳定夹持'):
            for _ in range(30):self.call(flow,gap=70.,goal=50.,previous=44.79,force=0.,target=-.4)

    def gripper_only_holding(self,commit_seconds=0.,confirm_seconds=.2):
        cfg=settings();cfg['release_gate']='model_intent'
        cfg.update(release_commit_seconds=commit_seconds,release_confirm_seconds=confirm_seconds)
        cfg.pop('release_joint_bounds_rad');cfg.pop('release_opening_delta_mm')
        flow=GraspFlow(cfg,{'sides':{'left':derive_side(calibration_record())}})
        flow.configure(initial_can_positions=[.048,.02],excursion_mm=100.,speed_limit_mm_s=452.)
        self.call(flow,gap=48.,goal=48.,previous=48.,force=0.,target=0.)
        for _ in range(17):self.call(flow)
        self.assertEqual(flow.phase,'await_fresh')
        flow.packet_is_usable({'oldest_source_monotonic_ns':flow.resume_after_ns+1},flow.last_now+.001)
        return flow

    def test_gripper_only_holds_through_transport_and_requires_combined_release_intent(self):
        flow=self.gripper_only_holding()
        for _ in range(30):
            out,_=self.call(flow,goal=60.,target=-.3,joints=[0.]*6)
            self.assertEqual(flow.phase,'holding');self.assertEqual(out[14],-.3)
        for _ in range(30):
            out,_=self.call(flow,goal=flow.goal_mm+.1,target=0.,joints=[0.]*6)
            self.assertEqual(flow.phase,'holding');self.assertEqual(out[14],-.3)

    def test_gripper_only_release_needs_no_joint_zone_or_fixed_final_opening(self):
        for final_opening in (44.5,63.1):
            flow=self.gripper_only_holding()
            for _ in range(15):out,r=self.call(flow,goal=final_opening,target=0.,joints=[0.]*6)
            self.assertEqual(flow.phase,'released')
            self.assertAlmostEqual((out[6]-RAW_CLOSED[0])*1000,final_opening)
            self.assertEqual(out[14],0.)
            self.assertFalse(r['release_outcome_automatically_verified'])

    def committed_release(self):
        flow=self.gripper_only_holding(commit_seconds=.3,confirm_seconds=.1)
        for _ in range(8):
            output,record=self.call(flow,goal=63.,target=0.)
            if flow.phase=='releasing':return flow,output,record
        self.fail('持续开爪与卸载意图未进入释放执行窗口')

    def test_confirmed_release_survives_model_reclosure_only_for_selected_gripper_and_bounded_time(self):
        flow,output,record=self.committed_release()
        started=flow.release_started
        self.assertFalse(flow.blocks_motion)
        self.assertTrue(record['release_confirmed'])
        self.assertAlmostEqual(record['release_commit_remaining_seconds'],.3)
        self.assertAlmostEqual(record['release_latched_can_mm'],63.)
        for i in range(1,15):
            output,record=self.call(flow,goal=40.,target=-.3,model_joint=.02*i,
                                   force=0.,now=started+i*.02)
            self.assertEqual(flow.phase,'releasing')
            self.assertAlmostEqual((output[6]-RAW_CLOSED[0])*1000,63.)
            self.assertEqual(output[14],0.)
            self.assertAlmostEqual(output[0],.02*i)
            self.assertAlmostEqual(output[13],.02+RAW_CLOSED[1])
            self.assertEqual(output[15],-.25)
            self.assertFalse(record['release_outcome_automatically_verified'])
        output,record=self.call(flow,goal=40.,target=-.3,force=0.,now=started+.3)
        self.assertEqual(flow.phase,'released')
        self.assertAlmostEqual((output[6]-RAW_CLOSED[0])*1000,40.)
        self.assertEqual(output[14],-.3)
        self.assertEqual(record['release_commit_remaining_seconds'],0.)
        self.call(flow,goal=63.,target=0.,force=0.)
        self.assertEqual(flow.phase,'released')

    def test_release_commit_does_not_accept_short_pulses_or_single_channel_intent(self):
        flow=self.gripper_only_holding(commit_seconds=.3,confirm_seconds=.1)
        for _ in range(10):
            for _ in range(4):self.call(flow,goal=63.,target=0.)
            self.call(flow,goal=63.,target=-.3)
        for _ in range(10):self.call(flow,goal=flow.goal_mm+.1,target=0.)
        self.assertEqual(flow.phase,'holding')
        self.assertIsNone(flow.release_started)
        self.assertIsNone(flow.release_since)

    def test_release_commit_still_refuses_fault_overload_protocol_and_sampling_interruptions(self):
        for change,reason in [({'status':0},'失能或故障'),({'force':-.43},'实际闭合负载超过'),
                              ({'target':-40.},'有符号协议范围')]:
            flow,_,_=self.committed_release()
            with self.subTest(change=change),self.assertRaisesRegex(GraspFlowRefused,reason):
                self.call(flow,goal=40.,**change)
        flow,_,_=self.committed_release()
        with self.assertRaisesRegex(GraspFlowRefused,'采样周期中断'):
            self.call(flow,now=flow.last_now+.11)

    def test_release_commit_validation_keeps_legacy_behavior_explicit(self):
        calibration={'sides':{'left':derive_side(calibration_record())}}
        cfg=settings()
        with self.assertRaisesRegex(ValueError,'只能用于模型意图释放'):
            validate_settings(dict(cfg,release_commit_seconds=.3),calibration)
        cfg['release_gate']='model_intent'
        for value in [True,None,-.1,.01,.6,float('nan'),float('inf')]:
            with self.subTest(value=value),self.assertRaises(ValueError):
                validate_settings(dict(cfg,release_commit_seconds=value),calibration)
        for value in [0.,.1,.3,.5]:validate_settings(dict(cfg,release_commit_seconds=value),calibration)
        flow=self.gripper_only_holding()
        self.assertEqual(flow.metadata()['release_commit_seconds'],0.)

    def test_load_dependent_curve_keeps_preload_relative_to_current_opening_and_measured_window(self):
        v=derive_side(calibration_record());v['max_correction_mm']=.2
        calibration={'sides':{'left':v},'response_curves':{'left':[
            {'command_mm':44.,'effort_nm':-.2},{'command_mm':43.8,'effort_nm':-.3},{'command_mm':43.6,'effort_nm':-.4}]}}
        flow=GraspFlow(settings(),calibration);flow.configure(initial_can_positions=[.048,.02],excursion_mm=100.,speed_limit_mm_s=452.)
        self.call(flow,gap=48.,goal=48.,previous=48.,force=0.,target=0.)
        command=44.
        for i in range(30):
            gap=44.1 if i==0 else 44.
            output,_=self.call(flow,gap=gap,goal=44.2,previous=command,force=-.2,target=-.3)
            new=(output[6]-RAW_CLOSED[0])*1000
            self.assertGreaterEqual(new+1e-9,gap-.2)
            self.assertGreaterEqual(new,v['min_command_mm'])
            self.assertLessEqual(abs(new-command),.010001)
            command=new
        self.assertAlmostEqual(command,43.8)

    def test_verified_static_inverse_adds_bounded_preload_and_stops_on_feedback(self):
        calibration={'sides':{'left':derive_side(calibration_record())},'response_curves':{'left':[
            {'command_mm':44.,'effort_nm':-.2},{'command_mm':43.8,'effort_nm':-.3},{'command_mm':43.6,'effort_nm':-.4}]}}
        flow=GraspFlow(settings(),calibration)
        flow.configure(initial_can_positions=[.048,.02],excursion_mm=100.,speed_limit_mm_s=452.)
        self.call(flow,gap=48.,goal=48.,previous=48.,force=0.,target=0.)
        output,r=self.call(flow,gap=44.1,goal=44.2,previous=44.,force=0.,target=-.3)
        self.assertAlmostEqual(r['calibrated_preload_goal_mm'],43.8)
        command=(output[6]-RAW_CLOSED[0])*1000
        self.assertAlmostEqual(command,43.99)
        output,_=self.call(flow,gap=44.1,goal=44.2,previous=command,force=-.285,target=-.3)
        next_command=(output[6]-RAW_CLOSED[0])*1000
        self.assertLess(next_command,command)
        command=next_command
        output,_=self.call(flow,gap=44.1,goal=44.2,previous=command,force=-.3,target=-.3)
        self.assertAlmostEqual((output[6]-RAW_CLOSED[0])*1000,command)
        output,_=self.call(flow,gap=44.1,goal=44.2,previous=command,force=-.35,target=-.3)
        self.assertGreaterEqual((output[6]-RAW_CLOSED[0])*1000,command)

    def test_invalid_static_inverse_and_unmeasured_force_are_rejected(self):
        calibration={'sides':{'left':derive_side(calibration_record())},'response_curves':{'left':[
            {'command_mm':44.,'effort_nm':-.3},{'command_mm':43.8,'effort_nm':-.2}]}}
        with self.assertRaises(ValueError):GraspFlow(settings(),calibration)
        calibration['response_curves']['left']=[{'command_mm':44.,'effort_nm':-.2},{'command_mm':43.8,'effort_nm':-.3}]
        flow=GraspFlow(settings(),calibration);flow.configure(initial_can_positions=[.048,.02],excursion_mm=100.,speed_limit_mm_s=452.)
        self.call(flow,gap=48.,goal=48.,previous=48.,force=0.,target=0.)
        with self.assertRaises(GraspFlowRefused):self.call(flow,force=0.,target=-.5)

    def setup_flow(self, sign=-1):
        v=derive_side(calibration_record(sign=sign))
        flow=GraspFlow(settings(), {'sides': {'left': v}})
        flow.configure(initial_can_positions=[.048,.02], excursion_mm=100., speed_limit_mm_s=452.)
        return flow

    def call(self, flow, *, gap=44.1, force=-.3, goal=44.2, target=-.3, previous=44.,
             now=None, joints=None, model_joint=.4, status=64):
        now=(.02 if flow.last_now is None else flow.last_now+.02) if now is None else now
        actual=np.zeros(16);actual[6]=gap/1000+RAW_CLOSED[0];actual[13]=.02+RAW_CLOSED[1]
        if joints is not None:actual[:6]=joints
        actual[14:]=[force,-.25]
        old=actual.copy();old[:6]=0.;old[6]=previous/1000+RAW_CLOSED[0]
        desired=old.copy();desired[0]=model_joint;desired[6]=goal/1000+RAW_CLOSED[0];desired[14]=target
        fb=[{'position_m':gap/1000,'effort_nm':force,'status':status},
            {'position_m':.02,'effort_nm':-.25,'status':64}]
        return flow.step(desired,actual,old,fb,previous_can_mm=previous,now=now,dt=.02)

    def armed(self, sign=-1):
        flow=self.setup_flow(sign)
        self.call(flow,gap=48.,goal=48.,previous=48.,force=0.,target=0.)
        self.assertEqual(flow.phase,'approach')
        return flow

    def stable(self, sign=-1):
        flow=self.armed(sign)
        for _ in range(17):self.call(flow,force=sign*.3,target=sign*.3)
        self.assertEqual(flow.phase,'await_fresh')
        return flow

    def holding(self):
        flow=self.stable()
        self.assertTrue(flow.packet_is_usable({'oldest_source_monotonic_ns':flow.resume_after_ns+1},flow.last_now+.001))
        self.assertEqual(flow.phase,'holding')
        return flow

    def test_negative_torque_without_open_close_task_context_does_not_arm(self):
        flow=self.setup_flow()
        for _ in range(20):
            output,record=self.call(flow,gap=.4,goal=0.,previous=0.,force=-.4,target=-.4)
            self.assertEqual(record['phase'],'await_open')
            self.assertFalse(record['blocks_motion'])
            self.assertEqual(output[0],.4)

    def test_acquisition_freezes_both_arms_without_changing_original_intent(self):
        flow=self.armed()
        output,r=self.call(flow,force=0.)
        self.assertTrue(r['blocks_motion']);self.assertEqual(output[0],0.)
        self.assertEqual(r['model_target_effort_nm'],-.3)
        self.assertEqual(r['flow_target_effort_nm'],-.3)

    def test_stability_requires_duration_and_post_confirmation_observation(self):
        flow=self.armed()
        for _ in range(10):self.call(flow)
        self.assertEqual(flow.phase,'acquiring')
        for _ in range(7):self.call(flow)
        self.assertEqual(flow.phase,'await_fresh')
        for ns in [None,flow.resume_after_ns-1,flow.resume_after_ns]:
            self.assertFalse(flow.packet_is_usable({'oldest_source_monotonic_ns':ns},flow.last_now))
            self.assertTrue(flow.blocks_motion)
        self.assertTrue(flow.packet_is_usable({'oldest_source_monotonic_ns':flow.resume_after_ns+1},flow.last_now))
        output,r=self.call(flow)
        self.assertFalse(r['blocks_motion']);self.assertEqual(output[0],.4)

    def test_small_opening_changes_and_relaxed_force_outside_placement_zone_keep_grip(self):
        flow=self.holding()
        for _ in range(30):
            output,r=self.call(flow,goal=45.,target=0.)
            self.assertEqual(r['phase'],'holding')
            self.assertEqual(output[14],-.3)
            self.assertLess((output[6]-RAW_CLOSED[0])*1000,44.01)
            self.assertEqual(r['model_target_effort_nm'],0.)

    def test_persistent_release_outside_placement_zone_stops_before_next_task_stage(self):
        flow=self.holding()
        with self.assertRaisesRegex(GraspFlowRefused,'未进入放置区域'):
            for _ in range(20):
                output,r=self.call(flow,goal=50.,target=0.)
                self.assertEqual(output[14],-.3)
                self.assertEqual(flow.phase,'holding')

    def test_release_requires_zone_opening_force_easing_and_persistence(self):
        flow=self.holding()
        for _ in range(20):self.call(flow,goal=50.,target=-.3,joints=[.6,0,0,0,0,0])
        self.assertEqual(flow.phase,'holding')
        for _ in range(5):self.call(flow,goal=50.,target=0.,joints=[.6,0,0,0,0,0])
        self.assertEqual(flow.phase,'holding')
        for _ in range(7):output,r=self.call(flow,goal=50.,target=0.,joints=[.6,0,0,0,0,0])
        self.assertEqual(flow.phase,'released')
        self.assertAlmostEqual((output[6]-RAW_CLOSED[0])*1000,50.)
        self.assertEqual(output[14],0.)
        self.call(flow,target=-.3,goal=44.)
        self.assertEqual(flow.phase,'released')

    def test_load_loss_during_lift_freezes_and_requires_a_new_stability_epoch(self):
        flow=self.holding();old_barrier=flow.resume_after_ns
        output,r=self.call(flow,force=0.)
        self.assertEqual(flow.phase,'acquiring');self.assertEqual(output[0],0.)
        self.assertIsNone(flow.resume_after_ns)
        for _ in range(17):self.call(flow)
        self.assertGreater(flow.resume_after_ns,old_barrier)
        self.assertFalse(flow.packet_is_usable({'oldest_source_monotonic_ns':old_barrier+1},flow.last_now))

    def test_opening_drift_restarts_stability_confirmation(self):
        flow=self.holding()
        self.call(flow,gap=44.4)
        self.assertEqual(flow.phase,'acquiring')

    def test_opening_drift_while_awaiting_inference_revokes_old_stability_epoch(self):
        flow=self.stable();old_barrier=flow.resume_after_ns
        output,record=self.call(flow,gap=44.4)
        self.assertEqual(flow.phase,'acquiring')
        self.assertIsNone(flow.resume_after_ns)
        self.assertTrue(record['blocks_motion']);self.assertEqual(output[0],0.)
        self.assertFalse(flow.packet_is_usable({'oldest_source_monotonic_ns':old_barrier+1},flow.last_now))
        for _ in range(17):self.call(flow)
        self.assertEqual(flow.phase,'await_fresh')
        self.assertGreater(flow.resume_after_ns,old_barrier)
        self.assertFalse(flow.packet_is_usable({'oldest_source_monotonic_ns':old_barrier+1},flow.last_now))
        self.assertTrue(flow.packet_is_usable({'oldest_source_monotonic_ns':flow.resume_after_ns+1},flow.last_now))

    def test_unreachable_target_is_not_silently_clipped_to_calibration_maximum(self):
        flow=self.armed()
        with self.assertRaisesRegex(GraspFlowRefused,'目标超出实测标定'):
            self.call(flow,target=-1.04)

    def test_loaded_contact_outside_calibration_window_is_refused(self):
        flow=self.armed()
        with self.assertRaisesRegex(GraspFlowRefused,'窗口之外'):
            self.call(flow,gap=46.5,previous=46.6,force=-.3)

    def test_feedback_fault_and_sampling_interruption_cannot_be_stable(self):
        flow=self.armed()
        with self.assertRaisesRegex(GraspFlowRefused,'失能或故障'):self.call(flow,status=0)
        flow=self.armed()
        with self.assertRaisesRegex(GraspFlowRefused,'采样周期中断'):self.call(flow,now=2.)

    def test_awaiting_new_inference_has_a_bounded_deadline(self):
        flow=self.stable()
        with self.assertRaisesRegex(GraspFlowRefused,'等待新观测和推理超时'):
            for _ in range(60):self.call(flow)

    def test_no_contact_stops_at_wait_deadline_without_releasing(self):
        flow=self.armed();previous=44.1
        with self.assertRaisesRegex(GraspFlowRefused,'未建立稳定夹持'):
            for _ in range(1300):
                output,r=self.call(flow,force=0.,previous=previous)
                previous=(output[6]-RAW_CLOSED[0])*1000
                self.assertGreaterEqual(previous,43.6-1e-9)
                self.assertTrue(r['blocks_motion'])

    def acquiring_flow(self,parallel=True,speed=None):
        flow=self.closing_flow(parallel=parallel)
        if speed is not None:
            flow.settings['acquire_speed_mm_s']=speed
            flow.configure(initial_can_positions=[.075,.02],excursion_mm=100.,speed_limit_mm_s=452.)
        self.start_closing(flow)
        previous=44.2
        for _ in range(10):
            output,_=self.call(flow,gap=44.1,goal=previous-.01,previous=previous,force=-.2,target=-.4)
            previous=(output[6]-RAW_CLOSED[0])*1000
            if flow.phase=='acquiring':break
        self.assertEqual(flow.phase,'acquiring')
        return flow,previous

    def test_acquire_speed_override_is_bounded_and_speeds_preload(self):
        flow,previous=self.acquiring_flow(speed=2.0)
        self.assertAlmostEqual(flow.speed,2.0)
        self.assertEqual(flow.metadata()['acquire_speed_mm_s'],2.0)
        nxt,record=self.call(flow,gap=43.6,goal=43.6,previous=previous,force=-.25,target=-.4)
        command=(nxt[6]-RAW_CLOSED[0])*1000
        self.assertAlmostEqual(previous-command,.04,delta=.002)
        for value in [.4,3.5,float('nan')]:
            cfg=settings();cfg.update(acquire_gate='closing_intent',closing_intent_travel_mm=5.,
                closing_intent_confirm_seconds=.1,release_gate='model_intent',acquire_speed_mm_s=value)
            cfg.pop('approach_mm');cfg.pop('open_margin_mm')
            with self.subTest(value=value),self.assertRaises(ValueError):
                GraspFlow(cfg,{'sides':{'left':derive_side(calibration_record())}})

    def test_closure_endpoint_accepts_reachable_closing_load_but_not_weak_contact(self):
        flow,previous=self.acquiring_flow(speed=2.0)
        for _ in range(30):
            output,record=self.call(flow,gap=44.,goal=43.6,previous=previous,force=-.25,target=-.3)
            previous=(output[6]-RAW_CLOSED[0])*1000
            if flow.phase=='await_fresh':break
        self.assertEqual(flow.phase,'await_fresh')
        self.assertAlmostEqual(flow.target_nm,-.25)
        flow,previous=self.acquiring_flow(speed=2.0)
        for _ in range(30):
            output,_=self.call(flow,gap=44.,goal=43.6,previous=previous,force=-.1,target=-.3)
            previous=(output[6]-RAW_CLOSED[0])*1000
        self.assertEqual(flow.phase,'acquiring')

    def test_holding_tolerates_small_load_fluctuation_without_losing_confirmed_grip(self):
        flow=self.holding()
        output,record=self.call(flow,force=-.27,target=-.3)
        self.assertEqual(flow.phase,'holding')
        output,record=self.call(flow,force=0.,target=-.3)
        self.assertEqual(flow.phase,'acquiring')

    def test_bounded_contact_plant_reaches_stability_for_both_closing_signs(self):
        for sign in (-1,1):
            flow=self.armed(sign);previous=44.1;force=0.;phases=[]
            for _ in range(1100):
                output,r=self.call(flow,force=sign*force,target=sign*.3,previous=previous)
                command=(output[6]-RAW_CLOSED[0])*1000
                self.assertLessEqual(abs(command-previous),.010001)
                self.assertGreaterEqual(command,43.6-1e-9)
                force=max(0.,(44.1-command)*.8);previous=command;phases.append(flow.phase)
                if flow.phase=='await_fresh':break
            self.assertIn('await_fresh',phases)
            self.assertAlmostEqual(force,.3,delta=.021)

    def test_right_side_uses_its_own_position_torque_and_release_coordinates(self):
        cfg=settings();cfg['side']='right'
        flow=GraspFlow(cfg,{'sides':{'right':derive_side(calibration_record(side='right'))}})
        flow.configure(initial_can_positions=[.02,.048],excursion_mm=100.,speed_limit_mm_s=452.)
        actual=np.zeros(16);actual[6]=.02+RAW_CLOSED[0];actual[13]=.048+RAW_CLOSED[1]
        old=actual.copy();fb=[{'position_m':.02,'effort_nm':0.,'status':64},
                             {'position_m':.048,'effort_nm':0.,'status':64}]
        flow.step(actual,actual,old,fb,previous_can_mm=48.,now=.02,dt=.02)
        self.assertEqual(flow.phase,'approach')
        actual[13]=.0441+RAW_CLOSED[1];old[13]=.044+RAW_CLOSED[1]
        model=old.copy();model[13]=.0442+RAW_CLOSED[1];model[15]=-.3
        fb[1].update(position_m=.0441,effort_nm=-.3)
        for i in range(17):
            out,r=flow.step(model,actual,old,fb,previous_can_mm=44.,now=.04+i*.02,dt=.02)
        self.assertEqual(flow.phase,'await_fresh')
        self.assertEqual(out[6],old[6]);self.assertEqual(out[14],old[14]);self.assertEqual(out[15],-.3)

    def test_release_commit_uses_right_gripper_without_overriding_left_or_joints(self):
        cfg=settings();cfg.update(side='right',release_gate='model_intent',
                                   release_confirm_seconds=.1,release_commit_seconds=.3)
        flow=GraspFlow(cfg,{'sides':{'right':derive_side(calibration_record(side='right',sign=1))}})
        flow.configure(initial_can_positions=[.02,.048],excursion_mm=100.,speed_limit_mm_s=452.)
        actual=np.zeros(16);actual[6]=.02+RAW_CLOSED[0];actual[13]=.048+RAW_CLOSED[1]
        feedback=[{'position_m':.02,'effort_nm':0.,'status':64},
                  {'position_m':.048,'effort_nm':0.,'status':64}]
        flow.step(actual,actual,actual,feedback,previous_can_mm=48.,now=.02,dt=.02)
        previous=actual.copy();previous[13]=.044+RAW_CLOSED[1]
        model=previous.copy();model[13]=.0442+RAW_CLOSED[1];model[15]=.3
        actual[13]=.0441+RAW_CLOSED[1];feedback[1].update(position_m=.0441,effort_nm=.3)
        for i in range(17):flow.step(model,actual,previous,feedback,previous_can_mm=44.,now=.04+i*.02,dt=.02)
        self.assertEqual(flow.phase,'await_fresh')
        flow.packet_is_usable({'oldest_source_monotonic_ns':flow.resume_after_ns+1},flow.last_now)
        model[13]=.063+RAW_CLOSED[1];model[15]=0.
        for _ in range(8):
            flow.step(model,actual,previous,feedback,previous_can_mm=44.,now=flow.last_now+.02,dt=.02)
            if flow.phase=='releasing':break
        self.assertEqual(flow.phase,'releasing')
        model[0]=.7;model[6]=.031+RAW_CLOSED[0];model[14]=-.1
        model[13]=.04+RAW_CLOSED[1];model[15]=.3
        out,record=flow.step(model,actual,previous,feedback,previous_can_mm=44.,now=flow.last_now+.02,dt=.02)
        self.assertEqual(out[0],.7);self.assertEqual(out[6],model[6]);self.assertEqual(out[14],-.1)
        self.assertAlmostEqual((out[13]-RAW_CLOSED[1])*1000,63.)
        self.assertEqual(out[15],0.)
        self.assertFalse(record['blocks_motion'])

    def test_unsupported_bounds_and_non_finite_settings_are_refused(self):
        calibration={'sides':{'left':derive_side(calibration_record())}}
        with self.assertRaises(ValueError):validate_settings([],calibration)
        for change in [dict(stable_seconds=float('nan')),dict(reviewed=False),dict(stable_seconds=.1),
                       dict(release_joint_bounds_rad=None),dict(side='right')]:
            cfg=settings();cfg.update(change)
            with self.assertRaises((ValueError,TypeError,AttributeError)):validate_settings(cfg,calibration)


class ProfileTests(unittest.TestCase):
    def test_unreviewed_config_exits_before_controller_or_model_can_start(self):
        import execute_pi05_timed as executor
        import run_pi05_real_timed as runner
        with tempfile.TemporaryDirectory() as directory:
            base=Path(directory);source=base/'calibration.json';source.write_text(json.dumps(calibration_record()))
            contact=base/'contact.json';contact.write_text(json.dumps(make_profile(source)))
            cfg=settings();cfg['reviewed']=False
            flow=base/'flow.json';flow.write_text(json.dumps(cfg))
            argv=['program','--output-dir',str(base/'unused'),'--gripper-feedback-control',
                  '--gripper-closing-sign','-1','-1','--gripper-contact-profile',str(contact),
                  '--grasp-flow-profile',str(flow)]
            with patch.object(executor,'ControlledArm') as arm,patch.object(runner,'load_policy') as load,\
                    patch('sys.stderr',new_callable=io.StringIO),patch('sys.argv',argv):
                with self.assertRaises(SystemExit):executor.main()
                with self.assertRaises(SystemExit):runner.main()
                arm.assert_not_called();load.assert_not_called()

    def test_profile_binding_and_cli_roundtrip_are_checked_before_hardware(self):
        parser=argparse.ArgumentParser();add_grasp_flow_arguments(parser)
        with tempfile.TemporaryDirectory() as directory:
            base=Path(directory);source=base/'calibration.json';source.write_text(json.dumps(calibration_record()))
            contact=base/'contact.json';contact.write_text(json.dumps(make_profile(source)))
            control=MeasuredEffortControl((1.,1.),(-1,-1),contact_profile=contact)
            cfg=settings();cfg['contact_profile_sha256']=control.contact_sha
            path=base/'flow.json';path.write_text(json.dumps(cfg))
            flow=grasp_flow_from_args(parser,parser.parse_args(['--grasp-flow-profile',str(path)]),control)
            duplicate=grasp_flow_from_args(parser,parser.parse_args(flow.controller_args()),control)
            self.assertEqual(flow.metadata(),duplicate.metadata())
            cfg['hold_inactive_arm_until_released']=True
            path.write_text(json.dumps(cfg))
            held=grasp_flow_from_args(parser,parser.parse_args(['--grasp-flow-profile',str(path)]),control)
            self.assertTrue(held.metadata()['hold_inactive_arm_until_released'])
            with patch('sys.stderr',new_callable=io.StringIO):
                with self.assertRaises(SystemExit):
                    grasp_flow_from_args(parser,parser.parse_args(['--grasp-flow-profile',str(path)]),
                                         control,execution_mode='left_hold_right')
                # 文件变化后，旧摘要不能继续授权另一种阶段行为。
                with self.assertRaises(SystemExit):
                    grasp_flow_from_args(parser,parser.parse_args(flow.controller_args()),control)
                for mutate in [lambda c:c.update(reviewed=False),lambda c:c.update(contact_profile_sha256='0'*64),
                               lambda c:c.update(release_joint_bounds_rad=None),
                               lambda c:c.update(hold_inactive_arm_until_released='true')]:
                    bad=copy.deepcopy(cfg);mutate(bad);path.write_text(json.dumps(bad))
                    with self.assertRaises(SystemExit):
                        grasp_flow_from_args(parser,parser.parse_args(['--grasp-flow-profile',str(path)]),control)


if __name__=='__main__':unittest.main()
