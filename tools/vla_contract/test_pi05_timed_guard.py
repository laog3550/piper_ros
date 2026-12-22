"""验证小幅越界可投影，硬件边界、严重越界和动作绑定保持有效。"""
import unittest
import json
from pathlib import Path
import tempfile
from unittest.mock import patch
import numpy as np
from pi05_chunk_guard import LOWER,UPPER,JOINTS,GRIPPERS,RAW_CLOSED,ActionValidationError,validate,gripper_command_counts
from pi05_timed_guard import ROOT,project,validate_packet,effective_limits,load_guard,state_deviation_limit_deg,publish_request_if_fresh
from pi05_async_inference import PendingChunk,fresh_for_handoff
from compute_pi05_motion_bounds import episode_statistics

class RequestPublicationTests(unittest.TestCase):
    def test_205ms_delay_after_write_cannot_publish_expired_request(self):
        now=[215_000_000]
        pending=PendingChunk(prediction=None,observation=None,observation_path='',
            captured={'oldest_source_monotonic_ns':0},frame_sequence=254,
            inference_started_ns=0,inference_finished_ns=1,inference_ms=107.,
            inference_finished_monotonic_ns=215_000_000)
        is_fresh=lambda:fresh_for_handoff(pending,0,now_monotonic_ns=now[0])
        self.assertTrue(is_fresh())
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'request.json';path.write_text(json.dumps({'sequence':223}))
            original=Path.write_text
            def delayed_write(path,*args,**kwargs):
                written=original(path,*args,**kwargs)
                now[0]+=205_000_000
                return written
            with patch.object(Path,'write_text',delayed_write):
                self.assertFalse(publish_request_if_fresh(path,{'sequence':224},is_fresh=is_fresh))
            self.assertEqual(json.loads(path.read_text()),{'sequence':223})
            self.assertFalse(path.with_suffix('.tmp.json').exists())
            # 下一次仍可使用未提交的序号，不覆盖或发送过期结果。
            self.assertTrue(publish_request_if_fresh(path,{'sequence':224},is_fresh=lambda:True))
            self.assertEqual(json.loads(path.read_text()),{'sequence':224})

class ProjectionTests(unittest.TestCase):
    def setUp(self):
        self.state=np.zeros(14);self.raw=np.tile(self.state,(16,1))
        self.lower=np.tile(LOWER,2);self.upper=np.tile(UPPER,2)
    def test_small_overshoot_projects_to_readback_without_expanding_limit(self):
        self.raw[0,2]=np.deg2rad(3.72);self.raw[1,1]=np.deg2rad(-2.24)
        effective,state,rows=project(self.raw,self.state,self.lower,self.upper,3)
        self.assertEqual(len(rows),2)
        self.assertAlmostEqual(np.rad2deg(effective[0,2]),2)
        self.assertAlmostEqual(np.rad2deg(effective[1,1]),-2)
        validate(effective,state)
        validate_packet(self.raw,effective,state,self.lower,self.upper,3)
        self.assertEqual(np.rad2deg(self.raw[0,2]),3.72)
    def test_driver_stricter_boundary_is_preserved(self):
        self.upper[2]=np.deg2rad(1)
        self.raw[:,2]=np.deg2rad(2)
        effective,_,_=project(self.raw,self.state,self.lower,self.upper,3)
        np.testing.assert_array_equal(effective[:,2],np.full(16,np.deg2rad(1)))
        lower,upper=effective_limits(self.lower,self.upper+1)
        self.assertTrue(np.all(upper<=np.tile(UPPER,2)))
    def test_large_overshoot_nonfinite_and_gripper_outlier_still_rejected(self):
        for dim,value in [(2,np.deg2rad(5.1)),(0,np.nan),(6,.106)]:
            with self.subTest(dim=dim):
                raw=self.raw.copy();raw[0,dim]=value
                with self.assertRaises(ValueError):project(raw,self.state,self.lower,self.upper,3)
    def test_modified_effective_packet_is_rejected(self):
        effective,_,_=project(self.raw,self.state,self.lower,self.upper,3)
        effective[0,0]=.001
        with self.assertRaises(ValueError):validate_packet(self.raw,effective,self.state,self.lower,self.upper,3)

class DatasetGateTests(unittest.TestCase):
    def setUp(self):
        self.guard,_=load_guard()
        self.state=np.zeros(14);self.state[GRIPPERS]=RAW_CLOSED
        self.raw=np.tile(self.state,(16,1))
        self.lower=np.tile(LOWER,2);self.upper=np.tile(UPPER,2)

    def project(self,raw):
        return project(raw,self.state,self.lower,self.upper,self.guard['projection_margin_deg'],
                       gripper_margin_mm=self.guard['gripper_projection_margin_mm'])

    def test_failed_negative_gripper_is_projected_to_closed_and_raw_sign_preserved(self):
        self.raw[:4,6]=np.array([-5.118937,-5.503495,-5.710126,-5.398501])/1000
        original=self.raw.copy()
        effective,state,rows=self.project(self.raw)
        self.assertEqual(len(rows),4)
        np.testing.assert_array_equal(self.raw,original)
        np.testing.assert_array_equal(effective[:4,6],np.full(4,RAW_CLOSED[0]))
        self.assertTrue(all(gripper_command_counts(value,0)==0 for value in effective[:4,6]))
        validate_packet(self.raw,effective,state,self.lower,self.upper,self.guard['projection_margin_deg'],
                        gripper_margin_mm=self.guard['gripper_projection_margin_mm'])
        effective[0,6]+=.0001
        with self.assertRaises(ValueError):
            validate_packet(self.raw,effective,state,self.lower,self.upper,self.guard['projection_margin_deg'],
                            gripper_margin_mm=self.guard['gripper_projection_margin_mm'])

    def test_velocity_times_period_bounds_projection_without_expanding_driver_limits(self):
        margin=self.guard['projection_margin_deg'];grip_margin=self.guard['gripper_projection_margin_mm']/1000
        self.upper[2]=np.deg2rad(1)
        self.raw[:,2]=self.upper[2]+np.deg2rad(margin)
        self.raw[:,6]=RAW_CLOSED[0]-grip_margin
        self.raw[:,13]=RAW_CLOSED[1]+.1+grip_margin
        effective,_,_=self.project(self.raw)
        self.assertTrue(np.all(effective[:,JOINTS]>=self.lower))
        self.assertTrue(np.all(effective[:,JOINTS]<=self.upper))
        self.assertTrue(np.all(effective[:,GRIPPERS]>=RAW_CLOSED))
        self.assertTrue(np.all(effective[:,GRIPPERS]<=RAW_CLOSED+.1))
        self.assertEqual(gripper_command_counts(effective[0,13],1),100000)
        for dimension,increment in [(2,np.deg2rad(.001)),(6,-.000001),(13,.000001)]:
            with self.subTest(dimension=dimension):
                bad=self.raw.copy();bad[0,dimension]+=increment
                with self.assertRaises(ActionValidationError):self.project(bad)

    def test_dataset_binding_rejects_threshold_or_digest_change(self):
        for field,value in [('joint_velocity_deg_s',self.guard['joint_velocity_deg_s']+1),
                            ('joint_velocity_scale',0.25),('chunk_transition_seconds',0.6),
                            ('command_limit_margin_deg',0.6),('feedback_limit_tolerance_deg',-0.1),
                            ('joint_limit_margins_deg',[.2]*5),('joint_limit_margins_deg',[.1]*6),
                            ('joint_limit_margins_deg',[.2,.2,.2,.2,5.01,.2]),
                            ('joint_feedback_limit_tolerances_deg',[.2]*5),
                            ('joint_feedback_limit_tolerances_deg',[.1]*6),
                            ('joint_feedback_limit_tolerances_deg',[.2,.2,.2,.2,3.01,.2]),
                            ('joint_interpolation','spline'),
                            ('gripper_projection_margin_mm',1000),('motion_statistics',{'path':self.guard['motion_statistics']['path'],'sha256':'0'*64})]:
            with self.subTest(field=field),tempfile.TemporaryDirectory(dir=ROOT/'.offline') as directory:
                altered=dict(self.guard);altered[field]=value
                path=Path(directory)/'guard.json';path.write_text(json.dumps(altered))
                with self.assertRaises(ValueError):load_guard(path)

    def test_v4_keeps_motion_statistics_and_adds_joint5_inner_margin(self):
        v4=self.guard
        v3,_=load_guard(ROOT/'config/pi05_timed_guard.v3.json')
        self.assertEqual(v4['schema_version'],'piper_timed_guard/4')
        self.assertEqual(v4['joint_velocity_scale'],0.5)
        self.assertEqual(v4['joint_velocity_deg_s'],v3['joint_velocity_deg_s']*0.5)
        self.assertEqual(v4['chunk_transition_seconds'],0.3)
        self.assertEqual(v4['joint_interpolation'],'monotone_cubic')
        self.assertEqual(v4['command_limit_margin_deg'],0.2)
        self.assertEqual(v4['feedback_limit_tolerance_deg'],0.2)
        self.assertEqual(v4['joint_limit_margins_deg'],[.2,.2,.2,.2,5.,.2])
        self.assertEqual(v4['joint_feedback_limit_tolerances_deg'],[.2,.2,.2,.2,2.5,.2])
        for key in ('gripper_velocity_mm_s','joint_excursion_deg','gripper_excursion_mm',
                    'projection_margin_deg','gripper_projection_margin_mm',
                    'state_deviation_deg','tracking_deviation_deg'):
            with self.subTest(key=key):self.assertEqual(v4[key],v3[key])

    def test_state_deviation_uses_actual_age_and_existing_freshness_window(self):
        maximum=self.guard['joint_velocity_deg_s']
        self.assertAlmostEqual(state_deviation_limit_deg(self.guard,.1),maximum*.1)
        self.assertAlmostEqual(state_deviation_limit_deg(self.guard,.4),maximum*.4)
        with self.assertRaises(ValueError):state_deviation_limit_deg(self.guard,.4001)
        legacy,_=load_guard(ROOT/'config/pi05_timed_guard.v2.json')
        self.assertEqual(state_deviation_limit_deg(legacy,.1),3)
        legacy['gripper_projection_margin_mm']=1000
        with tempfile.TemporaryDirectory(dir=ROOT/'.offline') as directory:
            path=Path(directory)/'guard.json';path.write_text(json.dumps(legacy))
            with self.assertRaises(ValueError):load_guard(path)

    def test_statistics_preserve_signed_difference_and_use_actual_timestamps(self):
        values=np.zeros((3,14));values[:,0]=np.deg2rad([-10,0,-30]);values[:,6]=[-.0018,.0082,.0282]
        measured=episode_statistics(values,[0,.1,.3],[4,5,6])
        self.assertAlmostEqual(measured['joint']['maximum_velocity'],150)
        self.assertAlmostEqual(measured['gripper']['maximum_velocity'],100)
        self.assertEqual(measured['joint']['peak']['frame_indices'],[5,6])
        for times,frames in [([0,0,.3],[4,5,6]),([0,.1,.3],[4,6,7])]:
            with self.subTest(times=times,frames=frames),self.assertRaises(ValueError):
                episode_statistics(values,times,frames)

if __name__=='__main__':unittest.main()
