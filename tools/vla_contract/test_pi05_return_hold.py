"""释放后回撤等待保持：场景绑定、连续观测确认、抗毛刺与恢复。"""
import copy
import hashlib
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from pi05_motion_handoff import ROOT,ReturnedArmHold,load_return_wait_config


def parameters(lower=None, upper=None):
    center=np.array([.1,.4,-.5,.1,.3,.1])
    return {'lower':center-.02 if lower is None else np.asarray(lower),
            'upper':center+.02 if upper is None else np.asarray(upper),
            'region_sha256':'a'*64,'entry_confirm_seconds':.6,'resume_confirm_seconds':.2,
            'resume_margin_deg':3.,'settle_span_deg':4.,
            'lookahead_start_seconds':.3,'lookahead_end_seconds':.9}


def write_region(directory, lower, upper):
    path=Path(directory)/'region.json'
    path.write_text(json.dumps({'schema_version':'piper_return_wait_region/1','side':'left',
        'site_id':'test_return_hold','joint_lower_rad':list(lower),'joint_upper_rad':list(upper)}))
    return {'path':str(path),'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}


def profile(binding):
    cfg=parameters()
    return {k:v for k,v in cfg.items() if k not in ('lower','upper','region_sha256')} | {'region':binding}


class ReturnHoldTests(unittest.TestCase):
    def setUp(self):
        self.cfg=parameters();self.hold=ReturnedArmHold(self.cfg,side='left',dim=16)
        self.state=np.zeros(16);self.state[:6]=(self.cfg['lower']+self.cfg['upper'])/2
        self.state[[6,13]]=.02;self.sequence=0

    def call(self, t, *, phase='released', state=None, goal=None, command=None, actions=None, sequence=None):
        state=self.state.copy() if state is None else state.copy()
        goal=state if goal is None else goal
        if actions is None:actions=np.tile(goal,(16,1))
        if sequence is None:
            sequence=self.sequence;self.sequence+=1
        return self.hold.update(phase,t,sequence,state,state if command is None else command,
                                actions,state,.2)

    def lock(self):
        events=[self.call(i/10) for i in range(7)]
        self.assertEqual(events[-1],'locked');self.assertTrue(self.hold.active)

    def test_release_and_return_region_are_required_not_a_small_motion_threshold(self):
        for i in range(20):self.call(i/10,phase='holding')
        self.assertFalse(self.hold.active)
        for i in range(20,40):
            outside=self.state.copy();outside[1]+=.2-i*.0001
            self.call(i/10,state=outside)
        self.assertFalse(self.hold.active)
        for i in range(40,47):event=self.call(i/10)
        self.assertEqual(event,'locked')

    def test_hold_changes_only_left_six_joints_and_does_not_refresh_its_target(self):
        self.lock();target=self.hold.target.copy()
        model=np.ones((16,16));applied=self.hold.apply(model)
        np.testing.assert_array_equal(applied[:,:6],np.broadcast_to(target,(16,6)))
        np.testing.assert_array_equal(applied[:,6:],model[:,6:])
        changed=self.state.copy();changed[:6]+=.005
        self.call(.7,state=changed)
        np.testing.assert_array_equal(self.hold.target,target)

    def test_repeated_single_block_and_long_gap_do_not_count_as_continuous_evidence(self):
        for i in range(20):self.call(i/10,sequence=0)
        self.assertFalse(self.hold.active)
        self.call(2.,sequence=1);self.call(2.8,sequence=2)
        self.assertFalse(self.hold.active)
        for i in range(29,35):event=self.call(i/10,sequence=i)
        self.assertEqual(event,'locked')

    def test_feedback_leaving_region_between_new_predictions_cancels_entry(self):
        for i in range(6):self.call(i/10,sequence=i)
        outside=self.state.copy();outside[0]+=.2
        self.call(.55,state=outside,sequence=5)
        self.assertIsNone(self.call(.6,sequence=6))
        self.assertFalse(self.hold.active)

    def test_forecast_and_feedback_must_also_have_returned(self):
        goal=self.state.copy();goal[0]+=.3
        for i in range(20):self.call(i/10,goal=goal)
        self.assertFalse(self.hold.active)

    def test_return_motion_inside_a_wide_region_is_not_immediately_frozen(self):
        center=self.state[:6]
        self.hold=ReturnedArmHold(parameters(center-.1,center+.1),side='left',dim=16)
        for i in range(7):
            moving=self.state.copy();moving[0]=center[0]-.05+i*.02
            self.call(i/10,state=moving)
        self.assertFalse(self.hold.active)
        actual=self.state.copy();actual[2]-=.3
        for i in range(20,40):self.call(i/10,state=actual,goal=self.state,command=self.state)
        self.assertFalse(self.hold.active)

    def test_resume_requires_persistent_same_direction_outside_larger_region(self):
        self.lock();goal=self.state.copy();goal[0]+=.2
        self.call(.7,goal=goal);self.call(.8)
        self.assertTrue(self.hold.active)
        for i in range(9,15):
            alternating=goal.copy();alternating[0]=self.state[0]+(.2 if i%2 else -.2)
            self.call(i/10,goal=alternating)
        self.assertTrue(self.hold.active)
        for i in range(15,18):event=self.call(i/10,goal=goal)
        self.assertEqual(event,'resumed');self.assertFalse(self.hold.active)
        for i in range(18,40):self.call(i/10)
        self.assertEqual(self.hold.phase,'completed')
        np.testing.assert_array_equal(self.hold.apply(goal),goal)

    def test_one_horizon_spike_does_not_override_median_forecast(self):
        self.lock();actions=np.tile(self.state,(16,1));actions[7,0]+=.5
        for i in range(7,15):self.call(i/10,actions=actions)
        self.assertTrue(self.hold.active)

    def test_bad_sequence_feedback_and_time_are_rejected(self):
        self.call(.1)
        with self.assertRaises(ValueError):self.call(.2,sequence=-1)
        with self.assertRaises(ValueError):self.call(float('nan'))
        value=self.state.copy();value[0]=np.nan
        with self.assertRaises(ValueError):self.call(.3,state=value)

    def test_both_14_dimensions_and_symmetric_right_waiting_are_supported(self):
        hold=ReturnedArmHold(self.cfg,side='right',dim=14)
        state=np.zeros(14);state[7:13]=self.state[:6]
        for i in range(7):hold.update('released',i/10,i,state,state,np.tile(state,(16,1)),state,.2)
        self.assertTrue(hold.active)
        np.testing.assert_array_equal(hold.apply(np.ones(14))[7:13],state[7:13])


class RegionBindingTests(unittest.TestCase):
    def test_config_is_optional_and_rejects_wrong_field_types(self):
        self.assertIsNone(load_return_wait_config({}))
        with self.assertRaises(ValueError):load_return_wait_config({'post_release_return_hold':True})
        for key,value in [('entry_confirm_seconds',True),('resume_margin_deg',float('nan')),
                          ('resume_confirm_seconds',0.),('lookahead_end_seconds',.1)]:
            cfg=profile({});cfg[key]=value
            with self.subTest(key=key),self.assertRaises(ValueError):
                load_return_wait_config({'post_release_return_hold':cfg})

    def test_asset_hash_scene_side_and_limits_are_checked(self):
        cfg=parameters()
        with tempfile.TemporaryDirectory(dir=ROOT/'config',prefix='return_hold_test_') as directory:
            binding=write_region(directory,cfg['lower'],cfg['upper'])
            settings={'side':'left','site_id':'test_return_hold','post_release_return_hold':profile(binding)}
            loaded=load_return_wait_config(settings)
            np.testing.assert_array_equal(loaded['lower'],cfg['lower'])
            for mutation in ('sha','scene','side','bounds'):
                bad=copy.deepcopy(settings)
                if mutation=='sha':bad['post_release_return_hold']['region']['sha256']='0'*64
                elif mutation=='scene':bad['site_id']='another_site'
                elif mutation=='side':bad['side']='right'
                else:
                    bad['post_release_return_hold']['region']=write_region(directory,np.full(6,-99.),np.ones(6))
                with self.subTest(mutation=mutation),self.assertRaises(ValueError):load_return_wait_config(bad)


if __name__=='__main__':unittest.main()
