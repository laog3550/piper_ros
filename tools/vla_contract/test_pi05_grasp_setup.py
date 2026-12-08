"""实际部位标定、现场释放证据和推理配置绑定的离线验证。"""
import argparse
import copy
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

from observe_pi05_grasp_site import load_capture
from pi05_grasp_setup import derive_release, verify_record, validate_flow_evidence, proof, main, SCHEMA
from pi05_grasp_flow import add_grasp_flow_arguments, grasp_flow_from_args
from pi05_gripper_contact import make_profile, load_profile
from pi05_gripper_control import MeasuredEffortControl
from test_pi05_gripper_contact import calibration_record
from test_pi05_grasp_flow import settings
from test_observe_pi05_grasp_site import save_capture


def setup_record(base):
    source=base/'contact_result.json';r=calibration_record();r['parameters']['site_id']='test_site'
    source.write_text(json.dumps(r));path=base/'contact_profile.json';path.write_text(json.dumps(make_profile(source)))
    contact,_=load_profile(path)
    before=save_capture(base/'before',opening=44.1,effort=-.35)
    after=save_capture(base/'after',opening=48.,effort=0.,start=3_000_000_000)
    cfg={'side':'left','site_id':'test_site','required_target_nm':-.35,'zone_margin_deg':2.,
         'release_opening_delta_mm':3.,'release_mode':'air_drop_into_box',
         'release_pose_over_box_confirmed':True,'object_landed_in_container_confirmed':True}
    r={'schema_version':SCHEMA,'status':'verified','parameters':cfg,
       'before':proof(before),'after':proof(after),'contact_profile':proof(path),
       'verification':derive_release(load_capture(before),load_capture(after),contact,cfg)}
    return r,contact


class SetupTests(unittest.TestCase):
    def test_gripper_only_accepts_landing_without_joint_or_opening_difference_matching(self):
        with tempfile.TemporaryDirectory() as d:
            r,contact=setup_record(Path(d));cfg=copy.deepcopy(r['parameters']);cfg['release_gate']='model_intent'
            cfg.pop('zone_margin_deg');cfg.pop('release_opening_delta_mm')
            before=load_capture(r['before']['path']);after=load_capture(r['after']['path'])
            after['summary'].update(joints_median_deg=[20.]*6,joints_span_deg=[3.]*6,opening_median_mm=44.11,opening_span_mm=1.)
            result=derive_release(before,after,contact,cfg)
            self.assertNotIn('release_joint_bounds_rad',result)
            self.assertAlmostEqual(result['actual_opening_delta_mm'],.01)
            cfg['object_landed_in_container_confirmed']=False
            with self.assertRaises(ValueError):derive_release(before,after,contact,cfg)

    def test_gripper_only_builder_removes_joint_gates_and_binds_mode(self):
        with tempfile.TemporaryDirectory() as d:
            base=Path(d);r,contact=setup_record(base);r['parameters']['release_gate']='model_intent'
            for k in ('zone_margin_deg','release_opening_delta_mm'):r['parameters'].pop(k)
            r['verification']=derive_release(load_capture(r['before']['path']),load_capture(r['after']['path']),contact,r['parameters'])
            verify=base/'verified.json';verify.write_text(json.dumps(r));template=base/'template.json';template.write_text(json.dumps(settings()));output=base/'flow.json'
            argv=['setup','build-flow','--verification',str(verify),'--template',str(template),'--output',str(output)]
            with patch.object(sys,'argv',argv),patch('sys.stdout',new_callable=io.StringIO):self.assertEqual(main(),0)
            cfg=json.loads(output.read_text());self.assertTrue(cfg['reviewed'])
            self.assertNotIn('release_joint_bounds_rad',cfg);self.assertNotIn('release_opening_delta_mm',cfg)
            validate_flow_evidence(cfg,r['contact_profile']['sha256'])
            cfg.update(release_gate='joint_region',release_joint_bounds_rad=settings()['release_joint_bounds_rad'],release_opening_delta_mm=3.)
            with self.assertRaisesRegex(ValueError,'证据不一致'):validate_flow_evidence(cfg,r['contact_profile']['sha256'])
            r['schema_version']='piper_grasp_site_verification/2'
            with self.assertRaisesRegex(ValueError,'旧现场核验'):verify_record(r)

    def test_air_drop_accepts_opening_direction_effort_without_support_requirement(self):
        with tempfile.TemporaryDirectory() as d:
            r,contact=setup_record(Path(d))
            before=load_capture(r['before']['path']);after=load_capture(r['after']['path'])
            after['summary']['effort_median_nm']=.2
            self.assertLess(derive_release(before,after,contact,r['parameters'])['after_closed_effort_delta_nm'],0.)
            cfg=copy.deepcopy(r['parameters']);cfg.pop('release_pose_over_box_confirmed');cfg['object_supported_confirmed']=True
            with self.assertRaises(ValueError):derive_release(before,after,contact,cfg)
    def test_release_requires_site_support_load_disappearance_and_opening(self):
        with tempfile.TemporaryDirectory() as d:
            r,contact=setup_record(Path(d))
            before=load_capture(Path(r['before']['path']));after=load_capture(Path(r['after']['path']))
            self.assertAlmostEqual(r['verification']['actual_opening_delta_mm'],3.9)
            self.assertFalse(r['verification']['perception_verified'])
            for change in [lambda a,b,c:c.update(release_pose_over_box_confirmed=False),
                           lambda a,b,c:c.update(object_landed_in_container_confirmed=False),
                           lambda a,b,c:c.update(release_mode='supported_placement'),
                           lambda a,b,c:c.update(required_target_nm=-1.04),
                           lambda a,b,c:b.update(site_id='different'),
                           lambda a,b,c:b['summary'].update(effort_median_nm=-.3),
                           lambda a,b,c:b['summary'].update(opening_median_mm=45.),
                           lambda a,b,c:b['summary'].update(joints_median_deg=[3.,0,0,0,0,0]),
                           lambda a,b,c:b['summary'].update(healthy=False),
                           lambda a,b,c:b['summary'].update(first_wall_ns=a['summary']['first_wall_ns'])]:
                a,b,c=copy.deepcopy((before,after,r['parameters']));change(a,b,c)
                with self.subTest(change=change),self.assertRaises(ValueError):derive_release(a,b,contact,c)

    def test_formal_builder_and_real_cli_revalidate_original_evidence(self):
        with tempfile.TemporaryDirectory() as d:
            base=Path(d);r,_=setup_record(base)
            verify=base/'verification.json';verify.write_text(json.dumps(r))
            template=base/'template.json';template.write_text(json.dumps(settings()))
            output=base/'flow.json'
            argv=['setup','build-flow','--verification',str(verify),'--template',str(template),'--output',str(output)]
            with patch.object(sys,'argv',argv),patch('sys.stdout',new_callable=io.StringIO):self.assertEqual(main(),0)
            cfg=json.loads(output.read_text());self.assertTrue(cfg['reviewed']);self.assertTrue(cfg['require_site_verification'])
            control=MeasuredEffortControl((1.,1.),(-1,-1),contact_profile=r['contact_profile']['path'])
            parser=argparse.ArgumentParser();add_grasp_flow_arguments(parser)
            args=parser.parse_args(['--grasp-flow-profile',str(output)])
            self.assertIsNotNone(grasp_flow_from_args(parser,args,control))
            for change in [lambda c:c.pop('site_verification'),lambda c:c.update(site_id='other'),
                           lambda c:c['release_joint_bounds_rad']['upper'].__setitem__(0,.5)]:
                altered=copy.deepcopy(cfg);change(altered);output.write_text(json.dumps(altered))
                with patch('sys.stderr',new_callable=io.StringIO),self.assertRaises(SystemExit):grasp_flow_from_args(parser,args,control)
            output.write_text(json.dumps(cfg))
            raw=Path(r['after']['path']).parent/'frames.jsonl';raw.write_text(raw.read_text()+'\n')
            with patch('sys.stderr',new_callable=io.StringIO),self.assertRaises(SystemExit):grasp_flow_from_args(parser,args,control)

    def test_verified_record_cannot_change_bounds_or_sources(self):
        with tempfile.TemporaryDirectory() as d:
            r,_=setup_record(Path(d));verify_record(r)
            r['verification']['release_joint_bounds_rad']['lower'][0]=-.9
            with self.assertRaisesRegex(ValueError,'原始证据'):verify_record(r)

    def test_cli_does_not_write_without_operator_confirmations(self):
        with tempfile.TemporaryDirectory() as d:
            base=Path(d);r,_=setup_record(base);out=base/'bad.json'
            argv=['setup','verify-release','--before',r['before']['path'],'--after',r['after']['path'],
                  '--contact-profile',r['contact_profile']['path'],'--output',str(out),'--site-id','test_site',
                  '--required-target-nm','-.35']
            with patch.object(sys,'argv',argv),patch('sys.stderr',new_callable=io.StringIO),self.assertRaises(SystemExit):main()
            self.assertFalse(out.exists())


if __name__=='__main__':unittest.main()
