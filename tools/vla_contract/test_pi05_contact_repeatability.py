"""负载相关开口的重复响应核验；不连接硬件。"""
import copy
import json
from pathlib import Path
import tempfile
import unittest

from pi05_contact_repeatability import compare,verify_repeatable_record,proof,SCHEMA,FIXED_OPENING_ERROR
from pi05_gripper_contact import derive_side,make_profile,load_profile
from test_pi05_gripper_contact import calibration_record


def fixture(base):
    sources=[];records=[]
    for index in range(2):
        folder=base/str(index);(folder/'left').mkdir(parents=True)
        r=calibration_record();r.update(status='stopped',error=FIXED_OPENING_ERROR,robot_commands=1)
        r['parameters'].update(hard_reference_object=True,site_id='site',target_measured_effort_nm=-.5)
        for stage,p in zip(r['stages'],(46.,44.1,43.9,43.7)):
            stage.update(position_median_mm=p,position_span_mm=0.,effort_span_nm=0.)
        r['stages'].append(dict(command_mm=43.4,samples=100,position_median_mm=43.5,position_span_mm=0.,effort_median_nm=-.5,effort_span_nm=0.))
        stage_refs=[]
        for i,s in enumerate(r['stages']):
            path=folder/f'stage_{i:03d}.json';path.write_text(json.dumps([{'t':10+index+i*.1+k*.001,'position_mm':s['position_median_mm'],'effort_nm':s['effort_median_nm']} for k in range(100)]));stage_refs.append(proof(path))
        path=folder/'result.json';path.write_text(json.dumps(r))
        raw=folder/'left/frames.jsonl';raw.write_text(json.dumps({'direction':'tx','id':0x159,'data':'0000abe003e80100'})+'\n'+json.dumps({'direction':'rx','id':0x2A8,'data':'0000abe0fe0c4000'})+'\n')
        sources.append({'result':proof(path),'raw_frames':proof(raw),'stage_samples':stage_refs});records.append(r)
    video=base/'video';video.mkdir();result=video/'result.json';result.write_text(json.dumps({'robot_commands':0,'errors':[],'frames':{'left_wrist':20,'top':20}}))
    times=video/'timestamps.jsonl';times.write_text(''.join(json.dumps({'role':role,'received_monotonic_ns':int(t*1e9)})+'\n' for role in ('left_wrist','top') for t in [10.5+k*.1 for k in range(16)]))
    videos=[]
    for name in ('left','top'):
        path=video/(name+'.avi');path.write_bytes(b'test video fixture');videos.append(proof(path))
    return {'schema_version':SCHEMA,'status':'repeatable_static_response_verified','fixed_object_confirmed':True,
            'visual_no_gross_motion_reviewed':True,'parameters':records[1]['parameters'],'source_records':sources,
            'comparison':compare(records),'video_evidence':{'result':proof(result),'timestamps':proof(times),'videos':videos}},records


class RepeatTests(unittest.TestCase):
    def test_cross_load_static_change_requires_new_proof_and_preserves_failed_sources(self):
        with tempfile.TemporaryDirectory() as d:
            base=Path(d);r,sources=fixture(base)
            with self.assertRaises(ValueError):derive_side(sources[1])
            verify_repeatable_record(r);v=derive_side(r)
            self.assertEqual(v['min_command_mm'],43.4);self.assertEqual(v['max_effort_delta_nm'],.5)
            review=base/'review.json';review.write_text(json.dumps(r));profile=base/'profile.json';profile.write_text(json.dumps(make_profile(review)))
            self.assertEqual(load_profile(profile)[0]['sides']['left'],v)
            tampered=json.loads(profile.read_text());tampered['response_curves']['left'][0]['command_mm']-=.1
            profile.write_text(json.dumps(tampered))
            with self.assertRaisesRegex(ValueError,'预紧响应曲线'):load_profile(profile)
            self.assertEqual(json.loads(Path(r['source_records'][1]['result']['path']).read_text())['status'],'stopped')

    def test_slip_drift_mismatch_or_wrong_failure_are_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            r,rs=fixture(Path(d))
            for change in [lambda a:a[1]['stages'][2].update(position_span_mm=.3),
                           lambda a:a[1]['stages'][2].update(position_median_mm=45.),
                           lambda a:a[1]['stages'][2].update(effort_median_nm=-.6),
                           lambda a:a[1].update(error='Refused: 超过负载上限'),
                           lambda a:a[1]['parameters'].update(site_id='other')]:
                altered=copy.deepcopy(rs);change(altered)
                with self.assertRaises(ValueError):compare(altered)

    def test_missing_review_and_tampered_video_or_stage_are_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            r,_=fixture(Path(d));bad=copy.deepcopy(r);bad['visual_no_gross_motion_reviewed']=False
            with self.assertRaises(ValueError):derive_side(bad)
            video=Path(r['video_evidence']['videos'][0]['path']);video.write_bytes(b'changed')
            with self.assertRaisesRegex(ValueError,'摘要'):derive_side(r)
            video.write_bytes(b'test video fixture')
            stage=Path(r['source_records'][1]['stage_samples'][0]['path']);values=json.loads(stage.read_text());values[-1]['position_mm']=40.;stage.write_text(json.dumps(values))
            r['source_records'][1]['stage_samples'][0]=proof(stage)
            with self.assertRaisesRegex(ValueError,'逐阶段'):derive_side(r)


if __name__=='__main__':unittest.main()
