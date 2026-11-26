"""完整任务 stale 裁剪末帧约定：真实来源、保存确认及原子技能隔离。"""

import copy
import hashlib
import json

import pytest

from completion_validation import validate_completion
from test_complete_task_export import task_fixture, read_task
from test_recorder_annotations import load_recorder_module, Publisher
from to_lerobot import TYPESTORE, CAN_ACTIONS, CAN_STATES, CAMERAS


@pytest.fixture
def stale_task(tmp_path, monkeypatch):
    module = load_recorder_module()
    path, metadata = task_fixture(tmp_path, 'pending', action_source='follower_next_state')
    base = metadata['ready_at_unix_ns']
    boundary = base + 3_850_000_000
    metadata.update(state='stopped', stop_reason='stale_tail', auto_trim_stale_tail=True,
        raw_stopped_at_unix_ns=metadata['stopped_at_unix_ns'], stopped_at_unix_ns=boundary,
        trim_boundary_ns=boundary, auto_trim_source='terminal_stale_master_target',
        auto_trim_stale_boundaries={'left':{'last_valid_header_ns':boundary},
                                    'right':{'last_valid_header_ns':boundary-50_000_000}},
        topics=[*CAN_ACTIONS.values(),*CAN_STATES.values(),*CAMERAS.values()],
        annotations=[], hold_segments=[])
    metadata.pop('outcome')
    instance = module.Recorder.__new__(module.Recorder)
    instance.current, instance.metadata = path, metadata
    instance.frame_topics = metadata['frame_topics']
    instance.max_camera_skew_ms = instance.max_source_skew_ms = 40
    instance.root = tmp_path/'saved'; instance.root.mkdir()
    instance.staging = tmp_path/'staging';instance.staging.mkdir()
    instance.min_free_bytes=0
    instance.event_publisher=Publisher()
    monkeypatch.setattr(module,'validate_completion', lambda *a,**kw:validate_completion(
        *a,**kw,deserialize=TYPESTORE.deserialize_cdr))
    monkeypatch.setattr(module.time,'time_ns',lambda:metadata['raw_stopped_at_unix_ns']+100_000)
    monkeypatch.setattr(module,'inspect_bag',lambda *a,**kw:{})
    return instance,module


def test_success_save_confirms_actual_terminal_frame_and_keeps_raw_bag(stale_task):
    recorder,module=stale_task
    database=next((recorder.current/'bag').glob('*.db3'))
    before=hashlib.sha256(database.read_bytes()).hexdigest()
    recorder._prepare_task_stale_completion()
    candidate=recorder.metadata['auto_completion_candidate']
    assert candidate['source_topic'] == CAMERAS['top_rgb']
    assert candidate['selection_policy'] == 'latest_valid_top_camera_bundle_v2'
    assert not recorder.metadata['annotations'] and not recorder.metadata.get('outcome')
    assert 0 <= candidate['boundary_ns']-candidate['header_stamp_ns'] <= 100_000_000
    assert candidate['source_validation']['window_count'] >= 16
    result=recorder.save('success')
    from pathlib import Path
    saved=Path(result['path'])
    metadata=json.loads((saved/'episode.json').read_text())
    markers=[a for a in metadata['annotations'] if a['kind']=='task_complete']
    assert len(markers)==1 and markers[0]['annotation_origin']=='save_selection'
    assert markers[0]['source_topic'] == CAMERAS['top_rgb']
    assert markers[0]['header_stamp_ns']==candidate['header_stamp_ns']==metadata['trim_boundary_ns']
    assert metadata['completion_validation']['frame_gate_passed']
    assert not metadata['training_eligibility']['eligible']
    assert hashlib.sha256(next((saved/'bag').glob('*.db3')).read_bytes()).hexdigest()==before
    _,frames,coverage=read_task(saved,'follower_next_state')
    assert len(frames)>=31 and coverage['window_count']>=16


def test_stale_stop_prepares_candidate_without_success_label(stale_task,monkeypatch):
    recorder,module=stale_task
    boundaries=copy.deepcopy(recorder.metadata['auto_trim_stale_boundaries'])
    recorder.metadata['state']='recording'
    recorder.topics=[];recorder.expected_fps={}
    recorder.metadata['required_topics']=[]
    from types import SimpleNamespace
    recorder.process=SimpleNamespace(poll=lambda:None)
    recorder.ready_monotonic_ns=None;recorder.auto_trim_stale_tail=True
    monkeypatch.setattr(recorder,'_sample_clock',lambda:None)
    monkeypatch.setattr(recorder,'_event',lambda *a,**kw:None)
    monkeypatch.setattr(recorder,'_terminate',lambda:None)
    monkeypatch.setattr(recorder,'status',lambda:{'state':recorder.metadata['state']})
    monkeypatch.setattr(module.time,'sleep',lambda _:None)
    monkeypatch.setattr(module,'terminal_stale_master_target',lambda path,arm,*args:boundaries[arm])
    recorder.stop(reason='stale_tail')
    assert recorder.metadata['state']=='stopped'
    assert recorder.metadata['auto_completion_candidate']['verified_in_bag'] is True
    assert not recorder.metadata['annotations'] and recorder.metadata.get('outcome') is None


@pytest.mark.parametrize('outcome',[None,'unknown','failure'])
def test_non_success_save_does_not_mark_completion(stale_task,outcome):
    recorder,module=stale_task
    recorder._prepare_task_stale_completion()
    result=recorder.save(outcome)
    from pathlib import Path
    metadata=json.loads((Path(result['path'])/'episode.json').read_text())
    assert not any(a['kind']=='task_complete' for a in metadata['annotations'])
    assert not metadata['training_eligibility']['eligible']


@pytest.mark.parametrize('reason',['duration_limit','manual'])
def test_other_stop_reasons_never_reuse_stale_candidate(stale_task,reason):
    recorder,module=stale_task
    recorder._prepare_task_stale_completion()
    recorder.metadata['stop_reason']=reason
    recorder._confirm_task_stale_completion('success')
    assert not recorder.metadata['annotations']


def test_explicit_task_completion_keeps_original_header(stale_task):
    recorder,module=stale_task
    marker={'kind':'task_complete','value':'success','header_stamp_ns':recorder.metadata['ready_at_unix_ns']+3_400_000_000}
    recorder.metadata['annotations']=[copy.deepcopy(marker)]
    recorder._prepare_task_stale_completion();recorder._confirm_task_stale_completion('success')
    assert recorder.metadata['annotations']==[marker]
    assert 'auto_completion_candidate' not in recorder.metadata


def test_atomic_skill_still_requires_its_own_confirmation(stale_task):
    recorder,module=stale_task
    recorder.metadata.update(mode='skill',skill=module.SKILLS[0])
    recorder._prepare_task_stale_completion();recorder._confirm_task_stale_completion('success')
    assert not recorder.metadata['annotations'] and 'auto_completion_candidate' not in recorder.metadata


def test_missing_bimanual_boundary_is_rejected(stale_task):
    recorder,module=stale_task
    recorder.metadata['auto_trim_stale_boundaries'].pop('right')
    with pytest.raises(ValueError,match='双臂 stale 裁剪边界'):
        recorder._prepare_task_stale_completion()
    assert 'auto_completion_candidate' not in recorder.metadata


def test_task_candidate_requires_top_camera_without_wrist_fallback(stale_task):
    recorder, _ = stale_task
    recorder.frame_topics = [CAMERAS['left_wrist_rgb'], CAMERAS['right_wrist_rgb']]
    with pytest.raises(ValueError, match='顶部'):
        recorder._prepare_task_stale_completion()
    assert 'auto_completion_candidate' not in recorder.metadata


def test_task_exact_completion_rejects_wrist_header(stale_task):
    recorder, _ = stale_task
    with pytest.raises(ValueError, match='顶部'):
        validate_completion(recorder.current, recorder.metadata, CAMERAS['left_wrist_rgb'],
                            recorder.metadata['stopped_at_unix_ns'],
                            exact_ns=recorder.metadata['stopped_at_unix_ns'])


def test_unqualified_candidate_does_not_create_completion_on_success_save(stale_task):
    recorder,module=stale_task
    recorder._prepare_task_stale_completion()
    recorder.metadata['auto_completion_candidate']['source_validation_error']='来源不同步'
    result=recorder.save('success')
    from pathlib import Path
    metadata=json.loads((Path(result['path'])/'episode.json').read_text())
    assert not any(a['kind']=='task_complete' for a in metadata['annotations'])
    assert metadata['completion_validation']['status']=='completion_pending'


def test_full_task_interruption_cannot_be_hidden_by_terminal_frame(tmp_path,stale_task):
    recorder,module=stale_task
    path,original=task_fixture(tmp_path,'broken',frame_count=45,action_source='follower_next_state',
        corrupt=lambda topic,index:topic in CAN_STATES.values() and index==20)
    recorder.current=path
    with pytest.raises(ValueError,match='中断|连续|片段'):
        recorder._prepare_task_stale_completion()
    assert 'auto_completion_candidate' not in recorder.metadata


def test_automatic_top_binding_retains_asynchronous_group_reference(tmp_path, stale_task):
    recorder, _ = stale_task
    path, _ = task_fixture(tmp_path, 'async_pending', action_source='follower_next_state',
                           top_offset_ns=-20_000_000)
    recorder.current = path
    recorder._prepare_task_stale_completion()
    candidate = recorder.metadata['auto_completion_candidate']
    assert candidate['source_topic'] == CAMERAS['top_rgb']
    assert candidate['alignment_reference_timestamp_ns'] - candidate['header_stamp_ns'] == 20_000_000
    result = recorder.save('success')
    from pathlib import Path
    saved = Path(result['path'])
    metadata = json.loads((saved / 'episode.json').read_text())
    marker = next(a for a in metadata['annotations'] if a['kind'] == 'task_complete')
    assert metadata['trim_boundary_ns'] == marker['alignment_reference_timestamp_ns']
    assert metadata['trim_boundary_ns'] > marker['header_stamp_ns']
    _, _, coverage = read_task(saved, 'follower_next_state')
    assert coverage['window_count'] >= 16
