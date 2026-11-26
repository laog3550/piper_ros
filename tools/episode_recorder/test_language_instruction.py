"""统一核对模型文本来自语言指令，管理任务名不参与训练条件。"""

import json
from types import SimpleNamespace

import pytest

import to_lerobot as converter
from audit_real_data import audit_native
from test_atomic_skill_export import annotate
from test_to_lerobot import fixture


@pytest.mark.parametrize('instruction', [None, '', ' \n ', 42, [], {}])
def test_legacy_reader_never_falls_back_to_task_name(tmp_path, instruction):
    episode = fixture(tmp_path, 'episode_000001')
    path = episode / 'episode.json'
    metadata = json.loads(path.read_text())
    metadata['task_metadata']['language_instruction'] = instruction
    path.write_text(json.dumps(metadata))
    with pytest.raises(ValueError, match='task_metadata.language_instruction'):
        converter.read_episode(episode, ['left'], 10, 20_000_000, 2_000_000)


def test_missing_instruction_aborts_unlabeled_conversion_before_output(tmp_path):
    source = tmp_path / 'source'
    source.mkdir()
    for name in ('episode_000001', 'episode_000002'):
        episode = fixture(source, name)
        path = episode / 'episode.json'
        metadata = json.loads(path.read_text())
        metadata['task_metadata'].pop('language_instruction')
        path.write_text(json.dumps(metadata))
    output = tmp_path / 'output'
    args = SimpleNamespace(input_dir=source, output_dir=output, repo_id='local/missing_instruction',
        arm_mode='LEFT', input_format='joint-state', fps=10, max_age_ms=20, jitter_ms=2,
        max_can_skew_ms=30, test_percent=50)
    with pytest.raises(ValueError, match='task_metadata.language_instruction'):
        converter.convert(args)
    assert not output.exists()


def test_atomic_audit_and_labels_use_instruction_even_if_task_name_changes(tmp_path):
    episode = fixture(tmp_path, 'episode_000001')
    instruction = '用左臂抓起桌上的香蕉并放入盒子'
    metadata = annotate(episode, task='香蕉入盒记录', instruction=f'  {instruction}\n')
    label, reasons = converter.sft_label(metadata)
    assert not reasons and label['task_text'] == instruction
    row = audit_native(episode, max_source_skew_ms=30)
    assert row['eligible'] and row['task'] == '香蕉入盒记录' and row['task_text'] == instruction
    path = episode / 'episode.json'
    metadata['task'] = '修改后的管理名称'
    path.write_text(json.dumps(metadata))
    _, frames = converter.read_episode(episode, ['left'], 10, 20_000_000, 2_000_000)
    assert all(frame['task'] == instruction for frame in frames)


def test_missing_instruction_is_an_audit_blocker_not_a_display_name_fallback(tmp_path):
    episode = fixture(tmp_path, 'episode_000001')
    metadata = annotate(episode)
    metadata['task_metadata'].pop('language_instruction')
    (episode / 'episode.json').write_text(json.dumps(metadata))
    label, reasons = converter.sft_label(metadata)
    assert label is None and 'language_instruction' in '；'.join(reasons)
    row = audit_native(episode, max_source_skew_ms=30)
    assert not row['eligible'] and row['task_text'] is None
    assert 'language_instruction' in '；'.join(row['reasons'])
