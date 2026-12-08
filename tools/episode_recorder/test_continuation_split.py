"""续训保留场景组隔离，不能改变留出组或遗漏未知场景。"""
import json
from pathlib import Path
import sys
import pytest
sys.path.insert(0,str(Path(__file__).parent))
from to_lerobot import group_split,load_group_splits
from piper_episode_splits import plan_episode_splits,validate_episode_split_plan


def test_explicit_scene_split_preserves_existing_holdout_and_rejects_incomplete_assignment(tmp_path):
    path=tmp_path/'split.json'
    path.write_text(json.dumps({'scene_01':'train','scene_02':'test'}))
    mapping,count=group_split(['scene_01','scene_01','scene_02'],20,load_group_splits(path))
    assert mapping=={'scene_01':'train','scene_02':'test'} and count==1
    for bad in ({'scene_01':'train'},{'scene_01':'train','scene_02':'train'},
                {'scene_01':'train','scene_02':'test','unknown':'test'}):
        with pytest.raises(ValueError):group_split(['scene_01','scene_02'],20,bad)
    path.write_text(json.dumps({'scene_01':['train'],'scene_02':'test'}))
    with pytest.raises(ValueError):load_group_splits(path)


def test_random_episode_split_is_reproducible_and_has_three_disjoint_sets():
    ids=[f'episode-{i}' for i in range(26)]
    plan=plan_episode_splits(ids,20261130,3,3)
    assert plan==plan_episode_splits(list(reversed(ids)),20261130,3,3)
    assert [list(plan['assignments'].values()).count(x) for x in ['train','validation','test']]==[20,3,3]
    assert plan['assignments']!=plan_episode_splits(ids,20261201,3,3)['assignments']
    assert validate_episode_split_plan(plan,ids)==plan
    for bad in [ids+ids[:1],ids[:6]]:
        with pytest.raises(ValueError):plan_episode_splits(bad,20261130,3,3)
    for bad in [dict(plan,seed=1),dict(plan,assignments={**plan['assignments'],'unknown':'train'})]:
        with pytest.raises(ValueError):validate_episode_split_plan(bad,ids)
