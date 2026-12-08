"""采集转换与训练共用的源 Episode 随机三划分；不依赖 ROS。"""
import hashlib
from collections import Counter


def plan_episode_splits(source_ids,seed,validation_count,test_count):
    ids=list(source_ids)
    if (not ids or any(not isinstance(x,str) or not x for x in ids)
            or len(set(ids))!=len(ids)):
        raise ValueError('源 Episode ID 须为非空且不重复的字符串')
    if any(type(x) is not int for x in (seed,validation_count,test_count)):
        raise ValueError('随机种子与留出数量必须为整数')
    if min(validation_count,test_count)<1 or len(ids)<=validation_count+test_count:
        raise ValueError('Episode 数量不足以同时提供非空 train、validation、test')
    ranked=sorted(ids,key=lambda x:(hashlib.sha256(f'{seed}\0{x}'.encode()).digest(),x))
    validation=set(ranked[:validation_count]);test=set(ranked[validation_count:validation_count+test_count])
    assignments={x:'validation' if x in validation else 'test' if x in test else 'train' for x in sorted(ids)}
    return {'schema_version':'piper_episode_random_split/1','unit':'source_episode',
            'method':'sha256_seeded_rank','seed':seed,'validation_count':validation_count,
            'test_count':test_count,'assignments':assignments}


def validate_episode_split_plan(plan,source_ids):
    if not isinstance(plan,dict):raise ValueError('Episode 划分计划必须为对象')
    try:expected=plan_episode_splits(source_ids,plan['seed'],plan['validation_count'],plan['test_count'])
    except KeyError as error:raise ValueError('Episode 划分计划缺少字段') from error
    if plan!=expected:raise ValueError('Episode 划分计划与来源、随机种子或留出数量不一致')
    return expected


def describe_episode_split(plan):
    counts=Counter(plan['assignments'].values())
    return (f"按源 Episode 随机划分，sha256 固定种子 {plan['seed']}："
            f"train={counts['train']}，validation={counts['validation']}，test={counts['test']}；"
            '同一源 Episode 的全部帧与片段属于同一集合')
