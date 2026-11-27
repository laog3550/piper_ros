#!/usr/bin/env python3
"""按 episode 统计双臂关节与夹爪的最大速度、最大位移及来源。"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


JOINTS = np.array([0, 1, 2, 3, 4, 5, 7, 8, 9, 10, 11, 12])
GRIPPERS = np.array([6, 13])


def episode_statistics(values, timestamps, frame_indices):
    """只比较同一条 episode 的连续帧；不跨 episode 求差分。"""
    values = np.asarray(values, dtype=float)
    timestamps = np.asarray(timestamps, dtype=float)
    frame_indices = np.asarray(frame_indices)
    if (values.shape != (len(timestamps), 14) or len(timestamps) < 2
            or frame_indices.shape != timestamps.shape
            or not np.isfinite(values).all() or not np.isfinite(timestamps).all()):
        raise ValueError('episode 必须包含至少两帧有限的十四维数据')
    dt = np.diff(timestamps)
    if np.any(dt <= 0) or np.any(np.diff(frame_indices) != 1):
        raise ValueError('episode 时间戳必须递增且帧序号必须连续')
    velocity = abs(np.diff(values, axis=0)) / dt[:, None]
    result = {}
    for name, dimensions, scale in (
            ('joint', JOINTS, 180 / np.pi), ('gripper', GRIPPERS, 1000)):
        speeds = velocity[:, dimensions] * scale
        row, column = np.unravel_index(np.argmax(speeds), speeds.shape)
        dimension = int(dimensions[column])
        result[name] = {
            'maximum_velocity': float(speeds[row, column]),
            'maximum_episode_excursion': float(np.ptp(values[:, dimensions], axis=0).max() * scale),
            'velocity_by_dimension': speeds.max(axis=0).tolist(),
            'peak': {
                'dimension': dimension,
                'frame_indices': frame_indices[row:row + 2].tolist(),
                'timestamps_s': timestamps[row:row + 2].tolist(),
                'dt_s': float(dt[row]),
                'raw_positions': values[row:row + 2, dimension].tolist(),
            },
        }
    result['dt_range_s'] = [float(dt.min()), float(dt.max())]
    return result


def collect_statistics(dataset_root):
    import pyarrow.parquet as pq

    root = Path(dataset_root).resolve()
    result = {
        'schema_version': 'piper_motion_statistics/1',
        'dataset_root': str(root),
        '说明': '分别在 train/test 的每条 episode 内，对 observation.state 与 action 求相邻连续帧绝对差除以实际时间差；不跨 episode，不去除极值。关节单位 deg/s，夹爪单位 mm/s。',
        'splits': {}, 'source_files': [],
    }
    sampling_periods = set()
    for split in ('train', 'test'):
        info_path = root / split / 'meta/info.json'
        info = json.loads(info_path.read_text())
        sampling_periods.add(1 / float(info['fps']))
        episodes = {}
        for path in sorted((root / split / 'data').rglob('*.parquet')):
            table = pq.read_table(path, columns=[
                'observation.state', 'action', 'timestamp', 'episode_index', 'frame_index']).to_pydict()
            indices = np.asarray(table['episode_index'])
            with path.open('rb') as stream:
                source_sha256 = hashlib.file_digest(stream, 'sha256').hexdigest()
            result['source_files'].append({
                'path': str(path.relative_to(root)), 'sha256': source_sha256,
            })
            for episode in np.unique(indices):
                mask = indices == episode
                rows = episodes.setdefault(int(episode), [])
                for row in np.flatnonzero(mask):
                    rows.append((table['frame_index'][row], table['timestamp'][row],
                                 table['observation.state'][row], table['action'][row],
                                 str(path.relative_to(root))))
        stats = {'episodes': len(episodes), 'frames': 0,
                 'joint': {'maximum_velocity': 0., 'maximum_episode_excursion': 0.},
                 'gripper': {'maximum_velocity': 0., 'maximum_episode_excursion': 0.}}
        for episode, rows in sorted(episodes.items()):
            rows.sort(key=lambda row: row[0])
            frame_indices = [row[0] for row in rows]
            timestamps = [row[1] for row in rows]
            stats['frames'] += len(rows)
            for column, offset in (('observation.state', 2), ('action', 3)):
                measured = episode_statistics([row[offset] for row in rows], timestamps, frame_indices)
                for name in ('joint', 'gripper'):
                    target, source = stats[name], measured[name]
                    target['maximum_episode_excursion'] = max(
                        target['maximum_episode_excursion'], source['maximum_episode_excursion'])
                    if source['maximum_velocity'] > target['maximum_velocity']:
                        target['maximum_velocity'] = source['maximum_velocity']
                        target['peak'] = {**source['peak'], 'episode_index': episode,
                                          'column': column, 'files': sorted({row[4] for row in rows})}
                    previous = target.get('velocity_by_dimension', [0.] * len(source['velocity_by_dimension']))
                    target['velocity_by_dimension'] = np.maximum(previous, source['velocity_by_dimension']).tolist()
        if stats['episodes'] != info['total_episodes'] or stats['frames'] != info['total_frames']:
            raise ValueError(f'{split} 实际 episode/帧数与 info.json 不一致')
        result['splits'][split] = stats
    if len(sampling_periods) != 1 or not 0 < next(iter(sampling_periods)) <= 1:
        raise ValueError('train/test 必须使用相同的有效采样频率')
    result['sampling_period_s'] = sampling_periods.pop()
    result['maxima'] = {
        key: max(split[name][field] for split in result['splits'].values())
        for key, name, field in (
            ('joint_velocity_deg_s', 'joint', 'maximum_velocity'),
            ('gripper_velocity_mm_s', 'gripper', 'maximum_velocity'),
            ('joint_excursion_deg', 'joint', 'maximum_episode_excursion'),
            ('gripper_excursion_mm', 'gripper', 'maximum_episode_excursion'))}
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset-root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = collect_statistics(args.dataset_root)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps({'统计文件': str(args.output.resolve()), **result['maxima']}, ensure_ascii=False))


if __name__ == '__main__':
    main()
