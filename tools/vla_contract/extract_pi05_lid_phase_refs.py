"""从训练示教提取抬盖托持与盒体放下交接参考；只读取数据，不连接机械臂。"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import pyarrow.parquet as pq


def extract(source):
    old = json.loads(source.read_bytes())
    if old['schema_version'] != 'piper_demonstration_arm_phases/1' or old['training_split'] != 'train':
        raise ValueError('需要已核对的旧训练阶段参考')
    new = dict(old)
    new['schema_version'] = 'piper_demonstration_arm_phases/2'
    new['parent_reference'] = {'path': str(source.resolve()),
                               'sha256': hashlib.sha256(source.read_bytes()).hexdigest()}
    refs = old['references']
    raised, placed = [], []
    for i, row in enumerate(refs['left_post']):
        path = Path(row['data_file'])
        if '/train/data/' not in str(path):
            raise ValueError('交接参考只能使用训练数据')
        with path.open('rb') as stream:
            if hashlib.file_digest(stream, 'sha256').hexdigest() != row['data_file_sha256']:
                raise ValueError('训练文件摘要已改变：' + str(path))
        state = np.asarray(pq.read_table(path, columns=['observation.state']).column(0).to_pylist())
        degrees = np.rad2deg(state)
        end = row['frame_range'][0]
        # 抬盖后的首次左臂停留，期间右臂开始放盒。排除更晚的闭盖后停留。
        candidates = []
        for start in range(refs['right_hold'][i]['frame_range'][0], end - 15):
            left = degrees[start:start + 16, :6]
            span = np.ptp(left, axis=0)
            if (np.max(span[[0, 1, 2, 3, 5]]) <= 1.5 and span[4] <= 5.
                    and np.max(np.ptp(degrees[start:start + 16, 7:13], axis=0)) >= 8.
                    and 40. < np.median(left[:, 1]) < 95.
                    and np.median(left[:, 3]) < -85. and np.median(left[:, 0]) < 5.):
                candidates.append(start)
        if not candidates:
            raise ValueError('没有可核对的抬盖停留：' + row['episode_id'])
        first = last = candidates[0]
        for value in candidates[1:]:
            if value != last + 1:
                break
            last = value
        raised_range = (first, last + 16)
        # 右爪已卸载、右臂停止、左臂开始回落的首次交接窗口。
        candidates = []
        for start in range(first, end + 6):
            right = degrees[start:start + 11, 7:13]
            if len(right) != 11:
                continue
            span = np.ptp(right, axis=0)
            if (np.max(span[[0, 1, 2, 3, 5]]) <= 2. and span[4] <= 5.
                    and np.max(np.ptp(degrees[start:start + 11, :6], axis=0)) >= 8.
                    and np.median(state[start:start + 11, 13] + .0011) < .002):
                candidates.append(start)
        if not candidates:
            raise ValueError('没有可核对的放盒交接：' + row['episode_id'])
        placed_range = (candidates[0], candidates[0] + 11)
        for target, span, arm in ((raised, raised_range, 0), (placed, placed_range, 1)):
            target.append({**row, 'frame_range': list(span),
                           'joint_pose_rad': np.median(state[span[0]:span[1], arm * 7:arm * 7 + 6], axis=0).tolist()})
    new['references'] = {'left_wait': refs['left_wait'], 'right_hold': refs['right_hold'],
                         'left_raised': raised, 'right_place': placed, 'left_post': refs['left_post'],
                         'right_finish': refs['right_finish'], 'return_left': refs['return_left'],
                         'return_right': refs['return_right']}
    new['说明'] = ('仅使用原14条训练示教。left_raised为抬盖后托持，right_place为右爪卸载后交接，'
                  'left_post为放盒后左臂回落，不能将left_post当作抬盖目标。'
                  '新参考只识别交接区域，翻盖、放盒及回落路径仍由模型产生。')
    return new


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = extract(args.source)
    # 已有正式参考不可被无意覆盖。
    with args.output.open('x') as stream:
        stream.write(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps({'输出': str(args.output), '各阶段数量': {k: len(v) for k, v in result['references'].items()}}, ensure_ascii=False))


if __name__ == '__main__':
    main()
