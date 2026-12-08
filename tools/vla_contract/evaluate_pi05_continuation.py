#!/usr/bin/env python3
"""只读验证续训模型，使用同批完整留出窗口比较来源模型和有符号夹爪力矩。"""
import argparse
from datetime import datetime
import gc
import json
from pathlib import Path
import re
import sys
import time
from zoneinfo import ZoneInfo

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

from evaluate_pi05_effort import Runner, vectors, uniform_indices, write
from pi05_effort_scoring import score, bootstrap_episode_difference
from pi05_effort_diagnostics import effort_diagnostics
from piper_pi05_openpi import (digest, checkpoint_hashes, dataset_files_digest,
                               verify_checkpoint_normalization, check_openpi, install_lerobot_v3_compat)


def snapshot(paths):
    return {str(p): {'size': st.st_size, 'mtime_ns': st.st_mtime_ns, 'ctime_ns': st.st_ctime_ns}
            for p in paths for st in (p.stat(),)}


def verify(run, output, event):
    import tensorstore as ts
    from openpi.shared.normalize import RunningStats
    from piper_episode_splits import validate_episode_split_plan
    record_path = run / 'training_record.json'
    record = json.loads(record_path.read_text())
    checkpoint, dataset = Path(record['final_checkpoint']), Path(record['dataset'])
    profile_path = Path(record['source_profile'])
    profile = json.loads(profile_path.read_text()); source = Path(profile['checkpoint'])
    assert record['state_action_dim'] == 16 and record['effort_action_source'] == 'follower_next_state'
    assert record['target_global_step'] == 30000 and record['new_optimizer_updates'] == 10000
    assert record['batch_size'] == 16 and checkpoint.name == '29999'
    assert digest(profile_path) == record['source_profile_sha256']
    paths = [record_path, profile_path, *[p for root in (checkpoint, dataset, source) for p in root.rglob('*') if p.is_file()]]
    before = snapshot(paths)
    event('verifying_checkpoint_hashes')
    actual = checkpoint_hashes(checkpoint)
    assert actual == record['checkpoint_sha256']
    for name, expected in profile['sha256'].items():
        assert digest(source / name) == expected, name
    verify_checkpoint_normalization(checkpoint, record)
    check_openpi(Path(profile['openpi_root']), checkpoint)
    counters = {}
    kv = {'driver': 'ocdbt', 'base': {'driver': 'file', 'path': str(checkpoint / 'train_state') + '/'}}
    for key in ('step', 'opt_state.1.0.count', 'opt_state.1.2.count'):
        counters[key] = int(ts.open({'driver': 'zarr', 'kvstore': kv, 'path': key}, open=True, read=True, write=False).result().read().result())
    assert counters == {'step': 30000, 'opt_state.1.0.count': 10000, 'opt_state.1.2.count': 10000}
    event('verifying_split_file_hashes')
    fingerprints = {s: dataset_files_digest(dataset / s) for s in ('train', 'validation', 'test')}
    for s, value in fingerprints.items():
        assert value == record[s + '_dataset_sha256'], s
    assert digest(dataset / 'conversion_manifest.json') == record['conversion_manifest_sha256']
    manifest = json.loads((dataset / 'conversion_manifest.json').read_text())
    validate_episode_split_plan(manifest['split_policy'], [r['source_episode_id'] for r in manifest['episodes']])
    ids = {s: {r['source_episode_id'] for r in manifest['episodes'] if r['split'] == s} for s in fingerprints}
    assert [len(ids[s]) for s in fingerprints] == [20, 3, 3]
    assert not (ids['train'] & ids['validation'] or ids['train'] & ids['test'] or ids['test'] & ids['validation'])
    assert all(r['group_id'] == 'scene_01' for r in manifest['episodes'])
    # 来源记录路径不依赖 checkpoint 的配置与实验名称。
    source_record = next(p / 'training_record.json' for p in source.parents if (p / 'training_record.json').is_file())
    old_training = json.loads(source_record.read_text())
    old_ids = {r['source_episode_id'] for r in old_training['train_episodes']}
    assert not (set.union(*ids.values()) & old_ids)
    event('recomputing_train_only_normalization')
    table = pa.concat_tables([pq.read_table(p, columns=['observation.state', 'action', 'action_mask', 'episode_index', 'frame_index'])
                              for p in sorted((dataset / 'train/data').rglob('*.parquet'))])
    states = np.asarray(table['observation.state'].to_pylist(), np.float32)
    actions = np.asarray(table['action'].to_pylist(), np.float32)
    masks = np.asarray(table['action_mask'].to_pylist(), bool)
    episodes = np.asarray(table['episode_index'].to_pylist()); frames = np.asarray(table['frame_index'].to_pylist())
    stats = {k: [RunningStats() for _ in range(16)] for k in ('state', 'actions')}
    counts = {k: np.zeros(16, np.int64) for k in stats}
    for ep in np.unique(episodes):
        rows = np.flatnonzero(episodes == ep); rows = rows[np.argsort(frames[rows])]
        assert np.array_equal(frames[rows], np.arange(len(rows)))
        indices = np.minimum(np.arange(len(rows))[:, None] + np.arange(16), len(rows) - 1)
        a, m = actions[rows][indices], masks[rows][indices]
        for i, row in enumerate(rows):
            for dim in range(16):
                stats['state'][dim].update(states[row:row+1, dim:dim+1]); counts['state'][dim] += 1
                known = a[i, :, dim][m[i, :, dim]]
                if len(known):
                    stats['actions'][dim].update(known[:, None]); counts['actions'][dim] += len(known)
    asset = checkpoint / record['checkpoint_normalization_path']
    normalization = json.loads(asset.read_text()); differences = {}
    for key, rows in stats.items():
        rebuilt = [r.get_statistics() for r in rows]
        for field in ('mean', 'std', 'q01', 'q99'):
            values = np.concatenate([getattr(r, field) for r in rebuilt])
            expected = np.asarray(normalization['norm_stats'][key][field])
            np.testing.assert_allclose(values, expected, atol=1e-8, rtol=1e-6)
            differences[key + '.' + field] = float(np.max(abs(values - expected)))
        assert counts[key].tolist() == normalization['masking']['action_valid_counts' if key == 'actions' else 'state_valid_counts']
    setup = Path('/home/mips/pi05_datas/training_setup') / run.name
    logs = (setup / 'training.log').read_text(); logged = []
    for step, line in re.findall(r'Step (\d+): ([^\r\n]+)', logs):
        values = {k: float(v) for k, v in re.findall(r'(loss|grad_norm|param_norm)=([^,\s]+)', line)}
        assert len(values) == 3 and all(np.isfinite(v) for v in values.values())
        logged.append({'step': int(step), **values})
    assert [r['step'] for r in logged] == list(range(20000, 30000, 20))
    assert snapshot(paths) == before
    result = {'status': 'integrity_passed', 'training_record_sha256': digest(record_path),
              'checkpoint': str(checkpoint), 'checkpoint_sha256': actual, 'checkpoint_scalar_counters': counters,
              'dataset_sha256': fingerprints, 'split_sources': {s: [Path(r['source']).name for r in manifest['episodes'] if r['split'] == s] for s in ids},
              'source_train_overlap': [], 'normalization_recompute_max_abs_difference': differences,
              'normalization_valid_counts': {k: v.tolist() for k, v in counts.items()},
              'finite_training_log_rows': len(logged), 'read_only_file_snapshot': before,
              'training_updates': 0, 'robot_commands': 0}
    write(output / 'integrity.json', result); write(output / 'logged_training_metrics.json', logged)
    return record, profile, result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--lerobot-v3-site-packages', type=Path, required=True)
    args = parser.parse_args(); output = args.output_dir; output.mkdir(parents=True, exist_ok=True)
    status = {}; began = time.monotonic()

    def event(phase, **fields):
        status.update(phase=phase, updated_at=datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(), **fields)
        write(output / 'status.json', status); print(json.dumps({'phase': phase, **fields}, ensure_ascii=False), flush=True)

    try:
        install_lerobot_v3_compat(args.lerobot_v3_site_packages)
        record, profile, integrity = verify(args.run_dir, output, event)
        import jax
        import jax.numpy as jnp
        from openpi.models import model as model_api
        from piper_lerobot_v3 import PiperLeRobotDataset
        from piper_masked_training import MaskedObservation
        assert jax.devices()[0].platform == 'gpu'
        jax.config.update('jax_compilation_cache_dir', str(output / 'compilation_cache'))
        dataset = Path(record['dataset']); manifest = json.loads((dataset / 'conversion_manifest.json').read_text())
        event('loading_datasets')
        vec = {s: vectors(dataset / s) for s in ('train', 'validation', 'test')}
        raw = {s: PiperLeRobotDataset('local/piper_train', root=dataset / s,
               delta_timestamps={k: [h / 10 for h in range(16)] for k in ('action', 'action_mask')}) for s in vec}
        names = {s: {r['dataset_episode_index']: Path(r['source']).name for r in manifest['episodes'] if r['split'] == s} for s in vec}
        checkpoint = Path(record['final_checkpoint'])
        train_mean = np.asarray(json.loads((checkpoint / record['checkpoint_normalization_path']).read_text())['norm_stats']['actions']['mean'], np.float32)
        results = {}; parameters = {}; timing = {}; roundtrip_max = {}

        def evaluate(label, split, indices, runner, seed=20261201, with_loss=False):
            indices = np.asarray(indices, np.int64); v = vec[split]
            assert len(indices) and np.isin(indices, v['candidates']).all()
            predictions = []; losses = []; durations = []; max_roundtrip = 0.
            event('evaluating', case=label, total_windows=len(indices), completed_windows=0)
            for begin in range(0, len(indices), 8):
                chosen = indices[begin:begin+8]; valid = len(chosen)
                if valid < 8: chosen = np.pad(chosen, (0, 8-valid), mode='edge')
                rows = [runner.transform(raw[split][int(i)]) for i in chosen]
                batch = jax.tree.map(lambda *x: np.stack(x), *rows)
                target = v['actions'][chosen[:, None] + np.arange(16)]
                mask = v['masks'][chosen[:, None] + np.arange(16)]
                reconstructed = runner.inverse({'actions': batch['actions']})['actions'][..., :16]
                max_roundtrip = max(max_roundtrip, float(abs(reconstructed[mask] - target[mask]).max()))
                np.testing.assert_allclose(reconstructed[mask], target[mask], atol=2e-6, rtol=0)
                assert all(np.all(value) for value in batch['image_mask'].values())
                inputs = jax.tree.map(jnp.asarray, batch); obs = model_api.Observation.from_dict(inputs)
                rng = jax.random.fold_in(jax.random.key(seed), int(chosen[0]))
                start = time.perf_counter()
                normalized = runner.predict(runner.parameters, obs, rng); jax.block_until_ready(normalized)
                durations.append(time.perf_counter() - start)
                normalized = np.asarray(normalized)
                assert normalized.shape == (8, 16, 32) and np.isfinite(normalized).all()
                physical = runner.inverse({'actions': normalized})['actions'][..., :16]
                assert np.isfinite(physical).all(); predictions.append(physical[:valid])
                if with_loss:
                    masked_obs = MaskedObservation(**vars(obs), action_mask=inputs['action_mask'])
                    loss = np.asarray(runner.loss(runner.parameters, masked_obs, inputs['actions'], jax.random.fold_in(rng, 1)))[:valid]
                    assert np.isfinite(loss).all(); losses.append(loss)
                if begin == 0 or (begin // 8 + 1) % 10 == 0 or begin + valid == len(indices):
                    event('evaluating', case=label, total_windows=len(indices), completed_windows=begin+valid,
                          last_batch_inference_seconds=durations[-1])
            p = np.concatenate(predictions); t = v['actions'][indices[:, None]+np.arange(16)]
            m = v['masks'][indices[:, None]+np.arange(16)]; s = v['states'][indices]; eps = v['episodes'][indices]
            hold = np.broadcast_to(s[:, None, :], t.shape); mean = np.broadcast_to(train_mean, t.shape)
            result = {'split': split, 'samples': len(indices), 'seed': seed, 'model': score(p, t, s, m),
                      'hold_current_feedback': score(hold, t, s, m), 'train_mean': score(mean, t, s, m),
                      'effort_diagnostics': effort_diagnostics(p, t, s, m), 'per_episode': {}}
            for ep in np.unique(eps):
                take = eps == ep
                result['per_episode'][names[split][int(ep)]] = {'model': score(p[take], t[take], s[take], m[take]),
                    'hold_current_feedback': score(hold[take], t[take], s[take], m[take])}
            ep_rows = list(result['per_episode'].values())
            result['episode_macro_effort_mae_nm'] = float(np.mean([r['model']['effort']['mae_nm'] for r in ep_rows]))
            result['episode_bootstrap_vs_hold'] = bootstrap_episode_difference(
                [r['model']['effort']['mae_nm'] for r in ep_rows], [r['hold_current_feedback']['effort']['mae_nm'] for r in ep_rows])
            result['masked_flow_loss_mean'] = float(np.concatenate(losses).mean()) if losses else None
            np.savez_compressed(output / (label + '_predictions.npz'), predicted=p, target=t, state=s,
                action_mask=m, indices=indices, episode_indices=eps, frame_indices=v['frames'][indices],
                flow_loss=np.concatenate(losses) if losses else np.array([]))
            results[label] = result; roundtrip_max[label] = max_roundtrip
            timing[label] = {'batch_size': 8, 'batches': len(durations), 'first_batch_seconds': durations[0],
                             'warm_batch_median_seconds': float(np.median(durations[1:])) if len(durations)>1 else None}
            write(output / 'metrics.partial.json', results)

        for model_name, path, model_values in (('29999', checkpoint, record['model']), ('19999', Path(profile['checkpoint']), profile['model'])):
            event('loading_checkpoint', model=model_name)
            runner = Runner(path, model_values, output, measured=True)
            parameters[model_name] = runner.parameter_summary
            for split in ('validation', 'test'):
                evaluate(f'{model_name}_{split}_full', split, vec[split]['candidates'], runner, with_loss=model_name=='29999')
            if model_name == '29999':
                evaluate('29999_train_diagnostic', 'train', uniform_indices(vec['train'], 12), runner)
                for seed in (42, 117):
                    evaluate(f'29999_test_seed_{seed}', 'test', uniform_indices(vec['test'], 32), runner, seed=seed)
            del runner; gc.collect(); jax.clear_caches()
        comparison = {}
        for split in ('validation', 'test'):
            current, old = (results[f'{name}_{split}_full'] for name in ('29999', '19999'))
            with np.load(output / f'29999_{split}_full_predictions.npz') as a, np.load(output / f'19999_{split}_full_predictions.npz') as b:
                assert all(np.array_equal(a[k], b[k]) for k in ('target', 'state', 'action_mask', 'indices', 'episode_indices', 'frame_indices'))
            comparison[split] = {'same_demonstration_windows': True,
                'effort_mae_improvement_percent': (old['model']['effort']['mae_nm'] - current['model']['effort']['mae_nm']) / old['model']['effort']['mae_nm'] * 100,
                'position_improvement_percent': {k: (old['model'][k] - current['model'][k]) / old['model'][k] * 100
                    for k in ('joint_rmse_rad', 'gripper_mae_mm', 'first_action_joint_rmse_rad', 'first_action_gripper_mae_mm')},
                'episode_bootstrap_vs_source': bootstrap_episode_difference(
                    [r['model']['effort']['mae_nm'] for r in current['per_episode'].values()],
                    [old['per_episode'][name]['model']['effort']['mae_nm'] for name in current['per_episode']])}
        assert snapshot([Path(p) for p in integrity['read_only_file_snapshot']]) == integrity['read_only_file_snapshot']
        report = {'status': 'offline_validation_completed', 'verified_at': datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(),
                  'checkpoint': str(checkpoint), 'training_record_sha256': digest(args.run_dir / 'training_record.json'),
                  'integrity_sha256': digest(output / 'integrity.json'), 'cumulative_model_updates': 30000,
                  'effective_action_dim': 16, 'model_internal_action_dim': 32, 'horizon': 16, 'denoising_steps': 10,
                  'dataset_counts': {s: {'frames': len(v['states']), 'full_windows': len(v['candidates']), 'episodes': len(np.unique(v['episodes']))} for s, v in vec.items()},
                  'parameters': parameters, 'cases': results, 'source_comparison': comparison, 'timing': timing,
                  'target_roundtrip_max_abs_error': roundtrip_max, 'elapsed_seconds': time.monotonic()-began,
                  'training_updates': 0, 'robot_commands': 0, 'checkpoint_unchanged': True, 'dataset_unchanged': True,
                  'closed_loop_success_tested': False, 'deployment_ready': False,
                  'limitations': ['完整16步窗口相互重叠，各留出集合只有3条同场景Episode，不能按窗口数当作独立重复实验。',
                                  '力矩为从臂下一时刻有符号实测反馈的预测，不是直接下发的驱动力矩参数。',
                                  '本次验证示教动作一致性，未证明闭环力矩跟踪、接触稳定性或香蕉抓取成功。',
                                  '旧模型使用其原有归一化，新模型使用本轮train归一化；变化不能单独归因于某一个因素。',
                                  '预测保留原始反归一化值，不经过真机限幅、平滑或夹爪闭环。']}
        write(output / 'evaluation.json', report)
        sources = [Path(__file__), Path(__file__).with_name('evaluate_pi05_effort.py'),
                   Path(__file__).with_name('pi05_effort_scoring.py'), Path(__file__).with_name('pi05_effort_diagnostics.py')]
        write(output / 'evaluation_provenance.json', {'source_sha256': {str(p): digest(p) for p in sources}, 'training_updates': 0, 'robot_commands': 0})
        event('completed', report=str(output / 'evaluation.json'), elapsed_seconds=time.monotonic()-began)
    except BaseException as exc:
        event('failed', error=f'{type(exc).__name__}: {exc}'); raise


if __name__ == '__main__':
    main()
