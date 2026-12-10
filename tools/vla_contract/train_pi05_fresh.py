#!/usr/bin/env python3
"""从本机官方 π0.5 初始权重训练；支持按实测显存选择 LoRA 混合解冻范围。"""
import argparse
import dataclasses
import functools
import importlib.util
import json
import math
import os
from pathlib import Path
import sys
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from piper_pi05_openpi import (ASSET_ID, OPENPI_COMMIT, bind_checkpoint_normalization, build_config,
    check_dataset, check_openpi, checkpoint_hashes, digest, install_lerobot_v3_compat,
    verify_base_checkpoint, write_normalization_provenance)
from continue_pi05_effort import conversion_source_verifier

MODES = ('all_except_embedding', 'vlm_gating', 'vlm_embedding',
         'vlm_linear', 'vlm_attention', 'action_expert', 'standard')


def write(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix('.tmp.json')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')
    temporary.replace(path)


def freeze_path(path, mode):
    """LoRA 始终可训练；依次解冻动作专家、VLM 注意力、VLM MLP 输出矩阵。"""
    if mode not in MODES:
        raise ValueError('未知解冻范围：' + mode)
    name = '/'.join(map(str, path))
    if 'llm/' not in name or 'lora' in name:
        return False
    if mode == 'all_except_embedding':
        return '/embedder/' in name
    if mode == 'vlm_gating':
        return '/embedder/' in name or '/mlp/linear' in name
    if mode == 'vlm_embedding':
        return '/mlp/gating_einsum' in name
    if mode == 'standard':
        return True
    if any(part.endswith('_1') for part in path) or name.endswith('/scale'):
        return False
    if mode in ('vlm_attention', 'vlm_linear') and '/attn/' in name:
        return False
    if mode == 'vlm_linear' and '/mlp/linear' in name:
        return False
    return True


def configure(args, mode):
    from openpi.training.optimizer import CosineDecaySchedule
    cfg = build_config('local/piper_train', args.base_checkpoint, args.work_dir,
        args.steps, args.batch_size, 'BIMANUAL', finetune_mode='lora',
        gripper_space='raw', control_mode='position_effort')
    return dataclasses.replace(cfg, name='pi05_banana50_fresh_' + mode,
        exp_name='banana_20261210', freeze_filter=lambda path, _: freeze_path(path, mode),
        num_train_steps=args.steps, batch_size=args.batch_size, seed=42,
        ema_decay=None, resume=False, overwrite=False, num_workers=0,
        save_interval=1000, keep_period=1000, log_interval=20,
        lr_schedule=CosineDecaySchedule(warmup_steps=500, peak_lr=2e-5,
                                      decay_steps=args.steps, decay_lr=2e-6))


def trainer_module(args):
    spec = importlib.util.spec_from_file_location('piper_fresh_trainer', args.openpi_root/'scripts/train.py')
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    from piper_masked_training import LoaderProxy
    module._data_loader = LoaderProxy(module._data_loader)
    return module


def profile(args):
    """编译与正式训练相同的 batch=16 计算图；不加载权重或更新参数。"""
    import jax
    import flax.nnx as nnx
    from openpi.training import sharding
    from openpi.shared import array_typing
    module = trainer_module(args)
    cfg = configure(args, args.mode)
    mesh = sharding.make_mesh(1)
    state, state_sharding = module.init_train_state(cfg, jax.random.key(42), mesh, resume=True)
    observation, actions = cfg.model.inputs_spec(batch_size=args.batch_size)
    data_sharding = jax.sharding.NamedSharding(mesh, jax.sharding.PartitionSpec(sharding.DATA_AXIS))
    replicated = jax.sharding.NamedSharding(mesh, jax.sharding.PartitionSpec())
    # lower() 临时用 ArgInfo 重建 dataclass，固定版 jaxtyping 不识别该抽象类型。
    with array_typing.disable_typechecking():
        compiled = jax.jit(functools.partial(module.train_step, cfg),
            in_shardings=(replicated, state_sharding, data_sharding),
            out_shardings=(state_sharding, replicated), donate_argnums=(1,)
        ).lower(jax.random.key(42), state, (observation, actions)).compile()
    memory = compiled.memory_analysis()
    fields = ('argument_size_in_bytes', 'output_size_in_bytes', 'alias_size_in_bytes',
              'temp_size_in_bytes', 'generated_code_size_in_bytes')
    stats = {key: int(getattr(memory, key)) for key in fields}
    total = stats['argument_size_in_bytes'] + stats['output_size_in_bytes'] - stats['alias_size_in_bytes'] + stats['temp_size_in_bytes']
    trainable = sum(math.prod(x.shape) for x in jax.tree.leaves(state.params.filter(cfg.trainable_filter)))
    all_params = sum(math.prod(x.shape) for x in jax.tree.leaves(state.params.filter(nnx.Param)))
    result = {'mode': args.mode, 'batch_size': args.batch_size, 'memory': stats,
        'estimated_step_bytes': total, 'estimated_step_gib': total/1024**3,
        'trainable_parameters': trainable, 'total_parameters': all_params,
        'frozen_parameters': all_params-trainable,
        '说明': '实际单步计算图编译器内存估计；正式运行还需预留桌面、预取、求值和分配器空间。未加载权重、未更新参数。'}
    write(args.work_dir/'memory_profiles'/(args.mode+'.json'), result)
    print(json.dumps(result, ensure_ascii=False), flush=True)


def smoke(args):
    """用真实初始权重和同形合成 batch 执行三次更新，结果仅用于显存验收并丢弃。"""
    import jax
    import jax.numpy as jnp
    from openpi.training import sharding
    cfg=configure(args,args.mode)
    module=trainer_module(args)
    mesh=sharding.make_mesh(1)
    state,state_sharding=module.init_train_state(cfg,jax.random.key(42),mesh,resume=False)
    jax.block_until_ready(state)
    pipeline_probe = probe_data_pipeline(cfg, state)
    obs,actions=cfg.model.inputs_spec(batch_size=args.batch_size)
    def values(spec):
        return jnp.ones(spec.shape,dtype=spec.dtype) if spec.dtype==jnp.bool_ else jnp.zeros(spec.shape,dtype=spec.dtype)
    obs,actions=jax.tree.map(values,(obs,actions))
    obs=dataclasses.replace(obs,action_mask=obs.action_mask.at[...,16:].set(False))
    data_sharding=jax.sharding.NamedSharding(mesh,jax.sharding.PartitionSpec(sharding.DATA_AXIS))
    replicated=jax.sharding.NamedSharding(mesh,jax.sharding.PartitionSpec())
    step=jax.jit(functools.partial(module.train_step,cfg),
        in_shardings=(replicated,state_sharding,data_sharding),
        out_shardings=(state_sharding,replicated),donate_argnums=(1,))
    metrics=[];began=time.monotonic()
    for i in range(3):
        with sharding.set_mesh(mesh):
            state,info=step(jax.random.key(20261210),state,(obs,actions))
        numeric={k:float(v) for k,v in jax.device_get(info).items()}
        if not all(math.isfinite(v) for v in numeric.values()):raise ValueError('显存验收出现非有限梯度或损失')
        metrics.append(numeric)
    result={'status':'passed','mode':args.mode,'batch_size':args.batch_size,
        'allocator':os.environ.get('XLA_PYTHON_CLIENT_ALLOCATOR','default'),
        'synthetic_updates_discarded':3,'metrics':metrics,'elapsed_seconds':time.monotonic()-began,
        'synthetic_data_pipeline_probe':pipeline_probe,
        'device_memory_stats':jax.devices()[0].memory_stats(),
        '说明':'合成batch仅验证真实权重下的梯度、优化器与显存；不计入正式15000步，不作为训练效果证据。'}
    write(args.work_dir/'memory_profiles'/(args.mode+'_smoke.json'),result)
    print(json.dumps(result,ensure_ascii=False),flush=True)


def probe_data_pipeline(cfg, state):
    """以小型合成 LeRobot 数据验证统计、掩码、读取和留出求值的实际接口。"""
    import tempfile
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from piper_control_schema import control_spec
    names=control_spec('position_effort')['feature_names']
    features={key:{'dtype':'float32','shape':(16,),'names':names}
              for key in ('observation.state','action','action_mask')}
    features.update({f'observation.images.{role}':{'dtype':'image','shape':(480,640,3),
        'names':['height','width','channel']} for role in ('top_rgb','left_wrist_rgb','right_wrist_rgb')})
    with tempfile.TemporaryDirectory(prefix='piper-training-probe-') as folder:
        root=Path(folder)
        ds=LeRobotDataset.create('local/piper_train',root=root/'train',fps=10,
            features=features,use_videos=False,image_writer_threads=2)
        masks=[]
        for ep in range(2):
            ep_masks=[]
            for index in range(40):
                value=np.full(16,.001*index+.01*ep,dtype=np.float32)
                mask=np.ones(16,dtype=np.float32);mask[14]=index%2
                frame={'observation.state':value,'action':value+.001,'action_mask':mask,
                       'task':'先将香蕉放入盒中，再翻盖扣好，最后双臂回位'}
                frame.update({f'observation.images.{role}':np.full((480,640,3),80,dtype=np.uint8)
                    for role in ('top_rgb','left_wrist_rgb','right_wrist_rgb')})
                ds.add_frame(frame);ep_masks.append(mask)
            masks.append(np.asarray(ep_masks));ds.save_episode()
        ds.finalize()
        (root/'validation').symlink_to(root/'train',target_is_directory=True)
        probe=dataclasses.replace(cfg,assets_base_dir=str(root/'assets'))
        asset=compute_stats(probe,root)
        record=json.loads(asset.read_text())
        expected=np.zeros(16,dtype=np.int64)
        for ep_mask in masks:
            for index in range(40):
                for offset in range(16):expected+=ep_mask[min(index+offset,39)].astype(np.int64)
        np.testing.assert_array_equal(record['masking']['action_valid_counts'],expected)
        evaluated=Evaluator(probe,root,root).evaluate(state,'validation',0)
        return {'status':'passed','synthetic_episodes':2,'synthetic_frames':80,
                'masked_window_statistics_verified':True,'synthetic_loss':evaluated['loss']}


def source_evidence(dataset, audit_path):
    from piper_control_schema import control_spec
    manifest = json.loads((dataset/'conversion_manifest.json').read_text())
    rows = manifest['episodes']
    versions = {r['calibration_version'] for r in rows}
    conventions = {r['data_convention_version'] for r in rows}
    if len(conventions) != 1:
        raise ValueError('原始数据约定不一致')
    calibration = next(iter(versions)) if len(versions) == 1 else {
        r['source_episode_id']: r['calibration_version'] for r in rows}
    return {'status': 'verified_for_piper_pi05_source_data', **control_spec('position_effort'),
        'arm_mode': 'BIMANUAL', 'action_source': 'follower_next_state',
        'action_provenance': 'teleoperation_follower_next_state', 'gripper_space': 'raw',
        'gripper_mapping_verified': True, 'calibration_verified': True,
        'calibration_version': calibration, 'data_convention_version': next(iter(conventions)),
        'conversion_manifest_sha256': digest(dataset/'conversion_manifest.json'),
        'source_audit_sha256': digest(audit_path),
        'episode_skills': {r['episode_id']: 'complete_task' for r in rows},
        'split_policy': manifest['split_policy'], 'completion_policy': manifest['completion_policy']}


def compute_stats(cfg, dataset):
    """只读 train 数值列，按各 Episode 末帧填充动作窗口，排除无监督维度。"""
    import pyarrow as pa
    import pyarrow.parquet as pq
    from openpi.shared import normalize
    from piper_masked_training import MaskedStatistics
    table = pa.concat_tables([pq.read_table(p, columns=['observation.state','action','action_mask','episode_index'])
        for p in sorted((dataset/'train/data').rglob('*.parquet'))])
    states, actions, masks = (np.asarray(table[k].to_pylist()) for k in ('observation.state','action','action_mask'))
    episode = np.asarray(table['episode_index'].to_pylist())
    state_stats, action_stats = MaskedStatistics(16), MaskedStatistics(16)
    state_stats.update(states, np.ones_like(states, dtype=bool))
    for ep in np.unique(episode):
        a, mask = actions[episode==ep], masks[episode==ep]
        indices = np.minimum(np.arange(len(a))[:,None]+np.arange(cfg.model.action_horizon)[None,:], len(a)-1)
        action_stats.update(a[indices], mask[indices])
    result = json.loads(normalize.serialize_json({'state':state_stats.result(),'actions':action_stats.result()}))
    result['masking'] = {'schema_version':'piper_action_mask/1',
        'state_valid_counts':state_stats.counts.tolist(), 'action_valid_counts':action_stats.counts.tolist()}
    asset = cfg.assets_dirs/ASSET_ID/'norm_stats.json'
    write(asset, result)
    return asset


class Evaluator:
    """固定完整窗口、固定流噪声的验证损失；测试集仅在训练完成时读取。"""
    def __init__(self, cfg, dataset, work):
        self.cfg, self.dataset, self.work = cfg, dataset, work
        self.batches = {}
        self.history = []
        self.best = None
        self.run = None

    def prepare(self, split):
        import jax
        import jax.numpy as jnp
        import pyarrow as pa
        import pyarrow.parquet as pq
        from openpi.training import data_loader
        from openpi.models.model import Observation
        from piper_lerobot_v3 import PiperLeRobotDataset
        from piper_masked_training import MaskedObservation
        raw = PiperLeRobotDataset('local/piper_train', root=self.dataset/split,
            delta_timestamps={k:[i/10 for i in range(16)] for k in ('action','action_mask')})
        dc = self.cfg.data.create(self.cfg.assets_dirs,self.cfg.model)
        transformed = data_loader.transform_dataset(raw,dc)
        table = pa.concat_tables([pq.read_table(p,columns=['episode_index'])
            for p in sorted((self.dataset/split/'data').rglob('*.parquet'))])
        episodes = np.asarray(table['episode_index'].to_pylist())
        selected = []
        for ep in np.unique(episodes):
            indices = np.flatnonzero(episodes == ep)[:-15]
            if len(indices)<8:raise ValueError('留出 Episode 完整窗口不足')
            selected.extend(indices[np.linspace(0,len(indices)-1,8,dtype=int)].tolist())
        batches=[]
        for start in range(0,len(selected),4):
            rows = [transformed[i] for i in selected[start:start+4]]
            batch = jax.tree.map(lambda *x:jnp.asarray(np.stack(x)),*rows)
            obs = Observation.from_dict(batch)
            batches.append((MaskedObservation(**vars(obs),action_mask=batch['action_mask']),batch['actions']))
        self.batches[split] = batches
        write(self.work/(split+'_evaluation_windows.json'),{'indices':selected,'windows_per_episode':8,
            '说明':'仅含不跨 Episode、不重复末帧填充的完整16步窗口；固定随机种子。'})

    def evaluate(self, state, split, step, checkpoint=None):
        import jax
        import jax.numpy as jnp
        import flax.nnx as nnx
        if split not in self.batches:self.prepare(split)
        if self.run is None:
            model_def=state.model_def
            def loss(params, rng, observation, actions):
                model=nnx.merge(model_def,params)
                model.eval()
                return jnp.mean(model.compute_loss(rng,observation,actions,train=False))
            self.run=jax.jit(loss)
        values=[float(self.run(state.params,jax.random.fold_in(jax.random.key(20261210),i),*batch))
                for i,batch in enumerate(self.batches[split])]
        if not all(math.isfinite(v) for v in values):raise ValueError('留出损失出现非有限数')
        entry={'split':split,'global_step':step,'loss':float(np.mean(values)),
               'checkpoint':str(checkpoint) if checkpoint else None,'windows':sum(len(x[1]) for x in self.batches[split])}
        self.history.append(entry)
        if split=='validation' and checkpoint and (self.best is None or entry['loss']<self.best['loss']):self.best=entry
        write(self.work/'evaluation.json',{'history':self.history,'best_validation':self.best,
            '说明':'固定窗口的掩码流匹配损失；不是实机成功率，测试集不参与模型选择。'})
        return entry


def train(args):
    import jax
    import flax.traverse_util
    from openpi.training import weight_loaders, checkpoints
    args.work_dir.mkdir(parents=True,exist_ok=True)
    def progress(status, **kw):
        write(args.work_dir/'progress.json',{'status':status,'pid':os.getpid(),
            'updated_at_unix_ns':time.time_ns(),'target_new_updates':args.steps,**kw})
    progress('verifying_base')
    verify_base_checkpoint(args.base_checkpoint)
    smoke_result=json.loads((args.work_dir/'memory_profiles'/(args.mode+'_smoke.json')).read_text())
    if (smoke_result.get('status')!='passed' or smoke_result.get('mode')!=args.mode
            or smoke_result.get('batch_size')!=args.batch_size
            or smoke_result.get('allocator')!=os.environ.get('XLA_PYTHON_CLIENT_ALLOCATOR','default')
            or smoke_result.get('synthetic_data_pipeline_probe',{}).get('status')!='passed'):
        raise ValueError('正式配置必须与通过真实权重、数据接口和显存验收的配置一致')
    evidence=source_evidence(args.dataset,args.audit_report)
    path=args.work_dir/'training_evidence.json'
    write(path,evidence)
    verifier=conversion_source_verifier(args.dataset,args.audit_report)
    gate=check_dataset(args.dataset,path,args.audit_report,require_normalization=False,source_digest_fn=verifier)
    if sum(gate['counts'].values())!=50:raise ValueError('本轮须完整覆盖50条来源')
    home=args.work_dir/'lerobot'
    (home/'local').mkdir(parents=True,exist_ok=True)
    link=home/'local/piper_train'
    if not link.exists():link.symlink_to(args.dataset/'train',target_is_directory=True)
    if link.resolve()!=(args.dataset/'train').resolve():raise ValueError('训练集别名指向改变')
    os.environ['HF_LEROBOT_HOME']=str(home)
    import lerobot.datasets.lerobot_dataset as ds_module
    ds_module.HF_LEROBOT_HOME=home
    cfg=configure(args,args.mode)
    if cfg.checkpoint_dir.exists():raise ValueError('训练目录已有检查点初始化记录，禁止覆盖')
    progress('computing_train_normalization')
    asset=compute_stats(cfg,args.dataset)
    provenance=args.work_dir/'normalization_provenance.json'
    write_normalization_provenance(asset,gate,'piper_banana50_train_20261210_v1',provenance)
    evidence.update(status='verified_for_piper_pi05_training',normalization_verified=True,
        normalization_version='piper_banana50_train_20261210_v1',normalization={'path':str(asset),'sha256':digest(asset)},
        normalization_provenance={'path':str(provenance),'sha256':digest(provenance)})
    write(path,evidence)
    approved=check_dataset(args.dataset,path,args.audit_report,source_digest_fn=verifier)
    @dataclasses.dataclass(frozen=True)
    class FreshLoader:
        def load(self, params):
            loaded=weight_loaders.CheckpointWeightLoader(str(args.base_checkpoint/'params')).load(params)
            flat=flax.traverse_util.flatten_dict(loaded,sep='/')
            fresh=[k for k,v in flat.items() if isinstance(v,jax.ShapeDtypeStruct)]
            existing=[k for k,v in flat.items() if not isinstance(v,jax.ShapeDtypeStruct)]
            if not fresh or not existing or any('lora' not in k for k in fresh) or any('lora' in k for k in existing):
                raise ValueError('必须只从官方初始权重加载基础参数，并全新初始化LoRA')
            write(args.work_dir/'initial_weights.json',{'base_checkpoint':str(args.base_checkpoint),
                'loaded_base_tensors':len(existing),'new_lora_tensors':len(fresh),'optimizer_state_restored':False})
            return loaded
    cfg=dataclasses.replace(cfg,weight_loader=FreshLoader())
    record={'status':'training','base_checkpoint':str(args.base_checkpoint),
        'base_variant':'pi05_droid','source_checkpoint':None,'initial_optimizer_step':0,
        'optimizer_state_restored':False,'steps':args.steps,'batch_size':args.batch_size,
        'mode':args.mode,'model':dataclasses.asdict(cfg.model),'lr_schedule':dataclasses.asdict(cfg.lr_schedule),
        'config':cfg.name,'exp_name':cfg.exp_name,'dataset':str(args.dataset),
        'checkpoint_dir':str(cfg.checkpoint_dir),'finetune_mode':'lora','training_variant':'lora_hybrid',
        'openpi_commit':OPENPI_COMMIT,'openpi_root':str(args.openpi_root),
        'jax_version':jax.__version__,'devices':[str(device) for device in jax.devices()],
        'runtime_environment':{key:os.environ.get(key) for key in ('XLA_PYTHON_CLIENT_ALLOCATOR',
            'XLA_PYTHON_CLIENT_PREALLOCATE','XLA_PYTHON_CLIENT_MEM_FRACTION','OMP_NUM_THREADS')},
        'code_sha256':{str(file):digest(file) for file in (Path(__file__),
            Path(__file__).with_name('piper_pi05_openpi.py'),Path(__file__).with_name('piper_masked_training.py'))},
        'memory_profile':json.loads((args.work_dir/'memory_profiles'/(args.mode+'.json')).read_text()),
        **approved}
    write(args.work_dir/'training_record.json',record)
    evaluator=Evaluator(cfg,args.dataset,args.work_dir)
    module=trainer_module(args)
    original_init=module.init_train_state
    def initialized(*a,**kw):
        if kw.get('resume'):raise ValueError('本轮禁止恢复历史优化器')
        state,sharding=original_init(*a,**kw)
        jax.block_until_ready(state)
        if int(state.step)!=0:raise ValueError('初始训练步数必须为0')
        progress('validation_baseline',global_step=0,new_updates=0)
        evaluator.evaluate(state,'validation',0)
        progress('training',global_step=0,new_updates=0)
        return state,sharding
    module.init_train_state=initialized
    start=time.monotonic()
    original_logging=module.init_wandb
    def logging(*a,**kw):
        original_logging(*a,**kw)
        original=module.wandb.log
        def log(metrics,*a,**kw):
            if 'loss' in metrics and kw.get('step') is not None:
                numeric={k:float(v) for k,v in metrics.items()}
                if not all(math.isfinite(v) for v in numeric.values()):raise ValueError('训练指标出现非有限数')
                number=int(kw['step'])+1
                progress('training',global_step=number,new_updates=number,metrics=numeric,
                    elapsed_seconds=time.monotonic()-start,device_memory_stats=jax.devices()[0].memory_stats())
            return original(metrics,*a,**kw)
        module.wandb.log=log
    module.init_wandb=logging
    save=checkpoints.save_state
    def checked_save(manager,state,loader,index):
        save(manager,state,loader,index)
        manager.wait_until_finished()
        checkpoint=cfg.checkpoint_dir/str(index)
        bind_checkpoint_normalization(checkpoint,approved)
        entry=evaluator.evaluate(state,'validation',int(state.step),checkpoint)
        progress('training',global_step=int(state.step),new_updates=int(state.step),
                 last_checkpoint=str(checkpoint),validation=entry,best_validation=evaluator.best)
        if int(state.step)==args.steps:evaluator.evaluate(state,'test',int(state.step),checkpoint)
    checkpoints.save_state=checked_save
    progress('initializing_training',global_step=0,new_updates=0)
    module.main(cfg)
    final=cfg.checkpoint_dir/str(args.steps-1)
    if check_dataset(args.dataset,path,args.audit_report,source_digest_fn=verifier)!=approved:
        raise ValueError('训练期间数据或来源发生变化')
    record.update(status='trained_unvalidated',final_checkpoint=str(final),
        completed_optimizer_updates=args.steps,best_validation=evaluator.best,
        checkpoint_sha256=checkpoint_hashes(final),**bind_checkpoint_normalization(final,approved))
    write(args.work_dir/'training_record.json',record)
    progress('completed',global_step=args.steps,new_updates=args.steps,final_checkpoint=str(final),best_validation=evaluator.best)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ('openpi-root','base-checkpoint','work-dir','lerobot-v3-site-packages'):
        parser.add_argument('--'+key,type=Path,required=True)
    parser.add_argument('--dataset',type=Path)
    parser.add_argument('--audit-report',type=Path)
    parser.add_argument('--steps',type=int,default=15000)
    parser.add_argument('--batch-size',type=int,default=16)
    parser.add_argument('--mode',choices=MODES,default='vlm_attention')
    parser.add_argument('--profile-only',action='store_true')
    parser.add_argument('--smoke-only',action='store_true')
    args=parser.parse_args()
    if args.steps<=500 or args.batch_size<=0:parser.error('训练步数须大于warmup=500，batch_size须为正')
    check_openpi(args.openpi_root,args.base_checkpoint)
    install_lerobot_v3_compat(args.lerobot_v3_site_packages)
    try:
        if args.profile_only:profile(args)
        elif args.smoke_only:smoke(args)
        else:
            if args.dataset is None or args.audit_report is None:parser.error('训练需要dataset与audit-report')
            train(args)
    except BaseException as exc:
        write(args.work_dir/('profile_failure.json' if args.profile_only or args.smoke_only else 'progress.json'),
              {'status':'failed','error':f'{type(exc).__name__}: {exc}'[:2000],'pid':os.getpid(),'mode':args.mode})
        raise


if __name__=='__main__':main()
