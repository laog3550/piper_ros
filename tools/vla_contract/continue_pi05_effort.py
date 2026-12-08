#!/usr/bin/env python3
"""从已固定指纹的 Piper LoRA 权重继续学习 16 维位置和从臂实测力矩。"""
import argparse
import dataclasses
import datetime
import importlib.util
import json
import math
import os
from pathlib import Path
import shutil
import sys
import time
from zoneinfo import ZoneInfo

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from piper_control_schema import control_spec
from piper_pi05_openpi import (OPENPI_COMMIT, ASSET_ID, CHECKPOINT_NORMALIZATION, check_dataset,
    check_openpi, install_lerobot_v3_compat, digest, checkpoint_hashes,
    write_normalization_provenance, normalization_stats, masked_stats_evidence,
    bind_checkpoint_normalization, verify_openpi_v3_reader, build_config, episode_source_digest)


def write(path, record):
    tmp=path.with_suffix('.tmp.json')
    tmp.write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n')
    tmp.replace(path)


def verify_source(profile_path):
    profile=json.loads(profile_path.read_text())
    source=Path(profile['checkpoint']).resolve()
    expected={name for name in profile['sha256'] if name.startswith('params/')}
    actual={str(p.relative_to(source)) for p in (source/'params').rglob('*') if p.is_file()}
    if expected!=actual:raise ValueError('续训来源参数集合与固定指纹不一致')
    for name,wanted in profile['sha256'].items():
        if digest(source/name)!=wanted:raise ValueError('续训来源摘要不一致：'+name)
    if (profile['model']['paligemma_variant']!='gemma_2b_lora'
            or profile['model']['action_expert_variant']!='gemma_300m_lora'
            or profile['model']['action_dim']!=32 or profile['model']['action_horizon']!=16):
        raise ValueError('续训入口只接受形状兼容的双分支 π0.5 LoRA 权重')
    return profile,source


def source_evidence(dataset, audit_path):
    manifest=json.loads((dataset/'conversion_manifest.json').read_text())
    cached=manifest.get('preflight_audit')
    if cached and cached.get('sha256')!=digest(audit_path):raise ValueError('转换预检与训练来源审计摘要不一致')
    spec=control_spec('position_effort')
    if any(manifest.get(k)!=v for k,v in spec.items()):raise ValueError('续训数据不是从臂实测力矩契约')
    rows=manifest['episodes']
    calibration={r['calibration_version'] for r in rows}
    convention={r['data_convention_version'] for r in rows}
    if len(calibration)!=1 or len(convention)!=1:raise ValueError('标定或原始约定版本混用')
    return {'status':'verified_for_piper_pi05_source_data',**spec,'arm_mode':'BIMANUAL',
        'action_source':'follower_next_state','action_provenance':'teleoperation_follower_next_state',
        'gripper_space':'raw','gripper_mapping_verified':True,'calibration_verified':True,
        'calibration_version':next(iter(calibration)),'data_convention_version':next(iter(convention)),
        'conversion_manifest_sha256':digest(dataset/'conversion_manifest.json'),
        'source_audit_sha256':digest(audit_path),'episode_skills':{r['episode_id']:'complete_task' for r in rows},
        **({'split_policy':manifest['split_policy']} if manifest.get('split_policy') else {}),
        **({'completion_policy':manifest['completion_policy']} if manifest.get('completion_policy') else {})}


def conversion_source_verifier(dataset, audit_path):
    """复用转换实际核验的摘要；只接受审计以来未修改的文件，否则重新读取全部字节。"""
    manifest=json.loads((dataset/'conversion_manifest.json').read_text())
    audit=json.loads(audit_path.read_text())
    if (manifest.get('preflight_audit') or {}).get('sha256')!=digest(audit_path):return episode_source_digest
    audited={r['episode_id']:r for r in audit['sources'] if r.get('eligible')}
    boundary=audit_path.stat().st_mtime_ns
    def signature(directory):
        files=[directory/'episode.json',directory/'bag/metadata.yaml',*sorted((directory/'bag').glob('*.db3'))]
        if len(files)<3:raise ValueError('来源文件缺失')
        return tuple((str(p),s.st_ino,s.st_size,s.st_mtime_ns,s.st_ctime_ns)
                     for p in files for s in (p.stat(),))
    cache={}
    for row in manifest['episodes']:
        source=Path(row['source']).resolve();stats=signature(source)
        proof=audited.get(row['source_episode_id'],{})
        if (row.get('source_sha256')==proof.get('source_sha256')
                and all(s[3]<=boundary and s[4]<=boundary for s in stats)):
            cache[str(source)]=(stats,row['source_sha256'])
    def verify(directory):
        source=Path(directory).resolve();previous=cache.get(str(source))
        if previous and signature(source)==previous[0]:return previous[1]
        return episode_source_digest(source)
    return verify


def configured_training(source, work, steps, batch_size, start_step, *,
                        config_name='pi05_piper_measured_effort_continue_9999',exp_name='banana_20261127'):
    from openpi.training.optimizer import CosineDecaySchedule
    cfg=build_config('local/piper_train',source,work,start_step+steps,batch_size,'BIMANUAL',
                     finetune_mode='lora',gripper_space='raw',control_mode='position_effort')
    cfg=dataclasses.replace(cfg,name=config_name,exp_name=exp_name,
        num_train_steps=start_step+steps,batch_size=batch_size,save_interval=2000,keep_period=None,
        log_interval=20,wandb_enabled=False,resume=False,overwrite=False,
        lr_schedule=CosineDecaySchedule(warmup_steps=100,peak_lr=5e-5,decay_steps=steps,decay_lr=5e-6))
    return cfg


def progress_logger(original, work, start_step, total_updates):
    began=time.monotonic()
    def log(metrics,*args,**kwargs):
        result=original(metrics,*args,**kwargs)
        step=kwargs.get('step')
        if 'loss' in metrics and step is not None and step>=start_step:
            loss=float(metrics['loss'])
            if not math.isfinite(loss):raise ValueError('训练 loss 非有限，停止更新')
            number=int(step)+1
            write(work/'progress.json',{'status':'training','global_step':number,
                'new_updates':number-start_step,'target_new_updates':total_updates,
                'loss':loss,'elapsed_seconds':time.monotonic()-began,'pid':os.getpid()})
        return result
    return log


def train(cfg, openpi_root, start_step, work, record):
    import jax
    import jax.numpy as jnp
    from piper_masked_training import LoaderProxy
    spec=importlib.util.spec_from_file_location('piper_continuation_train',openpi_root/'scripts/train.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    module._data_loader=LoaderProxy(module._data_loader)
    original_init=module.init_train_state
    def init(*args,**kwargs):
        state,sharding=original_init(*args,**kwargs)
        # 新数据和监督语义使用新优化器；仅累计训练编号，不恢复旧 Adam 状态。
        state=dataclasses.replace(state,step=jax.device_put(jnp.asarray(start_step,dtype=jnp.int32),sharding.step))
        return state,sharding
    module.init_train_state=init
    # 上游会在设备结果同步到主机后记录 loss，无需在 JIT 图中插入设备回调。
    original_wandb_init=module.init_wandb
    def init_logging(*args,**kwargs):
        result=original_wandb_init(*args,**kwargs)
        # wandb.init 会重设 log，必须在其初始化完成后安装主机端记录器。
        module.wandb.log=progress_logger(module.wandb.log,work,start_step,record['new_optimizer_updates'])
        return result
    module.init_wandb=init_logging
    module.main(cfg)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset',type=Path,required=True)
    parser.add_argument('--audit-report',type=Path,required=True)
    parser.add_argument('--source-profile',type=Path,required=True)
    parser.add_argument('--work-dir',type=Path,required=True)
    parser.add_argument('--lerobot-v3-site-packages',type=Path,required=True)
    parser.add_argument('--steps',type=int,default=10000)
    parser.add_argument('--batch-size',type=int,default=16)
    parser.add_argument('--start-step',type=int,default=10000)
    parser.add_argument('--reuse-preparation',action='store_true',help='仅在失败且没有已保存检查点时复用经过再次核验的统计与证据')
    parser.add_argument('--train-date',help='按 Asia/Shanghai 校验训练来源的采集日期，不限制留出测试来源日期')
    parser.add_argument('--config-name',default='pi05_piper_measured_effort_continue_9999')
    parser.add_argument('--exp-name',default='banana_20261127')
    parser.add_argument('--normalization-version',default='piper_measured_effort_train_20261127_v1')
    args=parser.parse_args()
    if min(args.steps,args.batch_size,args.start_step)<=0:parser.error('训练步数、batch 和来源步数必须为正整数')
    work=args.work_dir.resolve()
    if work.exists() and any(work.iterdir()):
        if not args.reuse_preparation:raise ValueError('续训目录必须为空，不能覆盖既有结果')
        previous=json.loads((work/'progress.json').read_text())
        if previous.get('status')!='failed' or any(p.is_dir() and p.name.isdigit() for p in work.glob('checkpoints/*/*/*')):
            raise ValueError('只能复用没有已保存检查点的失败准备结果')
    work.mkdir(parents=True,exist_ok=True)
    try:
        write(work/'progress.json',{'status':'verifying_source','pid':os.getpid()})
        profile,source=verify_source(args.source_profile)
        if args.start_step!=int(profile.get('checkpoint_index',source.name))+1:
            raise ValueError('来源 checkpoint 编号与续训累计步数不一致')
        openpi_root=Path(profile['openpi_root'])
        check_openpi(openpi_root,source)
        sys.path.insert(0,str(openpi_root/'packages/openpi-client/src'))
        install_lerobot_v3_compat(args.lerobot_v3_site_packages)
        import jax
        if not any(d.platform=='gpu' for d in jax.devices()):raise ValueError('续训未使用 GPU')
        dataset=args.dataset.resolve()
        if args.train_date:
            manifest=json.loads((dataset/'conversion_manifest.json').read_text())
            for row in manifest['episodes']:
                if row['split']!='train':continue
                meta=json.loads((Path(row['source'])/'episode.json').read_text())
                date=datetime.datetime.fromtimestamp(meta['started_at_unix_ns']/1e9,ZoneInfo('Asia/Shanghai')).date().isoformat()
                if date!=args.train_date:raise ValueError('训练来源采集日期不符：'+row['source'])
        evidence=source_evidence(dataset,args.audit_report)
        evidence_path=work/'training_evidence.json'
        if args.reuse_preparation:
            prepared=json.loads(evidence_path.read_text())
            if any(prepared.get(k)!=v for k,v in evidence.items() if k!='status'):
                raise ValueError('复用准备结果的来源或动作契约不一致')
            evidence=prepared
        else:write(evidence_path,evidence)
        source_verifier=conversion_source_verifier(dataset,args.audit_report)
        gate=check_dataset(dataset,evidence_path,args.audit_report,require_normalization=args.reuse_preparation,source_digest_fn=source_verifier)
        write(work/'progress.json',{'status':'checking_prepared_normalization' if args.reuse_preparation else 'computing_train_normalization','pid':os.getpid()})
        home=work/'lerobot';(home/'local').mkdir(parents=True,exist_ok=True)
        link=home/'local/piper_train'
        if not link.exists():link.symlink_to(dataset/'train',target_is_directory=True)
        elif link.resolve()!=(dataset/'train').resolve():raise ValueError('准备结果的数据引用改变')
        os.environ['HF_LEROBOT_HOME']=str(home)
        import lerobot.datasets.lerobot_dataset as dataset_module
        dataset_module.HF_LEROBOT_HOME=home
        cfg=configured_training(source,work,args.steps,args.batch_size,args.start_step,
            config_name=args.config_name,exp_name=args.exp_name)
        from piper_masked_training import compute_masked_norm_stats
        if not args.reuse_preparation:compute_masked_norm_stats(cfg)
        asset=cfg.assets_dirs/ASSET_ID/'norm_stats.json'
        normalization_stats(asset,dim=16);masked_stats_evidence(asset,control_spec('position_effort'))
        provenance=work/'normalization_provenance.json'
        if not args.reuse_preparation:
            stats_record=write_normalization_provenance(asset,gate,args.normalization_version,provenance)
            evidence.update(status='verified_for_piper_pi05_training',normalization_verified=True,
                normalization_version=args.normalization_version,
                normalization={'path':str(asset),'sha256':digest(asset)},
                normalization_provenance={'path':str(provenance),'sha256':digest(provenance)})
            write(evidence_path,evidence)
        approved=check_dataset(dataset,evidence_path,args.audit_report,source_digest_fn=source_verifier)
        reader=verify_openpi_v3_reader(dataset,source,'BIMANUAL',finetune_mode='lora',gripper_space='raw',control_mode='position_effort')
        if shutil.disk_usage(work).free<21_000_000_000:raise ValueError('检查点双份写入需要至少21GB可用空间')
        manifest=json.loads((dataset/'conversion_manifest.json').read_text())
        if args.reuse_preparation and cfg.checkpoint_dir.exists():
            attempts=work/'preparation_attempts';attempts.mkdir(exist_ok=True)
            cfg.checkpoint_dir.rename(attempts/f'checkpoint_initialization_{time.time_ns()}')
        record={'status':'continuation_training_running','source_checkpoint':str(source),
            'source_profile':str(args.source_profile.resolve()),'source_profile_sha256':digest(args.source_profile),
            'source_checkpoint_index':profile.get('checkpoint_index',int(source.name)),
            'source_weights_verified':True,'optimizer_state_restored':False,'initial_optimizer_step':0,
            'initial_global_step':args.start_step,'target_global_step':args.start_step+args.steps,
            'new_optimizer_updates':args.steps,'batch_size':args.batch_size,'finetune_mode':'lora',
            'model':dataclasses.asdict(cfg.model),'config':cfg.name,'exp_name':cfg.exp_name,
            'dataset':str(dataset),'openpi_commit':OPENPI_COMMIT,'v3_reader':reader,
            'training_collection_date':args.train_date,'timezone':'Asia/Shanghai',
            'normalization_reused':args.reuse_preparation,
            'train_episode_count':sum(r['split']=='train' for r in manifest['episodes']),
            'test_episode_count':sum(r['split']=='test' for r in manifest['episodes']),
            'validation_episode_count':sum(r['split']=='validation' for r in manifest['episodes']),
            'excluded_episodes':manifest['excluded_episodes'],'split_rule':manifest['split_rule'],
            'lr_schedule':dataclasses.asdict(cfg.lr_schedule),'checkpoint_dir':str(cfg.checkpoint_dir),
            '说明':'只用本轮train划分更新权重和计算统计；留出集合不参与训练。沿用来源LoRA权重，使用新优化器及16维掩码统计。',
            **approved}
        write(work/'training_record.json',record)
        write(work/'progress.json',{'status':'initializing_training','pid':os.getpid()})
        print(json.dumps(record,ensure_ascii=False),flush=True)
        train(cfg,openpi_root,args.start_step,work,record)
        if check_dataset(dataset,evidence_path,args.audit_report,source_digest_fn=source_verifier)!=approved:
            raise ValueError('训练期间数据或来源证据发生变化')
        final=cfg.checkpoint_dir/str(args.start_step+args.steps-1)
        binding=bind_checkpoint_normalization(final,approved)
        record.update(status='trained_unvalidated',completed_at_unix_ns=time.time_ns(),
                      final_checkpoint=str(final),checkpoint_sha256=checkpoint_hashes(final),**binding)
        write(work/'training_record.json',record)
        write(work/'progress.json',{'status':'completed','global_step':args.start_step+args.steps,
              'new_updates':args.steps,'final_checkpoint':str(final),'pid':os.getpid()})
    except BaseException as exc:
        write(work/'progress.json',{'status':'failed','error':f'{type(exc).__name__}: {exc}','pid':os.getpid()})
        raise


if __name__=='__main__':main()
