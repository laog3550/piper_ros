#!/usr/bin/env python3
"""只读验证位置和从臂实测力矩模型，覆盖完整留出窗口并保留原始预测。"""
import argparse
import dataclasses
from datetime import datetime
import json
from pathlib import Path
import sys
import time
from zoneinfo import ZoneInfo

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

from pi05_effort_scoring import score,positions,bootstrap_episode_difference,JOINTS,GRIPPERS
from piper_pi05_openpi import (ASSET_ID,build_config,check_openpi,install_lerobot_v3_compat,
                              digest,verify_checkpoint_normalization)
from pi05_checkpoint_restore import restore_params_bounded


def write(path,document):
    temporary=path.with_suffix('.tmp.json')
    temporary.write_text(json.dumps(document,ensure_ascii=False,indent=2)+'\n')
    temporary.replace(path)


def vectors(root):
    columns=['observation.state','action','action_mask','episode_index','frame_index','index']
    table=pa.concat_tables([pq.read_table(p,columns=columns) for p in sorted((root/'data').rglob('*.parquet'))])
    order=np.argsort(np.asarray(table['index'].to_pylist()),kind='stable')
    values={key:np.asarray(table[name].to_pylist(),dtype)[order] for key,name,dtype in (
        ('states','observation.state',np.float32),('actions','action',np.float32),
        ('masks','action_mask',bool),('episodes','episode_index',np.int64),('frames','frame_index',np.int64))}
    assert values['states'].shape==values['actions'].shape==values['masks'].shape==(len(table),16)
    assert values['masks'][:,:14].all()
    ep=values['episodes'];values['candidates']=np.flatnonzero(np.r_[ep[:-15]==ep[15:],np.zeros(15,bool)])
    return values


def header_bindings(path):
    cameras=('/camera_top/D455/color/image_raw','/camera_wrist_left/color/image_raw','/camera_wrist_right/color/image_raw')
    result={}
    with path.open() as stream:
        for line in stream:
            row=json.loads(line)
            if row['split']!='test':continue
            key=(row.get('source_episode_id',row['episode_id']),row['frame_index'])
            result[key]=(row['target_timestamp_ns'],tuple(row['header_timestamp_ns'][k] for k in cameras),
                         row.get('action_source_header_timestamp_ns'))
    return result


def uniform_indices(values,per_episode):
    out=[];c=values['candidates'];e=values['episodes']
    for ep in np.unique(e):
        choices=c[e[c]==ep]
        out.extend(choices[np.unique(np.linspace(0,len(choices)-1,min(per_episode,len(choices)),dtype=int))])
    return np.asarray(out,np.int64)


class Runner:
    def __init__(self, checkpoint, model_values, output, *, measured, asset_id=ASSET_ID):
        import jax
        import flax.nnx as nnx
        from openpi.models.pi0_config import Pi0Config
        from openpi.models import model as model_api
        from openpi import transforms
        from piper_masked_training import MaskedPi0Config
        self.measured=measured;self.width=16 if measured else 14
        self.config=(MaskedPi0Config if measured else Pi0Config)(**model_values)
        cfg=build_config(asset_id,checkpoint,output,1,8,'BIMANUAL',finetune_mode='lora',gripper_space='raw',
            control_mode='position_effort' if measured else 'position',asset_id=asset_id,assets_dir=str(checkpoint/'assets'))
        self.dc=cfg.data.create(checkpoint/'assets',self.config)
        self.inverse=transforms.Unnormalize({'actions':self.dc.norm_stats['actions']},use_quantiles=True)
        params=restore_params_bounded(checkpoint/'params')
        from flax import traverse_util
        flat=traverse_util.flatten_dict(params,sep='/')
        dtype_counts={}
        for value in flat.values():dtype_counts[str(value.dtype)]=dtype_counts.get(str(value.dtype),0)+int(value.size)
        self.parameter_summary={'leaves':len(flat),'lora_leaves':sum('lora' in k for k in flat),
                                'dtype_parameter_counts':dtype_counts,'checkpoint_dtypes_preserved':True,
                                'restore_concurrent_gb':6}
        model=self.config.load(params,remove_extra_params=False);model.eval()
        graph,self.parameters=nnx.split(model)
        def infer(parameters,observation,rng):
            network=nnx.merge(graph,parameters);network.eval()
            return network.sample_actions(rng,observation,num_steps=10)
        self.predict=jax.jit(infer)
        def infer_with_steps(parameters,observation,rng,*,num_steps):
            network=nnx.merge(graph,parameters);network.eval()
            return network.sample_actions(rng,observation,num_steps=num_steps)
        self.predict_with_steps=jax.jit(infer_with_steps,static_argnames=('num_steps',))
        if measured:
            def loss(parameters,observation,actions,rng):
                network=nnx.merge(graph,parameters);network.eval()
                return network.compute_loss(rng,observation,actions,train=False)
            self.loss=jax.jit(loss)

    def transform(self,row):
        from openpi import transforms
        if not self.measured:
            row=dict(row);row['observation.state']=row['observation.state'][...,:14]
            row['action']=row['action'][...,:14];row.pop('action_mask',None)
        for fn in (*self.dc.repack_transforms.inputs,*self.dc.data_transforms.inputs,
                   transforms.Normalize(self.dc.norm_stats,use_quantiles=self.dc.use_quantile_norm),
                   *self.dc.model_transforms.inputs):row=fn(row)
        return row


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir',type=Path,required=True)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--lerobot-v3-site-packages',type=Path,required=True)
    parser.add_argument('--batch-size',type=int,default=8)
    args=parser.parse_args();out=args.output_dir
    if args.batch_size!=8:parser.error('与原9999完整留出协议对照须使用batch8')
    status={}
    def event(phase,**fields):
        status.update(phase=phase,updated_at=datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(),**fields)
        write(out/'status.json',status);print(json.dumps({'phase':phase,**fields},ensure_ascii=False),flush=True)
    try:
        integrity=json.loads((out/'integrity.json').read_text());assert integrity['status']=='integrity_passed'
        record_path=args.run_dir/'training_record.json';record=json.loads(record_path.read_text())
        assert digest(record_path)==integrity['training_record_sha256']
        checkpoint=Path(record['final_checkpoint']);dataset=Path(record['dataset'])
        verify_checkpoint_normalization(checkpoint,record)
        source_profile=json.loads(Path(record['source_profile']).read_text())
        root=Path(source_profile['openpi_root']);check_openpi(root,checkpoint)
        sys.path.insert(0,str(root/'packages/openpi-client/src'))
        install_lerobot_v3_compat(args.lerobot_v3_site_packages)
        import jax
        import jax.numpy as jnp
        from openpi.models import model as model_api
        from piper_lerobot_v3 import PiperLeRobotDataset
        from piper_masked_training import MaskedObservation
        assert jax.devices()[0].platform=='gpu'
        jax.config.update('jax_compilation_cache_dir',str(out/'compilation_cache'))
        event('loading_datasets')
        vec={split:vectors(dataset/split) for split in ('train','test')}
        assert len(vec['test']['candidates'])==6340 and len(vec['test']['states'])==6535
        raw={split:PiperLeRobotDataset('local/piper_train',root=dataset/split,
                delta_timestamps={k:[h/10 for h in range(16)] for k in ('action','action_mask')}) for split in ('train','test')}
        manifest=json.loads((dataset/'conversion_manifest.json').read_text())
        names={s:{r['dataset_episode_index']:Path(r['source']).name for r in manifest['episodes'] if r['split']==s} for s in vec}
        event('loading_final_checkpoint')
        model=Runner(checkpoint,record['model'],out,measured=True)
        results={};timing={}
        window=np.arange(16)
        train_mean=np.asarray(json.loads((checkpoint/record['checkpoint_normalization_path']).read_text())['norm_stats']['actions']['mean'],np.float32)
        def evaluate(name,split,indices,seed,runner=model,with_loss=True):
            indices=np.asarray(indices,np.int64);v=vec[split]
            assert np.isin(indices,v['candidates']).all()
            event('evaluating',case=name,split=split,total_windows=len(indices),completed_windows=0)
            predictions=[];targets=[];states=[];masks=[];losses=[];durations=[]
            for begin in range(0,len(indices),8):
                chosen=indices[begin:begin+8];valid=len(chosen)
                if valid<8:chosen=np.pad(chosen,(0,8-valid),mode='edge')
                rows=[runner.transform(raw[split][int(i)]) for i in chosen]
                batch=jax.tree.map(lambda *x:np.stack(x),*rows)
                target=v['actions'][chosen[:,None]+window]
                target_mask=v['masks'][chosen[:,None]+window]
                reconstructed=runner.inverse({'actions':batch['actions']})['actions'][...,:runner.width]
                known=target_mask[...,:runner.width]
                np.testing.assert_allclose(reconstructed[known],target[...,:runner.width][known],atol=2e-6,rtol=0)
                assert all(np.all(value) for value in batch['image_mask'].values())
                inputs=jax.tree.map(jnp.asarray,batch);observation=model_api.Observation.from_dict(inputs)
                rng=jax.random.fold_in(jax.random.key(seed),int(chosen[0]))
                began=time.perf_counter();normalized=runner.predict(runner.parameters,observation,rng);jax.block_until_ready(normalized)
                durations.append(time.perf_counter()-began)
                normalized=np.asarray(normalized);assert normalized.shape==(8,16,32) and np.isfinite(normalized).all()
                physical=runner.inverse({'actions':normalized})['actions'][...,:runner.width]
                assert np.isfinite(physical).all()
                if with_loss and runner.measured:
                    obs=MaskedObservation(**vars(observation),action_mask=inputs['action_mask'])
                    value=runner.loss(runner.parameters,obs,inputs['actions'],jax.random.fold_in(jax.random.key(20261128),int(chosen[0])))
                    value=np.asarray(value)[:valid];assert np.isfinite(value).all();losses.append(value)
                predictions.append(physical[:valid]);targets.append(target[:valid]);states.append(v['states'][chosen[:valid]])
                masks.append(target_mask[:valid])
                if begin==0 or (begin//8+1)%25==0 or begin+valid==len(indices):
                    event('evaluating',case=name,completed_windows=begin+valid,total_windows=len(indices),last_batch_inference_seconds=durations[-1])
            p,t,s,m=map(np.concatenate,(predictions,targets,states,masks));eps=v['episodes'][indices]
            if runner.measured:
                baseline=np.broadcast_to(s[:,None,:],t.shape)
                constant=np.broadcast_to(train_mean[None,None,:],t.shape)
                result={'samples':len(indices),'split':split,'seed':seed,'model':score(p,t,s,m),
                    'hold_current_feedback':score(baseline,t,s,m),'train_mean':score(constant,t,s,m),'per_episode':{}}
                for ep in np.unique(eps):
                    take=eps==ep
                    result['per_episode'][names[split][int(ep)]]={
                        'model':score(p[take],t[take],s[take],m[take]),
                        'hold_current_feedback':score(baseline[take],t[take],s[take],m[take])}
                values=list(result['per_episode'].values())
                result['episode_macro_effort_mae_nm']=float(np.mean([x['model']['effort']['mae_nm'] for x in values]))
                result['episode_bootstrap_effort_vs_hold']=bootstrap_episode_difference(
                    [x['model']['effort']['mae_nm'] for x in values],
                    [x['hold_current_feedback']['effort']['mae_nm'] for x in values])
                result['masked_normalized_flow_loss_mean']=float(np.concatenate(losses).mean()) if losses else None
            else:result={'samples':len(indices),'model':positions(p,t[...,:14],s[:,:14]),'split':split,'seed':seed}
            np.savez_compressed(out/f'{name}_predictions.npz',predicted=p,target=t,state=s,action_mask=m,
                indices=indices,episode_indices=eps,flow_loss=np.concatenate(losses) if losses else np.array([]))
            results[name]=result;timing[name]={'first_batch_seconds':durations[0],
                'warm_batch_median_seconds':float(np.median(durations[1:])) if len(durations)>1 else None,
                'batch_size':8,'batches':len(durations),'includes_preprocessing':False}
            write(out/'metrics.partial.json',results)
            return p,t,s,m
        primary=evaluate('test_full','test',vec['test']['candidates'],20261124)
        evaluate('train_diagnostic','train',uniform_indices(vec['train'],16),20261124)
        for seed in (42,117):evaluate(f'test_seed_{seed}','test',uniform_indices(vec['test'],32),seed,with_loss=False)
        event('checking_source_model_baseline')
        old_eval=Path(source_profile['offline_evaluation']).parent
        with np.load(old_eval/'test_full_predictions.npz') as data:
            cached={k:data[k].copy() for k in ('predicted','target','state','indices','episode_indices')}
        old_integrity=json.loads((old_eval/'integrity.json').read_text())
        old_data=Path(old_integrity['dataset']);old_manifest=json.loads((old_data/'conversion_manifest.json').read_text())
        old_sources={r['source_episode_id']:r['source_sha256'] for r in old_manifest['episodes'] if r['split']=='test'}
        new_sources={r['source_episode_id']:r['source_sha256'] for r in manifest['episodes'] if r['split']=='test'}
        matched=(old_sources==new_sources and header_bindings(old_data/'source_timestamps.jsonl')==header_bindings(dataset/'source_timestamps.jsonl'))
        matched=bool(matched and np.array_equal(cached['indices'],vec['test']['candidates'])
            and np.array_equal(cached['episode_indices'],vec['test']['episodes'][vec['test']['candidates']])
            and np.array_equal(cached['target'],primary[1][...,:14]) and np.array_equal(cached['state'],primary[2][:,:14]))
        old_asset=str(Path(source_profile['normalization']).parent.relative_to('assets'))
        original=Runner(Path(source_profile['checkpoint']),source_profile['model'],out,measured=False,asset_id=old_asset)
        comparisons=[];reusable=matched
        if matched:
            for begin in (0,(len(cached['indices'])//2//8)*8,(len(cached['indices'])-1)//8*8):
                ids=cached['indices'][begin:begin+8]
                p,_,_,_=evaluate(f'source_spot_{begin}','test',ids,20261124,runner=original,with_loss=False)
                difference=abs(p-cached['predicted'][begin:begin+len(ids)])
                maximum_joint=float(difference[...,JOINTS].max());maximum_gripper_mm=float(difference[...,GRIPPERS].max()*1000)
                comparisons.append({'begin':begin,'samples':len(ids),'max_joint_difference_rad':maximum_joint,
                                    'max_gripper_difference_mm':maximum_gripper_mm})
                reusable=reusable and maximum_joint<=.01 and maximum_gripper_mm<=.5
        if reusable:
            previous=cached['predicted'];baseline_origin='verified_historical_full_test_predictions'
        else:
            previous,_,_,_=evaluate('source_full_recomputed','test',vec['test']['candidates'],20261124,runner=original,with_loss=False)
            baseline_origin='source_checkpoint_reloaded_and_full_test_recomputed'
        old_score=positions(previous,primary[1][...,:14],primary[2][:,:14])
        comparison={'baseline_origin':baseline_origin,'same_source_rgb_headers_and_demonstration_arrays':matched,
            'source_reloaded_spot_checks':comparisons,'cached_baseline_accepted':reusable,
            'cache_numerical_tolerance':{'max_joint_rad':.01,'max_gripper_mm':.5},'old_position_metrics':old_score,
            'new_position_metrics':results['test_full']['model'],
            'new_improvement_percent':{k:(old_score[k]-results['test_full']['model'][k])/old_score[k]*100
                for k in ('joint_rmse_rad','gripper_mae_mm','first_action_joint_rmse_rad','first_action_gripper_mae_mm')}}
        write(out/'source_comparison.json',comparison)
        for path,stats in integrity['read_only_file_snapshot'].items():
            p=Path(path);now=p.stat();assert {'size':now.st_size,'mtime_ns':now.st_mtime_ns,'ctime_ns':now.st_ctime_ns}==stats,path
        new_eff=results['test_full']['model']['effort'];hold_eff=results['test_full']['hold_current_feedback']['effort']
        report={'status':'offline_validation_completed','verified_at':datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(),
            'checkpoint':str(checkpoint),'training_record_sha256':digest(record_path),'integrity_sha256':digest(out/'integrity.json'),
            'cumulative_model_updates':20000,'effective_action_dim':16,'model_internal_action_dim':32,
            'full_test_episodes':13,'full_test_frames':6535,'full_test_windows':6340,'denoising_steps':10,
            'parameters':model.parameter_summary,'cases':results,'timing':timing,'source_comparison':comparison,
            'findings':{'all_predictions_finite':True,'effort_mae_better_than_hold':new_eff['mae_nm']<hold_eff['mae_nm'],
                'effort_mae_better_than_train_mean':new_eff['mae_nm']<results['test_full']['train_mean']['effort']['mae_nm'],
                'joints_better_than_source':comparison['new_improvement_percent']['joint_rmse_rad']>0,
                'gripper_better_than_source':comparison['new_improvement_percent']['gripper_mae_mm']>0},
            'training_updates':0,'robot_commands':0,'checkpoint_written':False,'checkpoint_unchanged':True,'dataset_unchanged':True,
            'closed_loop_success_tested':False,'deployment_ready':False,
            'limitations':['评估为示教动作一致性，未验证实物夹持或闭环成功率。',
                '13条留出Episode属于同一scene_02；窗口重叠，6340个窗口不是6340次独立试验。',
                '原9999不输出实测力矩，力矩仅与当前反馈保持及train均值基线比较。',
                '同源旧预测逐项绑定RGB Header、示教数值和随机种子，并从磁盘重载抽查；超容差则重算全部旧预测。',
                '权重、归一化、新数据和监督目标同时变化，不能把差异归因于单一修改。']}
        write(out/'evaluation.json',report)
        event('completed',report=str(out/'evaluation.json'),joint_rmse_rad=results['test_full']['model']['joint_rmse_rad'],
              gripper_mae_mm=results['test_full']['model']['gripper_mae_mm'],effort_mae_nm=new_eff['mae_nm'])
    except BaseException as exc:
        event('failed',error_type=type(exc).__name__,error=str(exc));raise


if __name__=='__main__':main()
