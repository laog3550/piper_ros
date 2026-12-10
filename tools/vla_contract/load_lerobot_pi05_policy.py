"""把 LeRobot π0.5 接入既有真机推理接口；位置坐标转换只在本适配层执行。"""
import hashlib
import copy
from importlib.metadata import distribution,version
import json
from pathlib import Path
import threading
import time

import numpy as np

from pi05_chunk_guard import GRIPPERS,RAW_CLOSED,GRIPPER_COORDINATE_SCHEMA

CAMERAS={
    'top_rgb':'observation.images.base_0_rgb',
    'left_wrist_rgb':'observation.images.left_wrist_0_rgb',
    'right_wrist_rgb':'observation.images.right_wrist_0_rgb',
}
FEATURES=[f'{arm}.{joint}' for arm in ('left','right')
          for joint in (*[f'joint{i}' for i in range(1,7)],'gripper')]
REQUIRED_FILES={
    'model.safetensors','config.json','training.json','split.json','train_stats.json',
    'policy_preprocessor.json','policy_postprocessor.json',
    'policy_preprocessor_step_2_normalizer_processor.safetensors',
    'policy_postprocessor_step_0_unnormalizer_processor.safetensors',
    'OFFLINE_EXPERIMENTAL_UNREVIEWED_NOT_FOR_DEPLOYMENT.txt',
    *('tokenizer/'+name for name in ('tokenizer.model','tokenizer.json','tokenizer_config.json',
                                    'special_tokens_map.json','added_tokens.json')),
}


def training_state(runtime_state,closed_reference=RAW_CLOSED):
    """既有运行时 raw 坐标减闭合参考，得到训练使用的开口；不取绝对值或裁剪。"""
    state=np.asarray(runtime_state,dtype=np.float32)
    reference=np.asarray(closed_reference,dtype=np.float32)
    if state.shape!=(14,) or not np.isfinite(state).all():
        raise ValueError('LeRobot 位置模型只接收有限的14维状态，不接收16维力矩状态')
    if reference.shape!=(2,) or not np.isfinite(reference).all():raise ValueError('夹爪闭合参考无效')
    result=state.copy();result[GRIPPERS]-=reference
    return result


def runtime_actions(training_actions,closed_reference=RAW_CLOSED):
    """反归一化后的开口加回参考，复用原控制器的 raw→CAN 转换。"""
    actions=np.asarray(training_actions,dtype=np.float32)
    reference=np.asarray(closed_reference,dtype=np.float32)
    if actions.shape!=(16,14) or not np.isfinite(actions).all():
        raise ValueError('LeRobot 位置模型输出必须为有限的16×14')
    if reference.shape!=(2,) or not np.isfinite(reference).all():raise ValueError('夹爪闭合参考无效')
    result=actions.copy();result[:,GRIPPERS]+=reference
    return result


def observation_batch(observation,closed_reference=RAW_CLOSED):
    if set(observation)!={'state','images','prompt'}:raise ValueError('推理输入必须包含且仅包含state/images/prompt')
    prompt=observation['prompt']
    if isinstance(prompt,bytes):prompt=prompt.decode('utf-8')
    if not isinstance(prompt,str) or not prompt.strip():raise ValueError('任务文本必须非空')
    images=observation['images']
    if set(images)!=set(CAMERAS):raise ValueError('需要顶视、左腕、右腕三路RGB')
    batch={'observation.state':training_state(observation['state'],closed_reference),'task':[prompt]}
    for role,key in CAMERAS.items():
        image=np.asarray(images[role])
        if image.shape!=(480,640,3):raise ValueError(role+'必须为640×480 HWC RGB')
        if image.dtype==np.uint8:
            image=image.astype(np.float32)/255.
        elif np.issubdtype(image.dtype,np.floating):
            if not np.isfinite(image).all() or image.min()<0 or image.max()>1:
                raise ValueError(role+'浮点RGB必须位于[0,1]')
            image=image.astype(np.float32)
        else:raise ValueError(role+'图像必须为uint8或[0,1]浮点数')
        batch[key]=np.ascontiguousarray(image.transpose(2,0,1))
    return batch


def verify_artifacts(profile,progress=None):
    checkpoint=Path(profile['checkpoint']).resolve()
    artifact_root=Path(profile['artifact_root']).resolve()
    if not checkpoint.is_relative_to(artifact_root):raise ValueError('checkpoint超出显式资产根目录')
    if (profile.get('control_mode')!='position' or profile.get('state_action_dim')!=14
            or profile.get('feature_names')!=FEATURES):
        raise ValueError('本LeRobot模型需要双臂14维位置控制配置')
    if profile.get('runtime_gripper_coordinate_schema')!=GRIPPER_COORDINATE_SCHEMA:
        raise ValueError('运行时夹爪坐标契约不匹配')
    reference=np.asarray(profile.get('training_closed_reference_m'),dtype=float)
    if reference.shape!=(2,) or not np.array_equal(reference,RAW_CLOSED):
        raise ValueError('训练与既有CAN适配的夹爪闭合参考不一致')
    expected=profile['sha256']
    if set(expected)!=REQUIRED_FILES:raise ValueError('checkpoint配套文件指纹集合不完整或含未知文件')
    total=len(expected)
    for index,(relative,wanted) in enumerate(expected.items(),1):
        part=Path(relative)
        if part.is_absolute() or '..' in part.parts:raise ValueError('资产相对路径无效')
        path=(checkpoint/part).resolve()
        if not path.is_relative_to(artifact_root):raise ValueError('资产链接超出显式资产根目录')
        if progress:progress('checking_checkpoint_files',verified_files=index-1,file_count=total,last_verified_file=relative)
        digest=hashlib.sha256()
        with path.open('rb') as stream:
            while block:=stream.read(8*1024*1024):digest.update(block)
        if digest.hexdigest()!=wanted:raise ValueError('参数摘要不匹配：'+relative)
    training=json.loads((checkpoint/'training.json').read_text())
    split=json.loads((checkpoint/'split.json').read_text())
    config=json.loads((checkpoint/'config.json').read_text())
    if training['update']!=profile['checkpoint_index']:raise ValueError('训练步数与运行配置不匹配')
    for name,key in [('train_stats.json','stats_sha256'),('split.json','split_sha256')]:
        if expected[name]!=training[key]:raise ValueError(name+'与训练记录不匹配')
    if (split['feature_names']!=FEATURES or split['camera_order']!=list(CAMERAS.values())
            or split['gripper_space']!='raw_minus_closed_reference_m'
            or split['physical_units']!=['rad']*6+['m']+['rad']*6+['m'] or split['fps']!=10):
        raise ValueError('数据集相机、单位、夹爪坐标或采样率与运行契约不一致')
    if (config['type']!='pi05' or config['chunk_size']!=16 or config['n_action_steps']!=16
            or config['max_action_dim']!=32 or config['max_state_dim']!=32
            or config['input_features']['observation.state']['shape']!=[14]
            or config['output_features']['action']['shape']!=[14]
            or config['normalization_mapping']!={'VISUAL':'IDENTITY','STATE':'QUANTILES','ACTION':'QUANTILES'}
            or list(key for key in config['input_features'] if key.startswith('observation.images.'))!=list(CAMERAS.values())
            or any(config['input_features'][key]['shape']!=[3,480,640] for key in CAMERAS.values())):
        raise ValueError('模型配置与三相机、14维、16步位置推理契约不一致')
    if progress:progress('checking_checkpoint_files',verified_files=total,file_count=total)
    return checkpoint


def graph_embed_suffix(model,noisy_actions,timestep):
    """与固定版embed_suffix同式；常量注意力标记通过GPU算子生成，避免捕获中主机拷贝。"""
    import torch
    import torch.nn.functional as F
    from lerobot.policies.pi05.modeling_pi05 import create_sinusoidal_pos_embedding
    time_emb=create_sinusoidal_pos_embedding(timestep,model.action_in_proj.out_features,
        min_period=model.config.min_period,max_period=model.config.max_period,device=timestep.device)
    time_emb=time_emb.type(dtype=timestep.dtype)
    action_emb=model._apply_checkpoint(lambda value:model.action_in_proj(value),noisy_actions)
    def time_mlp(value):
        return F.silu(model.time_mlp_out(F.silu(model.time_mlp_in(value))))
    time_emb=model._apply_checkpoint(time_mlp,time_emb)
    embs=torch.cat([action_emb],dim=1)
    batch,length=action_emb.shape[:2]
    pad_masks=torch.cat([torch.ones(batch,length,dtype=torch.bool,device=timestep.device)],dim=1)
    att_masks=(torch.arange(model.config.chunk_size,device=embs.device)==0).to(embs.dtype)
    return embs,pad_masks,att_masks[None,:].expand(batch,model.config.chunk_size),time_emb


class CapturedDenoiser:
    """捕获原始去噪算子，保留逐算子计算精度；每次复制新的前缀KV及时间、动作。"""
    def __init__(self,step):
        self.step=step;self.graph=None;self.reference_checked=False;self.last_cache=None

    def __call__(self,prefix_pad_masks,past_key_values,x_t,timestep):
        import torch
        if self.graph is None:
            self.mask=prefix_pad_masks.clone();self.x=x_t.clone();self.t=timestep.clone()
            self.cache=copy.copy(past_key_values)
            self.cache.key_cache=[value.clone() for value in past_key_values.key_cache]
            self.cache.value_cache=[value.clone() for value in past_key_values.value_cache]
            self.last_cache=past_key_values
            stream=torch.cuda.Stream();stream.wait_stream(torch.cuda.current_stream())
            with torch.cuda.stream(stream),torch.autocast('cuda',dtype=torch.bfloat16,cache_enabled=False):
                for _ in range(3):reference=self.step(self.mask,self.cache,self.x,self.t)
                reference=reference.clone()
            torch.cuda.current_stream().wait_stream(stream);torch.cuda.synchronize()
            self.graph=torch.cuda.CUDAGraph()
            with torch.cuda.graph(self.graph,stream=stream),torch.autocast('cuda',dtype=torch.bfloat16,cache_enabled=False):
                self.output=self.step(self.mask,self.cache,self.x,self.t)
            self.graph.replay()
            torch.testing.assert_close(self.output,reference,rtol=1e-5,atol=1e-6)
            self.reference_checked=True
        else:
            for target,value in ((self.mask,prefix_pad_masks),(self.x,x_t),(self.t,timestep)):
                if target.shape!=value.shape or target.dtype!=value.dtype or target.device!=value.device:
                    raise ValueError('捕获去噪器的输入形状、精度或设备发生变化')
                target.copy_(value)
            if past_key_values is not self.last_cache:
                if (type(past_key_values)!=type(self.cache)
                        or len(past_key_values.key_cache)!=len(self.cache.key_cache)
                        or len(past_key_values.value_cache)!=len(self.cache.value_cache)
                        or past_key_values._seen_tokens!=self.cache._seen_tokens):
                    raise ValueError('捕获去噪器的前缀KV结构发生变化')
                for original,static in ((past_key_values.key_cache,self.cache.key_cache),
                                        (past_key_values.value_cache,self.cache.value_cache)):
                    for source,target in zip(original,static):
                        if source.shape!=target.shape or source.dtype!=target.dtype or source.device!=target.device:
                            raise ValueError('捕获去噪器的前缀KV尺寸发生变化')
                        target.copy_(source)
                self.last_cache=past_key_values
            self.graph.replay()
        return self.output


class LeRobotRuntimePolicy:
    """保持既有 policy.infer 接口，输出控制器期望的raw坐标绝对位置。"""
    def __init__(self,policy,preprocessor,postprocessor,profile):
        import torch
        self.policy=policy;self.preprocessor=preprocessor;self.postprocessor=postprocessor
        self.profile=profile;self.closed_reference=np.asarray(profile['training_closed_reference_m'],np.float32)
        self.device_description='cuda:0 ('+torch.cuda.get_device_name()+')'
        self._generator=torch.Generator(device='cuda')
        self._lock=threading.Lock()
        self.eager_denoise_step=policy.model.denoise_step
        self.eager_embed_suffix=policy.model.embed_suffix
        self.captured_denoiser=None
        if profile.get('capture_denoiser',False):
            from types import MethodType
            policy.model.embed_suffix=MethodType(graph_embed_suffix,policy.model)
            self.captured_denoiser=CapturedDenoiser(self.eager_denoise_step)
            policy.model.denoise_step=self.captured_denoiser
        self.reset_rng(profile.get('seed',20261203))

    def reset_rng(self,seed):
        with self._lock:self._generator.manual_seed(int(seed))

    def infer(self,observation):
        import contextlib
        import torch
        began=time.perf_counter()
        arrays=observation_batch(observation,self.closed_reference)
        inputs={key:torch.from_numpy(value) if isinstance(value,np.ndarray) else value for key,value in arrays.items()}
        with self._lock,torch.inference_mode():
            batch=self.preprocessor(inputs)
            noise=torch.randn((1,16,32),device='cuda',dtype=torch.float32,generator=self._generator)
            context=(torch.autocast('cuda',dtype=torch.bfloat16) if self.profile.get('autocast_dtype')=='bfloat16'
                     else contextlib.nullcontext())
            with context:normalized=self.policy.predict_action_chunk(batch,noise=noise)
            action=self.postprocessor(normalized).detach().float().cpu().numpy()
        if action.shape!=(1,16,14):raise ValueError('LeRobot批量输出形状无效')
        actions=runtime_actions(action[0],self.closed_reference)
        return {'actions':actions,'policy_timing':{'infer_ms':(time.perf_counter()-began)*1000}}


def load_lerobot_policy(profile,progress=None):
    import os
    for name in ('HF_HUB_OFFLINE','HF_DATASETS_OFFLINE','TRANSFORMERS_OFFLINE'):os.environ[name]='1'
    os.environ['WANDB_MODE']='disabled';os.environ['TOKENIZERS_PARALLELISM']='false'
    checkpoint=verify_artifacts(profile,progress)
    def notify(stage,**details):
        if progress:progress(stage,**details)
    notify('loading_inference_libraries')
    for package,wanted in profile['package_versions'].items():
        if version(package).split('+')[0]!=wanted:raise ValueError(package+'版本与固定运行环境不一致')
    for package,revision in profile['source_revisions'].items():
        direct=json.loads(distribution(package).read_text('direct_url.json') or '{}')
        if revision not in direct.get('url','') and direct.get('vcs_info',{}).get('commit_id')!=revision:
            raise ValueError(package+'不是训练时锁定的源码版本')
    import gc
    import torch
    from safetensors.torch import load_file
    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.policies.pi05.configuration_pi05 import PI05Config
    from lerobot.policies.pi05.modeling_pi05 import PI05Policy
    import lerobot.policies.pi05.processor_pi05  # noqa: F401
    from lerobot.processor import PolicyProcessorPipeline
    from lerobot.processor.converters import policy_action_to_transition,transition_to_policy_action
    from transformers.modeling_utils import no_init_weights
    notify('checking_gpu')
    if not torch.cuda.is_available() or torch.version.cuda!='12.6':raise ValueError('需要CUDA 12.6运行库的GPU版PyTorch')
    if profile.get('autocast_dtype') not in ('bfloat16','float32'):raise ValueError('推理精度配置无效')
    if profile.get('capture_denoiser',False) and profile['autocast_dtype']!='bfloat16':
        raise ValueError('捕获去噪器需要BF16计算配置')
    if profile['autocast_dtype']=='bfloat16' and not torch.cuda.is_bf16_supported():raise ValueError('GPU不支持BF16')
    if torch.cuda.mem_get_info()[0]<18*1024**3:raise ValueError('当前GPU可用显存不足18 GiB')
    torch.set_num_threads(int(profile.get('cpu_threads',4)))
    stats=json.loads((checkpoint/'train_stats.json').read_text())
    for filename in ('policy_preprocessor_step_2_normalizer_processor.safetensors',
                     'policy_postprocessor_step_0_unnormalizer_processor.safetensors'):
        state=load_file(str(checkpoint/filename))
        for key,value in state.items():
            feature,quantile=key.rsplit('.',1)
            if not torch.equal(value,torch.tensor(stats[feature][quantile],dtype=torch.float32)):
                raise ValueError('处理链归一化统计与train_stats不一致')
    for feature in ('observation.state','action'):
        lo,hi=(np.asarray(stats[feature][key],dtype=np.float32) for key in ('q01','q99'))
        if lo.shape!=(14,) or hi.shape!=(14,) or not np.isfinite([lo,hi]).all() or not (hi>lo).all():
            raise ValueError('训练分位数范围无效')
    config=PreTrainedConfig.from_pretrained(str(checkpoint),local_files_only=True)
    if not isinstance(config,PI05Config):raise ValueError('模型类型不是PI05')
    config.device='cuda';config.gradient_checkpointing=False;config.compile_model=False
    if profile.get('parameter_dtype') not in ('float32','bfloat16'):raise ValueError('常驻参数精度配置无效')
    config.dtype=profile['parameter_dtype']
    notify('creating_model')
    # 每个已训练参数随后都会严格加载，省去数十秒无用的随机初始化。
    with no_init_weights():policy=PI05Policy(config)
    policy.model.paligemma_with_expert.paligemma.tie_weights()
    notify('restoring_model_parameters',device=torch.cuda.get_device_name())
    weights=load_file(str(checkpoint/'model.safetensors'),device='cpu')
    # 不走上游捕获加载异常后返回随机模型的分支；缺键或尺寸不匹配直接抛错。
    policy.load_state_dict(weights,strict=True)
    del weights;gc.collect()
    policy.eval().requires_grad_(False)
    notify('creating_policy_transforms')
    pre=PolicyProcessorPipeline.from_pretrained(str(checkpoint),config_filename='policy_preprocessor.json',
        local_files_only=True,overrides={'tokenizer_processor':{'tokenizer_name':str(checkpoint/'tokenizer')},
                                       'device_processor':{'device':'cuda'}})
    post=PolicyProcessorPipeline.from_pretrained(str(checkpoint),config_filename='policy_postprocessor.json',
        local_files_only=True,to_transition=policy_action_to_transition,to_output=transition_to_policy_action)
    return LeRobotRuntimePolicy(policy,pre,post,profile)
