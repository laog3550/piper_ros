"""在授权目录范围内加载配置指定的固定指纹 checkpoint。"""
import hashlib
from importlib.metadata import version
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from piper_control_schema import control_spec, recorded_effort_source


def runtime_control_spec(profile, control=None):
    spec=control_spec(profile.get('control_mode','position'),
                      effort_action_source=recorded_effort_source(profile))
    if control is not None:
        if control.measured != (spec['control_mode']=='position_effort'):
            raise ValueError('权重控制模式与执行模式不一致；16维从臂力矩模型须显式启用反馈控制')
        if control.measured and spec['effort_action_source']!='follower_next_state':
            raise ValueError('实测力矩反馈控制仅接收 follower_next_state 标签训练的权重')
    return spec


def load_policy(profile_path=ROOT/'config/pi05_checkpoint17999_runtime.json',*,progress=None,reuse=None):
    def notify(stage,**details):
        if progress is not None:progress(stage,**details)
    profile=json.loads(Path(profile_path).read_text())
    backend=profile.get('backend','openpi')
    if reuse is not None and (backend!='openpi' or profile!=reuse[1]):
        raise ValueError('常驻模型配置变化，须重新启动')
    if backend=='lerobot_pi05':
        from load_lerobot_pi05_policy import load_lerobot_policy
        return load_lerobot_policy(profile,progress=progress),profile
    if backend!='openpi':raise ValueError('未知模型加载后端：'+str(backend))
    spec=runtime_control_spec(profile)
    checkpoint=Path(profile['checkpoint']).resolve()
    source=Path(profile['openpi_root']).resolve()
    if 'tjp' in str(checkpoint) or 'tjp' in str(source) or not source.is_relative_to(ROOT):
        raise ValueError('模型或运行环境路径违反本轮读取范围')
    index=profile.get('checkpoint_index',17999)
    if not isinstance(index,int) or index<0 or checkpoint.name!=str(index):
        raise ValueError('checkpoint 编号与固定配置不一致')
    expected={r for r in profile['sha256'] if r.startswith('params/')}
    actual={str(p.relative_to(checkpoint)) for p in (checkpoint/'params').rglob('*') if p.is_file()}
    if actual!=expected:raise ValueError('参数文件集合与固定指纹不一致')
    file_count=len(profile['sha256'])
    notify('checking_checkpoint_files',file_count=file_count)
    for index,(relative,wanted) in enumerate(profile['sha256'].items(),1):
        path=(checkpoint/relative).resolve()
        if not path.is_relative_to(checkpoint):raise ValueError('参数文件超出授权 checkpoint')
        digest=hashlib.sha256()
        with path.open('rb') as stream:
            while block:=stream.read(8*1024*1024):digest.update(block)
        if digest.hexdigest()!=wanted:raise ValueError(f'参数摘要不匹配：{relative}')
        notify('checking_checkpoint_files',verified_files=index,file_count=file_count,last_verified_file=relative)
    revision=subprocess.check_output(['git','-C',str(source),'rev-parse','HEAD'],text=True).strip()
    if revision!=profile['openpi_commit']:raise ValueError('OpenPI 源码版本不匹配')
    for package,wanted in [('jax','0.5.3'),('flax','0.10.2'),('orbax-checkpoint','0.11.13'),('ml-dtypes','0.4.1'),('tensorstore','0.1.74')]:
        if version(package)!=wanted:raise ValueError(f'{package} 版本不匹配')
    # 每轮仍重算所有绑定摘要和依赖；仅跳过重复建图、权重恢复和设备拷贝。
    if reuse is not None:
        notify('reusing_verified_policy')
        return reuse[0],profile
    sys.path.insert(0,str(source/'src'))
    sys.path.insert(0,str(source/'packages/openpi-client/src'))
    notify('loading_inference_libraries')
    import jax
    import numpy as np
    from openpi.models.pi0_config import Pi0Config
    from openpi.models import model as model_api
    from openpi.models.tokenizer import PaligemmaTokenizer
    from openpi.policies.policy import Policy
    from openpi import transforms
    from openpi.shared import normalize
    from piper_pi05_adapter import PiperInputs,PiperOutputs
    notify('checking_gpu')
    if jax.devices()[0].platform!='gpu':raise ValueError('模型没有使用 GPU')
    config=Pi0Config(**profile['model'])
    stats=normalize.load((checkpoint/profile['normalization']).parent)
    if set(stats)!= {'state','actions'}:raise ValueError('归一化键不匹配')
    for value in stats.values():
        if any(np.asarray(getattr(value,k)).shape!=(spec['state_action_dim'],) for k in ('mean','std','q01','q99')):
            raise ValueError('归一化维度与权重的控制契约不一致')
    notify('restoring_model_parameters',device=str(jax.devices()[0]))
    if profile.get('restore_concurrent_gb') is not None:
        from pi05_checkpoint_restore import restore_params_bounded
        params=restore_params_bounded(checkpoint/'params',concurrent_gb=profile['restore_concurrent_gb'])
    else:
        params=model_api.restore_params(checkpoint/'params',dtype=None)
    notify('creating_model')
    model=config.load(params,remove_extra_params=False)
    model.eval()
    notify('creating_policy_transforms')
    adapter_args={'gripper_space':'raw','control_mode':spec['control_mode'],
                  'effort_action_source':recorded_effort_source(spec)}
    policy=Policy(model,
        transforms=[PiperInputs('bimanual',**adapter_args),transforms.Normalize(stats,use_quantiles=True),
                    transforms.InjectDefaultPrompt(None),transforms.ResizeImages(224,224),
                    transforms.TokenizePrompt(PaligemmaTokenizer(config.max_token_len),discrete_state_input=True),
                    transforms.PadStatesAndActions(config.action_dim)],
        output_transforms=[transforms.Unnormalize(stats,use_quantiles=True),PiperOutputs('bimanual',**adapter_args)],
        sample_kwargs={'num_steps':10},metadata={'checkpoint':str(checkpoint),'arm_mode':'BIMANUAL','gripper_space':'raw',**spec})
    return policy,profile


def reset_policy_rng(policy,seed):
    """预热后恢复采样种子，按实际模型后端处理。"""
    reset=getattr(policy,'reset_rng',None)
    if callable(reset):
        reset(seed)
    else:
        import jax
        policy._rng=jax.random.key(seed)


def policy_device(policy):
    description=getattr(policy,'device_description',None)
    if description is not None:return description
    import jax
    return str(jax.devices()[0])
