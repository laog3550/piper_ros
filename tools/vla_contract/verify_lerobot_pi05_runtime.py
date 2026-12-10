#!/usr/bin/env python3
"""用固定观测文件离线验证既有推理接口；不启动ROS或CAN控制器。"""
import argparse
import json
from pathlib import Path
import statistics
import time

import numpy as np

from capture_pi05_live import PROMPT
from load_checkpoint17999_policy import load_policy,reset_policy_rng

ROOT=Path(__file__).resolve().parents[2]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile',type=Path,default=ROOT/'config/pi05_checkpoint008000_lerobot_runtime.json')
    parser.add_argument('--observation',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    print('按原load_policy接口校验并加载当前权重',flush=True)
    began=time.perf_counter()
    policy,profile=load_policy(args.profile,progress=lambda stage,**details:print(stage,details,flush=True))
    load_seconds=time.perf_counter()-began
    warm={'state':np.zeros(14,np.float32),'images':{role:np.zeros((480,640,3),np.uint8)
          for role in ('top_rgb','left_wrist_rgb','right_wrist_rgb')},'prompt':PROMPT}
    policy.infer(warm)
    print('预热通过',flush=True)
    with np.load(args.observation,allow_pickle=False) as data:
        # 旧29999记录末尾两维是力矩；明确只取同顺序的位置字段，模型接口本身仍拒绝16维输入。
        source_dim=int(data['state'].size)
        if source_dim not in (14,16):raise ValueError('历史观测维度无效')
        observation={'state':data['state'][:14].copy(),'images':{role:data[role].copy()
                     for role in ('top_rgb','left_wrist_rgb','right_wrist_rgb')},'prompt':str(data['prompt'].item())}
    measurements=[];first_observation_ms=None
    for index in range(6):
        reset_policy_rng(policy,20261203+index)
        began=time.perf_counter();prediction=policy.infer(observation);elapsed=time.perf_counter()-began
        actions=np.asarray(prediction['actions'])
        if actions.shape!=(16,14) or not np.isfinite(actions).all():raise ValueError('输出无效')
        if index==0:first_observation_ms=elapsed*1000
        else:measurements.append(elapsed*1000)
        print(f'真实历史观测离线推理{index+1}: {elapsed*1000:.2f} ms',flush=True)
    # 更新图像、状态、提示后的捕获路径须与同噪声的原始前向一致。
    reset_policy_rng(policy,20261203)
    graphed=policy.infer(observation)['actions'].copy()
    reset_policy_rng(policy,20261203)
    captured_step=policy.policy.model.denoise_step
    captured_suffix=policy.policy.model.embed_suffix
    policy.policy.model.denoise_step=policy.eager_denoise_step
    policy.policy.model.embed_suffix=policy.eager_embed_suffix
    try:eager=policy.infer(observation)['actions'].copy()
    finally:
        policy.policy.model.denoise_step=captured_step
        policy.policy.model.embed_suffix=captured_suffix
    np.testing.assert_allclose(graphed,eager,rtol=1e-5,atol=1e-6)
    snapshot=graphed.copy();policy.infer(warm)
    np.testing.assert_array_equal(graphed,snapshot)
    import torch
    result={'passed':True,'checkpoint':profile['checkpoint'],'checkpoint_index':profile['checkpoint_index'],
            'model_sha256':profile['sha256']['model.safetensors'],'load_seconds':load_seconds,
            'observation':str(args.observation.resolve()),'observation_original_dim':source_dim,
            'input_kind':'recorded_real_observation_offline','output_shape':list(graphed.shape),'all_finite':True,
            'captured_denoiser':profile.get('capture_denoiser',False),'capture_matches_eager_after_input_change':True,
            'capture_reference_checked':policy.captured_denoiser.reference_checked,
            'capture_eager_max_absolute_difference':float(np.max(abs(graphed-eager))),
            'previous_output_unchanged_after_next_inference':True,'end_to_end_infer_ms':measurements,
            'first_recorded_observation_setup_ms':first_observation_ms,
            'median_infer_ms':statistics.median(measurements),'max_infer_ms':max(measurements),
            'peak_allocated_gib':torch.cuda.max_memory_allocated()/1024**3,
            'robot_commands':0,'ros_subscriptions_created':0,
            '说明':'耗时包含输入坐标转换、RGB张量准备、原处理链、10步去噪及输出转换；不含现场相机等待、动作交接和执行。历史观测推理不代表实机任务成功率。'}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(result,ensure_ascii=False,indent=2),flush=True)


if __name__=='__main__':main()
