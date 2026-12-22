"""固定 OpenPI 的本地掩码训练扩展；不改写上游源码或预训练参数布局。"""
import dataclasses
import json
import math
from pathlib import Path

import flax.nnx as nnx
from flax import struct
import jax
import jax.numpy as jnp
import numpy as np

from openpi.models import model as model_api
from openpi.models.pi0 import Pi0, make_attn_mask
from openpi.models.pi0_config import Pi0Config


@struct.dataclass
class MaskedObservation(model_api.Observation):
    action_mask: object = None


def masked_flow_inputs(actions, mask, noise, time):
    """未知目标只以无监督噪声进入网络，不让任意占位值影响位置梯度。"""
    clean = jnp.where(mask, actions, 0.)
    expanded = time[..., None, None]
    x_t = jnp.where(mask, expanded * noise + (1 - expanded) * clean, noise)
    return x_t, noise - clean


def masked_mse(prediction, target, mask):
    error = jnp.where(mask, jnp.square(prediction-target), 0.)
    return error.sum(axis=-1) / jnp.maximum(mask.sum(axis=-1), 1)


def weight_first_action_loss(loss, weight=1., *, train=False):
    """只重分配训练窗口内的监督权重；评估保持原始均匀流匹配目标。"""
    if not math.isfinite(weight) or weight <= 0:
        raise ValueError('首动作监督权重必须为有限正数')
    if not train or weight == 1.:
        return loss
    horizon = loss.shape[-1]
    weights = jnp.ones((horizon,), dtype=loss.dtype).at[0].set(weight)
    return loss * weights * (horizon / (horizon - 1 + weight))


class MaskedPi0(Pi0):
    def compute_loss(self, rng, observation, actions, *, train=False):
        mask = observation.action_mask
        if mask is None or mask.shape != actions.shape:
            raise ValueError('掩码训练必须传入与动作同形的 action_mask')
        mask = mask.astype(jnp.bool_)
        preprocess_rng, noise_rng, time_rng = jax.random.split(rng, 3)
        base = model_api.Observation(**{field.name: getattr(observation, field.name)
                                       for field in dataclasses.fields(model_api.Observation)})
        obs = model_api.preprocess_observation(preprocess_rng, base, train=train)
        noise = jax.random.normal(noise_rng, actions.shape)
        time = jax.random.beta(time_rng, 1.5, 1, actions.shape[:-2]) * .999 + .001
        x_t, u_t = masked_flow_inputs(actions, mask, noise, time)
        prefix_tokens, prefix_mask, prefix_ar_mask = self.embed_prefix(obs)
        suffix_tokens, suffix_mask, suffix_ar_mask, adarms_cond = self.embed_suffix(obs, x_t, time)
        input_mask = jnp.concatenate([prefix_mask, suffix_mask], axis=1)
        ar_mask = jnp.concatenate([prefix_ar_mask, suffix_ar_mask], axis=0)
        attn_mask = make_attn_mask(input_mask, ar_mask)
        positions = jnp.cumsum(input_mask, axis=1) - 1
        (_, suffix_out), _ = self.PaliGemma.llm(
            [prefix_tokens, suffix_tokens], mask=attn_mask, positions=positions,
            adarms_cond=[None, adarms_cond])
        v_t = self.action_out_proj(suffix_out[:, -self.action_horizon:])
        return weight_first_action_loss(masked_mse(v_t, u_t, mask),
                                        getattr(self, 'first_action_loss_weight', 1.), train=train)


@dataclasses.dataclass(frozen=True)
class MaskedPi0Config(Pi0Config):
    first_action_loss_weight: float = 1.

    def create(self, rng):
        if not math.isfinite(self.first_action_loss_weight) or self.first_action_loss_weight <= 0:
            raise ValueError('首动作监督权重必须为有限正数')
        model = MaskedPi0(self, rngs=nnx.Rngs(rng))
        model.first_action_loss_weight = self.first_action_loss_weight
        return model

    def inputs_spec(self, *, batch_size=1):
        observation, actions = super().inputs_spec(batch_size=batch_size)
        return MaskedObservation(**vars(observation), action_mask=jax.ShapeDtypeStruct(actions.shape, jnp.bool_)), actions


class MaskedLoader:
    def __init__(self, loader):
        self.loader = loader

    def data_config(self):
        return self.loader.data_config()

    def __iter__(self):
        # 固定版本的公开迭代器会丢弃额外列；直接读取其已经变换/分片的批次。
        for batch in self.loader._data_loader:
            if 'action_mask' not in batch or batch['action_mask'].shape != batch['actions'].shape:
                raise ValueError('训练批次缺少逐动作维度掩码')
            base = model_api.Observation.from_dict(batch)
            yield MaskedObservation(**vars(base), action_mask=batch['action_mask']), batch['actions']


class LoaderProxy:
    """只替换当前训练脚本使用的加载入口，不改变 OpenPI 模块的全局函数。"""
    def __init__(self, module):
        self.module = module

    def __getattr__(self, name):
        return getattr(self.module, name)

    def create_data_loader(self, *args, **kwargs):
        return MaskedLoader(self.module.create_data_loader(*args, **kwargs))


class MaskedStatistics:
    def __init__(self, dim):
        from openpi.shared.normalize import RunningStats
        self.stats = [RunningStats() for _ in range(dim)]
        self.counts = np.zeros(dim, dtype=np.int64)

    def update(self, values, mask):
        values = np.asarray(values).reshape(-1, len(self.stats))
        mask = np.asarray(mask).reshape(values.shape).astype(bool)
        for i, stats in enumerate(self.stats):
            selected = values[mask[:, i], i]
            if selected.size:
                stats.update(selected[:, None])
                self.counts[i] += selected.size

    def result(self):
        from openpi.shared.normalize import NormStats
        if np.any(self.counts < 2):
            raise ValueError(f'掩码排除后有效统计样本不足：{self.counts.tolist()}')
        rows = [stats.get_statistics() for stats in self.stats]
        return NormStats(**{key: np.concatenate([getattr(row, key) for row in rows])
                            for key in ('mean', 'std', 'q01', 'q99')})


def compute_masked_norm_stats(config):
    """只遍历配置绑定的 train 数据，每维统计排除未知标签。"""
    from openpi.shared import normalize
    from openpi.training import data_loader
    dc = config.data.create(config.assets_dirs, config.model)
    dataset = data_loader.create_torch_dataset(dc, config.model.action_horizon, config.model)
    dataset = data_loader.TransformedDataset(dataset, [*dc.repack_transforms.inputs, *dc.data_transforms.inputs])
    dim = config.policy_metadata['state_action_dim']
    state_stats, action_stats = MaskedStatistics(dim), MaskedStatistics(dim)
    for index in range(len(dataset)):
        sample = dataset[index]
        state_stats.update(sample['state'], np.ones(dim, bool))
        action_stats.update(sample['actions'], sample['action_mask'][..., :dim])
    document = json.loads(normalize.serialize_json({'state': state_stats.result(), 'actions': action_stats.result()}))
    document['masking'] = {'schema_version': 'piper_action_mask/1',
                           'state_valid_counts': state_stats.counts.tolist(),
                           'action_valid_counts': action_stats.counts.tolist()}
    # 与现有 Piper checkpoint 资产路径一致，避免和 repo_id 的临时别名混淆。
    output = Path(config.assets_dirs) / 'local/piper_train'
    output.mkdir(parents=True, exist_ok=True)
    (output / 'norm_stats.json').write_text(json.dumps(document, ensure_ascii=False, indent=2)+'\n')
