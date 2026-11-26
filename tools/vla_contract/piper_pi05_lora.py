#!/usr/bin/env python3
"""构造 RTX 5880 Ada 48 GB 的 π0.5 LoRA 配置；由现有 Piper 入口调用。"""

import dataclasses
import json
from pathlib import Path


PRESET_PATH = Path(__file__).resolve().parents[2] / 'config/pi05_piper_lora_rtx5880_48g.json'


def load_preset():
    preset = json.loads(PRESET_PATH.read_text(encoding='utf-8'))
    if preset.get('schema_version') != 'piper_pi05_lora_preset/1' or preset.get('framework') != 'jax':
        raise ValueError('LoRA 预设格式或训练框架无效')
    model = preset['model']
    if (model.get('pi05') is not True or model.get('paligemma_variant') != 'gemma_2b_lora'
            or model.get('action_expert_variant') != 'gemma_300m_lora'
            or model.get('action_dim') != 32 or model.get('action_horizon') != 16
            or model.get('dtype') != 'bfloat16' or preset.get('ema_decay') is not None
            or preset.get('fsdp_devices') != 1
            or preset.get('freeze_filter') != 'model.get_freeze_filter()'):
        raise ValueError('预设须为 π0.5 双分支 LoRA、32 维内部动作、16 步、BF16、单卡且关闭 EMA')
    return preset


def apply_lora_preset(config):
    """freeze_filter 必须由实际训练的同一模型配置派生，不能沿用全量或 FAST 配置。"""
    from openpi.models.pi0_config import Pi0Config
    from openpi.training.optimizer import CosineDecaySchedule

    preset = load_preset()
    model = Pi0Config(**preset['model'])
    return dataclasses.replace(
        config, name=preset['name'], model=model,
        freeze_filter=model.get_freeze_filter(), ema_decay=None,
        lr_schedule=CosineDecaySchedule(**preset['lr_schedule']),
        fsdp_devices=preset['fsdp_devices'], num_workers=preset['num_workers'],
        save_interval=min(preset['save_interval'], config.num_train_steps),
        log_interval=min(preset['log_interval'], config.num_train_steps),
        keep_period=preset['keep_period'],
    )
