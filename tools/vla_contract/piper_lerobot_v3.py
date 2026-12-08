"""Piper 的 LeRobot v3 读取适配：动作窗口查询只解码实际请求的列。"""

import torch
from pathlib import Path
from lerobot.datasets.lerobot_dataset import LeRobotDataset


class PiperLeRobotDataset(LeRobotDataset):
    def __init__(self, repo_id, root=None, *args, **kwargs):
        if root is None:
            from lerobot.datasets import lerobot_dataset
            root=Path(lerobot_dataset.HF_LEROBOT_HOME)/repo_id
        # 临时 repo 别名指向同一数据时共用 Arrow 缓存，避免重复解码/复制整套图像。
        super().__init__(repo_id,Path(root).expanduser().resolve(),*args,**kwargs)

    def _query_hf_dataset(self, query_indices):
        # HF custom transforms keep all columns even for dataset[key][indices].
        # Project the Arrow dataset before indexing to avoid decoding unrelated images.
        source = self.hf_dataset
        if getattr(self, "_piper_query_source", None) is not source:
            self._piper_query_source = source
            self._piper_query_columns = {}

        result = {}
        for key, indices in query_indices.items():
            if key in self.meta.video_keys:
                continue
            relative_indices = (
                indices if self._absolute_to_relative_idx is None
                else [self._absolute_to_relative_idx[index] for index in indices]
            )
            if key not in self._piper_query_columns:
                self._piper_query_columns[key] = source.select_columns([key])
            column = self._piper_query_columns[key]
            result[key] = torch.stack(column[relative_indices][key])
        return result
