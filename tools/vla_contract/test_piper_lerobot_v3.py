"""核验真实 HF/LeRobot 查询的图像解码范围、顺序、重复索引和子集映射。"""

import importlib.util
import io
import types
import unittest
from unittest import mock


@unittest.skipUnless(importlib.util.find_spec("lerobot") and importlib.util.find_spec("lerobot.datasets"),
                     "需要 LeRobot v3 环境")
class PiperLeRobotReaderTest(unittest.TestCase):
    def setUp(self):
        import datasets
        import numpy as np
        from PIL import Image
        from lerobot.datasets.utils import hf_transform_to_torch
        from piper_lerobot_v3 import PiperLeRobotDataset

        image = io.BytesIO()
        Image.fromarray(np.arange(36, dtype=np.uint8).reshape(3, 4, 3)).save(image, format="PNG")
        self.source = datasets.Dataset.from_dict({
            "action": [[float(index), index + .25] for index in range(5)],
            "observation.state": [[index + .5] for index in range(5)],
            "observation.images.camera": [{"bytes": image.getvalue(), "path": None}] * 5,
        }, features=datasets.Features({
            "action": datasets.Sequence(datasets.Value("float32"), length=2),
            "observation.state": datasets.Sequence(datasets.Value("float32"), length=1),
            "observation.images.camera": datasets.Image(),
        })).with_transform(hf_transform_to_torch)
        self.reader = PiperLeRobotDataset.__new__(PiperLeRobotDataset)
        self.reader.hf_dataset = self.source
        self.reader._absolute_to_relative_idx = None
        self.reader.meta = types.SimpleNamespace(video_keys=["observation.images.video"])

    def test_numeric_windows_do_not_decode_images(self):
        import datasets
        import torch
        from lerobot.datasets.lerobot_dataset import LeRobotDataset

        query = {"action": [4, 1, 1, 0], "observation.state": [2, 4],
                 "observation.images.video": [99]}
        expected = LeRobotDataset._query_hf_dataset(self.reader, query)
        with mock.patch.object(datasets.Image, "decode_example",
                               side_effect=AssertionError("动作查询不应解码图像")):
            actual = self.reader._query_hf_dataset(query)
        self.assertEqual(set(actual), set(expected))
        for key in expected:
            self.assertEqual(actual[key].dtype, expected[key].dtype)
            self.assertTrue(torch.equal(actual[key], expected[key]))

    def test_episode_subset_preserves_absolute_indices_and_tail_padding(self):
        import torch
        from lerobot.datasets.lerobot_dataset import LeRobotDataset

        self.reader.hf_dataset = self.source.select([1, 3, 4])
        self.reader._absolute_to_relative_idx = {1: 0, 3: 1, 4: 2}
        query = {"action": [3, 4, 4, 4]}
        expected = LeRobotDataset._query_hf_dataset(self.reader, query)
        actual = self.reader._query_hf_dataset(query)
        self.assertTrue(torch.equal(actual["action"], expected["action"]))

    def test_replacing_source_refreshes_cached_projection(self):
        import torch

        self.reader._query_hf_dataset({"action": [0]})
        self.reader.hf_dataset = self.source.select([4, 3, 2, 1, 0])
        actual = self.reader._query_hf_dataset({"action": [0]})
        self.assertTrue(torch.equal(actual["action"], torch.tensor([[4., 4.25]])))

    def test_explicit_image_query_still_returns_images(self):
        import torch
        from lerobot.datasets.lerobot_dataset import LeRobotDataset

        query = {"observation.images.camera": [2, 0]}
        expected = LeRobotDataset._query_hf_dataset(self.reader, query)
        actual = self.reader._query_hf_dataset(query)
        self.assertTrue(torch.equal(actual["observation.images.camera"],
                                    expected["observation.images.camera"]))

    def test_openpi_compat_uses_adapter_without_changing_installed_class(self):
        from pathlib import Path
        import lerobot.datasets.lerobot_dataset as original
        from piper_lerobot_v3 import PiperLeRobotDataset
        from piper_pi05_openpi import install_lerobot_v3_compat

        base = original.LeRobotDataset
        site = Path(original.__file__).resolve().parents[2]
        install_lerobot_v3_compat(site)
        import lerobot.common.datasets.lerobot_dataset as compat
        self.assertIs(compat.LeRobotDataset, PiperLeRobotDataset)
        self.assertIs(original.LeRobotDataset, base)
        self.assertIs(compat.LeRobotDatasetMetadata, original.LeRobotDatasetMetadata)


if __name__ == "__main__":
    unittest.main()
