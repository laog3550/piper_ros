"""验证新训练的参数解冻范围及多相机版本来源隔离。"""
import copy
import json
from pathlib import Path
import tempfile
import unittest

from train_pi05_fresh import freeze_path
from piper_pi05_openpi import digest, verified_calibration_versions


class FreshConfigTests(unittest.TestCase):
    def test_nested_unfreezing_preserves_lora_and_vision(self):
        examples={'vision':'PaliGemma/img/Transformer/kernel',
            'lora':'PaliGemma/llm/layers/mlp/gating_einsum_lora_a',
            'action':'PaliGemma/llm/layers/mlp_1/gating_einsum',
            'attention':'PaliGemma/llm/layers/attn/q_einsum/w',
            'linear':'PaliGemma/llm/layers/mlp/linear',
            'gating':'PaliGemma/llm/layers/mlp/gating_einsum',
            'embedding':'PaliGemma/llm/embedder/input_embedding'}
        expected={'standard':{'action','attention','linear','gating','embedding'},
            'action_expert':{'attention','linear','gating','embedding'},
            'vlm_attention':{'linear','gating','embedding'},'vlm_linear':{'gating','embedding'},
            'vlm_embedding':{'gating'},'vlm_gating':{'linear','embedding'},'all_except_embedding':{'embedding'}}
        for mode,frozen in expected.items():
            self.assertEqual({key for key,value in examples.items() if freeze_path(tuple(value.split('/')),mode)},frozen)

    def test_mixed_calibration_requires_real_profile_binding_and_same_installation(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);episodes=[];audited={}
            for index in range(2):
                identifier=f'episode-{index}';version=f'camera-v{index}'
                path=root/f'profile{index}.json'
                profile={'status':'accepted_for_raw_rgb_joint_camera_source','calibration_version':version,
                    'installation_epoch_id':'installation-1','cameras':{role:{'serial':role,'rgb_topic':'/'+role}
                    for role in ('top','left_wrist','right_wrist')}}
                path.write_text(json.dumps(profile))
                episodes.append({'episode_id':identifier,'source_episode_id':identifier,'calibration_version':version})
                audited[identifier]={'camera_source_profile':{'path':str(path),'sha256':digest(path),
                    'scope':'raw_rgb_joint_camera_source_only','installation_epoch_id':'installation-1'}}
            mapping={r['episode_id']:r['calibration_version'] for r in episodes}
            proof={'calibration_version':mapping}
            self.assertEqual(verified_calibration_versions(episodes,audited,proof),mapping)
            with self.assertRaisesRegex(ValueError,'逐源 Episode'):
                verified_calibration_versions(episodes,audited,{'calibration_version':'camera-v0'})
            bad=copy.deepcopy(audited);bad['episode-1']['camera_source_profile']['sha256']='wrong'
            with self.assertRaisesRegex(ValueError,'SHA-256'):
                verified_calibration_versions(episodes,bad,proof)
            profile['cameras']['top']['serial']='another-camera';path.write_text(json.dumps(profile))
            audited['episode-1']['camera_source_profile']['sha256']=digest(path)
            with self.assertRaisesRegex(ValueError,'安装、设备或图像角色'):
                verified_calibration_versions(episodes,audited,proof)


if __name__=='__main__':unittest.main()
