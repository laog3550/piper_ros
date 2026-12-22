"""验证自由运行和硬件同步配置都显式固定相机时间域。"""

import importlib.util
import json
from pathlib import Path

import pytest

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import perform_substitutions


@pytest.mark.parametrize('profile', ['standalone', 'd455_master', 'external_trigger'])
def test_camera_clock_configuration_and_trigger_roles(tmp_path, monkeypatch, profile):
    path = Path(__file__).resolve().parents[2] / 'src/piper/launch/start_cameras.launch.py'
    spec = importlib.util.spec_from_file_location('camera_clock_launch_under_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    mapping = tmp_path / 'map.json'
    mapping.write_text(json.dumps({role: {'serial': role, 'camera_name': role}
                                   for role in module.ROLES}))
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            context.launch_configurations[action.name] = perform_substitutions(context, action.default_value)
    context.launch_configurations.update(camera_map=str(mapping), camera_sync=profile)
    nodes = []
    original = module.Node

    def capture(**kwargs):
        nodes.append(kwargs)
        return original(**kwargs)

    monkeypatch.setattr(module, 'Node', capture)
    module._start_cameras(context)
    for node in nodes:
        parameters = node['parameters'][0]
        if node['package'] == 'orbbec_camera':
            assert parameters['time_domain'] == 'global'
            assert parameters['enable_sync_host_time'] is False
            assert parameters['trigger_out_enabled'] is False
            assert parameters['sync_mode'] == ('standalone' if profile == 'standalone' else 'secondary_synced')
        else:
            assert parameters['rgb_camera.global_time_enabled'] is True
            assert parameters['depth_module.global_time_enabled'] is True


def launch_parameters(tmp_path, monkeypatch, **overrides):
    path = Path(__file__).resolve().parents[2] / 'src/piper/launch/start_cameras.launch.py'
    spec = importlib.util.spec_from_file_location('mixed_fps_launch_under_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    mapping = tmp_path / 'map.json'
    mapping.write_text(json.dumps({role: {'serial': role, 'camera_name': role} for role in module.ROLES}))
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            context.launch_configurations[action.name] = perform_substitutions(context, action.default_value)
    context.launch_configurations.update(camera_map=str(mapping), enable_depth='false', **overrides)
    nodes = []
    original = module.Node
    monkeypatch.setattr(module, 'Node', lambda **kw: (nodes.append(kw), original(**kw))[1])
    module._start_cameras(context)
    return {node['namespace']: node['parameters'][0] for node in nodes}


def test_independent_camera_rates_do_not_change_other_roles(tmp_path, monkeypatch):
    parameters = launch_parameters(tmp_path, monkeypatch, top_fps='30', right_wrist_fps='10')
    assert parameters['top']['rgb_camera.color_profile'] == '640,480,30'
    assert parameters['top']['enable_depth'] is False
    assert parameters['left_wrist']['color_fps'] == 15
    assert parameters['right_wrist']['color_fps'] == 10


def test_wrist_uvc_backend_defaults_to_kernel_driver_and_can_be_explicit(tmp_path, monkeypatch):
    parameters = launch_parameters(tmp_path, monkeypatch)
    assert all(parameters[r]['uvc_backend'] == 'v4l2' for r in ('left_wrist', 'right_wrist'))
    parameters = launch_parameters(tmp_path, monkeypatch, orbbec_uvc_backend='libuvc')
    assert all(parameters[r]['uvc_backend'] == 'libuvc' for r in ('left_wrist', 'right_wrist'))


def test_top_lock_uses_the_top_override_instead_of_global_default(tmp_path, monkeypatch):
    parameters = launch_parameters(tmp_path, monkeypatch, camera_fps='30', top_fps='15')
    assert parameters['top']['rgb_camera.color_profile'] == '640,480,15'
    assert parameters['top']['enable_depth'] is True
    assert parameters['top']['depth_module.inter_cam_sync_mode'] == 1
    assert parameters['left_wrist']['color_fps'] == 30


@pytest.mark.parametrize('overrides,match', [
    ({'top_fps': '10'}, 'D455'),
    ({'left_wrist_fps': 'nan'}, 'left_wrist_fps'),
    ({'right_wrist_fps': '20'}, 'right_wrist_fps'),
    ({'orbbec_uvc_backend': 'unknown'}, 'orbbec_uvc_backend'),
    ({'top_fps': '30', 'camera_sync': 'external_trigger'}, '相同帧率'),
])
def test_invalid_or_incompatible_rate_configuration_is_rejected(tmp_path, monkeypatch, overrides, match):
    with pytest.raises(RuntimeError, match=match):
        launch_parameters(tmp_path, monkeypatch, **overrides)
