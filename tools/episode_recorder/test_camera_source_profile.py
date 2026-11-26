"""固定相机来源复用、参数变化拒绝和逐 Episode 来源绑定。"""

import copy
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest

import camera_source_profile as profiles
import to_lerobot as converter
from test_to_lerobot import vector_fixture


def write(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2)+'\n')
    return {'path':str(path), 'sha256':profiles.digest(path)}


@pytest.fixture
def rig(tmp_path):
    info = {'frame_id':'synthetic_frame','width':640,'height':480,'distortion_model':'plumb_bob',
        'd':[0.0]*5,'k':[400.0,0.0,320.0,0.0,400.0,240.0,0.0,0.0,1.0],
        'r':[1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0],
        'p':[400.0,0.0,320.0,0.0,0.0,400.0,240.0,0.0,0.0,0.0,1.0,0.0],
        'binning_x':0,'binning_y':0,'roi':{'x_offset':0,'y_offset':0,'width':0,'height':0,'do_rectify':False}}
    def transform(topic, index, message):
        if topic.endswith('/color/camera_info'):
            message.header.frame_id = info['frame_id']
            for key in ('width','height','distortion_model'):
                setattr(message,key,info[key])
            for key in ('d','k','r','p'):
                setattr(message,key,np.array(info[key],dtype=np.float64))
        return message
    episode = vector_fixture(tmp_path,'episode_000001',transform=transform)
    metadata_path=episode/'episode.json'
    meta=json.loads(metadata_path.read_text())
    cameras={}
    mapping={}
    publishers={}
    for index,role in enumerate(profiles.ROLES):
        image_key='top_rgb' if role=='top' else f'{role}_rgb'
        topic=converter.CAMERAS[image_key]
        cameras[role]={'serial':f'serial-{role}','usb_serial':f'usb-{role}',
            'node':f'/node_{role}','rgb_topic':topic,'info_topic':topic.replace('image_raw','camera_info'),
            'device_service':f'/device_{role}', 'device_service_type':'orbbec_camera_msgs/srv/GetDeviceInfo',
            'mount_status':'reviewed_consistent_with_confirmed_installation'}
        mapping[role]={'serial':cameras[role]['serial'],'usb_serial':cameras[role]['usb_serial']}
        for key in ('rgb_topic','info_topic'):
            publishers[cameras[role][key]]=[{'node_name':f'node_{role}','node_namespace':'/','gid':f'gid-{index}-{key}'}]
    snapshot={'version_id':'synthetic-calibration','cameras':{role:{**info,'serial':cam['serial']} for role,cam in cameras.items()}}
    baseline=write(tmp_path/'intrinsics.json',snapshot)
    identity={'checked_at_unix_ns':meta['started_at_unix_ns']-1_000_000,
        'cameras':{role:{'serial':cam['serial'],'usb_serial':cam['usb_serial'],'info':info} for role,cam in cameras.items()},
        'publishers':publishers}
    identity_asset=write(tmp_path/'review_identity.json',identity)
    profile={'schema_version':'piper_fixed_camera_source/1','version_id':'synthetic-fixed-v1',
        'status':'accepted_for_raw_rgb_joint_camera_source','installation_epoch_id':'synthetic-installation',
        'calibration_version':'synthetic-calibration','intrinsic_absolute_tolerance':1e-6,
        'camera_map':write(tmp_path/'mapping.json',mapping),'intrinsics':baseline,
        'evidence':{'acceptance':write(tmp_path/'acceptance.json',{'training_camera_evidence_ready':True,
            'installation_epoch_id':'synthetic-installation'})}, 'review_identity':identity_asset,'cameras':cameras}
    profile_path=tmp_path/'fixed_profile.json'
    write(profile_path,profile)
    checked=profiles.load_profile(profile_path)
    live={**identity,'profile_sha256':checked['_sha256']}
    meta['task_metadata'].update(collection_version_evidence={'calibration_version':baseline},
        collection_contract_checks={'calibration':{'status':'provisional','detail':'合成来源待审'}},
        collection_contract_blockers=['合成来源待审'],
        camera_source_profile={'path':str(profile_path),'sha256':checked['_sha256'],'live_check':live})
    meta['source_publishers_at_ready']=publishers
    write(metadata_path,meta)
    return episode,meta,profile_path,checked


def test_profile_acceptance_preserves_raw_episode_and_training_gate(rig):
    episode,meta,path,profile=rig
    before=(episode/'episode.json').read_bytes()
    checked,frames=converter.read_episode(episode,['left','right'],10,30_000_000,2_000_000,
        input_format='can-vector',gripper_space='raw')
    proof=checked['_camera_profile_acceptance']
    assert proof['identity_basis']=='episode_live_check'
    assert set(proof['camera_info_counts'])==set(profiles.ROLES)
    assert len(frames)==2 and not checked['_quality']['training_contract_reasons']
    assert (episode/'episode.json').read_bytes()==before
    assert meta['task_metadata']['collection_contract_checks']['calibration']['status']=='provisional'


def test_unchanged_profile_survives_driver_restart_with_fresh_identity(rig):
    episode,meta,path,profile=rig
    original=path.read_bytes()
    for topic in meta['source_publishers_at_ready']:
        meta['source_publishers_at_ready'][topic][0]['gid']='restarted-'+topic
    # JSON roundtrip removes fixture aliasing: the new live proof must agree independently.
    meta['task_metadata']['camera_source_profile']['live_check']['publishers']=copy.deepcopy(meta['source_publishers_at_ready'])
    proof=profiles.episode_profile_acceptance(episode,meta,converter.TYPESTORE.deserialize_cdr)
    assert proof and path.read_bytes()==original


def test_existing_episode_reuses_only_reviewed_driver_lifetime(rig):
    episode,meta,path,profile=rig
    meta['task_metadata'].pop('camera_source_profile')
    proof=profiles.episode_profile_acceptance(episode,meta,converter.TYPESTORE.deserialize_cdr,profile_path=path)
    assert proof['identity_basis']=='reviewed_same_publishers'
    meta['source_publishers_at_ready'][profile['cameras']['top']['rgb_topic']][0]['gid']='unknown-driver'
    with pytest.raises(ValueError,match='发布者'):
        profiles.episode_profile_acceptance(episode,meta,converter.TYPESTORE.deserialize_cdr,profile_path=path)


@pytest.mark.parametrize('mutation,match',[
    (lambda m:m['task_metadata']['camera_source_profile']['live_check']['cameras']['left_wrist'].update(serial='wrong'),'序列号'),
    (lambda m:m['task_metadata']['camera_source_profile'].update(sha256='0'*64),'已变化'),
    (lambda m:m['task_metadata']['camera_source_profile']['live_check']['cameras']['top']['info']['k'].__setitem__(0,500.0),'固定相机参数'),
    (lambda m:m['task_metadata']['camera_source_profile']['live_check'].update(checked_at_unix_ns=1),'有效时间窗'),
])
def test_mismatch_never_bypasses_source_gate(rig,mutation,match):
    episode,meta,path,profile=rig
    mutation(meta)
    write(episode/'episode.json',meta)
    # Claiming verified in metadata is insufficient when a fixed profile is bound.
    meta['task_metadata']['collection_contract_checks']['calibration']['status']='verified'
    write(episode/'episode.json',meta)
    with pytest.raises(ValueError,match=match):
        converter.read_episode(episode,['left','right'],10,30_000_000,2_000_000,input_format='can-vector')


def test_recorded_camera_info_is_checked_independently_of_live_claim(rig):
    episode,meta,path,profile=rig
    import sqlite3
    database=next((episode/'bag').glob('*.db3'))
    with sqlite3.connect(database) as db:
        tid=db.execute('SELECT id FROM topics WHERE name=?', (profile['cameras']['top']['info_topic'],)).fetchone()[0]
        message_id,raw=db.execute('SELECT id,data FROM messages WHERE topic_id=? ORDER BY timestamp,id LIMIT 1',(tid,)).fetchone()
        msg=converter.TYPESTORE.deserialize_cdr(raw,'sensor_msgs/msg/CameraInfo')
        msg.k=msg.k.copy()
        msg.k[0]+=1
        db.execute('UPDATE messages SET data=? WHERE id=?',(bytes(converter.TYPESTORE.serialize_cdr(msg,'sensor_msgs/msg/CameraInfo')),message_id))
    with pytest.raises(ValueError,match='top：k'):
        profiles.episode_profile_acceptance(episode,meta,converter.TYPESTORE.deserialize_cdr)


def test_changing_frozen_evidence_invalidates_profile(rig):
    episode,meta,path,profile=rig
    Path(profile['intrinsics']['path']).write_text('{}')
    with pytest.raises(ValueError,match='哈希'):
        profiles.load_profile(path)


def test_independently_accepted_legacy_source_does_not_require_current_profile(rig,monkeypatch):
    episode,meta,path,profile=rig
    meta['task_metadata'].pop('camera_source_profile')
    write(episode/'episode.json',meta)
    monkeypatch.setattr(converter,'source_acceptance_for_episode',
        lambda *args:{'record':{'checks':['calibration']}})
    def reject_unneeded_fallback(*args):
        pytest.fail('已有独立相机验收的旧数据不应依赖当前装置')
    monkeypatch.setattr(converter,'episode_profile_acceptance',reject_unneeded_fallback)
    checked,frames=converter.read_episode(episode,['left','right'],10,30_000_000,2_000_000,
        input_format='can-vector',gripper_space='raw')
    assert checked['_camera_profile_acceptance'] is None and len(frames)==2


def test_external_acceptance_cannot_override_a_broken_bound_profile(rig,monkeypatch):
    episode,meta,path,profile=rig
    meta['task_metadata']['camera_source_profile']['sha256']='0'*64
    write(episode/'episode.json',meta)
    monkeypatch.setattr(converter,'source_acceptance_for_episode',
        lambda *args:{'record':{'checks':['calibration']}})
    with pytest.raises(ValueError,match='已变化'):
        converter.read_episode(episode,['left','right'],10,30_000_000,2_000_000,
            input_format='can-vector',gripper_space='raw')


def test_live_check_waits_for_rgb_publisher_discovery(rig,monkeypatch):
    _,_,_,profile=rig
    callbacks={}
    destroyed=[]
    class Node:
        steps=0
        def create_subscription(self,kind,topic,callback,qos):
            callbacks[topic]=callback
            return topic
        def create_client(self,kind,service):
            camera=next(cam for cam in profile['cameras'].values() if cam['device_service']==service)
            response=SimpleNamespace(success=True,info=SimpleNamespace(serial_number=camera['serial']))
            future=SimpleNamespace(done=lambda:True,result=lambda:response)
            return SimpleNamespace(service_is_ready=lambda:True,call_async=lambda request:future)
        def tick(self):
            self.steps+=1
            for camera in profile['cameras'].values():
                callbacks[camera['info_topic']]({**camera['intrinsic_parameters'],'header_stamp_ns':time.time_ns()})
        def get_publishers_info_by_topic(self,topic):
            if self.steps==1 and topic==profile['cameras']['top']['rgb_topic']:
                return []
            camera=next(cam for cam in profile['cameras'].values() if topic in (cam['rgb_topic'],cam['info_topic']))
            return [SimpleNamespace(node_name=camera['node'].lstrip('/'),node_namespace='/',endpoint_gid=b'publisher')]
        def destroy_subscription(self,subscription):destroyed.append(subscription)
        def destroy_client(self,client):destroyed.append(client)
    fake_modules={
        'rclpy':SimpleNamespace(spin_once=lambda node,timeout_sec:node.tick()),
        'rclpy.qos':SimpleNamespace(qos_profile_sensor_data=object()),
        'rosidl_runtime_py':SimpleNamespace(),
        'rosidl_runtime_py.utilities':SimpleNamespace(get_service=lambda kind:SimpleNamespace(Request=lambda:None)),
        'sensor_msgs':SimpleNamespace(),
        'sensor_msgs.msg':SimpleNamespace(CameraInfo=object),
    }
    for name,module in fake_modules.items():monkeypatch.setitem(sys.modules,name,module)
    usb_entries=[SimpleNamespace(read_text=lambda serial=cam['usb_serial']:serial) for cam in profile['cameras'].values()]
    class UsbEntry:
        def __init__(self,entry):self.entry=entry
        def __truediv__(self,name):return self.entry
    monkeypatch.setattr(profiles,'Path',lambda path:SimpleNamespace(iterdir=lambda:[UsbEntry(entry) for entry in usb_entries]))
    monkeypatch.setattr(profiles,'info_dict',lambda message:message)
    node=Node()
    result=profiles.verify_live(node,profile)
    assert node.steps==2 and len(result['publishers'])==6
    assert len(destroyed)==6
