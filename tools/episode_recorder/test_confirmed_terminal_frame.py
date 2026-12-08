"""最后帧只作用户确认的完成标签；不能放过断段或制造训练图像。"""
import copy
import numpy as np
import pytest
from to_lerobot import CAMERAS,CAN_STATES,select_complete_task_frames


def fixture():
    begin=10_000_000_000;complete=begin+4_000_000_000;topic=CAMERAS['top_rgb']
    marker={'kind':'task_complete','value':'success','source_topic':topic,'header_stamp_ns':complete,
        'annotation_origin':'post_collection_backfill','completion_basis':'user_confirmed_last_recorded_top_frame'}
    meta={'mode':'task','started_at_unix_ns':begin,'ready_at_unix_ns':begin,'stopped_at_unix_ns':complete,
        '_camera_header_stamps':{topic:[complete]},'_completion_segment_by_header':{topic:{}},
        '_quality':{'segment_extraction':True,'rejected_frames':[],
            'segments':[{'segment_index':0,'valid_start_ns':begin,'valid_stop_ns':complete}]}}
    frames=[]
    for index in range(40):
        when=begin+index*100_000_000
        frames.append({'__target_timestamp_ns__':when,'__segment_index__':0,
            '__source_header_ns__':{k:when for k in [*CAMERAS.values(),*CAN_STATES.values()]},
            '__action_source_header_ns__':{k:when+100_000_000 for k in CAN_STATES.values()},
            'action':np.full(16,index*.01)})
    return meta,frames,{'completion_frame':marker}


def test_user_confirmed_last_image_can_label_existing_contiguous_training_samples():
    meta,frames,label=fixture();before=copy.deepcopy(frames)
    with pytest.raises(ValueError,match='完成帧不属于'):select_complete_task_frames(meta,frames,label,['left','right'],'can-vector')
    selected,coverage=select_complete_task_frames(meta,frames,label,['left','right'],'can-vector',allow_confirmed_last_frame=True)
    assert selected==frames and coverage['confirmed_last_frame_review']
    assert len(selected)==40 and coverage['window_count']==25
    for old,new in zip(before,selected):np.testing.assert_array_equal(old['action'],new['action'])


@pytest.mark.parametrize('kind',['not_last','source_gap','not_user_confirmed'])
def test_terminal_review_cannot_accept_wrong_image_or_source_gap(kind):
    meta,frames,label=fixture();stamp=label['completion_frame']['header_stamp_ns']
    if kind=='not_last':
        meta['stopped_at_unix_ns']+=10_000_000;meta['_camera_header_stamps'][CAMERAS['top_rgb']].append(stamp+1)
    elif kind=='source_gap':meta['_quality']['segments'][0]['valid_stop_ns']=stamp-1
    else:label['completion_frame']['annotation_origin']='automatic'
    with pytest.raises(ValueError,match='完成帧不属于'):
        select_complete_task_frames(meta,frames,label,['left','right'],'can-vector',allow_confirmed_last_frame=True)


def test_confirmed_last_frame_still_rejects_invalid_training_frame_inside_task():
    meta,frames,label=fixture();meta['_quality']['rejected_frames']=[{'target_timestamp_ns':frames[20]['__target_timestamp_ns__']}]
    with pytest.raises(ValueError,match='无效采样帧'):
        select_complete_task_frames(meta,frames,label,['left','right'],'can-vector',allow_confirmed_last_frame=True)
