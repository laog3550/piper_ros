"""离线验证新的回位入口；CAN 总线、解码与回位会话均被替换。"""
from collections import Counter
import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src/piper'))
import pi05_return as ret
import piper_can_session


class FakeBus:
    def __init__(self,ctrl=1,arm_status=0,err=0,enabled=True,foreign=False,
                 enable_effect=True,mode_effect=1):
        self.state={'ctrl':ctrl,'arm_status':arm_status,'err':err,
                    'enabled':enabled,'foreign':foreign}
        self.enable_effect=enable_effect;self.mode_effect=mode_effect
        self.sent=[];self._index=0;self.closed=False

    def _status(self):
        state=self.state
        return SimpleNamespace(
            arbitration_id=0x2A1,
            data=bytes((state['ctrl'],state['arm_status'],1,0,0,0))
                 +state['err'].to_bytes(2,'big'))

    def recv(self,timeout=None):
        frames=[self._status()]+[
            SimpleNamespace(arbitration_id=0x260+joint,data=bytes(8))
            for joint in range(1,7)]
        if self.state['foreign']:
            frames.append(SimpleNamespace(arbitration_id=0x155,data=bytes(8)))
        frame=frames[self._index%len(frames)];self._index+=1
        return frame

    def decode(self,can_id,data):
        if 0x261<=can_id<=0x266:
            return SimpleNamespace(joint=can_id-0x260,
                                   status_code=0x40 if self.state['enabled'] else 0x00)
        return None

    def send(self,message,timeout=None):
        self.sent.append((message.arbitration_id,bytes(message.data)))
        if message.arbitration_id==0x150:self.state['arm_status']=0
        elif message.arbitration_id==0x471:self.state['enabled']=self.enable_effect
        elif message.arbitration_id==0x151:self.state['ctrl']=self.mode_effect

    def shutdown(self):self.closed=True


class SilentBus:
    """总线没有任何帧：模拟 xHCI 掉线后 USB-CAN 适配器静默的现场。"""
    def __init__(self):self.sent=[];self.closed=False
    def recv(self,timeout=None):return None
    def decode(self,can_id,data):return None
    def send(self,*args,**kwargs):self.sent.append(args)
    def shutdown(self):self.closed=True


class StateTests(unittest.TestCase):
    def with_bus(self,bus,function,*args):
        with patch.object(ret.can,'Bus',return_value=bus),\
             patch.object(ret,'decode',bus.decode):
            return function(*args)

    def test_ready_arm_passes_both_checks(self):
        bus=FakeBus()
        state=self.with_bus(bus,ret.read_state,bus,.01)
        self.assertEqual(state['ctrl'],1)
        self.assertTrue(all(code==0x40 for code in state['motors'].values()))
        self.with_bus(bus,ret.require_ready,'can_left',.01)
        self.assertFalse(bus.sent)

    def test_disabled_arm_is_reported_with_recover_hint(self):
        with self.assertRaises(ret.Refused) as caught:
            self.with_bus(FakeBus(enabled=False),ret.require_ready,'can_left',.01)
        self.assertIn('未使能',str(caught.exception))
        self.assertIn('--after-estop',str(caught.exception))

    def test_standby_arm_is_reported(self):
        with self.assertRaises(ret.Refused) as caught:
            self.with_bus(FakeBus(ctrl=0),ret.require_ready,'can_left',.01)
        self.assertIn('CAN 控制模式',str(caught.exception))

    def test_emergency_stop_state_is_reported(self):
        with self.assertRaises(ret.Refused) as caught:
            self.with_bus(FakeBus(arm_status=1),ret.require_ready,'can_left',.01)
        self.assertIn('status=1',str(caught.exception))

    def test_foreign_command_source_is_reported(self):
        with self.assertRaises(ret.Refused) as caught:
            self.with_bus(FakeBus(foreign=True),ret.require_ready,'can_left',.01)
        self.assertIn('其他指令源',str(caught.exception))

    def test_silent_bus_is_reported_as_adapter_silence(self):
        with self.assertRaises(ret.Refused) as caught:
            self.with_bus(SilentBus(),ret.require_ready,'can_left',.01)
        self.assertIn('无反馈帧',str(caught.exception))
        self.assertIn('runtime suspend/resume',str(caught.exception))


class RecoverTests(unittest.TestCase):
    def recover(self,bus):
        with patch.object(ret.can,'Bus',return_value=bus),\
             patch.object(ret,'decode',bus.decode):
            return ret.recover_arm('can_left',.01)

    def test_ready_arm_sends_nothing(self):
        bus=FakeBus()
        self.assertEqual(self.recover(bus),[])
        self.assertFalse(bus.sent)

    def test_silent_bus_refuses_before_sending(self):
        bus=SilentBus()
        with self.assertRaises(ret.Refused) as caught:self.recover(bus)
        self.assertIn('无反馈帧',str(caught.exception))
        self.assertFalse(bus.sent)

    def test_disabled_arm_is_enabled(self):
        bus=FakeBus(enabled=False)
        self.assertEqual(self.recover(bus),['0x471 使能（第 1 次）'])
        self.assertEqual(bus.sent[0],(0x471,bytes((7,2,0,0,0,0,0,0))))

    def test_standby_arm_gets_mode_after_enable(self):
        bus=FakeBus(ctrl=0,enabled=False)
        self.assertEqual(self.recover(bus),['0x471 使能（第 1 次）','0x151 选择 CAN 控制模式（高跟随）'])
        self.assertEqual([can_id for can_id,_ in bus.sent],[0x471,0x151])

    def test_emergency_stop_is_reset_first(self):
        bus=FakeBus(arm_status=1,enabled=False)
        steps=self.recover(bus)
        self.assertEqual(steps[0],'0x150 恢复急停')
        self.assertEqual(bus.sent[0],(0x150,bytes.fromhex('0200000000000000')))

    def test_unconfirmed_mode_is_refused(self):
        bus=FakeBus(ctrl=0,enabled=True,mode_effect=0)
        with self.assertRaises(ret.Refused) as caught:self.recover(bus)
        self.assertIn('CAN 控制模式未确认',str(caught.exception))

    def test_foreign_source_and_unconfirmed_enable_are_refused(self):
        with self.assertRaises(ret.Refused):
            self.recover(FakeBus(foreign=True))
        bus=FakeBus(enabled=False,enable_effect=False)
        with self.assertRaises(ret.Refused) as caught:self.recover(bus)
        self.assertIn('使能未确认',str(caught.exception))
        self.assertEqual([can_id for can_id,_ in bus.sent],[0x471,0x471])


class FakeSession:
    instances=[]
    def __init__(self,port,directory,goals,raw_goal):
        self.port=port
        FakeSession.instances.append(self)
        self.goal=goals
        self.counts=Counter({cid:100 for cid in ret.CORE_FEEDBACK_CAN_IDS})
        self.limits={}
        self.gripper=.0001
        self.gripper_goal_opening_m=0.
        self.gripper_home_feedback_m=.0001
        self.angles=dict(goals)
        self.initial=None
        self.duration=None
        self.motion_ctrl_2_payload=b''
        self.last_target=None
        self.tx_count=Counter()
        self.sent=[]
        self.bus=SimpleNamespace(shutdown=lambda:None)
        self.log=io.StringIO()
    def drain(self,seconds):pass
    def check(self):pass
    def send(self,can_id,payload):
        self.sent.append((can_id,bytes(payload)))
        if can_id==0x472:
            self.limits[payload[0]]={'min_angle_deg':-180.,'max_angle_deg':180.,
                                     'max_joint_spd':300}
    def hold(self,angles,seconds,phase):self.last_target=dict(angles)
    def ramp(self,start,angles,phase):pass
    def home_gripper(self):self.gripper_home_feedback_m=self.gripper
    def settle(self,goal,attempts=3,gain=.8,tolerance=.15):return []


class ReturnTests(unittest.TestCase):
    def root(self):
        directory=tempfile.mkdtemp()
        root=Path(directory);(root/'config').mkdir();(root/'.offline/real17999').mkdir(parents=True)
        (root/'config/pi05_real_initial_pose_17999.json').write_text(json.dumps({
            'left':{'joints_deg':[0.]*6,'gripper_raw_m':-.00174},
            'right':{'joints_deg':[0.]*6,'gripper_raw_m':-.0011}}))
        return root

    def run_side(self,session,root,side='left',mode='inference',recover=None,ready=None):
        with patch.object(ret,'CanWriterLease',return_value=Mock()),\
             contextlib.redirect_stdout(io.StringIO()):
            return ret.return_side(side,mode,'T',root=root,session_factory=session,
                                   recover=recover or (lambda port:[]),
                                   ready=ready or (lambda port:None))

    def test_return_passes_and_records_ratio_and_gripper(self):
        root=self.root()
        result=self.run_side(FakeSession,root)
        self.assertTrue(result['passed'])
        self.assertEqual(result['joint_max_error_deg'],0.)
        self.assertEqual(result['joint_control_mode'],'high-follow')
        self.assertEqual(result['motion_ctrl_2_payload'],'010164ad00000000')
        saved=json.loads(next((root/'.offline/real17999').glob('return_inference_T_left/result.json')).read_text())
        self.assertTrue(saved['passed'])
        self.assertEqual(saved['gripper_home_mm'],.1)
        self.assertEqual(saved['feedback_limit_tolerance_deg'],.8)

    def test_gripper_deviation_is_a_warning_not_a_failure(self):
        class WideGripper(FakeSession):
            def __init__(self,*args,**kwargs):
                super().__init__(*args,**kwargs);self.gripper=.0004
        result=self.run_side(WideGripper,self.root())
        self.assertTrue(result['passed'])
        self.assertFalse(result['gripper_passed'])
        self.assertIn('warning',result)
        self.assertIn('夹爪警告',result['结论'])

    def test_joint_error_fails_the_side(self):
        class Drifted(FakeSession):
            def ramp(self,start,angles,phase):
                self.angles={j:angles[j]+(1.5 if j==5 else 0.) for j in angles}
        result=self.run_side(Drifted,self.root())
        self.assertFalse(result['passed'])
        self.assertIn('1.500',result['结论'])

    def test_mode_is_selected_once_before_the_targets(self):
        FakeSession.instances.clear()
        result=self.run_side(FakeSession,self.root())
        self.assertTrue(result['passed'])
        modes=[payload for can_id,payload in FakeSession.instances[-1].sent if can_id==0x151]
        self.assertEqual(modes,[bytes.fromhex('010164ad00000000')])

    def test_return_does_not_send_a_redundant_enable(self):
        FakeSession.instances.clear()
        result=self.run_side(FakeSession,self.root())
        self.assertTrue(result['passed'])
        sent=[can_id for can_id,_ in FakeSession.instances[-1].sent]
        self.assertNotIn(0x471,sent)

    def test_both_sides_are_attempted_even_if_one_fails(self):
        root=self.root()
        class LeftFails(FakeSession):
            def __init__(self,port,directory,goals,raw_goal):
                super().__init__(port,directory,goals,raw_goal)
                if port=='can_left':self.angles={j:goals[j]+1.5 for j in goals}
        with patch.object(ret,'CanWriterLease',return_value=Mock()),\
             contextlib.redirect_stdout(io.StringIO()):
            results=ret.run('inference',('left','right'),'T',root=root,
                            session_factory=LeftFails,recover=lambda port:[],
                            ready=lambda port:None)
        self.assertFalse(results['left']['passed'])
        self.assertTrue(results['right']['passed'])

    def test_settle_cancels_a_constant_static_error(self):
        with patch.object(ret.Session,'__init__',return_value=None):
            session=ret.ReturnSession('can_left',Path('/unused'),{j:0. for j in range(1,7)},-.00174)
        session.limits={j:{'min_angle_deg':-180.,'max_angle_deg':180.} for j in range(1,7)}
        session.peak_speed_deg_s=5.;session.duration=3.
        offset={j:(1.2 if j==5 else 0.) for j in range(1,7)}
        session.last_target={j:0. for j in range(1,7)}
        session.angles={j:-offset[j] for j in range(1,7)}
        def hold(cmd,seconds,phase):
            session.last_target=dict(cmd);session.angles={j:cmd[j]-offset[j] for j in cmd}
        def ramp(start,goal,phase):session.last_target=dict(goal)
        session.hold=hold;session.ramp=ramp
        corrections=session.settle({j:0. for j in range(1,7)})
        self.assertEqual(len(corrections),2)
        self.assertLess(abs(session.angles[5]),.15)
        self.assertLess(corrections[1]['max_error_before_deg'],corrections[0]['max_error_before_deg'])

    def test_home_gripper_frame_does_not_set_zero(self):
        with patch.object(ret.Session,'__init__',return_value=None),\
             patch.object(ret.ReturnSession,'check'),\
             patch.object(ret.ReturnSession,'drain'),\
             patch.object(ret,'GRIPPER_HOME_SECONDS',.03):
            session=ret.ReturnSession('can_left',Path('/unused'),{j:0. for j in range(1,7)},-.00174)
            session.gripper=.0004;session.send=Mock()
            session.home_gripper()
        frames=[call.args[1] for call in session.send.call_args_list if call.args[0]==0x159]
        self.assertTrue(frames)
        self.assertEqual(frames[0][:4],b'\x00'*4)
        self.assertEqual(int.from_bytes(frames[0][4:6],'big'),1000)
        self.assertEqual(frames[0][6:],bytes((1,0)))

    def test_return_takeover_reuses_last_command_without_outward_measurement_clamp(self):
        root=self.root()
        class OffsetSession(FakeSession):
            def __init__(self,*args):
                super().__init__(*args)
                self.angles[2]=100.
                self.angles[5]=65.4
                self.max_tracking_error_deg=max(3.,.5*ret.PEAK_SPEED_DEG_S)
                self.held=[]
            def hold(self,cmd,seconds,phase):
                super().hold(cmd,seconds,phase);self.held.append((dict(cmd),phase))
            def ramp(self,start,goal,phase):self.angles=dict(goal)
        takeover={j:0. for j in range(1,7)};takeover.update({2:99.,5:62.3})
        with patch.object(ret,'CanWriterLease',return_value=Mock()),\
             contextlib.redirect_stdout(io.StringIO()):
            result=ret.return_side('left','inference','ANCHOR',root=root,session_factory=OffsetSession,
                ready=lambda port:None,takeover_target_deg=takeover)
        self.assertTrue(result['passed'],result.get('error'))
        self.assertEqual(result['joint_control_mode'],'high-follow')
        self.assertEqual(result['peak_speed_deg_s'],15.)
        self.assertEqual(result['duration_s'],12.5)
        self.assertEqual(result['takeover_target_deg'],takeover)
        self.assertAlmostEqual(result['tracking_error_limits_deg'][5],7.5)
        self.assertEqual(FakeSession.instances[-1].held[0],(takeover,'原位接管'))

    def test_cannot_enable_or_send_when_can_writer_lease_is_unavailable(self):
        root=self.root();recover=Mock();lease=Mock()
        lease.acquire.side_effect=OSError('被其他控制会话占用')
        with patch.object(ret,'CanWriterLease',return_value=lease),\
             contextlib.redirect_stdout(io.StringIO()):
            result=ret.return_side('left','estop','LOCK',root=root,session_factory=FakeSession,
                                   recover=recover)
        self.assertFalse(result['passed'])
        recover.assert_not_called()

    def test_outside_feedback_start_is_clamped_inward_instead_of_refused(self):
        root=self.root()
        class OutsideSession(FakeSession):
            def __init__(self,*args):
                super().__init__(*args);self.angles[5]=70.265
                self.home_gripper=Mock();self.held=[]
            def hold(self,cmd,seconds,phase):
                super().hold(cmd,seconds,phase);self.held.append((dict(cmd),phase))
            def ramp(self,start,goal,phase):self.angles=dict(goal)
        result=self.run_side(OutsideSession,root)
        self.assertTrue(result['passed'],result.get('error'))
        self.assertAlmostEqual(result['start_limit_clamp_deg'][5],.265)
        self.assertAlmostEqual(result['takeover_target_deg'][5],70.)
        self.assertEqual(result['feedback_limit_tolerance_deg'],.8)
        arm=FakeSession.instances[-1]
        arm.home_gripper.assert_called_once_with()
        self.assertAlmostEqual(arm.held[0][0][5],70.)
        self.assertTrue(any(cid!=0x472 for cid,_ in arm.sent))

    def test_large_outside_start_widens_feedback_and_tracking_tolerance(self):
        root=self.root()
        class FarOutsideSession(FakeSession):
            def __init__(self,*args):
                super().__init__(*args);self.angles[5]=80.
                self.max_tracking_error_deg=7.5
            def ramp(self,start,goal,phase):self.angles=dict(goal)
        result=self.run_side(FarOutsideSession,root)
        self.assertTrue(result['passed'],result.get('error'))
        self.assertAlmostEqual(result['start_limit_clamp_deg'][5],10.)
        self.assertAlmostEqual(result['takeover_target_deg'][5],70.)
        self.assertAlmostEqual(result['feedback_limit_tolerance_deg'],10.)
        self.assertAlmostEqual(result['tracking_error_limits_deg'][5],10.2)

    def test_joint5_takeover_accepts_observed_bias_but_refuses_above_five_degrees(self):
        class BiasedSession(FakeSession):
            def __init__(self,*args):
                super().__init__(*args);self.angles[5]=65.;self.max_tracking_error_deg=7.5
            def ramp(self,start,goal,phase):self.angles=dict(goal)
        for difference,accepted in ((4.265,True),(5.,True),(5.001,False)):
            with self.subTest(difference=difference):
                root=self.root();takeover={j:0. for j in range(1,7)};takeover[5]=65.-difference
                with patch.object(ret,'CanWriterLease',return_value=Mock()),\
                     contextlib.redirect_stdout(io.StringIO()):
                    result=ret.return_side('left','inference','BIAS',root=root,session_factory=BiasedSession,
                        ready=lambda port:None,takeover_target_deg=takeover)
                self.assertEqual(result['passed'],accepted,result.get('error'))
                if not accepted:self.assertIn('超过 5°',result['error'])


if __name__=='__main__':unittest.main()
