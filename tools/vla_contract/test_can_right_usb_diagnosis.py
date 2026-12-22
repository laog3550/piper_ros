"""验证诊断只筛选目标USB事件，接收路径不向对端发送任何数据。"""
import socket
import struct
import tempfile
import unittest
from pathlib import Path
from diagnose_can_right_usb import usb_event,summarize_usb,verify_identity,receive_frames


class CanRightUsbDiagnosisTests(unittest.TestCase):
    def test_only_selected_device_is_counted(self):
        row='aabb 1234 C Bi:1:018:1 0 24 = aabbccdd'
        event=usb_event(row,1,18)
        self.assertEqual(event['bytes'],24)
        self.assertIsNone(usb_event(row,1,10))
        self.assertIsNone(usb_event('invalid',1,18))
        self.assertIsNone(usb_event('aabb 1234 C Bi:2:018:1 0 24',1,18))

    def test_cancellation_is_not_reported_as_protocol_failure(self):
        summary=summarize_usb({('S','B','i','-115',0):60,('C','B','i','-2',0):60,
                               ('C','B','i','0',24):3,('C','C','o','0',8):2})
        self.assertEqual(summary['bulk_in_submitted'],60)
        self.assertEqual(summary['bulk_in_completed_with_payload'],3)
        self.assertEqual(summary.get('bulk_in_unexpected_errors',0),0)
        self.assertEqual(summarize_usb({('C','B','i','-71',0):1})['bulk_in_unexpected_errors'],1)

    def test_wrong_adapter_is_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);device=root/'1-4:1.0';device.mkdir();(root/'serial').write_text('wrong')
            with self.assertRaises(RuntimeError):verify_identity(device)

    def test_receive_does_not_transmit_to_peer(self):
        receiver,peer=socket.socketpair(type=socket.SOCK_DGRAM)
        try:
            receiver.settimeout(.005);peer.setblocking(False)
            peer.send(struct.pack('=IB3x8s',0x2A1,8,b'\0'*8))
            peer.send(struct.pack('=IB3x8s',0x261,8,b'\0'*8))
            self.assertEqual(receive_frames(receiver,.02),{'0x2A1':1,'0x261':1})
            with self.assertRaises(BlockingIOError):peer.recv(72)
        finally:
            receiver.close();peer.close()


if __name__=='__main__':unittest.main()
