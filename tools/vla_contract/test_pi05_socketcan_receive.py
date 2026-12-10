"""验证快速接收保留原始帧、时间戳、空队列与故障语义，不连接硬件。"""
import errno
import socket
import struct
import unittest
from unittest.mock import Mock,patch

import can
from can.interfaces.socketcan import socketcan as backend
from pi05_socketcan_receive import SocketcanNonblockingReader


class SocketcanReceiveTests(unittest.TestCase):
    def test_payload_timestamp_and_flags_are_decoded_by_original_backend(self):
        for flags in ({},{'is_error_frame':True},{'is_remote_frame':True},{'is_extended_id':True}):
            with self.subTest(flags=flags):
                values={'arbitration_id':0x2A5,'data':bytes(range(8)),'is_extended_id':False,**flags}
                source=can.Message(**values)
                raw=backend.build_can_frame(source)
                constants=getattr(backend,'constants',backend)
                modern=hasattr(backend,'RECEIVED_TIMESTAMP_STRUCT')
                sock=Mock();sock.recv.return_value=raw;sock.fileno.return_value=123
                if modern:
                    ancillary=[(socket.SOL_SOCKET,constants.SO_TIMESTAMPNS,backend.RECEIVED_TIMESTAMP_STRUCT.pack(100,123456000))]
                    sock.recvmsg.return_value=(raw,ancillary,0,('can_right',))
                    actual=SocketcanNonblockingReader(sock,'can_right').receive()
                else:
                    with patch.object(backend.fcntl,'ioctl',return_value=struct.pack('@LL',100,123456)):
                        actual=SocketcanNonblockingReader(sock,'can_right').receive()
                self.assertEqual(actual.arbitration_id,source.arbitration_id)
                self.assertEqual(actual.data,source.data)
                self.assertAlmostEqual(actual.timestamp,100.123456)
                self.assertEqual(actual.channel,'can_right')
                for name in ['is_error_frame','is_remote_frame','is_extended_id']:
                    self.assertEqual(getattr(actual,name),getattr(source,name))
                if modern:sock.recvmsg.assert_called_once_with(constants.CANFD_MTU,backend.RECEIVED_ANCILLARY_BUFFER_SIZE,socket.MSG_DONTWAIT)
                else:sock.recv.assert_called_once_with(constants.CANFD_MTU,socket.MSG_DONTWAIT)

    def test_only_empty_queue_becomes_no_frame(self):
        for code in [errno.EAGAIN,errno.EWOULDBLOCK]:
            sock=Mock();sock.recvmsg.side_effect=BlockingIOError(code,'empty');sock.recv.side_effect=BlockingIOError(code,'empty')
            self.assertIsNone(SocketcanNonblockingReader(sock,'can_left').receive())
        sock=Mock();sock.recvmsg.side_effect=OSError(errno.ENETDOWN,'interface down');sock.recv.side_effect=OSError(errno.ENETDOWN,'interface down')
        with self.assertRaises(can.CanError) as result:SocketcanNonblockingReader(sock,'can_left').receive()
        code=getattr(result.exception,'error_code',None)
        if code is None:code=result.exception.__context__.errno
        self.assertEqual(code,errno.ENETDOWN)

    def test_other_backends_remain_on_normal_receive(self):
        self.assertIsNone(SocketcanNonblockingReader.from_bus(Mock()))


if __name__=='__main__':unittest.main()
