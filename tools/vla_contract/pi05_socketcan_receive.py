"""SocketCAN非阻塞接收：复用python-can原解码器，省去逐帧select系统调用。"""
import errno
import socket

import can


class _NonblockingSocket:
    def __init__(self,sock):self.socket=sock

    def recvmsg(self,size,ancillary_size):
        return self.socket.recvmsg(size,ancillary_size,socket.MSG_DONTWAIT)

    def recv(self,size):
        return self.socket.recv(size,socket.MSG_DONTWAIT)

    def recvfrom(self,size):
        return self.socket.recvfrom(size,socket.MSG_DONTWAIT)

    def fileno(self):return self.socket.fileno()


class SocketcanNonblockingReader:
    def __init__(self,sock,channel):
        from can.interfaces.socketcan.socketcan import capture_message
        self.socket=_NonblockingSocket(sock)
        self.channel=channel
        self.capture_message=capture_message

    @classmethod
    def from_bus(cls,bus):
        from can.interfaces.socketcan.socketcan import SocketcanBus
        if not isinstance(bus,SocketcanBus) or bus.filters not in (None,[]):return None
        return cls(bus.socket,bus.channel)

    def receive(self):
        try:message=self.capture_message(self.socket,get_channel=self.channel=='')
        except can.CanError as error:
            # 4.x公开error_code，3.x只保留原OSError的异常上下文。
            code=getattr(error,'error_code',None)
            if code is None:code=getattr(error.__context__,'errno',None)
            if code in (errno.EAGAIN,errno.EWOULDBLOCK):return None
            raise
        if message is not None and not message.channel and self.channel:message.channel=self.channel
        return message
