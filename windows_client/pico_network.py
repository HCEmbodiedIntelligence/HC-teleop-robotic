"""Receive workstation discovery with the IPv4 ingress interface on Windows and Linux."""
import ctypes
import ipaddress
import os
import socket
import struct
import uuid



def headset_interface(peer, index, pin=None):
    """Only accept unicast PICO addresses on the subnet of the receiving adapter."""
    import ifaddr

    ip = ipaddress.IPv4Address(peer)
    if not index or ip.is_unspecified or ip.is_multicast or ip == ipaddress.IPv4Address("255.255.255.255"):
        return None
    for adapter in ifaddr.get_adapters():
        if adapter.index != index:
            continue
        for address in adapter.ips:
            if not address.is_IPv4 or not address.network_prefix:
                continue
            local = ipaddress.IPv4Interface((address.ip, address.network_prefix))
            if pin and str(local.ip) != pin:
                continue
            if local.ip.is_loopback and not pin:
                continue
            if ip in local.network and ip not in (local.ip, local.network.network_address, local.network.broadcast_address):
                return str(local.ip)
    return None


class InterfaceDatagrams:
    """IPv4 packet-info is needed for broadcasts on multihomed Windows workstations."""
    def __init__(self, sock):
        self.sock = sock
        if os.name == "nt":
            self._windows_reader(sock)
        else:
            sock.setsockopt(socket.IPPROTO_IP, getattr(socket, "IP_PKTINFO", 8), 1)

    def receive(self):
        if os.name == "nt":
            return self.read_windows()
        data, control, _, sender = self.sock.recvmsg(65535, socket.CMSG_SPACE(12))
        for level, kind, info in control:
            if level == socket.IPPROTO_IP and kind == getattr(socket, "IP_PKTINFO", 8):
                index, _, destination = struct.unpack("=I4s4s", info[:12])
                return data, sender, index, socket.inet_ntoa(destination)
        return data, sender, 0, ""

    def reply(self, data, sender, index, local):
        if os.name == "nt":
            # IP_UNICAST_IF takes an IPv4 interface index in network byte order.
            self.sock.setsockopt(socket.IPPROTO_IP, 31, struct.pack("!I", index))
            self.sock.sendto(data, sender)
        else:
            info = struct.pack("=I4s4s", index, socket.inet_aton(local), bytes(4))
            self.sock.sendmsg([data], [(socket.IPPROTO_IP, getattr(socket, "IP_PKTINFO", 8), info)], 0, sender)

    def _windows_reader(self, sock):
        # Python on Windows does not expose recvmsg. Resolve Winsock's WSARecvMsg
        # for this socket provider and retain its buffers for the UDP receive loop.
        from ctypes import POINTER, Structure, byref, c_char, c_int, c_size_t, c_uint32, c_void_p, sizeof
        class Buffer(Structure):
            _fields_ = [("length", c_uint32), ("data", c_void_p)]
        class Message(Structure):
            _fields_ = [("sender", c_void_p), ("sender_size", c_int), ("buffers", POINTER(Buffer)),
                        ("count", c_uint32), ("control", Buffer), ("flags", c_uint32)]
        class ControlHeader(Structure):
            _fields_ = [("length", c_size_t), ("level", c_int), ("kind", c_int)]

        ws = ctypes.WinDLL("ws2_32")
        sock.setsockopt(socket.IPPROTO_IP, 19, 1)  # IP_PKTINFO
        guid = ctypes.create_string_buffer(uuid.UUID("f689d7c8-6f1f-436b-8a53-e54fe351c322").bytes_le, 16)
        addr, count = c_void_p(), c_uint32()
        handle = c_size_t(sock.fileno())
        if ws.WSAIoctl(handle, c_uint32(0xc8000006), byref(guid), sizeof(guid), byref(addr),
                       sizeof(addr), byref(count), None, None) != 0:
            raise ctypes.WinError(ws.WSAGetLastError())
        recv = ctypes.WINFUNCTYPE(c_int, c_size_t, POINTER(Message), POINTER(c_uint32), c_void_p, c_void_p)(addr.value)
        data, sender, control = (c_char * 65535)(), (c_char * 16)(), (c_char * 128)()
        payload = Buffer(sizeof(data), ctypes.addressof(data))
        msg = Message(ctypes.addressof(sender), sizeof(sender), ctypes.pointer(payload), 1,
                      Buffer(sizeof(control), ctypes.addressof(control)), 0)

        def read():
            msg.sender_size, msg.control.length, msg.flags = sizeof(sender), sizeof(control), 0
            if recv(handle, byref(msg), byref(count), None, None) != 0:
                raise ctypes.WinError(ws.WSAGetLastError())
            remote = socket.inet_ntoa(sender.raw[4:8]), struct.unpack("!H", sender.raw[2:4])[0]
            index, dest = 0, ""
            if msg.control.length >= sizeof(ControlHeader) + 8:
                header = ControlHeader.from_buffer(control)
                if header.level == socket.IPPROTO_IP and header.kind == 19:
                    raw, index = struct.unpack_from("=4sI", control, sizeof(ControlHeader))
                    dest = socket.inet_ntoa(raw)
            return data.raw[:count.value], remote, index, dest

        self.read_windows = read
