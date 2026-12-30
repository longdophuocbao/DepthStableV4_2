"""Opt-in NTRIP v1 rover client. Only validated RTCM3 frames go to GNSS."""
import base64
import socket
import threading
import time
import ntrip_credentials
from field_store import archive

HOST, PORT, MOUNT = "140.110.166.151", 2101, "MOAPRS0"


def crc24q(data):
    crc = 0
    for byte in data:
        crc ^= byte << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864CFB
    return crc


def frames(buf):
    while len(buf) >= 3:
        start = buf.find(b"\xd3")
        if start < 0:
            buf.clear()
            return
        del buf[:start]
        if len(buf) < 3:
            return
        if buf[1] & 252:
            del buf[0]
            continue
        size = ((buf[1] & 3) << 8) + buf[2] + 6
        if len(buf) < size:
            return
        if size < 8 or crc24q(buf[:size-3]) != int.from_bytes(buf[size-3:size], "big"):
            del buf[0]
            continue
        yield bytes(buf[:size])
        del buf[:size]


class Rover:
    def __init__(self):
        self.enabled = threading.Event()
        self.gga = None
        self.state = "Tắt"
        self.total = self.last = 0
        self.lease = 0
        self.sock = None

    def disable(self):
        self.enabled.clear()
        s = self.sock
        if s:
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        self.state = "Tắt"

    def status(self):
        gga=self.gga
        return dict(on=self.enabled.is_set(),ready=bool(gga and time.monotonic()-gga[0]<3),state=self.state,bytes=self.total,
                    age=round(time.monotonic()-self.last, 1) if self.last else None)

    def run(self, stream, done):
        while not done.is_set():
            if not self.enabled.wait(.2):
                continue
            if time.monotonic()-self.lease > 30:
                self.disable()
                continue
            if not self.gga or time.monotonic()-self.gga[0] > 3:
                self.state = "Chờ GGA có vị trí"
                done.wait(.3)
                continue
            try:
                credentials = ntrip_credentials.load()
            except OSError:
                self.disable()
                self.state = "Cần nhập lại tài khoản Windows"
                continue
            try:
                self.state = "Đang kết nối"
                with socket.create_connection((HOST, PORT), timeout=5) as sock:
                    self.sock = sock
                    if self.enabled.is_set() and not done.is_set():
                        self.session(sock, stream, credentials, done)
            except PermissionError:
                self.disable()
                self.state = "Caster từ chối · kiểm tra tài khoản / mountpoint"
            except OSError:
                if self.enabled.is_set() and not done.is_set():
                    self.state = "Mất luồng · thử lại sau 5 s"
                    for _ in range(25):
                        if done.wait(.2) or not self.enabled.is_set():
                            break
            finally:
                self.sock = None

    def session(self, sock, stream, credentials, done):
        token = base64.b64encode(credentials)
        sock.sendall(f"GET /{MOUNT} HTTP/1.0\r\nHost: {HOST}:{PORT}\r\nUser-Agent: NTRIP DepthStable/4.4\r\nAuthorization: Basic ".encode()
                     + token + b"\r\nConnection: close\r\n\r\n")
        buf = bytearray()
        while b"\n" not in buf:
            packet = sock.recv(2048)
            if not packet or len(buf)>4096:
                raise ConnectionError
            buf.extend(packet)
        line, _, buf = buf.partition(b"\n")
        if not line.startswith((b"ICY 200 ", b"HTTP/1.0 200 ", b"HTTP/1.1 200 ")):
            raise PermissionError
        self.state = "Chờ RTCM3"
        sock.settimeout(1)
        sent = 0
        last_data = time.monotonic()
        received = False
        while self.enabled.is_set() and not done.is_set():
            now = time.monotonic()
            if now-self.lease>30:
                self.disable()
                return
            if now-last_data>(6 if received else 15):
                raise TimeoutError
            position = self.gga
            if position and now-position[0]<3 and now-sent>=10:
                sock.sendall(position[1])
                sent = now
            for frame in frames(buf):
                if not self.enabled.is_set() or done.is_set():
                    return
                if stream.write(frame) != len(frame):
                    raise OSError
                archive.input("GNSS/corrections.rtcm3",frame)
                self.total += len(frame)
                self.state = "Đang chuyển RTCM3"
                received=True
                last_data = self.last = time.monotonic()
            try:
                packet = sock.recv(8192)
            except socket.timeout:
                continue
            if not packet:
                raise ConnectionError
            buf.extend(packet)
