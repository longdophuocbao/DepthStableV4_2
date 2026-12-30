"""Local ZED-F9P UBX and GGA bridge. Start this script, then use ExperimentCSV.html."""
import argparse
import collections
import functools
import json
import math
import operator
import pathlib
import re
import threading
import time
import webbrowser
import os
import subprocess
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit
import serial
from field_store import archive
from ubx_stream import packets,Epochs,gga_from_pvt
from ntrip_rover import Rover
from serial.tools.list_ports import comports

PAGE = pathlib.Path(__file__).with_name("ExperimentCSV.html")


def number(s):
    if not s:
        return None
    v = float(s)
    if not math.isfinite(v):
        raise ValueError
    return v


def coordinate(s, h, hemispheres, limit):
    value = float(s)
    deg, minute = divmod(value, 100)
    v = deg + minute / 60
    if h not in tuple(hemispheres) or not 0 <= minute < 60 or not 0 <= v <= limit:
        raise ValueError
    return v if h == hemispheres[0] else -v


def parse_gga(line, ms):
    body, check = line.strip()[1:].split(b"*")
    if len(check) != 2 or functools.reduce(operator.xor, body, 0) != int(check, 16):
        raise ValueError
    f = body.decode("ascii").split(",")
    if not re.fullmatch(r"[A-Z]{2}GGA", f[0]) or len(f) < 13:
        raise ValueError
    utc = f[1]
    if utc and not re.fullmatch(r"[0-9]{6}(?:[.][0-9]+)?", utc):
        raise ValueError
    q = int(f[6] or 0)
    if q not in range(9):
        raise ValueError
    lat = lon = alt = geoid = None
    if q in (1, 2, 4, 5):
        lat = coordinate(f[2], f[3], "NS", 90)
        lon = coordinate(f[4], f[5], "EW", 180)
        alt = number(f[9]) if f[10] == "M" else None
        geoid = number(f[11]) if f[12] == "M" else None
    return dict(gnss_rx_ms=ms, utc_hhmmss=utc, fix=q, satellites=int(f[7] or 0),
                hdop=number(f[8]), lat_deg=lat, lon_deg=lon, altitude_msl_m=alt,
                geoid_m=geoid, ellipsoid_m=alt+geoid if None not in (alt, geoid) else None,
                correction_age_s=number(f[13]) if len(f)>13 else None)


def devices():
    return {p.device: ('u-blox GNSS · '+p.description if (p.vid,p.pid)==(0x1546,0x01a9)
                       else p.description) for p in comports()}


class Receiver:
    def __init__(self):
        self.lock = threading.Lock()
        self.jobs = threading.Lock()
        self.worker = None
        self.halt = threading.Event()
        self.rover = Rover()
        self.port = ""
        self.error = ""
        self.seq = self.invalid = 0
        self.rows = collections.deque(maxlen=12000)

    def change(self, device, baud=460800):
        with self.jobs:
            if device and (device not in devices() or baud not in (38400, 9600, 115200, 230400, 460800)):
                raise ValueError
            if self.worker:
                self.rover.disable()
                self.halt.set()
                self.worker.join(2)
                if self.worker.is_alive():
                    raise ValueError
            self.port = self.error = ""
            if not device:
                return
            stream = serial.Serial(device, baud, timeout=.04, write_timeout=1)
            self.rover = Rover()
            self.halt.clear()
            with self.lock:
                self.rows.clear()
                self.invalid = 0
                self.port = device
            self.worker = threading.Thread(target=self.read, args=(stream,), daemon=True)
            self.worker.start()

    def read(self, stream):
        rover, done = self.rover, threading.Event()
        threading.Thread(target=rover.run, args=(stream, done), daemon=True).start()
        buf = bytearray()
        epochs=Epochs()
        def publish(row,gga=None):
            if row is None:return
            if gga is None:gga=gga_from_pvt(row)
            rover.gga=(time.monotonic(),gga) if gga else None
            row.update(rtcm_bytes=rover.total,rtcm_age_s=rover.status()["age"])
            with self.lock:
                self.seq+=1
                sample=dict(gnss_id=self.seq,**row)
                self.rows.append(sample)
            archive.input("row",sample)
        try:
            with stream:
                while not self.halt.is_set():
                    block = stream.read(max(1, min(8192, stream.in_waiting)))
                    if not block:
                        publish(epochs.flush(time.time_ns()//1000000))
                        continue
                    archive.input("GNSS/receiver.bin",block)
                    buf.extend(block)
                    for line in packets(buf):
                        ms=time.time_ns()//1000000
                        if line.startswith(b"\xb5\x62"):
                            archive.input("ubx",line)
                            for row in epochs.ingest(line,ms):publish(row)
                        else:
                            if not re.match(rb"^\$[A-Z]{2}GGA,", line):continue
                            try:
                                row=parse_gga(line,ms)
                            except (ValueError,UnicodeError,OverflowError):
                                self.invalid+=1
                                continue
                            row.update(source="GGA",gnss_valid=int(row["lat_deg"] is not None))
                            publish(row,line.strip()+b"\r\n" if row["gnss_valid"] else b'')
                    publish(epochs.flush(time.time_ns()//1000000))
                publish(epochs.flush(0,True))
        except (OSError, serial.SerialException):
            self.error = "Mất cổng GNSS. Kiểm tra cáp và kết nối lại."
        finally:
            done.set()
            rover.disable()
            self.port = ""

    def status(self, since):
        with self.lock:
            rows = []
            for row in reversed(self.rows):
                if row["gnss_id"] <= since:
                    break
                rows.append(row)
            self.rover.lease = time.monotonic()
            return dict(ntrip=self.rover.status(), port=self.port, error=self.error, invalid=self.invalid, seq=self.seq,
                        rows=rows[::-1] if since >= 0 else rows[:1])


gps = Receiver()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def handle_request(self):
        host = f"127.0.0.1:{self.server.server_port}"
        if self.headers.get("Host") != host or self.headers.get("Origin", "http://"+host) != "http://"+host:
            return self.send_error(403)
        url = urlsplit(self.path)
        mime = "application/json"
        try:
            if self.command == "POST":
                if url.path not in ("/receiver","/ntrip","/store") or self.headers.get("X-Experiment") != "1":
                    return self.send_error(403)
                n = int(self.headers["Content-Length"])
                if not 0 < n <= (200000 if url.path=="/store" else 512):
                    raise ValueError
                body=self.rfile.read(n)
                if url.path=="/store":
                    if url.query=="batch":
                        data=archive.request("batch",dict(token=self.headers.get("X-Session")),body)
                    else:data=archive.request(url.query,json.loads(body))
                else:
                    cfg=json.loads(body)
                if url.path=="/store":pass
                elif url.path == "/ntrip":
                    if cfg["enable"] is True:
                        if not gps.port or not gps.rover.gga or time.monotonic()-gps.rover.gga[0]>3:
                            raise ValueError
                        gps.rover.lease = time.monotonic()
                        gps.rover.enabled.set()
                    else:
                        gps.rover.disable()
                else:
                    gps.change(cfg["port"], int(cfg["baud"]))
                if url.path!="/store":data = gps.status(-1)
            elif url.path in ("/", "/ExperimentCSV.html"):
                mime = "text/html; charset=utf-8"
                data = PAGE.read_bytes()
            elif url.path == "/ports":
                data = devices()
            elif url.path == "/gps":
                data = gps.status(int(url.query or "-1"))
            else:
                return self.send_error(404)
        except (KeyError, ValueError, TypeError, OSError, serial.SerialException):
            return self.send_error(400)
        if not isinstance(data, bytes):
            data = json.dumps(data, allow_nan=False).encode()
        self.send_response(200)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.end_headers()
        self.wfile.write(data)

    do_GET = do_POST = handle_request


def open_page(link):
    for folder, app in (("ProgramFiles", "Google/Chrome/Application/chrome.exe"),
                        ("ProgramFiles(x86)", "Microsoft/Edge/Application/msedge.exe")):
        exe = pathlib.Path(os.environ.get(folder, ".")) / app
        if exe.is_file() and exe.is_absolute():
            subprocess.Popen([str(exe), link])
            return
    webbrowser.open(link)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    link = "http://127.0.0.1:8766/ExperimentCSV.html"
    try:
        instance = ThreadingHTTPServer(("127.0.0.1", 8766), Handler)
    except OSError:
        with urllib.request.urlopen(link, timeout=2) as response:
            if response.read() != PAGE.read_bytes():
                raise
        if not args.no_browser:
            open_page(link)
        raise SystemExit
    threading.Thread(target=archive.watch,daemon=True).start()
    with instance as server:
        print(link, flush=True)
        if not args.no_browser:
            open_page(link)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            gps.change("")
            with archive.lock:
                if archive.active:archive.finish("server_shutdown")
