"""ZED-F9P USB only. No writes unless --apply or --restore is specified."""
import argparse
import json
from pathlib import Path
import struct
import time
import serial
from serial.tools.list_ports import comports
from ubx_stream import packets

KEYS = dict(PVT=0x20910009, HP=0x20910036, DOP=0x2091003B,
            RAWX=0x209102A7, SFRBX=0x20910234, RTCM_IN=0x10770004,
            RTCM_STATUS=0x2091026B, MEAS=0x30210001, NAV=0x30210002)
TARGET = dict(RAWX=1, SFRBX=1, NAV=2, DOP=5)
LAYERS = ('RAM','BBR','Flash')

def packet(mid, payload=b''):
    msg = mid + struct.pack('<H',len(payload)) + payload
    a=b=0
    for x in msg:
        a=(a+x)&255
        b=(b+a)&255
    return b'\xb5\x62'+msg+bytes((a,b))

def exchange(s,mid,payload=b'',ack=False):
    buf=bytearray()
    s.write(packet(mid,payload))
    end=time.monotonic()+2
    while time.monotonic()<end:
        buf.extend(s.read(max(1,min(16384,s.in_waiting))))
        for msg in packets(buf):
            if msg[2]==5 and msg[6:8]==mid:
                if msg[3]==0:return None
                if ack:return True
            if not ack and msg[2:4]==mid:return msg[6:-2]
    raise TimeoutError('No UBX response: '+mid.hex())

def get(s,layer,name):
    k=struct.pack('<I',KEYS[name])
    reply=exchange(s,b'\x06\x8b',bytes((0,layer,0,0))+k)
    if reply is None or len(reply)==4:return None
    if reply[1]!=layer or reply[4:8]!=k:raise ValueError('VALGET mismatch')
    return int.from_bytes(reply[8:],'little')

def update(s,layer,values):
    for delete in (False,True):
        body=b''
        for name,v in values.items():
            if (v is None)==delete:
                body+=struct.pack('<I',KEYS[name])+(b'' if delete else int(v).to_bytes(2 if name in ('NAV','MEAS') else 1,'little'))
        if body:
            if delete and layer==0:raise ValueError('Cannot remove RAM value')
            mid=b'\x06\x8c' if delete else b'\x06\x8a'
            if not exchange(s,mid,bytes((0,1<<layer,0,0))+body,True):
                raise RuntimeError('Configuration rejected: '+LAYERS[layer])
    for k,v in values.items():
        if get(s,layer,k)!=v:raise RuntimeError('Readback failed: '+k)

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('port')
    mode=ap.add_mutually_exclusive_group()
    mode.add_argument('--apply',action='store_true')
    mode.add_argument('--restore',type=Path)
    args=ap.parse_args()
    if not any(p.device==args.port and (p.vid,p.pid)==(0x1546,0x01a9) for p in comports()):
        raise SystemExit('Expected native u-blox USB')
    with serial.Serial(args.port,460800,timeout=.05,write_timeout=1) as s:
        ver=exchange(s,b'\x0a\x04') or b''
        print(ver.replace(b'\0',b' ').split())
        if b'ZED-F9P' not in ver:raise SystemExit('Unexpected receiver')
        before={label:{k:get(s,i,k) for k in (KEYS if i==0 else TARGET)}
                for i,label in enumerate(LAYERS)}
        print(before)
        if not (args.apply or args.restore):return
        desired=json.loads(args.restore.read_text()) if args.restore else None
        if not desired and (before['RAM']['MEAS']!=100 or before['RAM']['PVT']!=1 or
                            before['RAM']['HP']!=1 or before['RAM']['RTCM_IN']!=1):
            raise ValueError('Expected 100 ms measurement, PVT/HP every solution and RTCM input')
        plan={}
        for i,label in enumerate(LAYERS):
            changes={k:(desired[label][k] if desired else v) for k,v in TARGET.items()
                     if desired is None or k in desired[label]}
            plan[i]={k:v for k,v in changes.items() if before[label][k]!=v}
        if not any(plan.values()):return print('Already configured')
        if any(before['RAM'][k] is None for k in TARGET):raise RuntimeError('Unsupported key')
        folder=Path(__file__).resolve().parents[1]/'Trials'/'ReceiverBackup'
        folder.mkdir(parents=True,exist_ok=True)
        backup=folder/f'F9P_{time.time_ns()}.json'
        backup.write_text(json.dumps(before,indent=2))
        print('Backup:',backup)
        for layer in (0,1,2):
            if plan[layer]:update(s,layer,plan[layer])
            print('Verified',LAYERS[layer])
if __name__=='__main__':main()
