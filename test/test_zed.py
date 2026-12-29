import time, threading, json, urllib.request, sys, pathlib
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]/"simulate"))
import zed_bridge as z
import ntrip_rover as n

def gga(quality):
    text=f"GNGGA,120003.12,2234.500000,N,12020.500000,E,{quality},21,0.7,12.345,M,18.100,M,1.1,0001"
    crc=0
    for b in text.encode(): crc ^= b
    return f"${text}*{crc:02X}\r\n".encode()

class Stream:
    def __init__(self):
        self.parts=[b'junk'+gga(4)[:7],gga(4)[7:]+gga(5)+gga(0)+gga(1).replace(b'GNGGA,1',b'GNGGA,0')]
        self.writes=[]
    def __enter__(self):return self
    def __exit__(self,*a):pass
    @property
    def in_waiting(self):return 1
    def read(self,n):
        if self.parts:return self.parts.pop(0)
        time.sleep(.01)
        return b''
    def write(self,b):
        self.writes.append(b)
        return len(b)

assert n.crc24q(b'123456789')==0xcde703
device=Stream()
gps=z.Receiver()
t=threading.Thread(target=gps.read,args=(device,),daemon=True)
t.start()
for _ in range(100):
    if gps.invalid:break
    time.sleep(.01)
gps.halt.set()
t.join(1)
report=gps.status(0)
assert report['invalid']==1,report
rows=report['rows']
assert [p['fix'] for p in rows]==[4,5,0]
assert rows[2]['lat_deg'] is None
assert abs(rows[0]['lat_deg']-22.575)<1e-7
assert abs(rows[0]['ellipsoid_m']-30.445)<1e-6
packet=bytes.fromhex('d300043ed00001')
packet+=n.crc24q(packet).to_bytes(3,'big')
class Caster:
    def __init__(self):
        self.data=[b'IC',b'Y 200 OK\r\n'+packet[:-1]+bytes([packet[-1]^1])+packet[:4],packet[4:],b'']
        self.requests=[]
    def sendall(self,b):self.requests.append(b)
    def settimeout(self,n):pass
    def recv(self,n):return self.data.pop(0)
r=n.Rover()
r.enabled.set()
r.lease=time.monotonic()
r.gga=(r.lease,gga(1))
caster=Caster()
try:r.session(caster,device,b'test:mock',threading.Event())
except ConnectionError:pass
assert device.writes==[packet]
assert caster.requests[1]==gga(1)
assert b'/MOAPRS0' in caster.requests[0]
z.gps=gps
with z.ThreadingHTTPServer(('127.0.0.1',0),z.Handler) as server:
    threading.Thread(target=server.serve_forever,daemon=True).start()
    base='http://127.0.0.1:'+str(server.server_port)
    def get(path):
        return urllib.request.urlopen(base+path,timeout=3).read()
    assert b'ZED-F9P' in get('/ExperimentCSV.html')
    assert len(json.loads(get('/gps?1'))['rows'])==2
    for path in ['/.ntrip.dpapi','/ntrip_credentials.py']:
        try:get(path);assert False
        except urllib.error.HTTPError as ex:assert ex.code==404
    server.shutdown()
print('PASS: GGA, fragmented input, no fix, checksum, NTRIP mock, CRC24Q, RTCM output, HTTP loopback')
