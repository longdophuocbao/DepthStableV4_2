import struct
from test_field import ubx
from ubx_stream import Epochs, gga_from_pvt, high_precision, packets
from zed_config import packet
from zed_bridge import parse_gga


def hp(tow, bad=0):
    return packet(bytes([1,20]), struct.pack('<BBBBI4i4b2I',0,0,0,bad,tow,
        1203000000,226000000,14000,12000,-17,63,8,-7,124,159))


for reverse in (False,True):
    decoder=Epochs()
    data=[ubx(0),hp(10000)]
    if reverse:data.reverse()
    rows=[]
    for b in packets(bytearray(b''.join(data))):
        rows.extend(decoder.ingest(b,10))
    assert len(rows)==1
    r=rows[0]
    assert r['source']=='PVT+HP' and r['fix']==4
    assert r['lat_deg']==22.600000063 and r['lon_deg']==120.299999983
    assert r['gnss_hacc_mm']==12.4 and r['gnss_vacc_mm']==15.9
    assert r['altitude_msl_m']==11.9993 and r['ellipsoid_m']==14.0008
    r['lat_deg']*=-1
    r['lon_deg']*=-1
    line=gga_from_pvt(r)
    g=parse_gga(line,10)
    assert g['fix']==4 and g['satellites']==22
    assert abs(g['lat_deg']-r['lat_deg'])<1e-8 and abs(g['lon_deg']-r['lon_deg'])<1e-8
    r['gnss_valid']=0
    assert gga_from_pvt(r) is None
assert not high_precision(hp(10000,1))
decoder=Epochs()
assert not decoder.ingest(ubx(0),0)
assert not decoder.ingest(hp(10100),1)
assert decoder.flush(70)['source']=='PVT'
assert decoder.ingest(ubx(10),75)[0]['source']=='PVT+HP'
print('PASS: HP signed units, epoch matching, fallback, no fix, GGA checksum and hemispheres')
