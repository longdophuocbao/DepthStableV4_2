"""Split a mixed NMEA/UBX stream without interpreting embedded CR/LF as delimiters."""
import struct

def packets(buf):
    while buf:
        if buf[0]==36:
            end=buf.find(b'\n')
            if end<0 and len(buf)<512:return
            if 0<end<512 and buf.find(b'\xb5\x62',1,end)<0:
                line=bytes(buf[:end+1])
                del buf[:end+1]
                yield line[line.rfind(b'$'):]
                continue
        elif buf[0]==181:
            if len(buf)<6:return
            if buf[1]==98:
                size=8+int.from_bytes(buf[4:6],'little')
                if size<=16384:
                    if len(buf)<size:return
                    a=b=0
                    for val in buf[2:size-2]:
                        a=(a+val)&255
                        b=(b+a)&255
                    if buf[size-2:size]==bytes([a,b]):
                        yield bytes(buf[:size])
                        del buf[:size]
                        continue
        del buf[0]

def pvt(frame,ms):
    if frame[2:4]!=b'\x01\x07' or len(frame)!=100:return None
    b=frame[6:-2]
    tow,year,month,day,h,m,s,valid=struct.unpack_from('<IH6B',b)
    fix,flags,_,sv=struct.unpack_from('4B',b,20)
    good=bool(flags&1 and fix in (2,3,4) and not b[78]&1)
    q=({1:5,2:4}.get(flags>>6,2 if flags&2 else 1)) if good else 0
    lon,lat,ell,alt,ha,va,n,e,d,spd,hdg,sa,da,pdop=struct.unpack_from('<4i2I5i2IH',b,24)
    return dict(source='PVT',gnss_rx_ms=ms,gnss_itow_ms=tow,gnss_valid=int(good),fix=q,satellites=sv,
                gnss_utc_date=f'{year:04}-{month:02}-{day:02}' if valid&1 else None,
                utc_hhmmss=f'{h:02}{m:02}{s:02}' if valid&2 else None,hdop=None,correction_age_s=None,
                lat_deg=lat*1e-7 if good else None,lon_deg=lon*1e-7 if good else None,
                altitude_msl_m=alt*.001 if good and fix!=2 else None,ellipsoid_m=ell*.001 if good and fix!=2 else None,
                geoid_m=(ell-alt)*.001 if good and fix!=2 else None,gnss_hacc_mm=ha,gnss_vacc_mm=va,
                vel_n_mps=n*.001 if good else None,vel_e_mps=e*.001 if good else None,vel_d_mps=d*.001 if good else None,
                ground_speed_mps=spd*.001 if good else None,heading_motion_deg=hdg*1e-5 if good else None,
                speed_accuracy_mps=sa*.001,heading_accuracy_deg=da*1e-5,pdop=pdop*.01)
