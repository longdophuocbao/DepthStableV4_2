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


def high_precision(frame):
    if len(frame)!=44 or frame[2:4]!=b'\x01\x14':return None
    b=frame[6:-2]
    if b[0]!=0 or b[3]&1:return None
    tow,lon,lat,ell,alt,x,y,z,m,ha,va=struct.unpack_from('<I4i4b2I',b,4)
    if abs(x)>99 or abs(y)>99 or abs(z)>9 or abs(m)>9:return None
    return tow,dict(lon_deg=(lon*100+x)/1e9,lat_deg=(lat*100+y)/1e9,
                    ellipsoid_m=(ell*10+z)/1e4,altitude_msl_m=(alt*10+m)/1e4,
                    geoid_m=((ell-alt)*10+z-m)/1e4,gnss_hacc_mm=ha/10,gnss_vacc_mm=va/10)


class Epochs:
    """At most one PVT pending. Only join HP from the same GPS millisecond."""
    def __init__(self):
        self.pending=self.hp=self.dop=None

    def flush(self,ms,force=False):
        r=self.pending
        if r is None or (not force and ms-r['gnss_rx_ms']<60):return None
        self.pending=None
        if self.dop and (r['gnss_itow_ms']-self.dop[0])%604800000<=1500:
            r['hdop']=self.dop[1]
        return r

    def ingest(self,frame,ms):
        rows=[]
        if frame[2:4]==b'\x01\x04' and len(frame)==26:
            self.dop=(struct.unpack_from('<I',frame,6)[0],struct.unpack_from('<H',frame,18)[0]/100)
        hp=high_precision(frame)
        if hp:self.hp=(hp,ms)
        row=pvt(frame,ms)
        if row:
            prior=self.flush(ms,True)
            if prior:rows.append(prior)
            self.pending=row
        r=self.pending
        if r and self.hp and abs(ms-self.hp[1])<100 and self.hp[0][0]==r['gnss_itow_ms']:
            if r['gnss_valid'] and r['altitude_msl_m'] is not None:
                r.update(self.hp[0][1],source='PVT+HP')
            self.hp=None
            rows.append(self.flush(ms,True))
        return rows


def gga_from_pvt(r):
    """NTRIP uplink only. Do not duplicate positions in the native CSV."""
    if not r['gnss_valid'] or not r.get('utc_hhmmss') or r['altitude_msl_m'] is None:return None
    def coord(value,width):
        minutes=round(abs(value)*60*10**7)
        degree,rem=divmod(minutes,60*10**7)
        return f'{degree:0{width}d}{rem/1e7:010.7f}'
    lat,lon=r['lat_deg'],r['lon_deg']
    if abs(lat)>90 or abs(lon)>180:return None
    utc=r['utc_hhmmss']
    if '.' not in utc:utc+=f".{r['gnss_itow_ms']%1000:03d}"
    hdop='' if r.get('hdop') is None else f"{r['hdop']:.2f}"
    body=(f"GPGGA,{utc},{coord(lat,2)},{'N' if lat>=0 else 'S'},"
          f"{coord(lon,3)},{'E' if lon>=0 else 'W'},{r['fix']},{r['satellites']:02d},"
          f"{hdop},{r['altitude_msl_m']:.3f},M,{r['geoid_m']:.3f},M,,").encode()
    checksum=0
    for byte in body:checksum^=byte
    return b'$'+body+f'*{checksum:02X}\r\n'.encode()
