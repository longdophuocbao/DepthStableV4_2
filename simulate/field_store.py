"""V4.4 append-only trial recorder. Local trusted UI. No actuator/Serial writes."""
import csv, datetime, json, math, os, pathlib, re, shutil, struct, threading, time, uuid, binascii
from collections import Counter, deque

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parent / "Trials"
SCHEMA = json.loads((HERE/"schema.json").read_text())
KEYS = SCHEMA["keys"]
PAYLOAD = struct.Struct(SCHEMA["fmt"])
WIDTH = PAYLOAD.size+6
GNSS = ("gnss_id gnss_rx_ms utc_hhmmss fix satellites hdop lat_deg lon_deg altitude_msl_m geoid_m "
        "ellipsoid_m correction_age_s gnss_itow_ms gnss_utc_date gnss_hacc_mm gnss_vacc_mm vel_n_mps "
        "vel_e_mps vel_d_mps ground_speed_mps heading_motion_deg speed_accuracy_mps heading_accuracy_deg "
        "pdop rtcm_age_s rtcm_bytes gnss_valid source").split()
BASE = ["trial_id","pass_id","event_id","esp_rx_ms"]+KEYS
RAW, NAV, MERGE, EVENTS, TRUTH = ("01_ESP32_Raw_100Hz.csv","02_GNSS_Native.csv","03_ESP32_GNSS_Merged.csv",
                                  "04_Experiment_Events.csv","05_Ground_Truth.csv")
def put(p,d):
    tmp=p.with_suffix(".partial")
    tmp.write_text(json.dumps(d,ensure_ascii=False,indent=2,allow_nan=False),encoding="utf8")
    tmp.replace(p)

def checkframe(f):
    if len(f)!=WIDTH or f[:2]!=b'\xaa\x64' or int.from_bytes(f[2:4],'little')!=PAYLOAD.size:
        raise ValueError("size")
    if binascii.crc_hqx(f[4:-2],65535)!=int.from_bytes(f[-2:],'little'):
        raise ValueError("CRC")
    row=PAYLOAD.unpack_from(f,4)
    if not all(map(math.isfinite,row)):
        raise ValueError("nonfinite")
    return row

def safe(value):
    v=str(value).replace(chr(10),' ').replace(chr(13),' ').strip()[:240]
    return "'"+v if v.startswith(('=','+','-','@')) else v

def millis():
    return time.time_ns()//1000000

class Archive:
    def __init__(self, root=ROOT):
        self.root=root
        self.lock=threading.RLock()
        self.active=False
        self.handles={}
        self.error=''
        self.name=''
        self.token=''
        self.n=0

    def csvfile(self,name,keys):
        f=open(self.path/name,'x',newline='',encoding='utf8')
        self.handles[name]=f
        wr=csv.writer(f)
        wr.writerow(keys)
        return wr

    def begin(self,cfg):
        self.root.mkdir(exist_ok=True,parents=True)
        if shutil.disk_usage(self.root).free<256*1024**2:raise OSError("disk")
        self.token=uuid.uuid4().hex
        label=re.sub('[^a-zA-Z0-9_-]','_',str(cfg.get('trial','AC18')))[:60]
        self.name=time.strftime('%Y%m%d_%H%M%S_')+label+'_'+self.token[:6]
        self.path=self.root/self.name
        self.path.mkdir()
        self.conf=self.path/'Configuration'
        for sub in ('Configuration','Quality','GNSS','Firmware'):
            (self.path/sub).mkdir()
        self.error=''
        self.dual=bool(cfg.get('dual'))
        self.n=self.gaps=self.late=self.invalid=self.nav=self.events=self.gaps_us=0
        self.fix_hist=Counter()
        self.merged_fixes=Counter()
        self.fixed_fresh=self.fixed_with_rtcm=0
        self.jitter=Counter()
        self.pvt_steps=Counter()
        self.last_tow=None
        self.peak_input=self.input_lost=0
        self.first_drop=None
        self.usb_losses=0
        self.prev=self.last_rx=None
        self.counts=Counter()
        self.passid=safe(cfg.get('pass','1'))
        self.auto_events=cfg.get('autoEvents') is True
        self.auto_segments=0
        if self.auto_events:self.passid='0'
        self.initial_pass=self.passid
        self.gnss=None
        self.since=self.sync_at=time.monotonic()
        self.lease=self.since
        self.raw=self.csvfile(RAW,BASE)
        self.native=self.csvfile(NAV,GNSS)
        self.merge=self.csvfile(MERGE,BASE+['gnss_age_ms']+GNSS)
        self.annotations=self.csvfile(EVENTS,['event_id','pass_id','host_ms','sample_id','timestamp_us','event','note'])
        self.truth=self.csvfile(TRUTH,['event_id','pass_id','host_ms','sample_id','timestamp_us','depth_mm','lat_deg','lon_deg','note'])
        for fn in ['ESP.frames','GNSS/rover.ubx','GNSS/receiver.bin','GNSS/corrections.rtcm3']:
            self.handles[fn]=open(self.path/fn,'xb')
        put(self.conf/'experiment_metadata.json',dict(version='4.4',trial_id=self.name,start_ms=millis(),baud=460800,
            dual=self.dual,auto_events=self.auto_events,initial_pass=self.initial_pass,field=cfg.get('field',{}),clock='MCU us and host Unix ms; not PPS',synthetic=bool(cfg.get('synthetic'))))
        put(self.conf/'tractor_geometry.json',cfg.get('geometry',{}))
        put(self.conf/'schema.json',SCHEMA)
        (self.path/'Firmware'/'firmware_version.txt').write_text('DepthStableV4_4 / AA64 / 460800 / source snapshot on laptop, not proof of flashed image')
        for f in (HERE.parent/'src').glob('*'):
            if f.suffix in ['.cpp','.h']:
                source=f.read_text(encoding='utf8')
                redacted=re.sub(r'(?im)^(\s*#define\s+\w*(?:PASSWORD|SSID|SECRET|TOKEN)\w*\s+).+$',r'\1"REDACTED"',source)
                (self.path/'Firmware'/f.name).write_text(redacted,encoding='utf8')
        self.active=True
        self.sync()

    def sync(self):
        for h in self.handles.values():
            h.flush()
            os.fsync(h.fileno())
        self.sync_at=time.monotonic()

    def finish(self,reason,diag=None):
        self.active=False
        try:
            self.sync()
        finally:
            for h in self.handles.values():h.close()
            self.handles.clear()
        def quantile(frac):
            k=math.ceil(sum(self.jitter.values())*frac)
            for value,num in sorted(self.jitter.items()):
                k-=num
                if k<=0:return value
        # Receiver cadence is inferred. Mixed rates or missing epochs make this an estimate.
        period=self.pvt_steps.most_common(1)[0][0] if self.pvt_steps else None
        missing=sum(max(0,round(step/period)-1)*n for step,n in self.pvt_steps.items()) if period else None
        put(self.path/'Quality'/'acquisition_report.json',dict(status=reason,rows=self.n,gnss=self.nav,
            fixed_valid_age_le_250ms_rtcm_le_3s=self.fixed_with_rtcm,
            merged_fix_histogram=dict(self.merged_fixes),fixed_valid_age_le_250ms=self.fixed_fresh,
            usb_drop_delta=self.usb_losses,gnss_queue_peak=self.peak_input,gnss_queue_rejected=self.input_lost,
            abs_period_error_us=dict(p50=quantile(.5),p95=quantile(.95),p99=quantile(.99),maximum=max(self.jitter,default=None)),
            pvt_period_ms_estimate=period,pvt_missing_estimate=missing,
            sample_ids_missing=self.gaps,intervals_over_15ms=self.gaps_us,deadline_miss=self.late,sensor_flags=self.invalid,
            gnss_messages=dict(self.counts),nav_pvt=self.counts['0107'],rawx=self.counts['0215'],
            sfrbx=self.counts['0213'],fix_histogram=dict(self.fix_hist),ppk_messages_seen=bool(self.counts['0215'] and self.counts['0213']),elapsed_host_s=round(time.monotonic()-self.since,3),end_ms=millis(),browser=diag or {}))

    def status(self):
        return dict(active=self.active,trial=self.name,rows=self.n,error=self.error,
                    gnssQueuePeak=self.peak_input,gnssRejected=self.input_lost,dropped=self.gaps,gnss=self.nav,pvt=self.counts['0107'],rawx=self.counts['0215'],
                    sfrbx=self.counts['0213'],late=self.late,sensors=self.invalid)

    def fail(self):
        self.error='Lỗi ghi ổ đĩa. Kiểm tra thư mục Trials và dung lượng trống.'
        self.active=False
        for h in self.handles.values():
            try:h.close()
            except OSError:pass
        self.handles.clear()

    def input(self,kind,data):
        with self.lock:
            if not self.active or not self.dual:return
            try:
                if kind=='row':
                    self.native.writerow([data.get(k) for k in GNSS])
                    self.nav+=1
                    if data.get('source') in ('PVT','PVT+HP') and data.get('gnss_itow_ms') is not None:
                        tow=int(data['gnss_itow_ms'])
                        if self.last_tow is not None:
                            step=(tow-self.last_tow)%604800000
                            if 0<step<302400000:self.pvt_steps[step]+=1
                        self.last_tow=tow
                    self.fix_hist[data.get("fix",0)]+=1
                    self.gnss=data.copy(); self.recent.append(self.gnss)
                elif kind=='ubx':
                    self.counts[data[2:4].hex()]+=1
                    self.handles['GNSS/rover.ubx'].write(data)
                else:self.handles[kind].write(data)
            except OSError:self.fail()

    def mark_control(self,r,t):
        # Observe firmware state, never assume a button click was accepted.
        state=r['control_state']
        prior=self.prev
        entered=not prior or prior['control_state']!=state
        if state==2 and entered:
            self.auto_segments+=1
            self.passid=str(self.auto_segments)
        elif state!=2:
            self.passid='0'
        if not entered and not (state==2 and prior['depth_target']!=r['depth_target']):
            return
        label={1:'Sẵn sàng',2:'Auto',3:'Home',4:'Chạm Home',5:'Dừng',
               6:'Góc nâng',7:'PWM',8:'Lưu chiều cao đất'}.get(state,'Trạng thái '+str(state))
        if state==2:
            label='Auto' if entered else 'Đổi độ sâu'
            note=f"{r['depth_target']:g} mm"
        elif state==5:
            note=f"Mã dừng {r['stop_reason']}"
        else:
            note=f"ID {r['sample_id']}"
        self.events+=1
        self.annotations.writerow([self.events,self.passid,t,r['sample_id'],r['timestamp_us'],label,note])

    def append(self,body):
        # Prefix each wire frame with laptop Unix milliseconds, little-endian uint64.
        stride=WIDTH+8
        if len(body)%stride:raise ValueError('batch')
        for p in range(0,len(body),stride):
            t=struct.unpack_from('<Q',body,p)[0]
            r=dict(zip(KEYS,checkframe(body[p+8:p+stride])))
            if self.prev:
                delta=r['sample_id']-self.prev['sample_id']
                elapsed=r['timestamp_us']-self.prev['timestamp_us']
                if delta<=0 or elapsed<=0:
                    self.finish('clock_reset');raise ValueError('nonmonotonic')
                if delta==1:self.jitter[abs(elapsed-10000)]+=1
                self.gaps+=delta-1
                self.gaps_us+=int(elapsed>15000)
            else:
                put(self.conf/'initial_states.json',r)
                for name,keys in [('controller_parameters','Kp Ki Kd K1 K2 K tau1 L fc_lift fc_tail fc_de omega_ref ref_zeta ref_vmax ref_amax height_soil_mm'),
                                  ('sensor_calibration','adc_offset_ch0 adc_offset_ch1 lift_offset tail_offset')]:
                    meta={k:r[k] for k in keys.split()}
                    if name=='sensor_calibration':
                        meta.update(ch0_reverse=True,ch1_reverse=False,adc_full_scale=8388607,
                                    ch0_span_deg=345,ch1_span_deg=250)
                    put(self.conf/(name+'.json'),meta)
            if self.first_drop is None:self.first_drop=r['usb_drop_count']
            self.usb_losses=(r['usb_drop_count']-self.first_drop)&0xffffffff
            self.handles['ESP.frames'].write(body[p:p+stride])
            if self.auto_events:self.mark_control(r,t)
            row=[self.name,self.passid,self.events,t]+list(r.values())
            self.raw.writerow(row)
            # GNSS received after this sample must never be back-filled.
            g=next((v for v in reversed(self.recent) if v['gnss_rx_ms']<=t),None) if self.dual else None
            if g and g.get('source')=='GGA' and g.get('gnss_valid'):
                # Keep both native streams. Enrich GGA only with a matching UTC epoch.
                u=g.get('utc_hhmmss') or ''
                v=next((x for x in reversed(self.recent) if x.get('source') in ('PVT','PVT+HP') and x['gnss_rx_ms']<=t and abs(x['gnss_rx_ms']-g['gnss_rx_ms'])<500),None)
                if v and v.get('gnss_valid') and v.get('utc_hhmmss') and u[:6]==v['utc_hhmmss'] and round(float('0'+u[6:])*1000)==v['gnss_itow_ms']%1000:
                    g={**v,**g}
                    if v['source']=='PVT+HP':
                        for k in ('lat_deg','lon_deg','altitude_msl_m','ellipsoid_m','geoid_m'):
                            g[k]=v[k]
            age=t-g['gnss_rx_ms'] if g else None
            if age is not None and age>=2000:g=None
            if self.dual:
                self.merged_fixes[str(g['fix']) if g else 'missing']+=1
                if g and g.get('fix')==4 and g.get('gnss_valid') and 0<=age<=250:
                    self.fixed_fresh+=1
                    if g.get('rtcm_age_s') not in (None,'') and 0<=float(g['rtcm_age_s'])<=3:
                        self.fixed_with_rtcm+=1
            self.merge.writerow(row+[age]+[g.get(k) if g else None for k in GNSS])
            self.n+=1
            self.late+=r['deadline_miss']
            self.invalid+=int(bool(r['sensor_status']))
            self.prev=r
            self.last_rx=t
        self.lease=time.monotonic()

    def request(self,action,cfg,body=b''):
        with self.lock:
            try:
                if action=='start':
                    if self.active:raise ValueError('occupied')
                    from collections import deque
                    self.recent=deque(maxlen=256)
                    self.begin(cfg)
                    return dict(self.status(),token=self.token)
                if not self.active or self.token!=cfg['token']:raise ValueError('inactive')
                if action=='batch':self.append(body)
                elif action=='stop':self.finish('closed',cfg.get('diagnostics'))
                elif action=='event':
                    if not self.prev:raise ValueError('no samples')
                    self.passid=safe(cfg['pass'])
                    self.events+=1
                    stamp=[self.events,self.passid,int(cfg['at']),self.prev['sample_id'],self.prev['timestamp_us']]
                    self.annotations.writerow(stamp+[safe(cfg['kind']),safe(cfg['note'])])
                    if cfg.get('depth') is not None:
                        d=float(cfg['depth'])
                        if not math.isfinite(d):raise ValueError
                        g=next((v for v in reversed(self.recent) if v['gnss_rx_ms']<=int(cfg['at'])),{})
                        if not 0<=int(cfg['at'])-g.get('gnss_rx_ms',0)<2000:g={}
                        self.truth.writerow(stamp+[d,g.get('lat_deg'),g.get('lon_deg'),safe(cfg['note'])])
                    self.sync()
                else:raise ValueError
                return self.status()
            except OSError:
                self.fail()
                raise

class BufferedArchive(Archive):
    """Live GNSS producers never acquire the disk lock. Offline recovery stays synchronous."""
    def __init__(self,root=ROOT,capacity=32768):
        super().__init__(root)
        self.capacity=capacity
        self.inbox=deque()
        self.gate=threading.Lock()
        self.accepting=False
        self.wake=threading.Event()

    def begin(self,cfg):
        super().begin(cfg)
        with self.gate:
            self.inbox.clear()
            self.accepting=self.dual

    def input(self,kind,data):
        with self.gate:
            if not self.accepting:return
            if len(self.inbox)>=self.capacity:
                self.input_lost+=1
                return
            self.inbox.append((kind,data))
            self.peak_input=max(self.peak_input,len(self.inbox))
        self.wake.set()

    def drain(self):
        # Called with self.lock held. Swap instead of blocking producers during writes.
        with self.gate:
            batch,self.inbox=self.inbox,deque()
        for kind,data in batch:
            super().input(kind,data)
            if not self.active:raise OSError('GNSS storage failed')

    def append(self,body):
        self.drain()
        super().append(body)

    def finish(self,reason,diag=None):
        with self.gate:self.accepting=False
        self.drain()
        super().finish(reason,diag)

    def fail(self):
        with self.gate:self.accepting=False
        super().fail()

    def watch(self):
        while True:
            self.wake.wait(.25)
            self.wake.clear()
            with self.lock:
                if not self.active:continue
                try:
                    self.drain()
                    if time.monotonic()-self.lease>15:self.finish('browser_timeout')
                    elif time.monotonic()-self.sync_at>=1:self.sync()
                except OSError:self.fail()

archive=BufferedArchive()

