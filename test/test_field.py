"""Synthetic test only. No COM, no actuator, no Internet."""
import sys, pathlib, math, struct, binascii, csv, json, threading, urllib.request, tempfile
ROOT=pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'simulate'))
from field_store import Archive, PAYLOAD, KEYS, MERGE
from ubx_stream import packets,pvt
import zed_bridge as z

def frame(i):
    t=i/100
    d=dict.fromkeys(KEYS,0)
    a,b=19+3*math.sin(t*1.5),24+math.cos(t)
    dep=53.76519901-.4259806*a+1.48380231*b-.40170446*40+.04849764*a*a-.00073745*a*b-.0010126*b*b+.00044869*b*40-.00080609*1600-15
    u=.26*math.sin(t*2.2)
    d.update(time_s=t,timestamp_us=10000000+10000*i,sample_id=i,dt_us=10000,execution_us=2400,
        adc_ch0_raw=8388607-1947410-round(a*8388607/345),adc_ch1_raw=4231062+round(b*8388607/250),
        adc_ch0_valid=1,adc_ch1_valid=1,adc_offset_ch0=1947410,adc_offset_ch1=4231062,
        lift_raw=a,lift_filt=a,tail_raw=b,tail_filt=b,depth_target=70 if i<600 else 80,
        sp_ref=20,sp_raw=20,est_depth=dep,height_soil_mm=40,y_pred=a,
        e=20-a,s=3*(20-a),u=u*255,u_eq=u*175,u_sw=u*80,u_applied=u,u_hardware=u,
        pwm_in1=max(u,0),pwm_in2=max(-u,0),run_state=1,control_state=2,control_source=1,
        K=13.4,tau1=.49,L=.10,Kp=3.2,Ki=.02,Kd=1,K1=2.7,K2=.01,
        omega_ref=2,ref_zeta=1,ref_amax=20,ref_vmax=8,fc_de=4,fc_tail=5,fc_lift=5,delay_steps=10)
    payload=PAYLOAD.pack(*d.values())
    return b'\xaa\x64'+struct.pack('<H',len(payload))+payload+struct.pack('<H',binascii.crc_hqx(payload,65535))

def ubx(i):
    b=bytearray(92)
    struct.pack_into('<IH6B',b,0,10000+i*10,2026,1,1,0,0,10+i//100,3)
    b[20:24]=bytes([3,131,0,22])
    struct.pack_into('<4i2I5i2IH',b,24,1203000000+i,226000000+i,14000,12000,12,22,1000,1000,0,1414,4500000,8,500,120)
    v=b'\x01\x07\x5c\x00'+b
    a=c=0
    for x in v:a=(a+x)&255;c=(c+a)&255
    return b'\xb5\x62'+v+bytes([a,c])

def demo(root,recorder=Archive):
    z.archive=recorder(root)
    with z.ThreadingHTTPServer(('127.0.0.1',0),z.Handler) as server:
        threading.Thread(target=server.serve_forever,daemon=True).start()
        def post(action,v):
            url='http://127.0.0.1:'+str(server.server_port)+'/store?'+action
            data=v if isinstance(v,bytes) else json.dumps(v).encode()
            return json.load(urllib.request.urlopen(urllib.request.Request(url,data,{'X-Experiment':'1','X-Session':z.archive.token}),timeout=6))
        token=post('start',dict(trial='DEMO_SYNTHETIC',dual=True,synthetic=True))['token']
        start=1767225610000
        for i in range(0,1200,10):
            t=start+i*10
            packet=ubx(i)
            assert list(packets(bytearray(b'garbage'+packet)))==[packet]
            row=pvt(packet,t)
            assert row['fix']==4 and row['ground_speed_mps']>1.41
            z.archive.input('ubx',packet)
            z.archive.input('row',dict(gnss_id=i//10+1,**row))
            post('batch',b''.join(struct.pack('<Q',t+10*j)+frame(i+j) for j in range(10)))
            if i==590:post('event',dict(token=token,at=t+90,kind='DEMO',note='Synthetic test',depth=71,**{'pass':'2'}))
        assert post('stop',dict(token=token))['rows']==1200
        server.shutdown()
    p=z.archive.path
    assert json.loads((p/'Configuration'/'experiment_metadata.json').read_text(encoding='utf8'))['baud']==460800
    with open(p/MERGE) as f:r=list(csv.DictReader(f))
    assert len(r[0])==204 and all(len(row)==204 and None not in row and None not in row.values() for row in r)
    assert len(r)==1200 and r[600]['pass_id']=='2' and r[0]['fix']=='4' and float(r[0]['ground_speed_mps'])>1.41
    assert r[9]['gnss_age_ms']=='90' and int(r[-1]['sample_id'])==1199
    assert (p/'ESP.frames').stat().st_size==1200*702
    quality=json.loads((p/'Quality/acquisition_report.json').read_text('utf8'))
    assert quality['fixed_valid_age_le_250ms']==1200
    assert quality['merged_fix_histogram']=={'4':1200}
    return p

def automatic(root):
    from recover_trial import recover
    from field_store import EVENTS
    a=Archive(root)
    cfg=dict(trial='AC18_YC100mm',autoEvents=True,field={'requested_depth_mm':100})
    token=a.request('start',cfg)['token']
    for i,(state,target) in enumerate([(1,0),(2,100),(2,100),(2,90),(3,90),(4,90),(2,80),(5,80)]):
        data=bytearray(frame(i))
        struct.pack_into('<i',data,4+52*4,state)
        struct.pack_into('<f',data,4+9*4,target)
        struct.pack_into('<H',data,692,binascii.crc_hqx(data[4:692],65535))
        a.request('batch',dict(token=token),struct.pack('<Q',1700000000000+10*i)+data)
    a.request('stop',dict(token=token))
    def rows(path):
        with path.open(encoding='utf8') as f:return list(csv.DictReader(f))
    events=rows(a.path/EVENTS)
    assert [int(r['sample_id']) for r in events]==[0,1,3,4,5,6,7]
    assert events[2]['note']=='90 mm'
    merged=rows(a.path/MERGE)
    assert [int(r['pass_id']) for r in merged]==[0,1,1,1,0,0,2,0]
    assert all(len(r)==204 for r in merged)
    restored=rows(recover(a.path)/MERGE)
    assert len(restored)==len(merged)
    for before,after in zip(merged,restored):
        assert before['trial_id']!=after['trial_id']
        assert all(before[k]==after[k] for k in before if k!='trial_id')
    assert a.request('start',cfg)['token']!=token
    a.request('stop',dict(token=a.token))


if __name__=='__main__':
    if '--demo' in sys.argv:
        p=demo(ROOT/'Examples')
        if not (p.parent/'DEMO_SYNTHETIC').exists():p.rename(p.parent/'DEMO_SYNTHETIC')
    else:
        with tempfile.TemporaryDirectory() as d:
            demo(pathlib.Path(d))
            automatic(pathlib.Path(d))
    print('PASS: 1200 recorded ESP frames / 120 PVT, HTTP, disk, marker, alignment, ground truth')

