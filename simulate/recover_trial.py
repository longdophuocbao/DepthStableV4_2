"""Recover complete CRC-valid records in a sibling folder. Never edit the source."""
import csv, json, pathlib, shutil, struct, sys, uuid
from collections import deque
from field_store import Archive, WIDTH, checkframe, RAW, NAV, EVENTS, TRUTH, put


def recover(folder):
    src=pathlib.Path(folder).resolve(strict=True)
    meta=json.loads((src/'Configuration/experiment_metadata.json').read_text(encoding='utf8'))
    store=Archive(src.parent)
    store.request('start',dict(trial='RECOVERED_'+uuid.uuid4().hex[:6],dual=meta['dual'],
        field=meta.get('field'),synthetic=meta.get('synthetic',False),**{'pass':meta.get('initial_pass','1')}))
    out=store.path
    def rows(name):
        with open(src/name,encoding='utf8',newline='',errors='replace') as f:
            for r in csv.DictReader(f):
                if None in r.values() or None in r:continue
                yield r
    def positions():
        for r in rows(NAV):
            try:
                for k in ('gnss_rx_ms','gnss_id','gnss_valid','fix','gnss_itow_ms'):
                    if r.get(k):r[k]=int(r[k])
                if r.get('rtcm_age_s'):float(r['rtcm_age_s'])
            except ValueError:continue
            if r.get('gnss_rx_ms'):yield r
    gps=iter(positions());p=next(gps,None)
    marks=deque(rows(EVENTS))
    rejected=0
    with open(src/'ESP.frames','rb') as f:
        while True:
            msg=f.read(WIDTH+8)
            if not msg:break
            try:checkframe(msg[8:])
            except ValueError:
                rejected+=1
                continue
            t=struct.unpack_from('<Q',msg)[0]
            while p and p['gnss_rx_ms']<=t:
                store.input('row',p)
                p=next(gps,None)
            # New automatic events label the observed sample itself. Legacy
            # manual markers take effect after the last sample seen at the click.
            cutoff=struct.unpack_from('<i',msg,8+164)[0] if meta.get('auto_events') else (
                store.prev['sample_id'] if store.prev else -1)
            while marks and int(marks[0]['sample_id'])<=cutoff:
                event=marks.popleft()
                store.events=int(event['event_id'])
                store.passid=event['pass_id']
            store.append(msg)
    while p:
        store.input('row',p)
        p=next(gps,None)
    store.finish('recovered',dict(rejected=rejected,recovered_from=src.name))
    for item in [EVENTS,TRUTH]:
        if (src/item).exists():shutil.copyfile(src/item,out/item)
    for d in ['Firmware','GNSS','Configuration']:
        shutil.copytree(src/d,out/d,dirs_exist_ok=True)
    print('Recovered',store.n,'samples;',rejected,'incomplete/invalid records.',out)
    return out

if __name__=='__main__':
    if len(sys.argv)>1:folder=sys.argv[1]
    else:
        import tkinter.filedialog
        folder=tkinter.filedialog.askdirectory(title='Chọn thư mục lượt cần phục hồi')
    if folder:recover(folder)
