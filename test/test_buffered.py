"""Exercise the live queue under disk contention, without opening a serial port."""
import json
import pathlib
import struct
import tempfile
import threading

from test_field import frame, ubx, pvt, demo
from field_store import BufferedArchive


def run(root,capacity):
    a=BufferedArchive(root,capacity=capacity)
    cfg=dict(trial='queue_test',dual=True,synthetic=True)
    token=a.request('start',cfg)['token']
    start=1700000000000
    def producer():
        for i in (0,10,30,40):
            b=ubx(i)
            a.input('GNSS/receiver.bin',b)
            a.input('ubx',b)
            a.input('row',dict(gnss_id=i+1,**pvt(b,start+i*10)))
            a.input('GNSS/corrections.rtcm3',b'abc')
    # Simulate a blocked fsync. A COM reader must still finish without the disk lock.
    with a.lock:
        thread=threading.Thread(target=producer)
        thread.start()
        thread.join(timeout=2)
        assert not thread.is_alive()
    body=b''.join(struct.pack('<Q',start+10*i)+frame(i) for i in (0,1,2,4,5))
    result=a.request('batch',dict(token=token),body)
    assert result['dropped']==1
    assert result['gnssRejected']==max(0,16-capacity)
    a.input('GNSS/receiver.bin',b'tail')
    a.request('stop',dict(token=token))
    assert (a.path/'GNSS/receiver.bin').read_bytes().endswith(b'tail')
    report=json.loads((a.path/'Quality/acquisition_report.json').read_text('utf8'))
    assert report['gnss_queue_peak']==min(16,capacity)
    assert report['gnss_queue_rejected']==max(0,16-capacity)
    assert report['abs_period_error_us']['p99']==0
    if capacity>=16:
        assert report['pvt_missing_estimate']==1 and report['pvt_period_ms_estimate']==100
        assert report['nav_pvt']==4
    a.input('GNSS/receiver.bin',b'outside')
    assert not a.inbox


if __name__=='__main__':
    with tempfile.TemporaryDirectory() as tmp:
        root=pathlib.Path(tmp)
        run(root,32)
        run(root,4)
        # Exercise the same buffered recorder through the HTTP test harness.
        demo(root,recorder=BufferedArchive)
    print('PASS: GNSS producer isolation, bounded overflow, PVT gap, stop drain, HTTP 204 columns')
