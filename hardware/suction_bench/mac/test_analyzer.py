"""Offline GUI and CSV checks. No hardware access."""
import os, sys, csv, tempfile, struct
from pathlib import Path
from unittest.mock import patch
os.environ['QT_QPA_PLATFORM']='offscreen'
from Analyzer import Analyzer, W, parse

def run():
    app=W.QApplication([])
    with tempfile.TemporaryDirectory() as tmp, patch.object(Path,'home',return_value=Path(tmp)), patch('Analyzer.list_ports.comports',return_value=[]):
        a=Analyzer()
        a.timer.stop()
        a.show()
        a.connect_port()
        app.processEvents()
        assert a.sim
        for dual in [False,True]:
            a.last=None
            a.base=None
            a.area.setValue(30)
            def sample(n,dp=0):
                b=(1015*4096 if dual else 0)
                r=parse(f'NB01,{n},{40*n},{1013*4096-round(dp*40.96)},-8400,{b},-8400,0')
                a.receive(r)
            sample(1)
            a.calibrate()
            for n in range(2,52):
                sample(n)
            assert a.base==(200 if dual else -101300)
            a.record()
            for n in range(52,153):
                sample(n,min(1300,max(0,(n-65)*130)))
            a.seq=153
            a.tick()
            app.processEvents()
            assert abs(a.data[-1][1]-1300)<.05
            assert '397.7 gf' in a.force.text()
            if dual and len(sys.argv)>1:
                a.grab().save(sys.argv[1])
            try:
                sample(155)
                raise AssertionError('lost frame undetected')
            except ValueError:
                a.reset('gap')
            assert a.file is None and a.base is None
            a.connect_port()
        files=list(Path(tmp).rglob('*.csv'))
        assert len(files)==2
        for f in files:
            with f.open(encoding='utf-8-sig') as fp:
                rows=list(csv.DictReader(fp))
            assert len(rows)==101 and float(rows[-1]['Pa'])==1300 and rows[0]['source']=='DEMO'
        with patch.object(W.QFileDialog,'getOpenFileNames',return_value=([str(x) for x in files],'')):
            a.compare()
            app.processEvents()
            assert a.overlay.layout().count()==3
            assert '読込不可' not in a.overlay.layout().itemAt(1).widget().text()
        a.close()
        print('PASS baseline / dual / 1300 Pa / 397.7 gf / gap / CSV / comparison')
if __name__=='__main__':
    run()
