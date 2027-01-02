"""Generate board and top stencil independently using KiCad CLI 10."""
import os, pathlib, re, subprocess, sys, tempfile, zipfile
from xml.etree import ElementTree as ET

here = pathlib.Path(__file__).resolve().parent
out = pathlib.Path(sys.argv[1]).resolve()
pcb, sch = 'NB01.kicad_pcb', 'NB01.kicad_sch'
for dest in ['Check','JLCPCB']:
    (out/dest).mkdir(parents=True, exist_ok=True)

def run(*args):
    subprocess.run([os.environ.get('KICAD_CLI','kicad-cli'), *args], cwd=here, check=True)

run('sch','erc','--exit-code-violations','-o',out/'Check/ERC.txt',sch)
run('pcb','drc','--all-track-errors','--schematic-parity','--exit-code-violations','-o',out/'Check/DRC.txt',pcb)
run('sch','export','svg','-o',out/'Check',sch)
run('pcb','render','-w','2000','-h','780','--zoom','2.32','--background','opaque','-o',out/'Check/Top.png',pcb)
with tempfile.TemporaryDirectory() as temp:
    d = pathlib.Path(temp)
    run('sch','export','netlist','--format','kicadxml','-o',d/'ref.xml',sch)
    net = {(node.get('ref'),int(node.get('pin'))): n.get('name')
           for n in ET.parse(d/'ref.xml').findall('nets/net') for node in n}
    for ref,addr in [('U1','GND'),('U2','3V3')]:
        expect=['3V3','SCL','GND','SDA',addr,'3V3',None,'GND','GND','3V3']
        for i,n in enumerate(expect,1):
            assert (net[ref,i]==n if n else net[ref,i].startswith('unconnected-'))
    assert [net['A1',i] for i in (5,6,12,13)]==['SDA','SCL','3V3','GND']
    assert [net['R1',1],net['R1',2],net['R2',1],net['R2',2]]==['3V3','SDA','3V3','SCL']
    for i in range(1,5):
        assert [net[f'C{i}',p] for p in (1,2)]==['3V3','GND']
    for key, layers, extensions in [
        ('PCB','F.Cu,B.Cu,F.Mask,B.Mask,F.Silkscreen,Edge.Cuts','gtl gbl gts gbs gto gm1 drl drl'),
        ('Stencil-Top','F.Paste,Edge.Cuts','gtp gm1')]:
        folder=d/key
        folder.mkdir()
        run('pcb','export','gerbers','--no-x2','--subtract-soldermask','--check-zones','-l',layers,'-o',str(folder)+'/',pcb)
        if key=='PCB':
            run('pcb','export','drill','--excellon-separate-th','-o',str(folder)+'/',pcb)
            def holes(kind):
                return re.findall(r'^X([.0-9]+)Y(-[.0-9]+)',(folder/f'NB01-{kind}.drl').read_text(),re.M)
            assert len(holes('PTH'))==23 and len(holes('NPTH'))==2
            assert all(abs(float(x)-100)>8 or abs(float(y)+100)>13 for x,y in holes('PTH')+holes('NPTH'))
            mask=next(folder.glob('*.gts')).read_text()
            assert mask.count('D03*')==48
            outline=next(folder.glob('*.gm1')).read_text().split('D10*')[-1]
            assert 'X88000000Y-84000000' in outline and 'X186000000Y-116000000' in outline
        else:
            paste=next(folder.glob('*.gtp')).read_text()
            assert paste.count('D03*')==32
            assert all(loc in mask for loc in re.findall(r'X\d+Y-\d+D03',paste))
            assert next(folder.glob('*.gm1')).read_text().split('D10*')[-1]==outline
        files=sorted(f for f in folder.iterdir() if f.suffix!='.gbrjob')
        assert sorted(f.suffix[1:] for f in files)==sorted(extensions.split())
        with zipfile.ZipFile(out/f'JLCPCB/NB01-{key}.zip','w',zipfile.ZIP_DEFLATED) as z:
            for f in files:
                z.write(f,f.name)
print('Connectivity / drills / masks / paste / outline OK')
