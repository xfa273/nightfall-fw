"""NB01 / printed fixture. Model axes +Y toward nose, +X toward USB.
Usage: python fixture.py OUTPUT_DIR   (CadQuery, trimesh, meshlib).
The panel and electronics are check solids, not printed parts.
"""
import json, sys
from pathlib import Path
import cadquery as cq
import trimesh
from meshlib import mrmeshpy as mr
from itertools import combinations

dest = Path(sys.argv[1])
for sub in ['STL','STEP','Check','3MF']:
    (dest/sub).mkdir(parents=True, exist_ok=True)
LOCS = [(x,y) for x in (-52,52) for y in (-72.5,72.5)]
FIX = [(63.8, y) for y in (-12.6,12.6)]
PILOT = 2.60
PANEL_Z = 16.0
GAP = 2.0
PCB_Z = PANEL_Z - GAP - 1.6
def box(w,h,t,x=0,y=0,z=0,r=0):
    m=cq.Workplane('XY').box(w,h,t,centered=(True,True,False))
    if r:
        m=m.edges('|Z').fillet(r)
    return m.translate((x,y,z))
def cyl(x,y,diam,z=-1,h=24):
    return cq.Workplane('XY').circle(diam/2).extrude(h).translate((x,y,z))
def drill(m,pts,diam,z=-1,h=24):
    for x,y in pts:
        m=m.cut(cyl(x,y,diam,z,h))
    return m

# Square-sided PCB recess with 0.4 mm side allowance. Full support under the seal.
base=box(122,163,16,r=6).union(box(34,41,16,71,0,0,4))
base=base.cut(box(98.8,32.8,6,37,0,PCB_Z))
# Header solder tails. The USB housing clears the end wall.
for y in (-7.62,7.62):
    base=base.cut(box(20,4.2,7,74,y,7.8,1.5))
base=base.cut(box(8,20,8,87,0,13.6))
# Atmospheric port to the left side via an open groove, below top panel.
base=base.cut(box(6,9,4,36,-19,13))
base=base.cut(box(103,4,4,-11,-21,13))
base=drill(base,LOCS+FIX,PILOT,1.4,17)
# Marks below transparent panel. Keep the ambient air groove separate.
for y in (33,-38):
    base=base.cut(box(.65,19,1,0,y,15.5))
for s in (-1,1):
    for y in range(-40,45,5):
        if y==-20:
            continue
        base=base.cut(box(5 if y%10==0 else 3,.6,1,41*s,y,15.5))
panel=drill(box(119,160,2,0,0,PANEL_Z,4),LOCS,3.0)
panel=panel.cut(cyl(0,0,1.0))
seal=box(16,26,GAP,0,0,14).cut(box(10,20,4,0,0,13))
board=drill(box(98,32,1.6,37,0,PCB_Z),FIX,3.4)
# Through-hole and mounting envelope for straight headers.
hdr=[]
for y in (-7.62,7.62):
    board=drill(board,[(74+i*2.54,y) for i in range(-3,4)],1.05)
    hdr.append(box(17.78,2.54,2.54,74,y,14))
    hdr.append(box(17.78,2.54,3.4,74,y,9))
module=box(21.2,17.8,1.6,74,0,16.54)
usb=box(8,9,3.4,81.4,0,18.14)
components={'Tray':(base,'#1d3940'),'Acrylic':(panel,'#d7f3f7'),'Seal':(seal,'#3a4d58'),
            'NB01':(board,'#148268'),'XIAO':(module,'#181f28'),'USB':(usb,'#bac8cf')}
for i,m in enumerate(hdr):
    components[f'Header_{i}']=(m,'#232b32')
for i,x in enumerate((0,36)):
    components[f'U{i+1}']=(box(2.5,2.5,.85,x,0,14),'#7b8791')
    for j in (0,1):
        components[f'C{2*i+j+1}']=(box(1,.5,.6,x-.1,2.35+j*1.35,14),'#daa366')
for j,(x,y) in enumerate(((52,-3.9),(49,-2.1))):
    components[f'R{j+1}']=(box(.5,1,.5,x,y,14),'#373332')
for j,(x,y) in enumerate(LOCS+FIX):
    components[f'Head_{j}']=(cyl(x,y,5.8,18 if j<4 else 14,2.4),'#c0c3c8')

def marker(x,y,points):
    return cq.Workplane('XY').polyline(points).close().extrude(2).translate((x,y,0))
def guide(off,tag):
    # Slip over four screw heads. Markers never act as vehicle restraints.
    a=drill(box(117,158,2,r=5).cut(box(86,130,4,z=-1,r=4)),LOCS,7)
    for s in (-1,1):
        a=a.union(marker(s*43,off,[(s*1,3),(s*1,-3),(-s*6,0)]))
        a=a.union(marker(0,s*65,[(3,s*1),(-3,s*1),(0,-s*5)]))
        for dy in (-3,3):
            a=a.cut(box(5,.75,1,46*s,off+dy,1.4))
        a=a.cut(box(7,.75,1,46*s,off,1.4))
    return a.cut(cq.Workplane('XY').text(tag,5,.9,font='Arial',combine=False).translate((0,-72,1.4)))

# A removable hole guide and a test coupon for FDM shrinkage.
tool=box(116,11,3,0,72.5,0,3).union(box(116,11,3,0,-72.5,0,3))
tool=tool.union(box(16,146,3)).union(cyl(0,0,10,3,3))
tool=drill(tool,LOCS,3.5).cut(cyl(0,0,1.30))
coupon=box(38,12,12,r=2)
for n in range(3):
    coupon=coupon.cut(cyl(12*n-12,0,2.45+n*.15))
coupon=coupon.cut(box(2,4,14,-17,-5,-1))
# Two separate templates for cutting the rectangular seal.
outer=box(16,26,2)
inner=box(10,20,2)
results={}
def output(name,m):
    assert m.val().isValid() and len(m.solids().vals())==1
    file=dest/'STL'/(name+'.stl')
    cq.exporters.export(m,str(file),tolerance=.015,angularTolerance=.08)
    cq.exporters.export(m,str(dest/'STEP'/(name+'.step')))
    mesh=trimesh.load_mesh(file)
    assert mesh.is_volume and mesh.is_watertight and mesh.body_count==1
    assert abs(mesh.bounds[0,2])<1e-5
    probe=mr.loadMesh(str(file))
    assert not len(mr.findSelfCollidingTriangles(probe)) and not probe.topology.findNumHoles()
    mesh.apply_translation(-mesh.bounds[0])
    mesh.export(dest/'3MF'/(name+'.3mf'))
    results[name]=[round(float(k),3) for k in mesh.extents]
    print(name,results[name],flush=True)

for key,m in [('01-Tray',base),('02-Drill',tool),('03-Classic',guide(15,'CLASSIC   15')),
              ('04-Mini',guide(12,'MINI   12')),('05-Pilot',coupon),('06-SealOuter',outer),('07-SealInner',inner)]:
    output(key,m)
model=cq.Assembly(name='NB01_Fixture')
for name,(m,col) in components.items():
    rgb=[int(col[i:i+2],16)/255 for i in [1,3,5]]
    model.add(m,name=name,color=cq.Color(*rgb,.35 if name=='Acrylic' else 1))
for (a,(u,_)),(b,(v,_)) in combinations(components.items(),2):
    common=u.val().intersect(v.val()).Volume()
    assert abs(common)<1e-5,(a,b,common)
for name,g in [('Classic',guide(15,'CLASSIC   15')),('Mini',guide(12,'MINI   12'))]:
    for b,(v,_) in components.items():
        assert g.translate((0,0,18)).val().intersect(v.val()).Volume()<1e-5,(name,b)
model.export(str(dest/'STEP/NB01-Assembly.step'))
cq.exporters.export(panel,str(dest/'STEP/Panel.step'))
cq.exporters.export(seal,str(dest/'STEP/Seal.step'))
for name,v,z in [('Seal',seal,15),('Panel',panel,17)]:
    cq.exporters.export(v.section(z),str(dest/'STEP'/(name+'.dxf')))
(dest/'Check/mechanical.json').write_text(json.dumps(dict(extents_mm=results,
    check_solids=list(components),nominal_overlaps=0,seal_opening_mm=[10,20],tap_mm=1),indent=2))
