#!/usr/bin/env python3
"""Offline structural checks, source configuration and repeatability."""
import ast
import importlib.util
import tempfile
import xml.etree.ElementTree as E
from pathlib import Path

P=Path(__file__).resolve().parents[1]
for f in P.rglob('*.py'):ast.parse(f.read_text(encoding='utf-8'),filename=str(f))
for f in list(P.rglob('*.xml'))+list(P.rglob('*.sdf'))+list(P.rglob('*.urdf'))+list(P.rglob('*.config')):E.parse(f)
root=E.parse(P/'worlds/mall.world').getroot();w=root.find('world');assert root.get('version')=='1.6'
assert len(w.findall('model'))==len({m.get('name') for m in w.findall('model')})
for m in w.findall('model'):
    assert len(m.findall('link'))==len({l.get('name') for l in m.findall('link')})
    for l in m.findall('link'):
        for k in ['collision','visual']:
            names=[o.get('name') for o in l.findall(k)];assert len(names)==len(set(names)),(m.get('name'),k)
            for o in l.findall(k):
                for dim in o.findall('.//size'):assert all(float(v)>0 for v in dim.text.split()),o.get('name')
    for j in m.findall('joint'):
        for tag in ('parent','child'):
            name=j.findtext(tag);assert name=='world' or m.find(f"link[@name='{name}']") is not None
lift=w.find("model[@name='construction_hoist']");assert lift is not None and lift.findtext('static')=='false'
assert {j.get('name') for j in lift.findall('joint')}=={'hoist_z','cage_gate_z','landing_gate_1_z','landing_gate_2_z','landing_gate_3_z'}
assert float(lift.findtext("joint[@name='hoist_z']/axis/limit/upper"))==9
for f,z in enumerate((0,4.5,9),1):
    m=w.find(f"model[@name='mall_level_{f}_structure']");assert m is not None
    slabs=[c for c in m.findall('.//collision') if 'slab' in c.get('name') or 'gallery' in c.get('name')]
    assert len(slabs)==(1 if f==1 else 4)
    for c in slabs:
        a=list(map(float,c.findtext('pose').split()));b=list(map(float,c.findtext('geometry/box/size').split()));assert abs(a[2]+b[2]/2-z)<1e-6
        if f>1:assert not (abs(a[0]-22)<b[0]/2 and abs(a[1])<b[1]/2), 'atrium must be open'
# World support deck at 0, no terrain overlaps the elevator pit.
for c in w.findall("model[@name='site_terrain']//collision"):
    a=list(map(float,c.findtext('pose').split()));b=list(map(float,c.findtext('geometry/box/size').split()))
    if abs(a[0]-50.53)<b[0]/2 and abs(a[1])<b[1]/2:assert a[2]+b[2]/2<=-.20
assert lift.findtext("link[@name='platform']/collision[@name='deck_collision']/geometry/box/size")=='5 3.6 0.2'
# Confirm original CAD assets and configured calibration resolve, including five heads.
from sys import path
path.insert(0,str(P))
from mall_construction.model import configure
robot=E.fromstring(configure(P/'urdf/four_ws.urdf',P/'config',P,P/'config',1200))
assert len(robot.findall(".//plugin[@name='four_ws_mid360']/head"))==5
assert len(robot.findall(".//plugin[@name='four_ws_mid360']/crop"))==2
for m in robot.findall('.//mesh'):assert m.get('filename').startswith('file://')
for k in ('concrete','concrete_dark','asphalt','soil','wood','brick'):assert (P/f'models/mall_site_assets/materials/textures/{k}.png').is_file()
spec=importlib.util.spec_from_file_location('generator',P/'tools/make_mall.py');module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
with tempfile.TemporaryDirectory() as d:
    p=Path(d)/'world';module.make().write(p,encoding='utf-8',xml_declaration=True);assert p.read_bytes()==(P/'worlds/mall.world').read_bytes()
print(f'PASS: {len(w.findall("model"))} models, {len(w.findall(".//collision"))} collision shapes, {len(w.findall(".//visual"))} visuals; XML, Python AST, CAD calibration, hoist and deterministic world generation.')
