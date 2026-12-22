#!/usr/bin/env python3
"""Regenerate the example ODE world and co-registered map in package coordinates."""
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
fixtures = [
    # name, centre x/y, length/width/height
    ('north_wall', 8, 10, 55, 0.3, 3.2), ('south_wall', 8, -10, 55, 0.3, 2.6),
    ('west_wall', -20, 0, 0.3, 20, 3.4), ('east_wall', 36, 0, 0.3, 20, 3.8),
    ('crate_a', -6, 5, 2, 1.5, 2), ('crate_b', 2, -4.5, 1.8, 2, 1.6),
    ('shelf_a', 9, 5.5, 3.4, 1.2, 3.8), ('crate_c', 15, -6, 1.2, 1.8, 2.2),
    ('shelf_b', 23, 4.8, 2.2, 2.4, 2.8), ('crate_d', 28, -4.8, 3.2, 1.2, 1.7),
]
def child(parent, tag, value=None, **attr):
    node = ET.SubElement(parent, tag, attr)
    if value is not None:
        node.text = str(value)
    return node

def save(root, path):
    ET.indent(root)
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)

def world():
    sdf = ET.Element('sdf', version='1.6')
    w = child(sdf, 'world', name='yard')
    phy = child(w, 'physics', name='ode_physics', type='ode')
    child(phy, 'max_step_size', '0.002'); child(phy, 'real_time_update_rate', '500')
    solver = child(child(phy, 'ode'), 'solver')
    child(solver, 'type', 'quick'); child(solver, 'iters', '70')
    child(w, 'gravity', '0 0 -9.81')
    scene = child(w, 'scene')
    child(scene, 'ambient', '0.5 0.5 0.5 1'); child(scene, 'background', '0.72 0.82 0.92 1')
    light = child(w, 'light', name='sun', type='directional')
    child(light, 'direction', '-0.4 0.3 -1'); child(light, 'diffuse', '0.9 0.9 0.9 1')
    child(child(child(w, 'gui'), 'camera', name='overview'), 'pose', '-5 -7 4 0 0.35 0.85')
    for name, x, y, dx, dy, dz in [('yard_floor',8,0,70,35,0.2)] + fixtures:
        floor = name=='yard_floor'
        m = child(w,'model',name=name)
        child(m,'static','true')
        child(m,'pose',f'{x} {y} {(-dz if floor else dz)/2} 0 0 0')
        link=child(m,'link',name='link')
        for tag in ('collision','visual'):
            shape=child(link,tag,name=tag)
            child(child(child(shape,'geometry'),'box'),'size',f'{dx} {dy} {dz}')
            if tag=='visual':
                mat=child(shape,'material')
                color='0.44 0.47 0.5 1' if floor else ('0.62 0.68 0.72 1' if 'wall' in name else '0.76 0.43 0.16 1')
                child(mat,'ambient',color); child(mat,'diffuse',color)
    save(sdf, ROOT/'worlds/yard.world')

def occupancy_grid(directory):
    """Rasterize the yard inside the wall centre lines, with north at the top of the PGM."""
    resolution = 0.05
    boxes = {name: (x, y, dx, dy) for name, x, y, dx, dy, _ in fixtures}
    left, right = boxes['west_wall'][0], boxes['east_wall'][0]
    bottom, top = boxes['south_wall'][1], boxes['north_wall'][1]
    width = round((right - left) / resolution)
    height = round((top - bottom) / resolution)
    pixels = bytearray([254]) * (width * height)
    for x, y, dx, dy in boxes.values():
        # All collision box edges in this world lie on 5 cm grid lines.
        x0 = max(0, round((x - dx / 2 - left) / resolution))
        x1 = min(width, round((x + dx / 2 - left) / resolution))
        y0 = max(0, round((top - y - dy / 2) / resolution))
        y1 = min(height, round((top - y + dy / 2) / resolution))
        for row in range(y0, y1):
            pixels[row * width + x0:row * width + x1] = bytes(x1 - x0)
    (directory / 'grid_map.pgm').write_bytes(f'P5\n{width} {height}\n255\n'.encode() + pixels)
    (directory / 'grid_map.yaml').write_text(
        f'image: grid_map.pgm\nmode: trinary\nresolution: {resolution}\n'
        f'origin: [{left}, {bottom}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n',
        encoding='utf-8')

def pcd():
    import numpy as np

    def grid(lo, hi, step=0.16):
        return np.linspace(lo, hi, int(np.ceil((hi-lo)/step))+1)

    clouds=[]
    def surface(x,y,z):
        xyz=np.meshgrid(x,y,z,indexing='ij')
        clouds.append(np.vstack([a.ravel() for a in xyz]).T)
    surface(grid(-20,36),grid(-10,10),[0])
    for _,x,y,dx,dy,dz in fixtures:
        xs=grid(x-dx/2,x+dx/2); ys=grid(y-dy/2,y+dy/2); zs=grid(0,dz)
        surface(xs,ys,[dz]); surface(xs,ys[[0,-1]],zs); surface(xs[[0,-1]],ys,zs)
    points=np.unique(np.vstack(clouds).round(4).astype('<f4'),axis=0)
    with (ROOT/'map/pointcloud_map.pcd').open('wb') as f:
        f.write(('VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                 f'WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
                 f'POINTS {len(points)}\nDATA binary\n').encode())
        f.write(points.tobytes())
    (ROOT/'map/pointcloud_map_metadata.yaml').write_text(
        'x_resolution: 80.0\ny_resolution: 40.0\npointcloud_map.pcd: [-24.0, -20.0]\n')

def lanelet():
    osm=ET.Element('osm',version='0.6',generator='four_ws_gazebo')
    child(osm,'MetaInfo',format_version='1.1',map_version='1')
    def tag(parent,k,v): child(parent,'tag',k=k,v=str(v))
    xs=[-12,-6,0,6,12,18,24,30]
    for side,y in enumerate((2,-2)):
        for i,x in enumerate(xs):
            n=child(osm,'node',id=str(1+side*10+i),lat='0',lon='0',version='1',visible='true')
            for key,v in [('local_x',x),('local_y',y),('ele',0)]: tag(n,key,v)
    for side in range(2):
        way=child(osm,'way',id=str(100+side),version='1')
        for i in range(len(xs)):child(way,'nd',ref=str(1+side*10+i))
        tag(way,'type','line_thin'); tag(way,'subtype','solid')
    rel=child(osm,'relation',id='200',version='1')
    for side,role in enumerate(('left','right')):child(rel,'member',type='way',ref=str(100+side),role=role)
    for k,v in [('type','lanelet'),('subtype','road'),('location','urban'),('one_way','yes'),
                ('participant:vehicle','yes'),('speed_limit','5')]:tag(rel,k,v)
    save(osm, ROOT/'map/lanelet2_map.osm')
    (ROOT/'map/map_projector_info.yaml').write_text('projector_type: Local\n')

if __name__=='__main__':
    world(); pcd(); lanelet()
    occupancy_grid(ROOT / 'map')
