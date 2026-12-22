#!/usr/bin/env python3
"""Generate a deterministic, offline Gazebo Classic SDF 1.6 construction site.
All dimensions in metres; x east, y north, z up. Floors 0 / 4.5 / 9 m.
Static objects grouped into models by zone; important geometry collides.
"""
import argparse
import math
from pathlib import Path
import random
import xml.etree.ElementTree as E

P = Path(__file__).resolve().parents[1]
R = random.Random(42)
FLOORS = (0., 4.5, 9.)
COLORS = dict(concrete=(.58,.57,.54), concrete_dark=(.39,.4,.39), asphalt=(.24,.25,.25),
              soil=(.46,.36,.26), steel=(.20,.24,.27), galvanized=(.56,.59,.60),
              yellow=(.96,.65,.08), orange=(.96,.30,.065), red=(.67,.10,.07),
              white=(.88,.88,.84), black=(.10,.11,.11), wood=(.62,.43,.25),
              brick=(.61,.29,.18), glass=(.25,.48,.55), blue=(.10,.28,.51),
              green=(.20,.40,.22), insulation=(.78,.77,.58), light=(.96,.94,.84))
TEXTURED = {'concrete':'Concrete','concrete_dark':'ConcreteDark','asphalt':'Asphalt','soil':'Soil','wood':'Wood','brick':'Brick'}

def tag(p,n,t=None,**attrs):
    q=E.SubElement(p,n,attrs)
    if t is not None:q.text=str(t)
    return q

def nums(v):return ' '.join(f'{x:.6g}' for x in v)
def pose(p,xyz,rpy=(0,0,0)):tag(p,'pose',nums((*xyz,*rpy)))

def material(v,c):
    m=tag(v,'material'); color=COLORS[c]; rgba=nums((*color,1))
    tag(m,'ambient',rgba);tag(m,'diffuse',rgba);tag(m,'specular','0.07 0.07 0.07 1')
    if c in TEXTURED:
        script=tag(m,'script');tag(script,'uri','model://mall_site_assets/materials/scripts');tag(script,'uri','model://mall_site_assets/materials/textures');tag(script,'name','Mall/'+TEXTURED[c])
    if c=='light':tag(m,'emissive','0.55 0.52 0.42 1')

def shape(p,name,xyz,kind,size,color='concrete',rpy=(0,0,0),collision=True,visual=True):
    for typ in (['collision'] if collision else [])+(['visual'] if visual else []):
        obj=tag(p,typ,name=name+'_'+typ);pose(obj,xyz,rpy);g=tag(tag(obj,'geometry'),kind)
        if kind=='box':tag(g,'size',nums(size))
        elif kind=='cylinder':tag(g,'radius',size[0]);tag(g,'length',size[1])
        elif kind=='sphere':tag(g,'radius',size[0])
        if typ=='visual':material(obj,color)
        else:
            fr=tag(tag(tag(obj,'surface'),'friction'),'ode');tag(fr,'mu','0.9');tag(fr,'mu2','0.9')

def box(p,n,xyz,size,c='concrete',rpy=(0,0,0),col=True,vis=True):shape(p,n,xyz,'box',size,c,rpy,col,vis)
def cyl(p,n,xyz,r,l,c='steel',rpy=(0,0,0),col=True):shape(p,n,xyz,'cylinder',(r,l),c,rpy,col)

def model(w,n,static=True):
    m=tag(w,'model',name=n);tag(m,'static',str(static).lower());return m

def zone(w,n):return tag(model(w,n),'link',name='structure')

def beam(p,n,a,b,w=.08,c='steel',col=False):
    dx,dy,dz=(b[i]-a[i] for i in range(3)); length=math.sqrt(dx*dx+dy*dy+dz*dz)
    center=tuple((a[i]+b[i])/2 for i in range(3)); yaw=math.atan2(dy,dx); pitch=-math.atan2(dz,math.hypot(dx,dy))
    box(p,n,center,(length,w,w),c,(0,pitch,yaw),col)

def rail(p,n,a,b,z,c='yellow'):
    ax,ay=a;bx,by=b;length=math.hypot(bx-ax,by-ay);N=max(1,math.ceil(length/2))
    for i in range(N+1):
        t=i/N;box(p,f'{n}_post{i}',(ax+(bx-ax)*t,ay+(by-ay)*t,z+.58),(.08,.08,1.16),c,col=False)
    for j,h in enumerate((.48,1.08)):beam(p,f'{n}_bar{j}',(ax,ay,z+h),(bx,by,z+h),.075,c,True)
    beam(p,n+'_toe',(ax,ay,z+.10),(bx,by,z+.10),.17,c,True)

def slab(p,n,x0,x1,y0,y1,z,thick=.24,c='concrete'):
    box(p,n,((x0+x1)/2,(y0+y1)/2,z-thick/2),(x1-x0,y1-y0,thick),c)

def wall(p,n,a,b,z,h=3.4,c='concrete',thick=.2):
    x,y=a;xx,yy=b;box(p,n,((x+xx)/2,(y+yy)/2,z+h/2),(math.hypot(xx-x,yy-y),thick,h),c,(0,0,math.atan2(yy-y,xx-x)))

def stripe(p,n,x,y,z,sx,sy,c='yellow',yaw=0.):box(p,n,(x,y,z+.006),(sx,sy,.012),c,(0,0,yaw),False)

def pallet(p,n,x,y,z,load='brick',yaw=0.):
    # Coarse collision hull for pallet/load, slats and joints are visual only.
    box(p,n+'_hull',(x,y,z+.44),(1.24,1.04,.88),load,(0,0,yaw),True,False)
    def loc(a,b,h):return (x+a*math.cos(yaw)-b*math.sin(yaw),y+a*math.sin(yaw)+b*math.cos(yaw),z+h)
    for i,a in enumerate((-.48,0,.48)):box(p,n+f'_runner{i}',loc(a,0,.07),(.13,1.04,.14),'wood',(0,0,yaw),False)
    for i,b in enumerate((-.42,-.21,0,.21,.42)):box(p,n+f'_slat{i}',loc(0,b,.17),(1.24,.15,.07),'wood',(0,0,yaw),False)
    for k in range(3):
        for i in range(3):
            for j in range(2):box(p,f'{n}_load{k}_{i}_{j}',loc((i-1)*.39,(j-.5)*.47,.32+k*.22),(.37,.45,.205),load,(0,0,yaw),False)
    for a in (-.36,.36):box(p,n+f'_strap{a}',loc(a,0,.89),(.035,1.03,.025),'black',(0,0,yaw),False)

def cone(p,n,x,y,z):
    box(p,n+'_foot',(x,y,z+.035),(.38,.38,.07),'black')
    # stacked tapered rings (visual), proxy cylinder for LiDAR/vehicle collisions
    shape(p,n+'_proxy',(x,y,z+.28),'cylinder',(.13,.48),'orange',collision=True,visual=False)
    for i in range(5):cyl(p,n+f'_band{i}',(x,y,z+.11+i*.085),.16-i*.025,.09,'white' if i in (1,3) else 'orange',col=False)

def scaffold(p,n,x,y,z,L=6):
    for i in range(4):
        a=x+L*i/3
        for j,b in enumerate((y-.65,y+.65)):cyl(p,f'{n}_upr{i}_{j}',(a,b,z+1.95),.045,3.9,'galvanized')
        if i<3:
            for b in (y-.65,y+.65):
                for k,h in enumerate((.45,1.85,3.35)):beam(p,f'{n}_h{i}_{b}_{k}',(a,b,z+h),(a+L/3,b,z+h),.06,'galvanized')
                beam(p,f'{n}_diag{i}_{b}',(a,b,z+.45),(a+L/3,b,z+3.35),.045,'galvanized')
    box(p,n+'_deck',(x+L/2,y,z+2.0),(L,1.3,.09),'wood')

def building(w):
    for f,z in enumerate(FLOORS,1):
        p=zone(w,f'mall_level_{f}_structure')
        if f==1:slab(p,'ground_slab',0,48,-16,16,z)
        else:
            slab(p,'west_slab',0,15,-16,16,z);slab(p,'east_slab',29,48,-16,16,z)
            slab(p,'north_gallery',15,29,6,16,z);slab(p,'south_gallery',15,29,-16,-6,z)
            for n,a,b in [('west',(15,-6),(15,6)),('east',(29,-6),(29,6)),('north',(15,6),(29,6)),('south',(15,-6),(29,-6))]:rail(p,'atrium_'+n,a,b,z,'yellow')
        for x in (1.0,8,14,30,38,46.5):
            for y in (-15.35,-6.85,6.85,15.35):
                box(p,f'column_{x}_{y}',(x,y,z+2.12),(.65,.65,4.24),'concrete')
        # Façade: lower masonry, large open shop/loading doorways on the east/west.
        for side,y in [('north',16),('south',-16)]:
            wall(p,side+'_parapet',(0,y),(48,y),z,1.05,'concrete')
            for x in (3,11,19,27,35,43):
                if (f==3 and x in (19,27,43)) or (f==2 and x==35): continue
                wall(p,f'{side}_infill{x}',(x-2.5,y),(x+2.5,y),z+1.05,2.30,'brick' if f>1 else 'concrete')
            box(p,side+'_edge_beam',(24,y,z+4.08),(48,.38,.36),'concrete')
        for x,side in [(0,'west'),(48,'east')]:
            for n,(a,b) in enumerate(((-16,-3.0),(3.0,16))):
                wall(p,side+f'_wall{n}',(x,a),(x,b),z,3.65,'concrete' if f==1 else 'brick')
            box(p,side+'_lintel',(x,0,z+4.08),(.45,6.0,.36),'concrete')
        if f>1:rail(p,'west_void_guard',(0,-3),(0,3),z,'yellow')
        # East opening to hoist: narrow side guards plus 3.6 m vehicle gate.
        for i,(a,b) in enumerate(((-3,-1.85),(1.85,3))):rail(p,f'east_guard{i}',(47.91,a),(47.91,b),z)
        for side,sign in [('N',1),('S',-1)]:
            # Shops line the outer galleries; each front has a 4.4 m opening.
            for k,x in enumerate((4,12,20,28,36,44)):
                wall(p,f'{side}_shop_partition{k}',(x-3.8,sign*12.6),(x-3.8,sign*15.8),z,3.1,'brick' if (k+f)%2 else 'concrete')
                for j,(a,b) in enumerate(((x-3.8,x-2.2),(x+2.2,x+3.8))):wall(p,f'{side}_shop_front{k}_{j}',(a,sign*12.6),(b,sign*12.6),z,3.05,'brick')
                box(p,f'{side}_shop_lintel{k}',(x,sign*12.6,z+3.32),(7.6,.22,.4),'concrete')
                if (k+f)%3!=0:pallet(p,f'{side}_stock{k}',x,sign*14.3,z,'brick' if k%2 else 'insulation',.10*(k%3))
            # overhead pipe runs and conduit clear above vehicle
            for j in range(2):cyl(p,f'{side}_pipe{j}',(24,sign*(10.9+j*.35),z+3.58+j*.11),.065,47,'red' if j==0 else 'galvanized',(0,math.pi/2,0),False)
            for x in (3,11,19,27,35,43):
                box(p,f'{side}_lamp{x}',(x,sign*9.6,z+3.85),(1.3,.19,.10),'light',col=False)
            for x in range(3,46,4):stripe(p,f'{side}_lane{x}',x,sign*10.4,z,2,.10,'white')
        # Keep y=0 east/west approach and galleries unobstructed.
        if f==1:
            for x in range(2,47,4):stripe(p,f'center_lane{x}',x,0,z,2,.10,'yellow')
            for i,(x,y) in enumerate(((16,4.2),(25,-4.2),(33,4.3))):
                pallet(p,f'atrium_staging{i}',x,y,z,'wood',.2);cone(p,f'atrium_cone{i}',x+1.0,y,z)
        for j in range(5):stripe(p,f'lift_warning{j}',45.8+j*.35,2.15,z,.22,.85,'yellow',.55)
        for j in range(5):stripe(p,f'lift_warning_s{j}',45.8+j*.35,-2.15,z,.22,.85,'yellow',-.55)
        for x,y in ((9,14.7),(32,-14.7)):
            # Pipe stacks placed behind shop fronts, not in navigation lane.
            for i in range(3):cyl(p,f'pipe_stack{x}_{i}',(x,y+(i-1)*.23,z+.18),.11,2.4,'galvanized',(0,math.pi/2,0))
    p=zone(w,'incomplete_roof')
    slab(p,'roof_west',0,15,-16,16,13.5);slab(p,'roof_east',29,41,-16,16,13.5)
    slab(p,'roof_north',15,29,6,16,13.5)
    for x in (1,8,14,30,38,46.5):
        beam(p,f'roof_crossbeam{x}',(x,-16,13.2),(x,16,13.2),.42,'concrete',True)
        for y in (-15.35,-6.85,6.85,15.35):
            for i in range(4):cyl(p,f'rebar{x}_{y}_{i}',(x+(.17 if i%2 else -.17),y+(.17 if i//2 else -.17),13.55),.019,.75,'steel',col=False)
    for n,a,b in [('west',(0,-16),(0,16)),('north',(0,16),(41,16)),('south',(0,-16),(15,-16)),('atrium',(15,-6),(15,6))]:rail(p,'roof_'+n,a,b,13.5)

def outdoor(w):
    p=zone(w,'site_terrain')
    # Pit under hoist: ground under whole site is 0.30 m below driving surface.
    slab(p,'subgrade',-32,72,-30,30,-.30,.50,'soil')
    # No overlapping top surface underneath the moving hoist at x48..53.1, y+-2.1.
    slab(p,'west_apron',-32,0,-16,16,0,.30,'asphalt')
    slab(p,'north_yard',-32,72,16,30,0,.30,'soil');slab(p,'south_yard',-32,72,-30,-16,0,.30,'soil')
    slab(p,'east_north',48,72,2.1,16,0,.30,'concrete_dark');slab(p,'east_south',48,72,-16,-2.1,0,.30,'concrete_dark')
    slab(p,'east_road',53.1,72,-2.1,2.1,0,.30,'asphalt')
    # Solid exterior perimeter fence with a broad 10 m vehicle gate on west.
    p=zone(w,'site_fencing')
    for j,(a,b) in enumerate([((-30,-27),(69,-27)),((-30,27),(69,27)),((69,-27),(69,27)),((-30,-27),(-30,-5)),((-30,5),(-30,27))]):
        L=math.dist(a,b); N=math.ceil(L/3)
        for i in range(N):
            t=(i+.5)/N;x=a[0]+(b[0]-a[0])*t;y=a[1]+(b[1]-a[1])*t;yaw=math.atan2(b[1]-a[1],b[0]-a[0])
            box(p,f'fence{j}_{i}',(x,y,1.0),(L/N-.035,.10,2.0),'blue' if i%3 else 'galvanized',(0,0,yaw))
        for i in range(N+1):
            t=i/N;box(p,f'fence_post{j}_{i}',(a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t,1.15),(.15,.15,2.3),'steel')
    p=zone(w,'road_markings_and_barriers')
    for x in range(-28,0,4):stripe(p,f'road_center{x}',x,0,0,2,.12,'yellow')
    for y in (-4.5,4.5):stripe(p,f'road_side{y}',-15,y,0,30,.12,'white')
    for i,x in enumerate((-23,-19,-15,-11,-7,-3)):
        for y in (-5.4,5.4):cone(p,f'road_cone{i}_{y}',x,y,0)
    # Material storage, office cabins and shipping container.
    p=zone(w,'outdoor_materials')
    for i,x in enumerate((-24,-20,-16,-12,-8)):
        for j,y in enumerate((10.5,13.5)):pallet(p,f'yard_pallet{i}_{j}',x,y,0,'brick' if i%2 else 'wood',.16*(-1)**j)
    for i,x in enumerate((-21,-13)):
        box(p,f'container{i}',(x,-13,1.3),(6.05,2.44,2.6),'blue' if i else 'red')
        for j in range(22):box(p,f'container_rib{i}_{j}',(x-2.85+j*.26,-11.75,1.3),(.065,.055,2.42),'galvanized',col=False)
        for j in range(2):box(p,f'container_door{i}_{j}',(x+3.04,-13+(j-.5)*1.16,1.3),(.07,1.12,2.45),'galvanized',col=False)
    box(p,'site_office',(-23,-20,1.38),(7,3.2,2.76),'white')
    for i in range(3):box(p,f'office_window{i}',(-25.4+i*2.4,-18.36,1.72),(1.3,.08,.9),'glass',col=False)
    box(p,'office_door',(-23,-18.34,1.05),(.9,.10,2.1),'blue',col=False)
    for i in range(4):pallet(p,f'pipe_yard{i}',6+i*3,-21,0,'insulation')
    scaffold(p,'west_scaffold',1,17.4,0,12);scaffold(p,'east_scaffold',31,-17.4,0,10)
    # Static tower crane: lattice details have visual geometry; base/mast coarse collisions.
    p=zone(w,'tower_crane')
    cx,cy=27,23;box(p,'crane_foundation',(cx,cy,.42),(4.0,4.0,.84),'concrete')
    box(p,'crane_mast_collision',(cx,cy,10.4),(1.5,1.5,20),'yellow',col=True,vis=False)
    for a in (-.65,.65):
        for b in (-.65,.65):beam(p,f'mast_leg{a}_{b}',(cx+a,cy+b,.84),(cx+a,cy+b,20.8),.12,'yellow')
    for k in range(10):
        z=.84+k*1.98
        for b in (-.65,.65):
            beam(p,f'mast_diag{k}_{b}',(cx-.65,cy+b,z),(cx+.65,cy+b,z+1.98),.075,'yellow')
            beam(p,f'mast_h{k}_{b}',(cx-.65,cy+b,z),(cx+.65,cy+b,z),.09,'yellow')
        for a in (-.65,.65):beam(p,f'mast_side{k}_{a}',(cx+a,cy-.65,z),(cx+a,cy+.65,z+1.98),.075,'yellow')
    box(p,'crane_turntable',(cx,cy,21.0),(2.3,2.3,.45),'steel')
    box(p,'crane_cab',(cx+1.6,cy,21.1),(1.6,1.35,1.75),'yellow')
    box(p,'crane_cab_glass',(cx+1.6,cy-.69,21.2),(1.2,.06,1.1),'glass',col=False)
    for j in (-1,1):
        for h in (21.65,22.75):beam(p,f'jib_{j}_{h}',(cx-8,cy+j*.48,h),(cx+20,cy+j*.48,h),.11,'yellow')
        for i in range(14):beam(p,f'jib_diag{j}_{i}',(cx-8+i*2,cy+j*.48,21.65),(cx-6+i*2,cy+j*.48,22.75),.065,'yellow')
    box(p,'counterweight',(cx-6.7,cy,21.1),(2.4,1.8,1.25),'concrete_dark')
    beam(p,'hook_cable',(cx+13,cy,21.7),(cx+13,cy,15.0),.035,'steel');box(p,'hook_block',(cx+13,cy,14.9),(.5,.35,.4),'yellow')
    # Excavator prop, static; keep separate from travel route.
    p=zone(w,'excavator_prop');x,y=11,-23
    for j in (-1,1):
        box(p,f'track{j}',(x,y+j*.9,.43),(3.5,.65,.78),'black')
        for i in range(14):box(p,f'tread{j}_{i}',(x-1.6+i*.245,y+j*.9,.84),(.10,.69,.055),'steel',col=False)
    box(p,'excavator_body',(x,y,1.15),(2.6,2.2,1.0),'yellow');box(p,'excavator_cab',(x+.45,y+.5,2.0),(1.25,.95,1.25),'yellow')
    box(p,'excavator_window',(x+1.09,y+.5,2.04),(.04,.76,.85),'glass',col=False)
    beam(p,'boom',(x+.8,y-.3,1.5),(x+2.8,y-.3,3.35),.33,'yellow',True)
    beam(p,'stick',(x+2.8,y-.3,3.35),(x+4.2,y-.3,.65),.25,'yellow',True)
    box(p,'bucket',(x+4.3,y-.3,.43),(.95,.9,.7),'steel')

def inertia(link,mass,size):
    i=tag(link,'inertial');tag(i,'mass',mass);a,b,c=size
    t=tag(i,'inertia');tag(t,'ixx',mass*(b*b+c*c)/12);tag(t,'iyy',mass*(a*a+c*c)/12);tag(t,'izz',mass*(a*a+b*b)/12)
    for n in ('ixy','ixz','iyz'):tag(t,n,0)

def slider(m,name,parent,child,upper,effort,velocity):
    j=tag(m,'joint',name=name,type='prismatic');tag(j,'parent',parent);tag(j,'child',child);pose(j,(0,0,0))
    a=tag(j,'axis');tag(a,'xyz','0 0 1');lim=tag(a,'limit');tag(lim,'lower',0);tag(lim,'upper',upper);tag(lim,'effort',effort);tag(lim,'velocity',velocity)
    d=tag(a,'dynamics');tag(d,'damping',10);tag(d,'friction',0)

def gate(m,name,parent,x,z,width):
    g=tag(m,'link',name=name);pose(g,(x,0,z+.66));inertia(g,34,(.12,width,1.12))
    box(g,'gate_collision',(0,0,0),(.12,width,1.12),'yellow',col=True,vis=False)
    for i in range(13):box(g,f'bar{i}',(0,-width/2+.055+(width-.11)*i/12,0),(.07,.048,1.10),'yellow',col=False)
    for h in (-.53,0,.53):box(g,f'crossbar{h}',(0,0,h),(.095,width,.065),'yellow',col=False)
    box(g,'warning_band',(-.06,0,-.41),(.025,width,.15),'black',col=False)
    for i in range(12):box(g,f'warning{i}',(-.077,-width/2+.15+(width-.30)*i/11,-.41),(.02,.12,.14),'yellow',(math.pi/5,0,0),False)
    slider(m,name+'_z',parent,name,2.30,6000,.9)


def elevator(w):
    # 5.0 m x 3.6 m deck, 4.45 x ~3.3 m usable envelope, top flush with landing.
    # Building ends at x=48. Deck begins x=48.03, leaving only 30 mm gap.
    p=zone(w,'hoist_tower_and_landing_frames')
    for x in (48.22,52.92):
        for y in (-2.02,2.02):
            box(p,f'tower_leg{x}_{y}',(x,y,6.8),(.18,.18,13.6),'red')
    for y in (-2.02,2.02):
        for i in range(6):
            h=i*2.2+.1
            beam(p,f'tower_cross{y}_{i}',(48.22,y,h),(52.92,y,h),.12,'red',True)
            beam(p,f'tower_diag{y}_{i}',(48.22,y,h),(52.92,y,h+2.2),.08,'red',True)
    for x in (48.22,52.92):
        # No cross braces on the entrance face. Back braces lie outside cage travel.
        if x==52.92: # visual rear lattice outside deck's rear safety rail; x moved beyond deck.
            for i in range(6):
                h=i*2.2+.1
                beam(p,f'back_cross{i}',(53.20,-2.02,h),(53.20,2.02,h),.10,'red',True)
                beam(p,f'back_diag{i}',(53.20,-2.02,h),(53.20,2.02,h+2.2),.075,'red',True)
    box(p,'top_cap',(50.53,0,13.75),(5.6,4.4,.24),'red')
    for f,z in enumerate(FLOORS,1):
        for y in (-1.81,1.81):box(p,f'landing_frame{f}_{y}',(47.72,y,z+1.83),(.16,.12,3.66),'yellow')
        box(p,f'landing_top{f}',(47.72,0,z+3.72),(.16,3.75,.15),'yellow')
        # A floor marker with one, two, or three white bars.
        box(p,f'floor_marker{f}',(47.59,2.42,z+2.4),(.09,.8,.8),'blue',col=False)
        for i in range(f):box(p,f'floor_number{f}_{i}',(47.535,2.42+(i-(f-1)/2)*.18,z+2.4),(.025,.085,.5),'white',col=False)
    m=model(w,'construction_hoist',False)
    # Platform root pose. All links are initialized in model coordinates.
    deck=tag(m,'link',name='platform');pose(deck,(50.53,0,-.10));inertia(deck,620,(5.0,3.6,2.8))
    box(deck,'deck',(0,0,0),(5,3.6,.20),'steel')
    for i in range(18):box(deck,f'anti_slip{i}',(-2.35+i*.275,0,.104),(.035,3.50,.008),'galvanized',col=False)
    for y in (-1.75,1.75):
        box(deck,f'side_collision{y}',(0,y,.79),(4.94,.10,1.38),'yellow',col=True,vis=False)
        for i in range(11):box(deck,f'cage_vert{y}_{i}',(-2.40+i*.48,y,1.68),(.055,.055,3.12),'yellow',col=False)
        for z in (.18,.65,1.35,3.35):box(deck,f'cage_h{y}_{z}',(0,y,z),(4.94,.075,.075),'yellow',col=False)
    box(deck,'rear_collision',(2.43,0,.80),(.13,3.4,1.40),'yellow',col=True,vis=False)
    for i in range(11):box(deck,f'rear_bar{i}',(2.43,-1.64+i*.328,1.68),(.06,.06,3.12),'yellow',col=False)
    for z in (.18,.65,1.35,3.35):box(deck,f'rear_h{z}',(2.43,0,z),(.08,3.4,.08),'yellow',col=False)
    for x in (-2.42,2.42):
        for y in (-1.74,1.74):box(deck,f'corner{x}_{y}',(x,y,1.95),(.12,.12,3.70),'yellow')
    box(deck,'cage_roof',(0,0,3.85),(5.0,3.60,.16),'steel')
    slider(m,'hoist_z','world','platform',9.,35000,.7)
    gate(m,'cage_gate','platform',48.22,0,3.34)
    for f,z in enumerate(FLOORS,1):gate(m,f'landing_gate_{f}','world',47.72,z,3.46)
    tag(m,'plugin',name='construction_hoist_controller',filename='libmall_lift.so')


def make():
    root=E.Element('sdf',version='1.6');w=tag(root,'world',name='construction_mall')
    p=tag(w,'physics',name='ode',type='ode');tag(p,'max_step_size',.002);tag(p,'real_time_update_rate',500);tag(p,'real_time_factor',1)
    ode=tag(p,'ode');solver=tag(ode,'solver');tag(solver,'type','quick');tag(solver,'iters',90)
    tag(w,'gravity','0 0 -9.81');scene=tag(w,'scene');tag(scene,'ambient','.56 .56 .56 1');tag(scene,'background','.68 .79 .88 1');tag(scene,'shadows','true')
    sun=tag(w,'light',name='sun',type='directional');pose(sun,(0,0,30));tag(sun,'cast_shadows','true');tag(sun,'diffuse','.90 .86 .78 1');tag(sun,'specular','.16 .16 .16 1');tag(sun,'direction','-.45 .30 -1')
    # modest number of actual lights; fixtures elsewhere are emissive-only for performance.
    for f,z in enumerate(FLOORS,1):
        for i,(x,y) in enumerate(((9,0),(36,0),(22,10),(22,-10))):
            light=tag(w,'light',name=f'worklight_{f}_{i}',type='point');pose(light,(x,y,z+3.9));tag(light,'cast_shadows','false');tag(light,'diffuse','.38 .38 .34 1');tag(light,'specular','.03 .03 .03 1');a=tag(light,'attenuation');tag(a,'range',13);tag(a,'constant',.6);tag(a,'linear',.08);tag(a,'quadratic',.02)
    gui=tag(w,'gui');cam=tag(gui,'camera',name='overview');pose(cam,(-27,-37,27),(0,.45,.70))
    state=tag(w,'plugin',name='gazebo_ros_state',filename='libgazebo_ros_state.so');tag(tag(state,'ros'),'namespace','/gazebo');tag(state,'update_rate',10.0)
    outdoor(w);building(w);elevator(w)
    E.indent(root,space='  ');return E.ElementTree(root)

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,default=P/'worlds/mall.world');args=parser.parse_args()
    args.output.parent.mkdir(parents=True,exist_ok=True);make().write(args.output,encoding='utf-8',xml_declaration=True);print(args.output)
