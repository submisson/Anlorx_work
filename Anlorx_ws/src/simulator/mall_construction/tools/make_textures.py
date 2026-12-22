#!/usr/bin/env python3
"""Original, deterministic tileable procedural texture maps. No internet assets."""
from pathlib import Path
import numpy as np
from PIL import Image
P=Path(__file__).resolve().parents[1]/'models/mall_site_assets/materials'
R=np.random.default_rng(42); N=256
x,y=np.meshgrid(np.arange(N),np.arange(N)); tau=2*np.pi

def noise(scale):
    return sum(np.sin(tau*(a*x+b*y)/N+R.uniform(0,tau))*R.uniform(.3,1) for a,b in [(1,2),(4,3),(7,5),(13,9),(23,19)])*scale

def save(name,base,v):
    rgb=np.clip(np.array(base)[None,None,:]+v[:,:,None],0,255).astype('uint8');Image.fromarray(rgb).save(P/'textures'/f'{name}.png')

save('concrete',(158,155,146),noise(8)+R.normal(0,9,(N,N)))
save('concrete_dark',(105,108,106),noise(7)+R.normal(0,7,(N,N)))
save('asphalt',(65,67,66),noise(4)+R.normal(0,16,(N,N)))
save('soil',(134,106,76),noise(16)+R.normal(0,13,(N,N)))
save('wood',(164,122,77),12*np.sin(tau*(y*8/N)+2*np.sin(tau*x/N))+noise(5)+R.normal(0,5,(N,N)))
row=y//32; mortar=((y%32)<3)|(((x+(row%2)*32)%64)<3)
brick=np.zeros((N,N,3),dtype=float)+[159,79,51];brick+= (noise(5)+R.normal(0,6,(N,N)))[:,:,None];brick[mortar]=[150,143,130];Image.fromarray(np.clip(brick,0,255).astype('uint8')).save(P/'textures/brick.png')
items={'Concrete':'concrete','ConcreteDark':'concrete_dark','Asphalt':'asphalt','Soil':'soil','Wood':'wood','Brick':'brick'}
with (P/'scripts/mall.material').open('w') as f:
    for name,texture in items.items():
        f.write(f'''material Mall/{name}
{{
  technique {{ pass {{
    ambient 0.85 0.85 0.85 1
    diffuse 0.95 0.95 0.95 1
    specular 0.05 0.05 0.05 1 12
    texture_unit {{ texture {texture}.png
      scale 0.25 0.25
      tex_address_mode wrap
      filtering trilinear
    }}
  }} }}
}}
''')
