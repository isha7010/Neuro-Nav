from PIL import Image, ImageDraw, ImageFilter
import numpy as np, math
from .core import W,H,sense,SENSOR_ANGLES

def terrain(size=(1200,720),seed=42):
    w,h=size; rng=np.random.default_rng(seed); arr=np.zeros((h,w,3),dtype=np.float32)
    arr[:]=np.array([48,70,48]); arr += rng.normal(0,10,(h,w,1));
    im=Image.fromarray(np.uint8(np.clip(arr,0,255))).filter(ImageFilter.GaussianBlur(3)); d=ImageDraw.Draw(im,'RGBA')
    for _ in range(400):
        x=int(rng.integers(0,w)); y=int(rng.integers(0,h)); r=int(rng.integers(2,13)); d.ellipse((x-r,y-r,x+r,y+r),fill=(18,35,22,int(rng.integers(12,45))))
    return im

def frame(sc,robot,trail=(),info=None,size=(1200,720)):
    im=terrain(size); w,h=size; d=ImageDraw.Draw(im,'RGBA')
    sx=w/W; sy=h/H
    def P(x,y):return x*sx,y*sy
    gx,gy=P(sc.goal.x,sc.goal.y); gr=sc.goal.radius*sx
    d.ellipse((gx-gr*2,gy-gr*2,gx+gr*2,gy+gr*2),fill=(198,242,78,18),outline=(198,242,78,80),width=2)
    d.ellipse((gx-gr,gy-gr,gx+gr,gy+gr),fill=(198,242,78,110),outline=(245,255,220,220),width=2)
    if len(trail)>1:d.line([P(x,y) for x,y in trail],fill=(198,242,78,100),width=3)
    for o in sc.obstacles:
        x,y=P(o.x,o.y)
        if o.kind in {"wall","gate"}:
            ww=max(o.w,o.r*2)*sx; hh=max(o.h,o.r*2)*sy
            d.rounded_rectangle((x-ww/2,y-hh/2,x+ww/2,y+hh/2),radius=8,fill=(56,60,58,245),outline=(190,200,192,190),width=2)
        elif o.kind=="tree":
            rr=o.r*sx; d.ellipse((x-rr*.35,y-rr*.35,x+rr*.35,y+rr*.7),fill=(79,48,25,230)); d.ellipse((x-rr,y-rr,x+rr,y+rr),fill=(28,75,38,255),outline=(115,155,85,220),width=2)
        elif o.kind=="vehicle":
            rr=o.r*sx; d.rounded_rectangle((x-rr*1.5,y-rr*.8,x+rr*1.5,y+rr*.8),radius=7,fill=(40,44,50,255),outline=(220,225,228,190),width=2); d.rectangle((x-rr*.7,y-rr*.55,x+rr*.8,y+rr*.1),fill=(110,150,165,180))
        else:
            rr=o.r*sx; d.ellipse((x-rr*1.25,y-rr*1.25,x+rr*1.25,y+rr*1.25),fill=(20,25,20,90)); d.ellipse((x-rr,y-rr,x+rr,y+rr),fill=(95,86,75,255),outline=(184,170,145,210),width=2); d.ellipse((x-rr*.5,y-rr*.65,x+rr*.3,y+rr*.1),fill=(180,166,145,120))
    # sensor rays
    dists=sense(robot,sc.obstacles); rx,ry=P(robot.x,robot.y)
    for dist,rel in zip(dists,SENSOR_ANGLES):
        a=robot.angle+rel; ex,ey=P(robot.x+dist*math.cos(a),robot.y+dist*math.sin(a)); d.line((rx,ry,ex,ey),fill=(75,220,255,125),width=2)
    # vehicle
    rr=3.1*sx; d.ellipse((rx-rr*1.35,ry-rr*1.35,rx+rr*1.35,ry+rr*1.35),fill=(0,0,0,100)); d.rounded_rectangle((rx-rr,ry-rr*.7,rx+rr,ry+rr*.7),radius=8,fill=(43,49,52,255),outline=(224,233,230,230),width=2); d.rectangle((rx-rr*.65,ry-rr*.45,rx+rr*.55,ry+rr*.25),fill=(100,140,150,210)); d.ellipse((rx-rr*.27,ry-rr*.27,rx+rr*.27,ry+rr*.27),fill=(220,240,235,230));
    hx,hy=P(robot.x+8*math.cos(robot.angle),robot.y+8*math.sin(robot.angle)); d.ellipse((hx-4,hy-4,hx+4,hy+4),fill=(198,242,78,240))
    if info:
        d.rounded_rectangle((18,18,390,110),radius=12,fill=(5,12,9,205),outline=(70,95,80,220),width=1)
        txt=f"NEURONAV  •  {sc.name}\nAction: {info.get('action','—')}   SNN: {info.get('snn_action','—')}\nL {dists[1]:.1f}   C {dists[2]:.1f}   R {dists[3]:.1f} cm"
        d.multiline_text((30,30),txt,fill=(235,244,238),spacing=8)
    return im
