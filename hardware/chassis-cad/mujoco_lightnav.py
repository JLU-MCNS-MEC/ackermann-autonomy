"""Drive the native MJCF using per-round LightNav predictions and wheel actuators."""
import argparse
import json
import math
import os
import time
from pathlib import Path

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw

XML = Path(__file__).resolve().parent/'mujoco/ackermann_rover.xml'
L,W,R=.435,.450,.0825
KMAX=1/(L/math.tan(math.radians(39))+W/2)
GEMINI='gemini_pro_rgbd'


def basis(data):
    rotation=data.body('base_link').xmat.reshape(3,3)
    return np.array([rotation[:2,1],-rotation[:2,0]])


def safe(model,xy):
    radius=math.hypot(.30,.25)+.02
    for name in ('cone_front_1','cone_front_2','box_side'):
        geom=model.geom(name)
        delta=np.abs(xy-geom.pos[:2])
        if name=='box_side':
            distance=np.linalg.norm(np.maximum(delta-geom.size[:2],0))
        else:
            distance=np.linalg.norm(delta)-geom.size[0]
        if distance<radius:
            return False
    return True


def curvature(forward,left):
    return 2*left/(forward**2+left**2+L*forward)


def choose(model,data,pred,goal):
    origin=data.body('base_link').xpos[:2].copy()
    frame=basis(data)
    for i in reversed(range(10)):
        f,l,_=pred[i]
        if f<=.05 or f>2.:
            continue
        target=origin+pred[i,:2]@frame
        if np.linalg.norm(goal-target)>=np.linalg.norm(goal-origin):
            continue
        k=curvature(f,l)
        if abs(k)>KMAX:
            continue
        for dist in np.arange(0,2.5,.015):
            a=k*dist
            dx,dy=(dist,0.) if abs(k)<1e-7 else (math.sin(a)/k,(1-math.cos(a))/k)
            offset=np.array([dx+L/2*(math.cos(a)-1),dy+L/2*math.sin(a)])
            if not safe(model,origin+offset@frame):
                break
            if np.linalg.norm(offset-pred[i,:2])<.02:
                return i,target
    return None,None


def drive(data,k,speed):
    for side,tag in [(-1,'l'),(1,'r')]:
        ratio=1+side*W*k/2
        angle=math.atan2(L*k,ratio)
        data.actuator('act_steer_f'+tag).ctrl[0]=angle
        data.actuator('act_drive_f'+tag).ctrl[0]=-speed*ratio/math.cos(angle)/R
        data.actuator('act_drive_r'+tag).ctrl[0]=-speed*ratio/R


def show(out,model,data,renderer,points,selected,detail,record=None):
    canvas=Image.new('RGB',(1120,550),'#152029')
    draw=ImageDraw.Draw(canvas)
    for j,cam in enumerate(('ref_rear_34',GEMINI)):
        renderer.update_scene(data,camera=cam)
        frame=Image.fromarray(renderer.render()).resize((560,420))
        canvas.paste(frame,(j*560,0))
        if points is None:
            continue
        camera=data.camera(cam)
        local=(np.column_stack([points,np.full(len(points),.015)])-camera.xpos)@camera.xmat.reshape(3,3)
        focal=210/math.tan(math.radians(float(model.camera(cam).fovy[0])/2))
        for i,(x,y,z) in enumerate(local):
            if z>=-.01:continue
            u,v=280+focal*x/-z,210-focal*y/-z
            if 4<u<556 and 4<v<416:
                x=u+j*560
                draw.ellipse((x-4,v-4,x+4,v+4),fill='yellow' if i==selected else '#39ff65',outline='black')
    draw.text((12,426),detail,fill='white')
    if record:
        text=[f'{i+1:2d} ({f:+.3f},{l:+.3f},{a:+.3f})' for i,(f,l,a) in enumerate(record['waypoints'])]
        draw.text((12,450),'LightNav: (forward m, left m, yaw rad)    green = prediction    yellow = selected',fill='#92f4a8')
        draw.text((12,475),'     '.join(text[:5]),fill='white')
        draw.text((12,498),'     '.join(text[5:]),fill='white')
        draw.text((12,523),record['hint'],fill='#9ebee1')
    path=out/'display.tmp'
    canvas.save(path,format='JPEG',quality=91)
    os.replace(path,out/'display.jpg')


def main(out,limit):
    model=mj.MjModel.from_xml_path(str(XML))
    # Hide the CAD field-of-view illustration from the physical camera.
    model.geom('mid360_fov_plane').rgba[3]=0
    data=mj.MjData(model)
    mj.mj_step(model,data,nstep=250)
    ipc=out/'ipc'
    goal=np.array([0.,1.35])
    frames=[]
    def rgb():
        renderer.update_scene(data,camera=GEMINI)
        return renderer.render().copy()
    with mj.Renderer(model,height=480,width=640) as renderer, (out/'rounds.jsonl').open('w',buffering=1) as log:
        show(out,model,data,renderer,None,None,'MuJoCo 3030   |   Gemini RGB   |   Loading LightNav-0.5')
        for n in range(1,limit+1):
            start=data.body('base_link').xpos[:2].copy()
            frame=basis(data)
            forward,left=frame@(goal-start)
            hint=f'Drive straight ahead on the clear floor, keeping the orange cylinder on your right. Local goal: {forward:.2f} m ahead, {abs(left):.2f} m to your {"left" if left>=0 else "right"}.'
            frames.append(rgb())
            Image.fromarray(frames[-1]).save(out/f'round-{n:02}-rgb.jpg')
            np.savez(ipc/'new.npz',instruction=hint,frames=np.asarray(frames))
            os.replace(ipc/'new.npz',ipc/'request.npz')
            frames.clear()
            deadline=time.monotonic()+180
            while not (ipc/'response.json').is_file():
                if time.monotonic()>deadline:
                    raise TimeoutError('LightNav prediction timed out; inspect inference.log')
                time.sleep(.05)
            record=json.loads((ipc/'response.json').read_text())
            (ipc/'response.json').unlink()
            pred=np.asarray(record['waypoints'])
            if pred.shape!=(10,3) or not np.isfinite(pred).all():raise ValueError('Invalid model output')
            points=start+pred[:,:2]@frame
            idx,target=(None,None) if record['stop'] else choose(model,data,pred,goal)
            sel=None if idx is None else idx+1
            record.update(round=n,hint=hint,world_xy_m=points.tolist(),selected=sel,start_xy=start.tolist())
            print(f'Round {n}    (forward m, left m, yaw rad)\n{np.round(pred,4)}\nSelected: {sel}',flush=True)
            detail=f'MuJoCo 3030   |   Gemini RGB   |   round {n}   |   selected {sel}'
            show(out,model,data,renderer,points,idx,detail,record)
            (out/f'round-{n:02}-overlay.jpg').write_bytes((out/'display.jpg').read_bytes())
            actual=[start.tolist()]
            status='no feasible target' if idx is None else 'segment complete'
            if record['stop']:status='model STOP'
            contact=False
            if target is not None:
                obstacle_ids={model.geom(name).id for name in ('cone_front_1','cone_front_2','box_side')}
                for t in range(35):
                    xy=data.body('base_link').xpos[:2].copy()
                    f,l=basis(data)@(target-xy)
                    if f<.025 or np.linalg.norm(xy-start)>=.12:break
                    if not safe(model,xy):
                        status='clearance stop'
                        break
                    k=np.clip(curvature(f,l),-KMAX,KMAX)
                    drive(data,k,.25)
                    mj.mj_step(model,data,nstep=25)
                    actual.append(data.body('base_link').xpos[:2].tolist())
                    if any(int(c.geom1) in obstacle_ids or int(c.geom2) in obstacle_ids for c in data.contact):
                        contact=True
                        status='obstacle contact'
                        break
                    if t%2==1:
                        frames.append(rgb())
                        show(out,model,data,renderer,points,idx,detail,record)
                        time.sleep(.06)
                drive(data,0.,0.)
                mj.mj_step(model,data,nstep=50)
                actual.append(data.body('base_link').xpos[:2].tolist())
            record.update(actual_xy_m=actual,end_xy=actual[-1],status=status,obstacle_contact=contact)
            log.write(json.dumps(record)+'\n')
            print('MuJoCo actual XY m:',np.round(actual,4).tolist(),flush=True)
            if idx is None or status!='segment complete' or np.linalg.norm(goal-actual[-1])<.16:break
        show(out,model,data,renderer,points,idx,detail+'   |   run complete',record)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('output',type=Path)
    parser.add_argument('--rounds',type=int,default=14)
    args=parser.parse_args()
    main(args.output,args.rounds)
