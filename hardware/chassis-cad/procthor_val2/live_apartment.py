import csv,json,math,os,sys,time
import drive_dashboard as dashboard
from pathlib import Path
import mujoco as mj
import numpy as np
from PIL import Image,ImageDraw
base=Path(__file__).resolve().parent
sys.path.insert(0,str(base.parent))
from mujoco_lightnav import basis,drive,curvature,KMAX,L,GEMINI
out=Path(sys.argv[1])
ipc=out/'ipc'
route=np.array(json.loads((base/'reference_route.json').read_text())['waypoints_xy'])
model=mj.MjModel.from_xml_path(str(base/'apartment_rover.xml'))
model.geom('mid360_fov_plane').rgba[3]=0
model.vis.global_.offheight=360
data=mj.MjData(model)
probe=mj.MjData(model)
mj.mj_step(model,data,nstep=250)
robot=np.zeros(model.nbody,bool)
robot[model.body('base_link').id]=True
for i in range(1,model.nbody):robot[i]|=robot[model.body_parentid[i]]
robot=robot[model.geom_bodyid]
floor=model.geom('floor').id
def contact(d):
    return any(robot[c.geom1]!=robot[c.geom2] and floor not in (c.geom1,c.geom2) for c in d.contact)
def select(pred,goal,xy,frame):
    best=None
    heading=math.atan2(frame[0,1],frame[0,0])
    for i,(f,l,_) in enumerate(pred):
        if f<.06 or f>2.:continue
        k=float(np.clip(curvature(f,l),-KMAX,KMAX))
        dest=xy+np.array([f,l])@frame
        if np.linalg.norm(dest-goal)>=np.linalg.norm(xy-goal):continue
        probe.qpos[:]=data.qpos
        for dist in np.arange(.02,2.5,.04):
            a=k*dist
            dx,dy=(dist,0.) if abs(k)<1e-6 else (math.sin(a)/k,(1-math.cos(a))/k)
            offset=np.array([dx+L/2*(math.cos(a)-1),dy+L/2*math.sin(a)])
            probe.qpos[:2]=xy+offset@frame
            h=(heading+a-math.pi/2)/2
            probe.qpos[3:7]=[math.cos(h),0,0,math.sin(h)]
            mj.mj_forward(model,probe)
            if contact(probe):break
            if np.linalg.norm(offset-[f,l])<min(.05,.02+.025*f):
                score=np.linalg.norm(dest-goal)
                if best is None or score<best[0]:best=(score,i,dest)
                break
            if dist>f*1.6+.15:break
    return (None,None) if best is None else best[1:]

def marks(scene,pts,idx):
    for i,p in enumerate(pts):
        g=scene.geoms[scene.ngeom];sz=.035 if i==idx else .021
        mj.mjv_initGeom(g,mj.mjtGeom.mjGEOM_SPHERE,np.full(3,sz),[*p,.025],np.eye(3).ravel(),
                        np.array([1,.83,0,1] if i==idx else [.08,1,.22,1],np.float32))
        scene.ngeom+=1

cam=mj.MjvCamera()
cam.type=mj.mjtCamera.mjCAMERA_FREE
n=progress=0; mode='plan'; index=target=None;points=[];history=[];pred=None
position=lambda:data.body('base_link').xpos[:2].copy()
last_render=0.; cmd={}; segment=0; source="model"
with mj.Renderer(model,360,480,max_geom=10000) as renderer,(out/'rounds.jsonl').open('w',buffering=1) as log:
    def observe():
        renderer.update_scene(data,camera=GEMINI)
        return renderer.render().copy()
    dashboard.attach_live(out,model)
    telemetry=(out/'drive_telemetry.csv').open('w',buffering=1)
    collisions=(out/'contacts.jsonl').open('w',buffering=1)
    writer=None
    last_state=None
    def measure(command,span):
        global writer,last_state
        row=dashboard.sample_live(data,n,mode,source,index,target,points,command,span)
        if writer is None:
            writer=csv.DictWriter(telemetry,fieldnames=row);writer.writeheader()
        writer.writerow(row)
        last_state=(mode,n)
    def advance(steps,command):
        global mode
        for j in range(steps):
            mj.mj_step(model,data)
            if contact(data):
                for c in data.contact:
                    g,h=c.geom1,c.geom2
                    if robot[g]==robot[h] or floor in (g,h):continue
                    if not robot[g]:g,h=h,g
                    event=dict(t=data.time-.5,round=n,robot_geom=model.geom(g).name,
                               scene_geom=model.geom(h).name,xyz=c.pos.tolist(),dist_m=float(c.dist))
                    dashboard.hits.append(event);collisions.write(json.dumps(event)+'\n')
                mode='obstacle contact'
                drive(data,0.,0.);measure(0.,(j+1)*model.opt.timestep)
                log.write(json.dumps(dict(segment=n,state=mode,contact=event))+'\n')
                return False
        measure(command,steps*model.opt.timestep)
        return True
    rgb=observe()
    while not (out/'close').exists():
        if (out/'camera.json').exists():cmd=json.loads((out/'camera.json').read_text())
        paused=cmd.get('paused',False)
        xy=position()
        if not paused:
            if mode=='plan':
                progress+=int(np.linalg.norm(route[progress:progress+22]-xy,axis=1).argmin())
                goal=route[min(len(route)-1,progress+18)]
                f,l=basis(data)@(goal-xy)
                hint=f'Roll forward along the open floor. Follow the path using a gradual steering arc. The next route point is {f:.2f} m ahead and {abs(l):.2f} m to the {"left" if l>0 else "right"}. Steer toward it.'
                n+=1;start=xy.copy();history.append(observe())
                np.savez(ipc/'new.npz',instruction=hint,frames=history)
                os.replace(ipc/'new.npz',ipc/'request.npz');history=[];mode='predicting'
            elif mode=='predicting' and (ipc/'response.json').exists():
                record=json.loads((ipc/'response.json').read_text());(ipc/'response.json').unlink()
                pred=np.array(record['waypoints']);assert pred.shape==(10,3) and np.isfinite(pred).all()
                points=xy+pred[:,:2]@basis(data)
                index,target=(None,None) if record['stop'] else select(pred,goal,xy,basis(data))
                source='model'
                if index is None and not record['stop']:
                    # A point-turn token has no drivable XY. Realize its yaw as a forward arc.
                    turn_only=(np.linalg.norm(pred[:,:2],axis=1)<.02)&(np.abs(pred[:,2])>.04)
                    arcs=np.zeros_like(pred)
                    for i in np.flatnonzero(turn_only):
                        angle=np.clip(pred[i,2],-1.15,1.15)
                        k=math.copysign(KMAX,angle)
                        arcs[i]=[math.sin(angle)/k+L/2*(math.cos(angle)-1),
                                 (1-math.cos(angle))/k+L/2*math.sin(angle),angle]
                    index,target=select(arcs,goal,xy,basis(data))
                    if index is not None:
                        source='yaw to Ackermann arc'
                if index is None and not record['stop']:
                    # An explicitly labelled route recovery uses the same swept collision test.
                    ahead=route[progress+1:min(progress+26,len(route))]
                    if len(ahead):
                        local=(ahead-xy)@basis(data).T
                        recover=np.column_stack([local,np.zeros(len(local))])
                        route_index,target=select(recover,goal,xy,basis(data))
                        if route_index is not None:
                            source='route recovery'
                mode=('model STOP' if record['stop'] else 'no traversable prediction') if target is None else 'tracking'
                record.update(round=n,start_xy=xy.tolist(),hint=hint,selected=None if index is None else index+1,world_xy=points.tolist(),target_source=source,target_xy=None if target is None else target.tolist(),state=mode)
                log.write(json.dumps(record)+'\n');segment=0;actual=[xy.tolist()]
            elif mode=='tracking':
                f,l=basis(data)@(target-xy)
                if np.linalg.norm(xy-start)>=.14 or f<.022 or segment>=32:
                    drive(data,0.,0.);mode='brake'
                    if not advance(25,0.) or not advance(25,0.):continue
                    mode='goal reached' if np.linalg.norm(position()-route[-1])<.18 else 'plan'
                    log.write(json.dumps(dict(segment=n,actual_xy=actual,end_xy=position().tolist()))+'\n')
                else:
                    drive(data,np.clip(curvature(f,l),-KMAX,KMAX),.25)
                    if not advance(25,.25):continue
                    segment+=1
                    actual.append(position().tolist())
                    if segment%2==0:history.append(observe())
                    if contact(data):drive(data,0.,0.);mode='obstacle contact';log.write(json.dumps(dict(segment=n,state=mode,actual_xy=actual))+'\n')
        if last_state!=(mode,n):
            measure(0.,0.)
        if time.monotonic()-last_render>=.09:
            cfg=dict(cmd)
            canvas=dashboard.draw(renderer,len(dashboard.rows)-1,cfg)
            canvas.save(out/'frame.tmp',format='JPEG',quality=88)
            os.replace(out/'frame.tmp',out/'frame.jpg')
            last_render=time.monotonic()
        time.sleep(.035 if mode=='tracking' else .02)
