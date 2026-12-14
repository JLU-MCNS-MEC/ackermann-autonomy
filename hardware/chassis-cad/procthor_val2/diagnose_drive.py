"""Reconstruct every executed 2 ms physics step from the logged actuator targets."""
import csv
import json
import math
import sys
from pathlib import Path

import mujoco as mj
import numpy as np

BASE=Path(__file__).resolve().parent
sys.path.insert(0,str(BASE.parent))
from mujoco_lightnav import basis, curvature, drive, KMAX

def reconstruct(out):
    model=mj.MjModel.from_xml_path(str(BASE/'apartment_rover.xml'))
    data=mj.MjData(model)
    mj.mj_step(model,data,nstep=250)
    start_time=data.time
    robot=np.zeros(model.nbody,bool)
    robot[model.body('base_link').id]=True
    for i in range(1,model.nbody):
        robot[i]|=robot[model.body_parentid[i]]
    owner=robot[model.geom_bodyid]
    floor=model.geom('floor').id
    rounds={}
    poses=[]; metrics=[]; hits=[];errors=[]
    prev_speed=float(np.linalg.norm(data.qvel[:2]))
    def sample(n,v,action,span):
        nonlocal prev_speed
        for _ in range(span):
            mj.mj_step(model,data)
            for i,c in enumerate(data.contact):
                g,h=int(c.geom1),int(c.geom2)
                if owner[g]==owner[h] or floor in (g,h):continue
                force=np.zeros(6)
                mj.mj_contactForce(model,data,i,force)
                if not owner[g]:g,h=h,g
                hits.append(dict(t=round(data.time-start_time,4),round=n,robot_geom=model.geom(g).name,
                                 scene_geom=model.geom(h).name,xyz=c.pos.tolist(),dist_m=float(c.dist),normal_force_N=float(force[0])))
        speed=float(np.linalg.norm(data.qvel[:2]))
        accel=(speed-prev_speed)/(span*model.opt.timestep) if span else 0.
        prev_speed=speed
        xy=data.body('base_link').xpos[:2]
        direction=basis(data)[0]
        steer=[float(data.actuator('act_steer_f'+side).ctrl[0]) for side in ('l','r')]
        metrics.append((data.time-start_time,n,action,*xy,math.atan2(direction[1],direction[0]),speed,accel,v,*np.degrees(steer),float(direction@data.qvel[:2])))
        poses.append(data.qpos.copy())
    for line in (out/'rounds.jsonl').read_text().splitlines():
        r=json.loads(line)
        if 'round' in r:
            n=r['round'];rounds[n]=r
            sample(n,0.,r['state'],0)
            continue
        n=r['segment'];target=np.array(rounds[n]['target_xy'])
        for observed in r['actual_xy'][1:]:
            xy=data.body('base_link').xpos[:2]
            f,l=basis(data)@(target-xy)
            drive(data,np.clip(curvature(f,l),-KMAX,KMAX),.25)
            sample(n,.25,'track',25)
            errors.append(np.linalg.norm(data.body('base_link').xpos[:2]-observed))
        if 'end_xy' in r:
            drive(data,0.,0.)
            for _ in range(2):sample(n,0.,'brake',25)
            errors.append(np.linalg.norm(data.body('base_link').xpos[:2]-r['end_xy']))
    if max(errors,default=0)>1e-4:
        raise RuntimeError(f'Position reconstruction error {max(errors)}')
    fields='t_s round action x_m y_m heading_rad speed_mps tangential_accel_mps2 cmd_mps steer_left_deg steer_right_deg forward_mps'.split()
    with (out/'drive_telemetry.csv').open('w') as fp:
        w=csv.writer(fp);w.writerow(fields);w.writerows(metrics)
    (out/'scene_contacts.json').write_text(json.dumps(dict(max_position_error_m=max(errors,default=0),samples=len(metrics),contacts=hits),indent=2))
    np.save(out/'drive_poses.npy',np.asarray(poses))
    print('frames',len(metrics),'error_m',max(errors,default=0),'contacts',len(hits),'last',metrics[-1],flush=True)
    if hits:print('first contact',hits[0],flush=True)

if __name__=='__main__':
    reconstruct(Path(sys.argv[1]))
