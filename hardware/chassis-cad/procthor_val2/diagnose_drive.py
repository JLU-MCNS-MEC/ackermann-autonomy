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

def verify_continuous(out, model, data, owner, floor):
    """Replay recorded setpoints without changing any recorded measurements."""
    physics = np.load(out/'physics.npy')
    poses = np.load(out/'drive_poses.npy')
    if not len(physics) or len(poses) != 1 + (len(physics)+24)//25:
        raise ValueError('Incomplete continuous run')
    np.testing.assert_allclose(physics[:,0], np.arange(1,len(physics)+1)*model.opt.timestep,
                               rtol=0., atol=1e-8)
    errors = [np.max(np.abs(data.qpos-poses[0]))]
    velocities = []
    hits = 0
    for i, (_,speed,k,vx,vy) in enumerate(physics):
        drive(data,k,speed)
        mj.mj_step(model,data)
        velocities.append(data.qvel[:2].copy())
        hits += sum(owner[c.geom1] != owner[c.geom2] and floor not in (c.geom1,c.geom2)
                    for c in data.contact)
        if (i+1)%25 == 0 or i+1 == len(physics):
            errors.append(np.max(np.abs(data.qpos-poses[i//25+1])))
    np.testing.assert_allclose(velocities,physics[:,3:],rtol=0.,atol=1e-8)
    if max(errors)>1e-8 or hits!=len(json.loads((out/'scene_contacts.json').read_text())['contacts']):
        raise RuntimeError(f'Replay mismatch: qpos error {max(errors)}, contacts {hits}')
    print('physics steps',len(physics),'max qpos error',max(errors),'contacts',hits)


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
    if (out/'physics.npy').exists():
        return verify_continuous(out,model,data,owner,floor)
    if any('progress' in json.loads(line) for line in (out/'rounds.jsonl').read_text().splitlines()):
        raise ValueError('Missing physics.npy for continuous run')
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
