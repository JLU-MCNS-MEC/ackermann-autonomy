"""Short-horizon Ackermann tracking for LightNav's local SE(2) predictions."""
import json
import math
import os
import subprocess
from pathlib import Path

import numpy as np
import quaternion
from PIL import Image, ImageDraw

from habitat_rover_config import SPECS as s, ackermann_step


def axes(yaw):
    return np.array([[-math.sin(yaw),-math.cos(yaw)],[-math.cos(yaw),math.sin(yaw)]])


def feasible(pf, pos, yaw, waypoint):
    forward,left,_ = waypoint
    if forward <= .045:
        return None
    half = s.wheelbase_m/2
    curve = 2*left/(forward*forward+left*left+2*half*forward)
    radius_min = s.wheelbase_m/math.tan(math.radians(39))+s.track_width_m/2
    if abs(curve)>1/radius_min:
        return None
    steer = math.degrees(math.atan2(s.wheelbase_m*curve,1-abs(curve)*s.track_width_m/2))
    target = pos[[0,2]] + waypoint[:2] @ axes(yaw)
    rear = (*tuple(pos[[0,2]]-half*axes(yaw)[0]),yaw)
    last = pos.copy()
    for _ in range(min(250,int(130*np.linalg.norm(waypoint[:2]))+8)):
        rear = ackermann_step(*rear,.2,steer,.05)
        center = np.array(rear[:2])+half*axes(rear[2])[0]
        reached = np.array(pf.try_step_no_sliding(last,[center[0],last[1],center[1]]))
        if np.linalg.norm(center-reached[[0,2]])>.001 or abs(last[1]-reached[1])>s.max_climb_m:
            return None
        # Recast's circular agent is narrower than the corners of this rectangle.
        if pf.distance_to_closest_obstacle(reached,.1)<math.hypot(.30,.25)-s.agent_radius_m+.01:
            return None
        if np.linalg.norm(center-target)<.018:
            return math.atan(s.wheelbase_m*curve)
        last = reached
    return None


class LocalPlanner:
    def __init__(self, args, folder):
        self.folder = folder
        self.output = args.lightnav_log
        self.output.mkdir(parents=True,exist_ok=False)
        self.log = (self.output/'rounds.jsonl').open('w',buffering=1)
        self.worker_log = (self.output/'inference.log').open('w')
        env = os.environ.copy()
        env['PYTHONPATH'] = args.lightnav_pythonpath
        self.process = subprocess.Popen([args.lightnav_python,'-u',str(Path(__file__).with_name('lightnav_worker.py')),
            str(args.lightnav_source),str(args.lightnav_model),str(folder)],stdout=self.worker_log,
            stderr=subprocess.STDOUT,env=env)
        self.round = 0
        self.waiting = False
        self.frames = []
        self.target = None
        self.points = None
        self.selected = None
        self.anchor = None
        self.goal = None
        self.ended = False
        self.ticks = 0
        self.status = 'Starting LightNav-0.5'
        self.angle = 0.
        self.actual = []

    def close(self):
        self.process.terminate()
        self.process.wait()
        self.log.close()
        self.worker_log.close()

    def command(self,obs,pos,yaw,pf):
        if self.ended or obs is None:
            return 0.,0.
        if self.process.poll() is not None:
            self.ended = True
            self.status = 'Inference stopped; see inference.log'
            return 0.,0.
        here = pos[[0,2]]
        if self.goal is None:
            self.goal = here + 1.35*axes(yaw)[0]
        if self.waiting:
            response = self.folder/'response.json'
            if not response.exists():
                return 0.,0.
            record = json.loads(response.read_text())
            response.unlink()
            self.waiting = False
            pred = np.asarray(record['waypoints'])
            if pred.shape!=(10,3) or not np.isfinite(pred).all():
                raise ValueError('Invalid LightNav prediction')
            self.points = here + pred[:,:2] @ axes(yaw)
            self.selected = None
            self.target = None
            if not record['stop']:
                for idx in reversed(range(10)):
                    if np.linalg.norm(self.points[idx]-self.goal)>=np.linalg.norm(here-self.goal):
                        continue
                    angle = feasible(pf,pos,yaw,pred[idx])
                    if angle is not None:
                        self.angle = angle
                        self.selected = idx
                        self.target = self.points[idx]
                        break
            self.anchor = here.copy()
            record.update(round=self.round,instruction=self.instruction,world_xz=self.points.tolist(),
                          selected_index_1based=None if self.selected is None else self.selected+1,
                          body_xyz=pos.tolist(),yaw_rad=yaw,goal_xz=self.goal.tolist())
            self.log.write(json.dumps(record)+'\n')
            print(f"Round {self.round}: [forward m, left m, yaw rad]\n{np.round(pred,3)}\nSelected: {record['selected_index_1based']}",flush=True)
            self.status = f'Round {self.round}   |   '+('hold' if self.selected is None else f'track #{self.selected+1}')
            self.last_record = record
            if self.target is None:
                self.ended = True
                self.status += '   |   STOP' if record['stop'] else '   |   no feasible target'
                return 0.,0.
        if self.target is not None:
            if self.ticks%2==0:
                self.frames.append(obs['gemini_rgb'][:,:,:3].copy())
            self.ticks+=1
            self.actual.append(here.tolist())
            if np.linalg.norm(here-self.anchor)<.125 and np.linalg.norm(here-self.target)>.025:
                return .25,self.angle
            self.finish_segment(pos)
        if np.linalg.norm(here-self.goal)<.16:
            self.status = 'Local goal reached'
            self.ended = True
            return 0.,0.
        forward,left = axes(yaw)@(self.goal-here)
        bearing = math.degrees(math.atan2(left,forward))
        self.instruction = (f'Drive through the open floor toward a local goal {forward:.2f} meters forward '
                            f'and {abs(left):.2f} meters to your {"left" if left>=0 else "right"}. '
                            f'Keep going {"straight" if abs(bearing)<8 else ("left" if bearing>0 else "right")} toward it.')
        self.round+=1
        self.ticks=0
        self.frames.append(obs['gemini_rgb'][:,:,:3].copy())
        Image.fromarray(self.frames[-1]).save(self.output/f'round-{self.round:03d}-rgb.jpg')
        tmp = self.folder/'next.npz'
        np.savez(tmp,instruction=self.instruction,frames=np.asarray(self.frames))
        self.frames.clear()
        os.replace(tmp,self.folder/'request.npz')
        self.waiting=True
        self.status=f'Round {self.round}   |   predicting'
        return 0.,0.

    def finish_segment(self,pos):
        self.log.write(json.dumps(dict(segment=self.round,executed_xz=self.actual,end_xyz=pos.tolist()))+'\n')
        self.target=None
        self.actual=[]

    def blocked(self,pos):
        if self.target is not None:
            self.finish_segment(pos)
        self.status='Stopped at NavMesh boundary'
        self.ended=True

    def draw(self,img,pos,yaw,camera):
        if self.points is None:
            return
        d=ImageDraw.Draw(img)
        local=(self.points-pos[[0,2]])@axes(yaw).T
        side=img.width/2
        # Draw the same world targets on the exterior camera using its actual extrinsic.
        world=np.column_stack([self.points[:,0],np.full(10,pos[1]+.015),self.points[:,1]])
        view=quaternion.rotate_vectors(camera.rotation.inverse(),world-camera.position)
        for i,(x,y,z) in enumerate(view):
            if -z<=.01:
                continue
            u,v=side*(.5+x/(-2*z)),img.height/2-side*y/(-2*z)
            if 3<u<side-3 and 3<v<img.height-3:
                color='#ffda20' if self.selected==i else '#39ff61'
                d.ellipse([u-4,v-4,u+4,v+4],fill=color,outline='#15212a')
        # Map all ten points in a robot-local inset, including those below the camera FOV.
        scale=115/max(1.,float(np.max(np.abs(local))))
        ox,oy=side+78,img.height-18
        d.rectangle([side+3,img.height-160,side+154,img.height-4],fill='#15212a')
        d.text((side+8,img.height-158),'LOCAL / forward ^',fill='white')
        d.polygon([(ox,oy-5),(ox-4,oy+4),(ox+4,oy+4)],fill='white')
        focal=320/math.tan(math.radians(s.gemini_hfov_deg/2))
        for i,(forward,left) in enumerate(local):
            color='#ffda20' if i==self.selected else '#39ff61'
            x,y=ox-left*scale,oy-forward*scale
            d.ellipse([x-3,y-3,x+3,y+3],fill=color)
            z=forward+s.gemini_pos[2]
            if z>.01:
                u,v=320-focal*left/z,240+focal*s.gemini_pos[1]/z
                if 0<=u<640 and 0<=v<480:
                    x,y=side+u*side/640,v*img.height/480
                    d.ellipse([x-4,y-4,x+4,y+4],fill=color)
        if self.selected is not None:
            x,y=ox-local[self.selected,1]*scale,oy-local[self.selected,0]*scale
            d.ellipse([x-5,y-5,x+5,y+5],outline='yellow',width=2)
