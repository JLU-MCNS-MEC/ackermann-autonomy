"""Run with Habitat-Sim 0.3.3: python validate_rover.py SCENE.glb OUTPUT."""
import argparse
import csv
import json
import math
from pathlib import Path

import habitat_sim as hs
import magnum as mn
import numpy as np
import quaternion
from PIL import Image

from rover_payload import assembled_asset, payload_returns
from habitat_rover_config import SPECS as s, ackermann_step, make_habitat_agent_config


def rotation(axis, angle):
    return quaternion.from_rotation_vector(np.eye(3)[axis] * angle)


def matrix(q):
    return quaternion.as_rotation_matrix(q)


def body_center(rear):
    x, z, yaw = rear
    return np.array([x, z]) - s.wheelbase_m / 2 * np.array([math.sin(yaw), math.cos(yaw)])


def fit(points):
    p = np.asarray(points)
    x, z, c = np.linalg.lstsq(np.c_[2*p, np.ones(len(p))], (p*p).sum(1), rcond=None)[0]
    return float(math.sqrt(c+x*x+z*z))


def capture(sim, rover, output, idx, faces, bearings, payload_range, labels):
    # Matched scene depth with/without the vehicle detects visible self returns.
    present = sim.get_sensor_observations()
    location = rover.translation
    rover.translation = location + mn.Vector3(0, -1000, 0)
    try:
        empty = sim.get_sensor_observations()
    finally:
        rover.translation = location
    rgb = Image.fromarray(present['gemini_rgb'][:, :, :3])
    Image.fromarray(present['overview'][:,:,:3]).save(output / f'{idx}_rover.png')
    rgb.save(output / f'{idx}_gemini_rgb.png')
    depth = present['gemini_depth']
    valid = (depth >= .3) & (depth <= 5)
    Image.fromarray(np.where(valid, 255*(5-depth)/4.7, 0).clip(0,255).astype('uint8')).save(output / f'{idx}_gemini_depth_preview.png')
    Image.fromarray(np.where(valid, depth*1000, 0).astype('uint16')).save(output / f'{idx}_gemini_depth_mm.png')
    cloud, self_hits = [], 0
    dirs = bearings @ matrix(rotation(0, s.lidar_ori[0])).T
    # Choose the cube face with the largest forward component.
    axes = np.array([matrix(q)[:, 2] * -1 for q in faces])
    assignment = (dirs @ axes.T).argmax(axis=1)
    for i, q in enumerate(faces):
        rays = dirs[assignment == i]
        local = rays @ matrix(q)
        key = f'face{i}'
        size = present[key].shape[0]
        px = np.clip(((local[:, 0]/-local[:, 2]+1)*size/2).astype(int), 0, size-1)
        py = np.clip(((1-local[:, 1]/-local[:, 2])*size/2).astype(int), 0, size-1)
        z = present[key][py, px]
        clean = empty[key][py, px]
        measured = np.where(z > 0, z / -local[:, 2], np.inf)
        extra = payload_range[assignment == i]
        measured = np.minimum(measured, extra)
        z = np.where(np.isfinite(measured), measured * -local[:,2], 0)
        self_hits += int(np.sum((z > 0) & ((clean == 0) | (clean-z > .005))))
        ok = (z > 0) & np.isfinite(z)
        cloud.extend(s.lidar_pos + rays[ok]*(z[ok]/-local[ok, 2])[:, None])
    points = np.asarray(cloud)
    np.save(output / f'{idx}_lidar_body_xyz_m.npy', points)
    delta = points - s.gemini_pos
    delta = delta[delta[:,2] < -.3]
    f = 320 / math.tan(math.radians(s.gemini_hfov_deg/2))
    u = np.floor(320 + f*delta[:,0]/-delta[:,2]).astype(int)
    v = np.floor(240 - f*delta[:,1]/-delta[:,2]).astype(int)
    inside = (u>=0)&(u<640)&(v>=0)&(v<480)&(-delta[:,2]<=5)
    u,v,dist = u[inside],v[inside],-delta[inside,2]
    ok = valid[v,u]
    err = abs(depth[v[ok],u[ok]]-dist[ok])
    overlay = np.array(rgb)
    overlay[v[ok],u[ok]] = np.where((err<.05)[:,None], [0,255,70], [255,50,30])
    Image.fromarray(overlay).save(output / f'{idx}_lidar_projection.png')
    bg = np.full((640,640,3), 22, np.uint8)
    xy = np.floor(points[:,[0,2]]*64+320).astype(int)
    mask = ((xy>=0)&(xy<640)).all(axis=1)
    xy = xy[mask]
    bg[xy[:,1],xy[:,0]] = np.column_stack((np.clip(points[mask,1]*110,0,255), np.full(len(xy),200),np.full(len(xy),255)))
    Image.fromarray(bg).save(output / f'{idx}_lidar_top.png')
    baseline = empty['gemini_depth']
    return dict(step=idx, screen_or_base_hits=int(np.sum(labels=='legion_16in')), cage_hits=int(np.sum(labels=='cage')), points=len(points), lidar_self_hits=self_hits, camera_self_pixels=int(np.sum((depth>0)&((baseline==0)|(baseline-depth>.005)))),
                projected=len(err), median_error_m=float(np.median(err)), within_5cm=float(np.mean(err<.05)))


def run(scene, out):
    out.mkdir(parents=True, exist_ok=True)
    cfg = hs.SimulatorConfiguration()
    cfg.scene_id = str(scene.resolve())
    cfg.enable_physics = True
    agent_cfg = make_habitat_agent_config(hs)
    agent_cfg.action_space = {}
    faces = [rotation(1,k*math.pi/2) for k in range(4)] + [rotation(0,a*math.pi/2) for a in (-1,1)]
    specs = list(agent_cfg.sensor_specifications)
    for i,q in enumerate(faces):
        cam = hs.CameraSensorSpec()
        cam.uuid = f'face{i}'
        cam.sensor_type = hs.SensorType.DEPTH
        cam.position = s.lidar_pos
        cam.orientation = quaternion.as_rotation_vector(q)
        cam.resolution = [384,384]
        cam.hfov = 90
        cam.near = .045  # outside optical housing
        specs.append(cam)
    overview = hs.CameraSensorSpec()
    overview.uuid = 'overview'
    overview.sensor_type = hs.SensorType.COLOR
    overview.resolution = [480,640]
    overview.position = [.72,.90,.94]
    overview.orientation = mn.Vector3(-.45,.65,0)
    specs.append(overview)
    agent_cfg.sensor_specifications = specs
    az, el = np.meshgrid(np.radians(np.arange(360)), np.radians(np.arange(-7,53)))
    bearings = np.stack([np.cos(el)*np.sin(az),np.sin(el),-np.cos(el)*np.cos(az)],axis=-1).reshape(-1,3)
    path, groups = assembled_asset(out)
    payload_range, labels = payload_returns(groups,bearings @ matrix(rotation(0,s.lidar_ori[0])).T)
    with hs.Simulator(hs.Configuration(cfg,[agent_cfg])) as sim:
        nav = hs.NavMeshSettings()
        nav.set_defaults()
        nav.agent_radius, nav.agent_height, nav.agent_max_climb = s.agent_radius_m,s.agent_height_m,s.max_climb_m
        nav.cell_height = .01
        assert sim.recompute_navmesh(sim.pathfinder,nav)
        pf = sim.pathfinder
        pf.seed(42)
        start = max((pf.get_random_navigable_point() for _ in range(3000)),
                    key=lambda p: pf.distance_to_closest_obstacle(p,4))
        tm = sim.get_object_template_manager()
        path = str(path)
        template = tm.create_template(path)
        template.compute_COM_from_shape = False
        template.com = mn.Vector3(0,0,0)
        tid = tm.register_template(template)
        rover = sim.get_rigid_object_manager().add_object_by_template_id(tid)
        rover.motion_type = hs.physics.MotionType.KINEMATIC
        agent = sim.get_agent(0)
        def apply(pos, yaw):
            state = hs.AgentState()
            state.position, state.rotation = pos, rotation(1,yaw)
            agent.set_state(state)
            rover.translation = pos
            rover.rotation = mn.Quaternion.rotation(mn.Rad(yaw),mn.Vector3.y_axis())

        report = dict(scene=str(scene),frames=[],trials={})
        rows = []
        for name, steer, speed, count in [('stationary',39,0,20),('left',39,.4,610),('right',-39,.4,610),('straight',0,.4,12000)]:
            rear = (start[0], start[2]+s.wheelbase_m/2, 0.)
            pos = np.array(start)
            initial = pos.copy()
            rear_path, center_path = [], []
            blocked = False
            apply(pos,0)
            for k in range(count):
                new = ackermann_step(*rear,speed,steer,.02)
                center = body_center(new)
                target = np.array([center[0],pos[1],center[1]])
                reached = np.array(pf.try_step_no_sliding(pos,target))
                if np.linalg.norm(reached[[0,2]]-center) > .0001 or abs(reached[1]-pos[1]) > s.max_climb_m:
                    blocked = True
                    break
                rear,pos = new,reached
                apply(pos,rear[2])
                rear_path.append(rear[:2])
                center_path.append(agent.get_state().position[[0,2]])
                rows.append((name,k,*rear,*pos))
                if name=='left' and k in (0,75,150):
                    report['frames'].append(capture(sim,rover,out,k,faces,bearings,payload_range,labels))
            result = dict(steps=len(center_path), navmesh_blocked=blocked, yaw_rad=rear[2], displacement_m=float(np.linalg.norm(pos[[0,2]]-initial[[0,2]])))
            if speed and steer and len(center_path)>2:
                result.update(rear_radius_m=fit(rear_path),body_radius_m=fit(center_path))
            report['trials'][name]=result
        with (out/'trajectory.csv').open('w') as stream:
            writer = csv.writer(stream)
            writer.writerow(['trial','step','rear_x','rear_z','yaw_rad','body_x','body_y','body_z'])
            writer.writerows(rows)
        (out/'results.json').write_text(json.dumps(report,indent=2))
        print(json.dumps(report,indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scene',type=Path)
    parser.add_argument('output',type=Path)
    args = parser.parse_args()
    run(args.scene,args.output)
