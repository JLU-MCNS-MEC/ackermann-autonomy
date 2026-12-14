"""Habitat desktop preview using CAD link meshes and the chassis command convention."""
import argparse
import math
import sys
import tkinter as tk
import xml.etree.ElementTree as ET
from pathlib import Path
from tempfile import TemporaryDirectory

import habitat_sim as hs
import magnum as mn
import numpy as np
import quaternion
import trimesh
from PIL import Image, ImageTk

from habitat_rover_config import SPECS as s, ackermann_step, make_habitat_agent_config
from rover_payload import payload_meshes

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / 'src/ackermann_autonomy'))
from ackermann_autonomy.control import AckermannCommandLimiter, twist_to_ackermann


def material_mesh(mesh, name, folder, rgb, metal, rough):
    mesh.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
        name=name, baseColorFactor=[*rgb,255], metallicFactor=metal, roughnessFactor=rough))
    path = folder / (name+'.glb')
    mesh.export(path)
    return str(path)


def build_links(folder):
    tree = ET.parse(HERE/'ackermann_rover.urdf')
    base = tree.find(".//link[@name='base_link']")
    body = trimesh.load_mesh(HERE/'meshes/rover_body.stl',process=False)
    body.apply_scale(.001)
    # The CAD body STL includes the camera case and optical dome above the mast.
    h = body.triangles_center[:,2]
    cases = h > .568
    dome = (np.linalg.norm(body.vertices[body.faces] - [0,.102,.655],axis=2) < .0291).all(axis=1)
    base.remove(base.find('visual'))
    for name,mask,color,metal,rough in [
        ('satin_aluminium',~cases,(233,239,245),.24,.36),
        ('sensor_housings',cases & ~dome,(49,53,56),.25,.48),
        ('optical_dome',dome,(38,53,64),.18,.2)]:
        mesh = body.submesh([np.flatnonzero(mask)],append=True,repair=False)
        path = material_mesh(mesh,name,folder,color,metal,rough)
        ET.SubElement(ET.SubElement(ET.SubElement(base,'visual'),'geometry'),'mesh',filename=path)
    for name,mesh in payload_meshes()[0].items():
        mesh.apply_transform(trimesh.transformations.rotation_matrix(math.pi/2,[1,0,0]))
        path = material_mesh(mesh,name,folder,mesh.visual.face_colors[0,:3],.12,.55)
        ET.SubElement(ET.SubElement(ET.SubElement(base,'visual'),'geometry'),'mesh',filename=path)
    wheel = trimesh.load_mesh(HERE/'meshes/wheel.stl',process=False)
    wheel.apply_scale(.001)
    tire = material_mesh(wheel,'rubber',folder,(43,45,47),0,.9)
    for link in tree.findall('link'):
        if link.get('name').startswith('wheel_'):
            visual = link.find('visual')
            visual.remove(visual.find('material'))
            mesh = visual.find('geometry/mesh')
            mesh.attrib = dict(filename=tire)
    # A dedicated fixed link also works on importers that take one visual per link.
    for visual in base.findall('visual')[1:]:
        name = Path(visual.find('geometry/mesh').get('filename')).stem
        base.remove(visual)
        link = ET.SubElement(tree.getroot(),'link',name=name)
        link.append(visual)
        joint = ET.SubElement(tree.getroot(),'joint',name=name+'_mount',type='fixed')
        ET.SubElement(joint,'parent',link='base_link')
        ET.SubElement(joint,'child',link=name)
    urdf = folder/'preview.urdf'
    tree.write(urdf)
    return urdf


def run(scene, folder, snapshot, planner=None):
    cfg = hs.SimulatorConfiguration()
    cfg.scene_id = str(scene.resolve())
    cfg.enable_physics = True
    agent_cfg = make_habitat_agent_config(hs)
    cam = hs.CameraSensorSpec()
    cam.uuid = 'overview'
    cam.sensor_type = hs.SensorType.COLOR
    cam.position = [.58,.65,-.83]
    cam.orientation = mn.Vector3(-.35,2.54,0)
    cam.resolution = [600,800]
    agent_cfg.sensor_specifications = list(agent_cfg.sensor_specifications)+[cam]
    with hs.Simulator(hs.Configuration(cfg,[agent_cfg])) as sim:
        lights = [hs.gfx.LightInfo(mn.Vector4(*vec,0),mn.Color3(*rgb))
                  for vec,rgb in [((.4,-1,.3),(2.2,2.3,2.4)), ((-.8,-.4,-.5),(1.5,1.6,1.7)),
                                  ((.2,-.2,-1),(1.3,1.4,1.5))]]
        sim.set_light_setup(lights,'workshop')
        obj = sim.get_articulated_object_manager().add_articulated_object_from_urdf(
            str(build_links(folder)), fixed_base=True, light_setup_key='workshop')
        obj.motion_type = hs.physics.MotionType.KINEMATIC
        offsets = {obj.get_link_joint_name(i):obj.get_link_joint_pos_offset(i)
                   for i in obj.get_link_ids() if obj.get_link_num_joint_pos(i)}
        nav = hs.NavMeshSettings()
        nav.set_defaults()
        nav.agent_radius,nav.agent_height,nav.agent_max_climb = s.agent_radius_m,s.agent_height_m,s.max_climb_m
        nav.cell_height = .01
        assert sim.recompute_navmesh(sim.pathfinder,nav)
        pf = sim.pathfinder
        pf.seed(42)
        start = max((pf.get_random_navigable_point() for _ in range(3000)),
                    key=lambda p:pf.distance_to_closest_obstacle(p,4))
        root = tk.Tk()
        root.title('Habitat-Sim | Ackermann 3030 | '+('LightNav-0.5' if planner else 'Articulated'))
        width = min(1200,root.winfo_screenwidth()-120)
        panel = tk.Label(root)
        panel.pack()
        info = tk.StringVar()
        tk.Label(root,textvariable=info,font=('Sans',13)).pack(pady=5)
        pos = np.array(start)
        half = s.wheelbase_m/2
        rear = (pos[0],pos[2]+half,0.)
        max_angle = math.atan(s.wheelbase_m/(s.wheelbase_m/math.tan(math.radians(39))+s.track_width_m/2))
        limiter = AckermannCommandLimiter(max_speed=.3,max_steering=max_angle)
        dt = .05
        elapsed = 0.
        direction = 1
        obs = None
        displayed = 0
        table = tk.StringVar()
        if planner:
            tk.Label(root,textvariable=table,font=('Monospace',10),justify='left').pack()
        paused = False
        axes = mn.Quaternion.rotation(mn.Rad(-math.pi/2),mn.Vector3.x_axis())
        joints = np.array(obj.joint_positions)
        def toggle(event):
            nonlocal paused
            paused = not paused
        def tick():
            nonlocal elapsed,direction,pos,rear,obs,displayed
            if not paused:
                cmd = .24*direction
                if planner:
                    command = planner.command(obs,pos,rear[2],pf)
                    if command[0]==0:
                        limiter.reset()
                else:
                    command = twist_to_ackermann(cmd,cmd*math.sin(elapsed*.65)/.77,s.wheelbase_m,.3,max_angle)
                speed,angle = limiter.update(*command,dt)
                curvature = math.tan(angle)/s.wheelbase_m
                inner = math.atan2(s.wheelbase_m*curvature,1-abs(curvature)*s.track_width_m/2)
                candidate = ackermann_step(*rear,speed,math.degrees(inner),dt)
                x,z,yaw = candidate
                target = np.array([x-half*math.sin(yaw),pos[1],z-half*math.cos(yaw)])
                reached = np.asarray(pf.try_step_no_sliding(pos,target))
                if np.linalg.norm(reached[[0,2]]-target[[0,2]])>.0001 or abs(reached[1]-pos[1])>s.max_climb_m:
                    if planner:
                        planner.blocked(pos)
                    direction *= -1
                    limiter.reset()
                    speed = 0.
                else:
                    pos,rear = reached,candidate
                for tag,side in [('l',-1),('r',1)]:
                    ratio = 1+side*s.track_width_m*curvature/2
                    steer = math.atan2(s.wheelbase_m*curvature,ratio)
                    joints[offsets['steer_f'+tag+'_joint']] = steer
                    for axle,rate in [('f',ratio/math.cos(steer)),('r',ratio)]:
                        joints[offsets['wheel_'+axle+tag+'_joint']] -= speed*rate*dt/s.wheel_radius_m
                obj.joint_positions = joints
                state = hs.AgentState()
                state.position = pos
                state.rotation = quaternion.from_rotation_vector([0,rear[2],0])
                sim.get_agent(0).set_state(state)
                obj.rotation = mn.Quaternion.rotation(mn.Rad(rear[2]),mn.Vector3.y_axis())*axes
                obj.translation = pos
                # Habitat exposes the Bullet base COM. Anchor the camera fixed TF at CAD coordinates.
                sensor = obj.get_link_scene_node(obj.get_link_id_from_name('gemini_pro_link'))
                expected = pos+quaternion.rotate_vectors(state.rotation,s.gemini_pos)
                obj.translation = np.asarray(obj.translation)+expected-np.array(sensor.absolute_translation)
                obs = sim.get_sensor_observations()
                img = Image.new('RGB',(width,3*width//8))
                for i,key in enumerate(('overview','gemini_rgb')):
                    frame = Image.fromarray(obs[key][:,:,:3])
                    img.paste(frame.resize((width//2,img.height)),(i*width//2,0))
                    if snapshot and i==0 and elapsed==0:
                        frame.save(snapshot)
                if planner:
                    planner.draw(img,pos,rear[2],sim.get_agent(0).get_state().sensor_states['overview'])
                    record = getattr(planner,'last_record',None)
                    if record and displayed != record['round']:
                        displayed = record['round']
                        coords = [f'{i+1:2} ({f:+.3f}, {l:+.3f}, {a:+.3f})' for i,(f,l,a) in enumerate(record['waypoints'])]
                        table.set('forward m, left m, yaw rad     '+planner.status+'\n'+'    '.join(coords[:5])+'\n'+'    '.join(coords[5:]))
                        img.save(planner.output/f'round-{displayed:03d}-overlay.jpg')
                panel.photo = ImageTk.PhotoImage(img)
                panel.configure(image=panel.photo)
                info.set(f'3030 chassis   |   Gemini RGB       {speed:+.2f} m/s      L {math.degrees(joints[offsets["steer_fl_joint"]]):+.1f}°    R {math.degrees(joints[offsets["steer_fr_joint"]]):+.1f}°     •     Space: pause')
                if planner:
                    info.set(planner.status+f"    |    {speed:.2f} m/s    |    green: predicted    yellow: selected    |    Space: pause")
                elapsed += dt
            root.after(40,tick)
        root.bind('<space>',toggle)
        tick()
        root.mainloop()


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('scene',type=Path)
    parser.add_argument('--snapshot',type=Path)
    parser.add_argument('--lightnav-model',type=Path)
    parser.add_argument('--lightnav-source',type=Path)
    parser.add_argument('--lightnav-python',default=sys.executable)
    parser.add_argument('--lightnav-pythonpath',default='')
    parser.add_argument('--lightnav-log',type=Path)
    args = parser.parse_args()
    with TemporaryDirectory() as directory:
        planner = None
        if args.lightnav_model:
            from lightnav_controller import LocalPlanner
            planner = LocalPlanner(args,Path(directory))
        try:
            run(args.scene,Path(directory),args.snapshot,planner)
        finally:
            if planner:
                planner.close()
