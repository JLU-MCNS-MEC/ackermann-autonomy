"""Interactively inspect a recorded LightNav closed loop with MuJoCo's free camera."""
import argparse
import json
import glfw
import time
from pathlib import Path

import mujoco as mj
import numpy as np

from mujoco_lightnav import XML, KMAX, basis, curvature, drive


def states(model, records):
    data = mj.MjData(model)
    mj.mj_step(model, data, nstep=250)
    frames = []
    for r in records:
        selection = r['selected']
        frames.append((r,data.qpos.copy()))
        if selection is None:
            continue
        target = np.array(r['world_xy_m'][selection-1])
        for _ in r['actual_xy_m'][1:-1]:
            pos = data.body('base_link').xpos[:2]
            forward,left = basis(data) @ (target-pos)
            drive(data,np.clip(curvature(forward,left),-KMAX,KMAX),.25)
            for _ in range(5):
                mj.mj_step(model,data,nstep=5)
                frames.append((r,data.qpos.copy()))
        drive(data,0.,0.)
        mj.mj_step(model,data,nstep=50)
        if not np.allclose(data.body('base_link').xpos[:2], r['end_xy'], atol=1e-5):
            raise ValueError(f"Replay diverged in round {r['round']}")
        frames.extend([(r,data.qpos.copy())]*20)
    return frames


def markers(scene,r):
    for i,(x,y) in enumerate(r['world_xy_m'],1):
        selected=i==r['selected']
        size=.031 if selected else .020
        color=[1,.82,.03,1] if selected else [.04,.92,.15,1]
        g=scene.geoms[scene.ngeom]
        mj.mjv_initGeom(g,mj.mjtGeom.mjGEOM_SPHERE,np.full(3,size),[x,y,.024],
                        np.eye(3).ravel(),np.array(color,dtype=np.float32))
        scene.ngeom+=1


def main(path):
    records=[json.loads(line) for line in path.read_text().splitlines() if line.strip()]
    model=mj.MjModel.from_xml_path(str(XML))
    model.geom('mid360_fov_plane').rgba[3]=0
    frames=states(model,records)
    data=mj.MjData(model)
    if not glfw.init():
        raise RuntimeError('GLFW could not connect to the desktop')
    window = glfw.create_window(960,600,'MuJoCo | LightNav-0.5 | Orbit',None,None)
    if not window:
        glfw.terminate()
        raise RuntimeError('Could not create a window')
    try:
        glfw.make_context_current(window)
        glfw.swap_interval(0)
        model.vis.quality.offsamples = 0
        context = mj.MjrContext(model,mj.mjtFontScale.mjFONTSCALE_100)
        scene = mj.MjvScene(model,maxgeom=2000)
        scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = False
        scene.flags[mj.mjtRndFlag.mjRND_REFLECTION] = False
        camera = mj.MjvCamera()
        camera.lookat[:] = [0,.62,.27]
        camera.distance,camera.azimuth,camera.elevation = 3.25,145,-27
        options = mj.MjvOption()
        paused = False
        def keyboard(win,key,scan,action,mods):
            nonlocal paused
            if action==glfw.PRESS and key in (glfw.KEY_P,glfw.KEY_SPACE):
                paused = not paused
        last = glfw.get_cursor_pos(window)
        def cursor(win,x,y):
            nonlocal last
            dx,dy=x-last[0],y-last[1]
            last=(x,y)
            if glfw.get_mouse_button(win,glfw.MOUSE_BUTTON_LEFT)==glfw.PRESS:
                action=mj.mjtMouse.mjMOUSE_ROTATE_V
            elif glfw.get_mouse_button(win,glfw.MOUSE_BUTTON_RIGHT)==glfw.PRESS:
                action=mj.mjtMouse.mjMOUSE_MOVE_V
            else:
                return
            height=max(1,glfw.get_window_size(win)[1])
            mj.mjv_moveCamera(model,action,dx/height,dy/height,scene,camera)
        def zoom(win,dx,dy):
            mj.mjv_moveCamera(model,mj.mjtMouse.mjMOUSE_ZOOM,0,-.06*dy,scene,camera)
        glfw.set_key_callback(window,keyboard)
        glfw.set_cursor_pos_callback(window,cursor)
        glfw.set_scroll_callback(window,zoom)
        play_time = 0.
        previous = time.monotonic()
        while not glfw.window_should_close(window):
            glfw.poll_events()
            now=time.monotonic()
            if not paused:
                play_time+=min(now-previous,.20)
            previous=now
            record,qpos=frames[int(play_time/.017)%len(frames)]
            data.qpos[:]=qpos
            mj.mj_forward(model,data)
            mj.mjv_updateScene(model,data,options,None,camera,mj.mjtCatBit.mjCAT_ALL,scene)
            markers(scene,record)
            rect=mj.MjrRect(0,0,*glfw.get_framebuffer_size(window))
            mj.mjr_render(rect,scene,context)
            status='Paused' if paused else 'Playing'
            mj.mjr_overlay(mj.mjtFont.mjFONT_NORMAL,mj.mjtGridPos.mjGRID_TOPLEFT,rect,
                           f"LightNav-0.5   {status}   Round {record['round']}/{len(records)}   Target #{record['selected']}",
                           "Left: orbit   Right: pan   Scroll: zoom   Space/P: pause",context)
            glfw.swap_buffers(window)
            glfw.wait_events_timeout(max(.001,1/30-(time.monotonic()-now)))
        context.free()
    finally:
        glfw.destroy_window(window)
        glfw.terminate()


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('records',type=Path)
    main(parser.parse_args().records)
