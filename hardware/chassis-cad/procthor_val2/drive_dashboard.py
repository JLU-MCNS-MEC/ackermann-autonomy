"""Synchronized diagnostic views for a measured MuJoCo run."""
import csv,json,math,os,sys,time
from pathlib import Path
from functools import lru_cache
import numpy as np
import mujoco as mj
from lidar_view import LidarView
from PIL import Image,ImageDraw,ImageFont

base=Path(__file__).resolve().parent
mappic=Image.open(base/'reference_route.png').convert('RGB')
fnt=ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',14,index=2)
title=ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',17,index=2)
cam=mj.MjvCamera();cam.type=mj.mjtCamera.mjCAMERA_FREE
colors={'route':'#1464ca','trail':'#db7300','car':'#ae2471','point':'#43c860','target':'#ffdf22'}
bg='#16232d'
@lru_cache(maxsize=192)
def label_mask(text, font):
    x,y,w,h = font.getbbox(text)
    mask = Image.new("L", (w-x,h-y))
    ImageDraw.Draw(mask).text((-x,-y), text, font=font, fill=255)
    return mask,x,y

def txt(d,x,y,t,c='white',font=fnt):
    mask,dx,dy=label_mask(t,font)
    d.bitmap((int(x)+dx,int(y)+dy),mask,fill=c)
def tob(p):return np.array([50*p[0],840-50*p[1]])
def draw_map(img,i,r):
    full=mappic.copy()
    d=ImageDraw.Draw(full)
    if i:d.line((np.asarray(trail[:i+1])*[50,-50]+[0,840]).ravel().tolist(),fill=colors['trail'],width=5)
    for p in r['world_xy']:
        x,y=tob(p);d.ellipse([x-3,y-3,x+3,y+3],fill=colors['point'])
    if r['target_xy'] is not None:
        x,y=tob(r['target_xy']);d.ellipse([x-6,y-6,x+6,y+6],fill=colors['target'],outline='black',width=2)
    for h in hits:
        if h['t']<=times[i]:
            x,y=tob(h['xyz']);d.ellipse((x-4,y-4,x+4,y+4),fill='red')
    t=float(rows[i]['heading_rad']);ax=np.array([np.cos(t),np.sin(t)]);side=ax[::-1]*[-1,1]
    d.polygon([tuple(tob(trail[i]+a*ax+b*side)) for a,b in ((.3,.25),(.3,-.25),(-.3,-.25),(-.3,.25))],fill=colors['car'],outline='white')
    d.line([tuple(tob(trail[i])),tuple(tob(trail[i]+ax*.53))],fill='white',width=3)
    img.paste(full.resize((314,349),Image.Resampling.NEAREST),(866,29))
    x,y=tob(trail[i]);zoom=full.crop((round(x-90),round(y-90),round(x+90),round(y+90)))
    img.paste(zoom.resize((234,234),Image.Resampling.NEAREST),(946,410))
def curve(d,box,arr,limits,i,unit,label,color,cmd=None):
    x,y,w,h=box;lo,hi=limits
    def Y(v):return round(y+h-(np.clip(v,lo,hi)-lo)/(hi-lo)*h)
    xx=np.rint(x+np.asarray(times)/max(.1,times[-1])*w).astype(int)
    txt(d,x,y-26,label+'  '+unit,font=title)
    for tick in np.linspace(lo,hi,3):
        yy=Y(tick);d.line((x,yy,x+w,yy),fill='#41525d');txt(d,x-44,yy-10,f'{tick:.1f}','#a8bac8')
    def series(a,c,width):
        yy=y+h-(np.clip(a,lo,hi)-lo)/(hi-lo)*h
        d.line(np.column_stack((xx,np.rint(yy))).ravel().tolist(),fill=c,width=width)
    if cmd is not None:series(cmd,'#f4ad42',2)
    series(arr,color,2)
    d.line((int(xx[i]),y,int(xx[i]),y+h),fill='white')
    for t in np.unique(np.linspace(0,max(1,int(times[-1])),6).astype(int)):
        if t<=times[-1]:txt(d,x+w*t/max(.1,times[-1]),y+h+1,str(t),'#b2c1ca')
    txt(d,x+w-34,y+h+1,'秒','#b2c1ca')
lidar=None
def draw(renderer,i,cfg,cloud_panel=None):
    global lidar
    r=rows[i];rec=records[int(r['round'])]
    data.qpos[:]=poses[i];mj.mj_forward(model,data)
    img=Image.new('RGB',(1200,682),bg);d=ImageDraw.Draw(img)
    for j,view in enumerate((cam,'gemini_pro_rgbd')):
        cam.lookat[:]=[*trail[i],.30]
        for k,v in [('azimuth',45),('elevation',-30),('distance',2.)]:setattr(cam,k,cfg.get(k,v))
        renderer.update_scene(data,camera=view)
        for p,selected in [(p,False) for p in rec['world_xy']]+([(rec['target_xy'],True)] if rec['target_xy'] is not None else []):
            g=renderer.scene.geoms[renderer.scene.ngeom];sz=.035 if selected else .02
            mj.mjv_initGeom(g,mj.mjtGeom.mjGEOM_SPHERE,np.full(3,sz),[*p,.025],np.eye(3).ravel(),np.array([1,.85,.03,1] if selected else [.08,1,.2,1],np.float32));renderer.scene.ngeom+=1
        img.paste(Image.fromarray(renderer.render()).resize((420,315)),(10+j*425,29))
    for x,s in [(10,'车外视角 · 拖动旋转'),(435,'Gemini 车载相机'),(866,'房间俯视图 · 上方为世界 +Y')]:txt(d,x,2,s,font=title)
    draw_map(img,i,rec)
    txt(d,946,382,'车身局部放大 · 3.6 m',font=title)
    txt(d,10,348,f"{'实时执行' if live else '执行回放'}  {times[i]:.2f} / {times[-1]:.2f} s     第 {r['round']} 轮     XY ({trail[i][0]:.2f}, {trail[i][1]:.2f}) m     航向 {math.degrees(float(r['heading_rad'])):+.1f}°",font=title)
    action={'inference timeout':'推理超时停车','goal reached':'到达终点','goal missed':'终点未达标','blocked':'前方受阻','plan':'准备下一轮','predicting':'等待推理','obstacle contact':'碰撞停车','track':'驱动','brake':'制动','tracking':('跟踪' if live or 'progress' in rec else '选点'),'no traversable prediction':'停车 · 无可通行目标','model STOP':'模型停车'}.get(r['action'],r['action'])
    source={'model + route':'模型与路线融合','route after STOP':'模型停车后路线接管','model':'模型航点','route recovery':'路线恢复','yaw to Ackermann arc':'航向转前进弧'}.get(rec['target_source'],rec['target_source'])
    txt(d,10,380,f"动作  {action}    来源  {source}    目标编号  {rec['selected'] or '—'}    转向指令  左 {float(r['steer_left_deg']):+.1f}° / 右 {float(r['steer_right_deg']):+.1f}°")
    txt(d,10,407,f"速度指令 {cmdv[i]:.2f} m/s     实测 {vel[i]:.3f} m/s     切向加速度 {acc[i]:+.2f} m/s²     已发生非地面接触 {sum(h['t']<=times[i] for h in hits)} 条")
    txt(d,10,439,'蓝线 参考路线    橙线 实际轨迹    紫色 车身 / 白线 车头    绿点 模型预测    黄点 执行目标')
    curve(d,(54,515,203,79),vel,(0.,max(.30,math.ceil(max(vel)*10)/10)),i,'m/s','平面速率','#62e5ad',cmdv)
    bound=max(1,math.ceil(max(np.abs(acc))))
    curve(d,(310,515,203,79),acc,(-bound,bound),i,'m/s²','切向加速度','#72ccef')
    txt(d,12,632,'绿线 实测   橙线 指令   白线 当前时刻','#c2ced7')
    txt(d,290,632,'加速度按 50 ms 速率差分','#c2ced7')
    if cloud_panel is None:
        if lidar is None or lidar.model is not model:lidar=LidarView(model)
        cloud_panel=lidar.panel(data)
    cloud,count=cloud_panel
    txt(d,550,463,f'Livox 环境点云 · {count} 点',font=title)
    img.paste(cloud,(550,491))
    txt(d,550,657,'车体坐标 · 白线朝前 · 蓝低 / 青中 / 黄高','#c2ced7')
    return img

def attach_live(folder,sim):
    global model,data,records,hits,out,rows,poses,times,trail,vel,acc,cmdv,live
    out=folder;model=sim;data=mj.MjData(model);records={};hits=[];rows=[];poses=[]
    times=[];trail=[];vel=[];acc=[];cmdv=[];live=True

def sample_live(sim,n,state,source,selected,target,predictions,speed_command,span):
    speed=float(np.linalg.norm(sim.qvel[:2]))
    acceleration=(speed-vel[-1])/span if span and vel else (acc[-1] if acc else 0.)
    heading=sim.body('base_link').xmat.reshape(3,3)[:2,1]
    xy=sim.body('base_link').xpos[:2].copy()
    r={'t_s':sim.time-.5,'round':n,'action':state,'x_m':xy[0],'y_m':xy[1],
       'heading_rad':math.atan2(heading[1],heading[0]),'speed_mps':speed,'tangential_accel_mps2':acceleration,
       'cmd_mps':speed_command,'steer_left_deg':math.degrees(sim.actuator('act_steer_fl').ctrl[0]),
       'steer_right_deg':math.degrees(sim.actuator('act_steer_fr').ctrl[0]),'forward_mps':float(heading@sim.qvel[:2])}
    records[n]=dict(target_source=source,selected=None if selected is None else selected+1,
                    target_xy=None if target is None else target.tolist(),world_xy=np.asarray(predictions).tolist())
    rows.append(r);poses.append(sim.qpos.copy());times.append(r['t_s']);trail.append(xy)
    vel.append(speed);acc.append(acceleration);cmdv.append(speed_command)
    return r

live=False
if __name__=='__main__':
    out=Path(sys.argv[1])
    rows=list(csv.DictReader((out/'drive_telemetry.csv').open()))
    poses=np.load(out/'drive_poses.npy')
    records={r['round']:r for line in (out/'rounds.jsonl').read_text().splitlines() if 'round' in (r:=json.loads(line))}
    hits=json.loads((out/'scene_contacts.json').read_text())['contacts']
    model=mj.MjModel.from_xml_path(str(base/'apartment_rover.xml'));data=mj.MjData(model)
    model.geom('mid360_fov_plane').rgba[3]=0
    times=np.array([float(r['t_s']) for r in rows])
    trail=np.array([[float(r['x_m']),float(r['y_m'])] for r in rows])
    vel=np.array([float(r['speed_mps']) for r in rows])
    acc=np.array([float(r['tangential_accel_mps2']) for r in rows])
    cmdv=np.array([float(r['cmd_mps']) for r in rows])
    with mj.Renderer(model,270,360,max_geom=10000) as renderer:
        idx=len(rows)-1;previous=None
        while not (out/'debug-close').exists():
            cfg=json.loads((out/'debug-control.json').read_text()) if (out/'debug-control.json').exists() else {}
            idx=min(len(rows)-1,max(0,int(cfg.get('index',idx))))
            state=(idx,cfg.get('azimuth'),cfg.get('elevation'),cfg.get('distance'))
            if state!=previous:
                img=draw(renderer,idx,cfg);img.save(out/'debug.tmp',format='JPEG',quality=90);os.replace(out/'debug.tmp',out/'debug.jpg');previous=state
            time.sleep(.04)
