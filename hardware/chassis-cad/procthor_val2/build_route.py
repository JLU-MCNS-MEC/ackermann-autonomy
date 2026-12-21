"""Compile the official apartment and measure traversable routes for the 3030 rover."""
import argparse, json, heapq, math, sys
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import mujoco as mj
from PIL import Image,ImageDraw
from scipy.ndimage import distance_transform_edt

out=Path(__file__).resolve().parent
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('lightnav_source',type=Path)
parser.add_argument('--scene-only',action='store_true',help='Use the saved reference route')
parser.add_argument('--alternate', type=Path, help='Save a second long route and leave the default scene and route intact')
parser.add_argument('--clearance-target', type=Path, help='Replan the alternate long approach with extra clearance around the given target')
parser.add_argument('--curvature-cap', type=float, help='Limit planning arcs in inverse metres when replanning')
parser.add_argument('--envelope', choices=['standard', 'medium', 'wide'], help='Occupancy rectangle for a curvature-limited route')
args=parser.parse_args()
if args.curvature_cap is not None and (not args.clearance_target or not 0 < args.curvature_cap <= 1.30):
    parser.error('Use --clearance-target and a curvature cap in (0, 1.30]')
if args.envelope and args.curvature_cap is None:
    parser.error('--envelope requires --curvature-cap')
cap = args.curvature_cap or 1.30
if args.clearance_target and not args.alternate:
    parser.error('--clearance-target requires --alternate')
if args.alternate and (args.scene_only or args.alternate.exists()):
    parser.error('Use a fresh --alternate path without --scene-only')
demo=args.lightnav_source.resolve()/'mujoco_demo'
sys.path.insert(0,str(demo))
from vln_mujoco.model import load_scene_xml,INDOOR
base=out.parent/'mujoco'
root=load_scene_xml()
root.find('visual/quality').set('shadowsize','1024')
rover=ET.parse(base/'ackermann_rover.xml').getroot()
for item in rover.find('asset'):
    if item.tag=='texture' or item.get('name')=='floor_mat':continue
    if item.get('file'):item.set('file',str(base/'meshes'/item.get('file')))
    root.find('asset').append(item)
body=rover.find("worldbody/body[@name='base_link']")
body.set('pos','8.2 13.6 0.012')
body.set('euler','0 0 '+str(INDOOR.spawn[2]-math.pi/2))
root.find('worldbody').append(body)
root.append(rover.find('actuator'))
root.find('option').set('timestep','.002')
path=out/'apartment_rover.xml'
if not args.alternate:ET.ElementTree(root).write(path)
if args.scene_only:
    sys.exit(0)
# A vertically extruded probe queries the compiled collision meshes at chassis height.
probe=ET.SubElement(root.find('worldbody'),'body',name='route_probe',mocap='true')
ET.SubElement(probe,'geom',type='cylinder',name='route_probe',size='.03 .36',contype='0',conaffinity='0')
model=mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
data=mj.MjData(model);mj.mj_forward(model,data)
coll=(model.geom_contype!=0)|(model.geom_conaffinity!=0)
robot=model.body('base_link').id
isrobot=np.zeros(model.nbody,bool);isrobot[robot]=True
for i in range(robot+1,model.nbody):isrobot[i]=isrobot[model.body_parentid[i]]
coll &= ~isrobot[model.geom_bodyid]
coll &= model.geom_type!=mj.mjtGeom.mjGEOM_PLANE
cent=data.geom_xpos+np.einsum('ijk,ik->ij',data.geom_xmat.reshape(-1,3,3),model.geom_aabb[:,:3])
ext=np.einsum('ijk,ik->ij',abs(data.geom_xmat.reshape(-1,3,3)),model.geom_aabb[:,3:])
low,high=cent-ext,cent+ext
ids=np.where(coll & (low[:,2]<.74) & (high[:,2]>.025))[0]
pid=model.geom('route_probe').id
res=.08
mask=np.zeros((211,190),bool)
for gid in ids:
    lo=np.maximum(0,np.floor((low[gid,:2]-.09)/res).astype(int))
    hi=np.minimum([189,210],np.ceil((high[gid,:2]+.09)/res).astype(int))
    for y in range(lo[1],hi[1]+1):
        for x in range(lo[0],hi[0]+1):
            if mask[y,x]:continue
            data.geom_xpos[pid]=[x*res,y*res,.385]
            if mj.mj_geomDistance(model,data,pid,int(gid),.065,None)<.032:mask[y,x]=1
rooms=json.load(open(INDOOR.source.with_name('val_2.json')))['rooms']
inside=Image.new('1',(190,211));draw=ImageDraw.Draw(inside)
for room in rooms:draw.polygon([(p['x']/res,p['z']/res) for p in room['floorPolygon']],fill=1)
clear=distance_transform_edt(~mask & np.array(inside))*res
# Quantized heading for collision lookup. Inflate the rectangle for grid and heading quantization.
from scipy.ndimage import binary_dilation
occupied=mask | ~np.array(inside)
bins=48
angle_step=2*math.pi/bins
u,v=np.meshgrid(np.arange(-7,8)*res,np.arange(-7,8)*res)
invalid=[]
envelope = args.envelope or ('wide' if args.clearance_target else 'standard')
half_length,half_width={'standard':(.37,.32), 'medium':(.39,.345), 'wide':(.415,.37)}[envelope]
for n in range(bins):
    t=n*angle_step
    footprint=(abs(u*np.cos(t)+v*np.sin(t))<half_length)&(abs(-u*np.sin(t)+v*np.cos(t))<half_width)
    invalid.append(binary_dilation(occupied,footprint))
# Integrate rear-axle motion, checking center positions along forward-only arcs.
half=.435/2
starts=(8.2,13.6,INDOOR.spawn[2])
def cell(x,y,t):return (round(y/res),round(x/res),round(t/angle_step)%bins)
def action(p,k):
    x,y,t=p
    cx=x-half*math.cos(t);cy=y-half*math.sin(t)
    samples=[]
    for step in range(1,7):
        ds=step*.048; a=t+k*ds
        X=cx+(ds*math.cos(t) if not k else (math.sin(a)-math.sin(t))/k)+half*math.cos(a)
        Y=cy+(ds*math.sin(t) if not k else (math.cos(t)-math.cos(a))/k)+half*math.sin(a)
        h,g,b=cell(X,Y,a)
        if not(0<=h<211 and 0<=g<190) or invalid[b][h,g]:return None
        samples.append((X,Y,a))
    return samples
st=cell(*starts); poses={st:starts};dist={st:0};parent={};q=[(0,st)]
while q:
    cost,a=heapq.heappop(q)
    if cost!=dist[a]:continue
    for k in [0,cap/2,-cap/2,cap,-cap]:
        traj=action(poses[a],k)
        if traj is None:continue
        b=cell(*traj[-1])
        new=cost+.288+.008*abs(k)
        if new<dist.get(b,1e9):
            dist[b]=new;parent[b]=(a,k);poses[b]=traj[-1];heapq.heappush(q,(new,b))
end=max(dist,key=lambda a: math.dist(starts[:2],poses[a][:2]))
if args.alternate:
    # Find a long approach to a different goal with room to brake.
    choices=(a for a in dist if 21 < dist[a] < 28 and clear[a[:2]] >= .72)
    if args.clearance_target:
        target=json.loads(args.clearance_target.read_text())
        if args.curvature_cap:
            # Reuse the target's known stopping area, including narrow terminal rooms.
            choices=(a for a in dist if 20 < dist[a] < 60)
        def score(a):
            heading=math.remainder(poses[a][2]-target['yaw_rad'][-1],2*math.pi)
            return math.dist(poses[a][:2],target['goal'])+(.04 if args.curvature_cap else .2)*abs(heading)
        end=min(choices,key=score,default=None)
        if end is None or math.dist(poses[end][:2],target['goal'])>.10:
            raise RuntimeError("No long approach within goal tolerance")
    else:
        end=max(choices,key=lambda a:(math.dist(poses[a][:2], poses[end][:2]), a))
print('reachable oriented states',len(dist),'distance',dist[end],flush=True)
route=[]
while end!=st:
    a,k=parent[end];route.append(action(poses[a],k));end=a
trace=[starts]+[p for arc in reversed(route) for p in arc]
xy=np.array(trace)[:,:2]
names=[]
for x,y in xy:
    for r in rooms:
        poly=[(p['x'],p['z']) for p in r['floorPolygon']]
        if sum((a[1]>y)!=(b[1]>y) and x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0] for a,b in zip(poly,poly[1:]+poly[:1]))%2:
            label=r['roomType']+' '+r['id']
            if not names or names[-1]!=label:names.append(label)
            break
result=dict(source='Ai2 MolmoSpaces ProcTHOR val_2, CC BY 4.0; LightNav-0.5 demo',route_type='forward Ackermann reference, swept rectangle, 0.08 m grid, 48 headings',room_sequence=names,start=xy[0].tolist(),goal=xy[-1].tolist(),length_m=np.linalg.norm(np.diff(xy,axis=0),axis=1).sum(),waypoints_xy=xy.tolist(),yaw_rad=[p[2] for p in trace])
if args.curvature_cap:
    result.update(curvature_limit=cap, envelope=envelope, requested_goal=target['goal'])
(args.alternate or out/'reference_route.json').write_text(json.dumps(result,indent=2))
print({k:v for k,v in result.items() if k not in ('waypoints_xy','yaw_rad')})
if args.alternate:sys.exit(0)
im=Image.fromarray(np.where(~np.array(inside),35,np.where(mask,70,np.where(clear<.43,145,232))).astype('uint8')).convert('RGB').transpose(Image.Transpose.FLIP_TOP_BOTTOM).resize((760,844),Image.Resampling.NEAREST)
d=ImageDraw.Draw(im);pts=[(x/res*4,(210-y/res)*4) for x,y in xy];d.line(pts,fill='#1464ca',width=5)
for pt,color in [(pts[0],'green'),(pts[-1],'red')]:
    x,y=pt;d.ellipse([x-8,y-8,x+8,y+8],fill=color)
im.save(out/'reference_route.png')
