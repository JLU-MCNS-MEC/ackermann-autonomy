"""Scene-only Livox-style returns, sampled at the current MJCF optical pose."""
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw


class LidarView:
    def __init__(self, model):
        self.model = model
        self.sensor = model.body('livox_mid360s_tilted').id
        self.dome = model.geom('mid360_dome').id
        self.base = model.body('base_link').id
        belongs = np.zeros(model.nbody, bool)
        belongs[self.base] = True
        for i in range(self.base + 1, model.nbody):
            belongs[i] = belongs[model.body_parentid[i]]
        self.rover_geoms = np.flatnonzero(belongs[model.geom_bodyid])
        az, el = np.meshgrid(np.deg2rad(np.arange(0, 360, 3)),
                             np.deg2rad(np.linspace(-7, 52, 24)))
        self.rays = np.stack((np.sin(az)*np.cos(el), np.cos(az)*np.cos(el),
                              np.sin(el)), axis=-1).reshape(-1, 3)
        self.prev_pose = None

    def scan(self, data):
        origin = data.geom_xpos[self.dome]
        attitude = data.xmat[self.sensor].reshape(3, 3)
        world = np.ascontiguousarray(self.rays @ attitude.T)
        n = len(world)
        ids = np.full(n, -1, np.int32)
        dist = np.full(n, -1.0)
        # Group 0 contains the apartment's visual surfaces. Exclude the robot,
        # including the optical dome, from this environment-only point layer.
        old = self.model.geom_group[self.rover_geoms].copy()
        try:
            self.model.geom_group[self.rover_geoms] = 5
            mj.mj_multiRay(self.model, data, origin, world.ravel(),
                           np.array([1,0,0,0,0,0], np.uint8), 1, -1, ids, dist, n, 10.)
        finally:
            self.model.geom_group[self.rover_geoms] = old
        keep = (ids >= 0) & (dist > 0) & (dist <= 10)
        xyz = origin + world[keep]*dist[keep,None]
        return (xyz-data.xpos[self.base]) @ data.xmat[self.base].reshape(3,3)

    def panel(self, data, pts=None):
        pose = np.r_[data.geom_xpos[self.dome], data.xmat[self.sensor]]
        if self.prev_pose is not None and np.array_equal(pose,self.prev_pose):
            return self.image, self.count
        if pts is None:
            pts = self.scan(data)
        self.prev_pose = pose.copy()
        self.count = len(pts)
        image = Image.new('RGB',(376,167),'#101d26')
        draw = ImageDraw.Draw(image)
        if len(pts):
            x,y,z = pts.T
            u = .82*x+.57*y
            v = -.27*x+.39*y+.88*z
            scale = min(172/max(2.,np.max(abs(u))),137/max(2.,np.ptp(v)))
            origin_v = 82 + scale*(np.max(v)+np.min(v))*.5
            heights=np.clip(z,0,2.6)
            colors=np.column_stack([np.interp(heights,[0,1.1,2.6],values)
                                    for values in ([55,70,255],[146,233,186],[235,152,60])])
            pixels=np.column_stack((188+scale*u,origin_v-scale*v))
            # Preserve depth order at overlapping points, including pixel rounding.
            for i in np.argsort(.56*x-.8*y+.45*z):
                px,py=pixels[i]
                draw.rectangle((px,py,px+1,py+1),fill=tuple(colors[i].astype(int)))
            draw.ellipse((185,origin_v-3,191,origin_v+3),fill='white')
            draw.line((188,origin_v,188+.57*scale,origin_v-.39*scale),fill='white',width=2)
        self.image=image
        return image,self.count
