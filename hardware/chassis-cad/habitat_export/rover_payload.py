"""Fill equipment omitted by the chassis GLB using the repository's MJCF geometry."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
from trimesh import transformations as tf

from habitat_rover_config import SPECS


def numbers(elem, attr):
    return np.fromstring(elem.get(attr, "0 0 0"), sep=" ")


def payload_meshes():
    root = Path(__file__).resolve().parent
    parts = {}
    xml = ET.parse(root.parent / 'mujoco/ackermann_rover.xml')
    colors = {m.get('name'): (255*numbers(m,'rgba')).astype('uint8')
              for m in xml.findall('.//material') if m.get('rgba')}
    convert = tf.rotation_matrix(-np.pi/2, [1,0,0])
    groups = {}

    def add(mesh, transform, elem, group):
        mesh.apply_transform(transform)
        mesh.visual.face_colors = colors[elem.get('material')]
        parts[elem.get('name')] = mesh
        groups.setdefault(group, []).append(mesh)

    def boxes(body, parent, group):
        pose = parent @ tf.translation_matrix(numbers(body,'pos')) @ tf.euler_matrix(*numbers(body,'euler'))
        for geom in body.findall('geom'):
            mesh = trimesh.creation.box(2*numbers(geom,'size'))
            add(mesh, pose @ tf.translation_matrix(numbers(geom,'pos')), geom, group)
        for child in body.findall('body'):
            boxes(child, pose, group)

    for name in ('legion_16in','raspberry_pi_ros'):
        boxes(xml.find(f'.//body[@name="{name}"]'), convert, name)

    # Place the MJCF cage relative to the requested optical center.
    # Its solid-cylinder ring proxy is hollowed to the dome radius.
    pose = tf.translation_matrix(SPECS.lidar_pos) @ tf.rotation_matrix(SPECS.lidar_ori[0],[1,0,0]) @ convert
    for geom in xml.findall('.//geom'):
        name = geom.get('name','')
        if name == 'mid360_cage_ring':
            r, h = numbers(geom,'size')
            add(trimesh.creation.annulus(.029,r,2*h),pose,geom,'cage')
        if name.startswith('mid360_cage_arch'):
            ends = numbers(geom,'fromto').reshape(2,3) - [0,0,.034]
            # Keep the MJCF feet and rail thickness; set the apex to the requested vehicle height.
            ends[1,2] = (.720 - SPECS.lidar_pos[1]) / np.cos(SPECS.lidar_ori[0])
            mesh = trimesh.creation.cylinder(radius=numbers(geom,'size')[0],segment=ends, sections=16)
            add(mesh,pose,geom,'cage')
    return parts, groups


def assembled_asset(out):
    scene = trimesh.load_scene(Path(__file__).with_name('ackermann_rover_habitat.glb'))
    parts, groups = payload_meshes()
    for name, mesh in parts.items():
        scene.add_geometry(mesh, node_name=name)
    path = out.resolve() / 'assembled_rover.glb'
    scene.export(path)
    return path, {key:trimesh.util.concatenate(meshes) for key,meshes in groups.items()}


def payload_returns(groups, dirs):
    distances = np.full(len(dirs), np.inf)
    labels = np.full(len(dirs), '', dtype='<U20')
    for name,mesh in groups.items():
        for ids in np.array_split(np.arange(len(dirs)), 96):
            locations, indices, _ = mesh.ray.intersects_location(
                np.tile(SPECS.lidar_pos,(len(ids),1)), dirs[ids],multiple_hits=False)
            indices = ids[indices]
            dist = np.linalg.norm(locations.reshape(-1,3)-SPECS.lidar_pos,axis=1)
            nearer = dist < distances[indices]
            labels[indices[nearer]] = name
            distances[indices[nearer]] = dist[nearer]
    return distances, labels
