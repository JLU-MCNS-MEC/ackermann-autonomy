"""Offline checks for this calibration snapshot. No ROS nodes or hardware are started."""
from pathlib import Path
import ast
import shlex
import hashlib
import json
import subprocess
import numpy as np
import yaml

root = Path(__file__).resolve().parents[1]
record = root / 'calibration/2026-12-13'
config = root / 'config'

def read(p):
    return json.loads(p.read_text())

def check(value, label):
    if not value:
        raise ValueError(label)

def main():
    for base in [config, root/'camera', root/'tools', root/'calibration']:
        for path in base.rglob('*'):
            if any(part.startswith('.') for part in path.relative_to(base).parts):
                continue
            if path.suffix == '.py':
                ast.parse(path.read_text(), filename=str(path))
            elif path.suffix == '.json':
                read(path)
            elif path.suffix in ('.yaml', '.rviz'):
                yaml.safe_load(path.read_text())
            elif path.suffix == '.sh':
                subprocess.run(['bash','-n',path],check=True)
    for script in root.glob('*.sh'):
        subprocess.run(['bash','-n',script],check=True)
    path = config / 'livox-gemini-extrinsics.json'
    ext = read(path)
    timing = read(config / 'livox-gemini-timing.json')
    check(ext['state']=='validation_passed' and timing['state']=='validated', 'validation flags')
    check(timing['rgb']['extrinsics_sha256']==hashlib.sha256(path.read_bytes()).hexdigest(),'timing/extrinsics mismatch')
    mat = np.array(ext['T_rgb_from_livox'])
    rot = mat[:3,:3]
    check(mat.shape==(4,4) and np.isfinite(mat).all(), 'transform')
    np.testing.assert_allclose(rot.T@rot, np.eye(3), atol=1e-6)
    np.testing.assert_allclose(np.linalg.det(rot), 1., atol=1e-6)
    np.testing.assert_equal(mat[3], [0,0,0,1])
    original = np.array(read(record/'rig/initial-plane-fit.json')['T_rgb_from_livox'])
    original[:3,3] += ext['translation_correction_m']
    np.testing.assert_allclose(mat, original, atol=1e-12, rtol=0)
    check(ext['square_mm']==[29.75,29.75], 'board')
    for i,pose in enumerate(ext['fitting']+ext['validation'],1):
        check(pose['name']==f'pose-{i:02d}', 'pose order')
        report=read(record/'rig'/("pose-%02d-check.json"%i))
        check(report['corners']==54 and report['lidar_points']==pose['board_points'], 'pose observations')
    check(len(ext['fitting'])==4 and len(ext['validation'])==2,'held-out poses')
    intr=read(config/ext['rgb_profile'])['rgb_intrinsics']
    check([intr['width'],intr['height']]==[2560,1440],'RGB profile')
    runs=read(record/'timing/timing-comparison.json')
    check(len(runs)==2 and runs==timing['rgb']['runs'],'timing logs')
    offsets=[]
    for run in runs:
        result=read(record/'timing'/(run['recording']+'.json'))
        check(result==run['trajectory'],'trajectory')
        offsets += [result['rgb_minus_livox_event_time_ms'],run['point_plane_ms']]
    check(round(np.mean(offsets))==timing['rgb_minus_livox_ms']==28,'RGB offset')
    settings=yaml.safe_load((config/'fastlio-mid360s.yaml').read_text())['/**']['ros__parameters']
    check(settings['mapping']['align_gravity'] and not settings['mapping']['extrinsic_est_en'],'FAST-LIO2 config')
    for template in (root/'desktop').glob('*.in'):
        for line in template.read_text().splitlines():
            if line.startswith('Exec='):
                check(Path(shlex.split(line[5:])[0].replace('@WORKSPACE@',str(root))).is_file(),line)
    print('OK: syntax, 4+2 poses, fixed rig, RGB 1440p, -28 ms, gravity alignment, desktop paths')

if __name__ == '__main__':
    main()
