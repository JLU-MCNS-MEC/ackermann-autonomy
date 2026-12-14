"""Inference process in LightNav's torch environment, separate from Habitat."""
import argparse
import json
import os
import sys
import time
from pathlib import Path

import numpy as np


def main():
    parser = argparse.ArgumentParser()
    for key in ('source','model','ipc'):
        parser.add_argument(key,type=Path)
    args = parser.parse_args()
    sys.path.insert(0,str(args.source/'src'))
    from lightnav.agent import build_agent
    agent = build_agent(str(args.model),task='vlnce',backend='hf')
    # The published VLNCE codebook accepts only its training-range speed prior.
    # These limits scale model outputs; the independent controller caps the rover at 0.30 m/s.
    agent.reset('', embodiment=dict(base_type='Ackermann steering',radius_m=.35,height_m=.75,
                                    max_lin_vel_mps=1.52,max_ang_vel_radps=3.142),camera='pinhole')
    request = args.ipc/'request.npz'
    while True:
        if not request.exists():
            time.sleep(.03)
            continue
        with np.load(request) as data:
            agent.instruction = str(data['instruction'])
            for frame in data['frames']:
                agent.observe(frame)
        request.unlink()
        pred = agent.predict()
        result = dict(waypoints=pred.waypoints.tolist(),stop=pred.is_stop,codes=pred.codes,
                      raw=pred.text,latency_ms=pred.latency_ms)
        temp = args.ipc/'response.tmp'
        temp.write_text(json.dumps(result))
        os.replace(temp,args.ipc/'response.json')


if __name__=='__main__':
    main()
