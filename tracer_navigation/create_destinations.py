"""Create explicit A/B configuration from measured map poses; no ROS or movement."""
import argparse
import hashlib
import json
import math
from pathlib import Path


def document(map_sha,a,b):
    if len(map_sha)!=64 or any(c not in '0123456789abcdef' for c in map_sha):raise ValueError('Invalid map SHA256')
    for pose in (a,b):
        if len(pose)!=3 or any(type(v) not in (int,float) or not math.isfinite(v) for v in pose):raise ValueError('Require finite x_m y_m yaw_rad')
    if math.dist(a[:2],b[:2])<.05:raise ValueError('A and B must be distinct measured locations')
    return {'frame_id':'map','units':'m','map_sha256':map_sha,'locations':{'A':list(a),'B':list(b)}}


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--a',nargs=3,type=float,required=True,metavar=('X_M','Y_M','YAW_RAD'))
    parser.add_argument('--b',nargs=3,type=float,required=True,metavar=('X_M','Y_M','YAW_RAD'))
    parser.add_argument('--map-source',type=Path,default=Path(__file__).parent/'generated/map_source.json')
    parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    source=json.loads(args.map_source.read_text());actual=hashlib.sha256(Path(source['source']).read_bytes()).hexdigest()
    if actual!=source['sha256']:raise SystemExit('Generated/source map mismatch')
    result=document(actual,args.a,args.b);args.output.parent.mkdir(parents=True,exist_ok=True)
    with args.output.open('x',encoding='utf-8') as stream:json.dump(result,stream,indent=2)
    print('Registered A/B configuration created (not field-validated): '+str(args.output))


if __name__=='__main__':main()
