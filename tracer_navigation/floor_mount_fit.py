"""Estimate a stationary floor reference. The result is suitable for preview only."""
import math

import numpy as np
from scipy.spatial.transform import Rotation

from common import ground_correction, mount_matrix

MOUNT_FIELDS = ('x_m','y_m','z_m','roll_deg','pitch_deg','yaw_deg')


def estimate_plane(points, rng):
    x, y, z = points.T
    points = points[(x>.75)&(x<3.0)&(np.abs(y)<.95)&(np.abs(z)<.58)]
    if len(points)<500:
        raise ValueError('Too few returns in the floor fitting region')
    sample = points[rng.choice(len(points), min(len(points), 3000), replace=False)]
    design = np.column_stack((sample[:,:2],np.ones(len(sample))))
    best = np.zeros(len(sample),dtype=bool)
    for _ in range(260):
        rows = rng.choice(len(sample),3,replace=False)
        matrix = design[rows]
        if abs(np.linalg.det(matrix))<.03:
            continue
        plane = np.linalg.solve(matrix,sample[rows,2])
        if np.linalg.norm(plane[:2])>.75 or abs(plane[2])>.3:
            continue
        mask = abs(np.einsum('ij,j->i',design,plane)-sample[:,2])<.015
        if mask.sum()>best.sum():
            best = mask
    if best.sum()<max(300,.65*len(sample)):
        raise ValueError('No dominant floor plane')
    inliers = sample[best]
    span = np.percentile(inliers[:,:2],95,axis=0)-np.percentile(inliers[:,:2],5,axis=0)
    if (span < [.72,.56]).any():
        raise ValueError('Floor points lack range or width coverage')
    plane = np.linalg.lstsq(design[best],inliers[:,2],rcond=None)[0]
    rms = float(np.sqrt(np.mean((design[best]@plane-inliers[:,2])**2)))
    if rms>.009:
        raise ValueError('Floor plane residual is too high')
    return plane, {'samples':len(sample), 'inliers':int(best.sum()), 'rms_m':rms,
                   'horizontal_span_m':span.tolist()}


def estimate_preview_mount(frames, config, x_m=None):
    if len(frames)<18:
        raise ValueError('Need at least 18 fresh, distinct stationary scans')
    old = mount_matrix(config)
    planes = []
    fits = []
    estimates = []
    rng = np.random.default_rng(42)
    for indices in np.array_split(np.arange(len(frames)),3):
        points = np.concatenate([frames[i] for i in indices])
        points = points[np.isfinite(points).all(axis=1)]
        nominal = points @ old[:3,:3].T + old[:3,3]
        plane, quality = estimate_plane(nominal, rng)
        adjusted = ground_correction(*plane) @ old
        roll,pitch,_ = Rotation.from_matrix(adjusted[:3,:3]).as_euler('xyz',degrees=True)
        planes.append(plane)
        fits.append(quality)
        estimates.append([roll,pitch,adjusted[2,3]])
    spread = np.ptp(estimates,axis=0)
    if np.any(spread > [.7,.7,.015]):
        raise ValueError('Floor estimates changed between scan groups; keep the robot still on flat ground')
    roll,pitch,z = map(float,np.median(estimates,axis=0))
    previous = config['mount']
    mount = {'x_m':previous['x_m'] if x_m is None else float(x_m),
             'y_m':previous['y_m'], 'z_m':z, 'roll_deg':roll, 'pitch_deg':pitch,
             'yaw_deg':previous['yaw_deg']}
    return {'kind':'stationary_floor_preview','mount':mount, 'scan_count':len(frames),
            'fits':fits,'spread_roll_pitch_height':spread.tolist(),
            'plane_in_original_base_frame':np.median(planes,axis=0).tolist()}


def validated_mount(document):
    mount = document.get('mount', {})
    if (document.get('kind')!='stationary_floor_preview' or set(mount)!=set(MOUNT_FIELDS) or
            any(type(v) not in (int,float) or not math.isfinite(v) for v in mount.values())):
        raise ValueError('Invalid stationary floor preview mount')
    if (max(abs(mount[k]) for k in ('x_m','y_m'))>1. or not .10<=mount['z_m']<=1.5 or
            abs(mount['roll_deg'])>25 or abs(mount['pitch_deg'])>65 or abs(mount['yaw_deg'])>180):
        raise ValueError('Preview mount exceeds supported bounds')
    return {**mount,'verified':False,'source':'stationary floor fit; preview only'}
