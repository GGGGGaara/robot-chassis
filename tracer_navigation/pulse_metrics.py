"""Integrate timestamped pulse evidence; wheel distance is not a tape measurement."""
import math


def integral(samples, component, max_gap_s=None):
    if len(samples)<2:return None
    total=0.
    for a,b in zip(samples,samples[1:]):
        dt=b[0]-a[0]
        if not all(math.isfinite(v) for v in (*a,*b)) or dt<=0:return None
        if max_gap_s is not None and dt>max_gap_s:return None
        total+=dt*(a[component]+b[component])*.5
    return total


def summarize(commands, wheels):
    # Commands are held until the next publication; feedback is sampled.
    commanded=sum((b[0]-a[0])*a[1] for a,b in zip(commands,commands[1:]))
    gaps=[b[0]-a[0] for a,b in zip(wheels,wheels[1:])]
    return {'commanded_distance_m':commanded,
            'wheel_estimated_distance_m':integral(wheels,1,.3),
            'wheel_estimated_yaw_rad':integral(wheels,2,.3),
            'max_wheel_receive_gap_s':max(gaps,default=None),
            'distance_is_physical_measurement':False,
            'note':'Time-bounded velocity pulse, not a 3 cm position command. Compare wheel estimate with an external measurement.'}
