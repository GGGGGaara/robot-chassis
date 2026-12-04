"""Task-2 evidence summary; never mixes physical, synthetic and bag runs."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path


def finite_number(value):
    return type(value) in (int, float) and math.isfinite(value)


def stop_evidence_errors(report):
    """Check the saved independent evidence, not just the success flags.

    Times in wheel_samples are relative to the stop request. This audits the
    server receipt; it does not replace live freshness checks or tape measures.
    """
    evidence = report.get('stop_evidence')
    if not isinstance(evidence, dict):
        return ['stop_evidence_missing']
    errors = []
    if report.get('stop_confirmed') is not True or evidence.get('confirmed') is not True:
        errors.append('stop_not_confirmed')
    if evidence.get('disarm_response') is not True or evidence.get('nav2_ended') is not True:
        errors.append('backend_stop_incomplete')
    source = evidence.get('source')
    if not isinstance(source, str) or not source.endswith('/tracer/wheel_odom'):
        errors.append('independent_wheel_source_missing')
    gate = evidence.get('gate')
    if (not isinstance(gate, dict) or gate.get('mode') != 'hardware' or
            gate.get('armed') is not False or
            not all(finite_number(gate.get(k)) and gate[k] == 0 for k in ('linear', 'angular'))):
        errors.append('gate_stop_invalid')
    duration = evidence.get('stable_duration_s')
    if not finite_number(duration) or duration < .15:
        errors.append('stop_stability_insufficient')
    samples = evidence.get('wheel_samples')
    valid = isinstance(samples, list) and len(samples) >= 3
    previous = -1.
    seen = set()
    if valid:
        for sample in samples:
            if (not isinstance(sample, list) or len(sample) != 4 or
                    not all(finite_number(v) for v in sample[:3]) or
                    type(sample[3]) is not int or sample[3] < 1 or sample[3] in seen or
                    sample[0] < 0 or sample[0] <= previous or
                    abs(sample[1]) >= .01 or abs(sample[2]) >= .02):
                valid = False
                break
            previous = sample[0]
            seen.add(sample[3])
    if not valid:
        errors.append('independent_wheel_samples_invalid')
    return errors


def arrival_evidence_errors(report):
    errors = stop_evidence_errors(report)
    if (report.get('success') is not True or report.get('nav2_status') != 4 or
            report.get('action_status') != 4 or report.get('error') is not None):
        errors.append('action_not_successful')
    try:
        goal, pose = report['goal'], report['final']
        valid = (isinstance(goal, list) and isinstance(pose, list) and len(goal) == len(pose) == 3 and
                 all(finite_number(v) for v in goal + pose))
        valid = valid and math.dist(goal[:2], pose[:2]) <= .20 and abs(
            math.atan2(math.sin(goal[2]-pose[2]), math.cos(goal[2]-pose[2]))) <= .15
    except (KeyError, TypeError, ValueError):
        valid = False
    if not valid:
        errors.append('arrival_pose_invalid')
    return errors


def summarize(reports):
    groups={}
    for report in reports:
        platform=report.get('test_platform','unlabeled')
        target=report.get('target_location','unknown')
        # A coordinate UUID is a request identifier, not a physical named station.
        target='coordinate_requests' if target.startswith('coordinate:') else target
        group=groups.setdefault(platform,{}).setdefault(target,{'requests':0,'attempts':0,'verified_arrivals':0,
            'unknown_targets':0,'unconfirmed_stops':0,'failures':Counter(),'evidence_errors':Counter(),'position_errors_m':[],
            'yaw_errors_rad':[],'planned_lengths_m':[],'lio_distances_m':[],
            'wheel_estimated_distances_m':[],'straight_distances_m':[],'durations_s':[]})
        group['requests']+=1
        if str(report.get('error','')).startswith('unknown_target'):
            group['unknown_targets']+=1
        elif 'goal' in report:group['attempts']+=1
        errors=arrival_evidence_errors(report)
        valid=not errors
        if report.get('success') is True:group['evidence_errors'].update(errors)
        if valid:group['verified_arrivals']+=1
        else:group['failures'][report.get('error') or 'invalid_arrival_evidence']+=1
        if report.get('motion_requested') and stop_evidence_errors(report):group['unconfirmed_stops']+=1
        for source,dest in (('position_error_m','position_errors_m'),('yaw_error_rad','yaw_errors_rad'),
            ('planned_length_m','planned_lengths_m'),('lio_travelled_m','lio_distances_m'),
            ('wheel_estimated_distance_m','wheel_estimated_distances_m'),
            ('straight_distance_m','straight_distances_m'),('duration_s','durations_s')):
            value=report.get(source)
            if type(value) in (int,float) and math.isfinite(value):group[dest].append(value)
    for targets in groups.values():
        for group in targets.values():
            group['arrival_rate']=group['verified_arrivals']/group['attempts'] if group['attempts'] else None
            group['failures']=dict(group['failures'])
            group['evidence_errors']=dict(group['evidence_errors'])
    return {'groups':groups,'physical_scale_verified':False,'note':'Synthetic/bag/physical results are separate. No external tape measurement is inferred.'}


def main():
    parser=argparse.ArgumentParser();parser.add_argument('folder',type=Path);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();reports=[]
    for path in sorted(args.folder.glob('*.json')):
        value=json.loads(path.read_text())
        if 'run_id' in value and 'target_location' in value:reports.append(value)
    result=summarize(reports);args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2,ensure_ascii=False));print(json.dumps(result,indent=2,ensure_ascii=False))


if __name__=='__main__':main()
