"""Verify saved event timing independently, without loading ROS or connecting."""
import argparse
import json
from pathlib import Path
from statistics import median


def verify(folder):
    path = folder/"final-report.json"
    result = json.loads((path if path.exists() else folder/"report.json").read_text())
    if result["outcome"] != "saved" or result["echo_ns"] is None:
        raise ValueError("no completed echo trial")
    start = result["baseline_ns"]
    t1 = result["echo_ns"]
    rows = {k: [] for k in ("live", "slam", "src", "accepted")}
    with (folder/"events.jsonl").open() as f:
        for line in f:
            event = json.loads(line)
            key = event["kind"]
            if key in ("live", "slam"):
                rows[key].append((event["t_ns"], event["ros_ns"], event["roi"]))
            elif key in ("src","accepted"):
                count = len(event["hits"]) if key == "src" else event["hits"]
                rows[key].append((event["t_ns"], count, event["source_ns"]))
    samples = rows["accepted"] or rows["src"]
    if not all(all(a < b for a,b in zip(x[2], y[2])) for x,y in zip(samples,samples[1:])):
        raise ValueError("device timestamps failed to advance")
    echo = next(a[0] for a,b,c in zip(samples,samples[1:],samples[2:])
                if a[0] > start and min(a[1],b[1],c[1]) >= 3)
    if echo != t1:
        raise ValueError("echo time mismatch")
    periods = [(y[0]-x[0])/1e6 for x,y in zip(samples,samples[1:]) if t1-1e9 <= y[0] <= t1+2e9]
    audit = dict(wait_s=(t1-start)/1e9, samples=len(samples), median_period_ms=median(periods),
                 max_period_near_echo_ms=max(periods), maps={})
    for key in ("live","slam"):
        updates = []
        for row in rows[key]:
            if not updates or row[1] != updates[-1][1]:
                updates.append(row)
        baseline = [r for r in updates if r[0] <= start][-1]
        prior = [r for r in updates if r[0] < t1][-1]
        subsequent = [r for r in updates if r[0] >= t1]
        first = next((a[0] for a,b in zip(subsequent,subsequent[1:])
                      if any(old <= 0 and pre <= 0 and x > 0 and y > 0
                             for old,pre,x,y in zip(baseline[2],prior[2],a[2],b[2]))), None)
        if first != result["maps"][key]["first_ns"]:
            raise ValueError("map change time mismatch: "+key)
        audit["maps"][key] = dict(distinct_after_echo=len(subsequent),
                                  delay_ms=None if first is None else (first-t1)/1e6,
                                  baseline_occupied=sum(v>0 for v in baseline[2]),
                                  final_occupied=sum(v>0 for v in updates[-1][2]))
    return audit


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    folder = parser.parse_args().folder
    text = json.dumps(verify(folder), indent=2)
    (folder/"audit.json").write_text(text+"\n")
    print(text)
