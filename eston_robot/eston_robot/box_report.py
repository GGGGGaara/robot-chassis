"""Rebuild a standalone visual comparison from one recorded box session."""
import argparse
from html import escape
import json
from pathlib import Path

import numpy as np

from .box_monitor import AXIS, inside


def render(folder):
    path = folder/"final-report.json"
    report = json.loads((path if path.exists() else folder/"report.json").read_text())
    bounds = report["bounds_xy_m"]
    mask = inside(AXIS[None, :], AXIS[:, None], bounds)
    mode = "历史场景＋模拟箱子" if report["platform"].startswith("synthetic") else "实车只读"
    times = {key: [] for key in ("live", "slam", "src")}
    echo = report["echo_ns"]
    with (folder/"events.jsonl").open() as events:
        for line in events:
            row = json.loads(line)
            if row["kind"] not in times:
                continue
            dt = (row["t_ns"]-(echo or report["start_ns"]))/1e9
            if -1 <= dt <= 10:
                count = len(row["hits"]) if row["kind"] == "src" else sum(v > 0 for v in row["roi"])
                times[row["kind"]].append((dt, count))
    parts = ['''<!doctype html><meta charset="utf-8"><title>静止放箱记录</title>
<style>body{margin:3% auto;max-width:960px;font:16px/1.65 system-ui;color:#173248}
section{display:flex;gap:20px}figure{margin:0;flex:1}svg{width:100%}small,figcaption{color:#416273}
h2{margin:30px 0 6px}strong{color:#ad4526}</style>''',
             f'<h1>静止放箱记录 · {mode}</h1>{escape(folder.name)} · {escape(report["outcome"])}',
             f'<p>试验区域 X {bounds[0]} 至 {bounds[1]} m，Y {bounds[2]} 至 {bounds[3]} m。'
             '每格 5 cm。红色为区域内新增占用，灰色为未知，深色为已有占用。车头朝右。</p>']
    if report.get("stationary_profile"):
        parts.append("<p>静止试验专用配置。具体参数见本会话的 slam.yaml。</p>")
    if report.get("outcome") != "saved":
        parts.append("<p><strong>会话未正常完成，不能用作验收结果。</strong></p>")
    if echo is not None:
        parts.append('<h2>回波与占用格变化</h2>横轴为相对首次持续回波的秒数。纵轴为回波点数或占用格数。'
                     '<p style="color:#076d6a">前雷达回波　<span style="color:#1362ad">实时图</span>　'
                     '<span style="color:#b54a29">SLAM 图</span></p><svg viewBox="0 0 940 225">')
        peak = max([1]+[y for rows in times.values() for x,y in rows])
        for i in range(-1,11):
            x = 45+78*(i+1)
            parts.append(f'<path d="M{x} 10V190" stroke="#d7dfe5"/><text x="{x-5}" y="213">{i}</text>')
        for i in sorted({0, peak//2, peak}):
            y = 190-174*i/peak
            parts.append(f'<text x="6" y="{y+5}">{i}</text><path d="M40 {y}h870" stroke="#d7dfe5"/>')
        for key,color in zip(("src","live","slam"), ("#076d6a","#1362ad","#b54a29")):
            points = " ".join(f"{45+78*(x+1):.1f},{190-174*y/peak:.1f}" for x,y in times[key])
            parts.append(f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="2"/>')
        parts.append('</svg>')
    for key,title in (("live","实时导航栅格"), ("slam","SLAM 地图")):
        data = report["maps"][key]
        delay = data["delay_ms"]
        label = (f"首次稳定新增 {data['first_new_occupied']} 格，延迟 {delay:.1f} ms"
                 if delay is not None else dict(no_echo="缺少连续回波", no_baseline="未建立基线",
                     no_fresh_map="未收到新鲜地图", not_observed="观察期内未见稳定新增")[data["state"]])
        parts.append(f'<h2>{title}</h2><strong>{label}</strong>　结束时新增 {data["new_occupied"]} 格<section>')
        before = folder/f"{key}-before.npy"
        if before.exists():
            base = np.load(before)
            for suffix,name in (("before","放箱前"),("first","首次稳定更新"),("after","结束时")):
                image = folder/f"{key}-{suffix}.npy"
                if not image.exists():
                    continue
                grid = np.load(image)
                parts.append(f'<figure><figcaption>{name}</figcaption><svg viewBox="0 0 44 42" shape-rendering="crispEdges">')
                for y in range(19,61):
                    for x in range(36,80):
                        v = grid[y,x]
                        color = ("#e65434" if mask[y,x] and v>0 and base[y,x]<=0 else
                                 "#183247" if v>0 else "#b6c4cf" if v<0 else "#f2f5f7")
                        parts.append(f'<rect x="{x-36}" y="{60-y}" width="1" height="1" fill="{color}"/>')
                l,r,b,t = bounds
                parts.append(f'<rect x="{4+l*20}" y="{21-t*20}" width="{(r-l)*20}" height="{(t-b)*20}" '
                             'stroke="#e69519" fill="none" stroke-width=".18"/></svg></figure>')
        parts.append('</section>')
    parts.append('<p>计时采用同一进程的单调时钟，包含传输后的软件处理和回调等待。'
                 '连续三帧每帧至少三个回波点，连续两张地图有重合新增格，分别回溯到第一帧。</p>')
    (folder/"comparison.html").write_text("".join(parts), encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    render(parser.parse_args().folder)
