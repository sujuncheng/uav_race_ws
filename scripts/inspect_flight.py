#!/usr/bin/env python3
"""Build an offline, non-scoring telemetry view from onboard records only."""
import argparse
import json
import math
from pathlib import Path
import sys


def rows(path):
    if not path.is_file():
        return []
    with path.open(encoding="utf-8") as f:
        data = []
        for number, line in enumerate(f, 1):
            if not line.strip():
                continue
            try:
                data.append(json.loads(line))
            except json.JSONDecodeError:
                if line.endswith("\n"):
                    raise ValueError(f"{path.name} 第 {number} 行不是完整的 JSON")
                print(f"末行数据不完整，已略过 {path.name} 第 {number} 行", file=sys.stderr)
        return data


def describe(event):
    name = event.get("event", "")
    if name == "phase":
        return event["state"]
    if name == "task_code":
        return "读码 " + event.get("task", "")
    if name in ("pass", "entry", "miss"):
        return {"pass": "穿过", "entry": "进入", "miss": "补穿"}[name]+f" G{event['gate']}"
    if name == "turn":
        return "向西折返" if event["direction"] == "west" else "向东折返"
    if name in ("identified", "release_command", "release"):
        task = {"relay": "中继", "fire": "消防", "aid": "急救"}.get(event.get("payload"), "")
        return task + {"identified": "识别", "release_command": "释放指令", "release": "脱离反馈"}[name]
    return {"takeoff": "离地确认", "door_pass": "通过门洞", "bypass": "绕墙",
            "landing_marker": "确认标记", "request_land": "请求降落", "touchdown": "抵近地面",
            "abort": "中止 " + event.get("reason", ""), "servo_ack": "舵机回执"}.get(name)


def telemetry(directory):
    events = rows(directory/"events.jsonl")
    results = rows(directory/"flight.jsonl")
    if not results:
        raise ValueError("没有飞行采样。请查看 events.jsonl 和 result.json 中的预检或启动错误。")
    path = directory/"result.json"
    result = json.loads(path.read_text(encoding="utf-8")) if path.is_file() else {}
    signal = next((e.get("ros") for e in events if e.get("event") == "start"), result.get("signal"))
    timeline = []
    for e in events:
        label = describe(e)
        t = e.get("time")
        if t is None and signal is not None and "ros" in e:
            t = e["ros"] - signal
        if label and t is not None and t >= 0:
            timeline.append([round(t, 3), label])
    points = []
    for row in results:
        t = row["time"]
        p = row["pose"][:3]
        goal = row.get("goal")
        delay = 1000*(t-row["sample_time"]) if "sample_time" in row else None
        if not all(map(math.isfinite, (t, *p))) or t < 0:
            raise ValueError("采样时刻或位置含有无效值")
        if points and t < points[-1][0]-1e-3:
            raise ValueError("飞行时钟发生回跳，不能按正常时序复盘")
        points.append([round(t, 3), *[round(x, 4) for x in p],
                       [round(x, 4) for x in goal[:3]] if goal else None,
                       round(delay, 1) if delay is not None else None,
                       row["state"], row.get("controller", "")])
    return dict(points=points, events=sorted(timeline, key=lambda item: item[0]), reason=result.get("reason", "无终态记录"),
                mode="PX4 SITL" if result.get("sitl") else
                     ("运动学仿真" if result.get("simulation") else "机载日志"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="包含 flight.jsonl 的单场目录")
    args = parser.parse_args()
    try:
        data = telemetry(args.directory)
        template = Path(__file__).with_name("telemetry.html.in").read_text(encoding="utf-8")
        body = json.dumps(data, allow_nan=False, ensure_ascii=False, separators=(",", ":"))
        target = args.directory/"telemetry.html"
        if target.is_symlink():
            raise ValueError("输出文件是符号链接，已停止写入")
        target.write_text(template.replace("__TELEMETRY__", body.replace("<", "\\u003c")),
                          encoding="utf-8")
        print("机载记录复盘", target)
        return 0
    except (ValueError, OSError, TypeError, KeyError) as exc:
        print("无法复盘", exc, file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
