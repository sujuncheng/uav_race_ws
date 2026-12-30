"""Shared startup checks. No node, topic, service or flight hardware is opened here."""
import argparse
from pathlib import Path
import sys

import cv2
import yaml

from .control import Guidance
from .mission import Mission
from .perception import Perception
from .sensors import Frames


class Settings:
    def __init__(self, cfg, *, simulation=False):
        if not isinstance(cfg, dict):
            raise ValueError("车辆配置须为 YAML 映射")
        issues = []
        if not simulation:
            if cfg.get("calibrated") is not True:
                issues.append("calibrated 未启用。请先完成实际测量和无桨验证")
            if cfg.get("simulation", False) is not False or cfg.get("sitl", False) is not False:
                issues.append("实机配置不能启用 simulation 或 sitl")
        self.channel = cfg.get("start_channel", 0)
        if type(self.channel) is not int or not 0 <= self.channel <= 18:
            issues.append("start_channel 应为 0（机载发令）或 1 到 18 的 RC 通道号")

        def load(key, cls):
            try:
                if not isinstance(cfg.get(key), dict):
                    raise ValueError("缺少配置节或格式错误")
                return cls(cfg[key])
            except (KeyError, TypeError, AttributeError, OverflowError, ValueError,
                    RuntimeError, OSError, cv2.error) as error:
                issues.append(f"{key} 配置错误  {error}")
                return None

        self.mission = load("mission", Mission)
        self.guidance = load("guidance", Guidance)
        self.frames = load("sensors", Frames)
        self.vision = load("perception", Perception)
        if issues:
            raise ValueError("\n".join(issues))


def main():
    parser = argparse.ArgumentParser(description="离线检查实机 YAML，不连接飞控或 ROS Master")
    parser.add_argument("vehicle", type=Path)
    args = parser.parse_args()
    try:
        cfg = yaml.safe_load(args.vehicle.read_text(encoding="utf-8"))
        settings = Settings(cfg)
    except (ValueError, OSError, yaml.YAMLError) as exc:
        print("配置检查未通过", file=sys.stderr)
        print(exc, file=sys.stderr)
        return 2
    print("配置文件可解析，尚未检查实际设备、话题、定位和飞行状态。")
    print("启动方式", "RC 通道 "+str(settings.channel) if settings.channel else "机载 Trigger")
    print("相机光心偏移 (m)", settings.frames.offset.tolist())
    body = settings.mission.body
    print("机身半径和规划半径 (m)", body.radius, body.width)
    print("绿半环规划中心低于门心 (m)", round(body.half_ring_depth, 4))
    print("当前包络至封板的剩余竖向距离 (m)", round(body.half_ring_depth-body.height, 4))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
