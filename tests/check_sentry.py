# SPDX-License-Identifier: Apache-2.0
"""Check the pair of BSP profiles and their generated headers, using PyYAML."""
import argparse
from pathlib import Path
import re

import yaml


def parameters(module):
    return {k: v for item in module["args"] for k, v in item.items()}


def check(profile, kind, header):
    config = yaml.safe_load(Path("User", profile + ".yaml").read_text(encoding="utf-8"))
    modules = config["modules"]
    instances = {row["id"]: row for row in modules if "id" in row}
    assert [row["id"] for row in modules if row["module"].endswith("SynergeticGimbal")] == ["gimbal"]
    assert instances["gimbal"]["module"].endswith("/" + kind)
    args = parameters(instances["gimbal"])
    settings = args["param"]
    control = settings["control"]
    for axis, name in (("big", "motor_big_yaw"), ("pit", "motor_pit")):
        assert args[name] == name
        motor = parameters(instances[name])["param"]
        # Motor's abstract interface does not expose the DM driver's configured limit.
        assert float(str(motor["t_max"]).rstrip("f")) == float(
            str(control[axis + "_max_torque"]).rstrip("f")
        )
    assert settings["head_gyro_topic"] == "gimbal_gyro"
    assert settings["dr16_topic"] == "dr16_data"
    assert settings["auto_topic"] == "synergetic_auto_cmd"
    if profile == "sentry_auto":
        assert control["calibrated"] is False and control["auto_enabled"] is False
        assert all(control["mbc"]["enable_" + axis] is False
                   for axis in ("pit", "small_yaw", "big_yaw"))
    if header:
        text = header.read_text(encoding="utf-8")
        assert re.findall(r"static ((?:Auto)?SynergeticGimbal) gimbal\(", text) == [kind]
        assert f'#include "{kind}.hpp"' in text
        assert "gimbal(cmd, motor_pit, motor_small_yaw, motor_big_yaw," in text
        assert "tests/" not in text
        names = re.findall(r"\b((?:Auto)?SynergeticGimbal)::(Mode|Source|Signal)::(\w+)", text)
        expected = [("Mode", "RELAX"), ("Mode", "FOLLOW"), ("Mode", "AUTOPATROL"),
                    ("Source", "MANUAL"), ("Source", "AUTO_MID"), ("Source", "AUTO_BOT"),
                    ("Signal", "CHASSIS_RELAX"), ("Signal", "CHASSIS_FOLLOW")]
        assert sorted(names) == sorted((kind, group, item) for group, item in expected)
    return instances


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--sentry", type=Path)
    parser.add_argument("--sentry-auto", type=Path)
    paths = parser.parse_args()
    old = check("sentry", "SynergeticGimbal", paths.sentry)
    new = check("sentry_auto", "AutoSynergeticGimbal", paths.sentry_auto)
    assert list(old) == list(new)
    for key in old.keys() - {"gimbal", "event_binder"}:
        assert old[key] == new[key], key
    assert str(old["event_binder"]).replace("SynergeticGimbal::", "AutoSynergeticGimbal::") == str(new["event_binder"])
    print("Sentry profiles, motor limits and event mappings passed")
