"""可选步骤。仅从指定的 M01 三次已结算运行提取公开回放数据。"""
import bisect
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

CODE = "b10bee0bda081258f7124c1eecff11d2b4ed7030"
PREFIX = "plan-101-M01-standard-clean-fixed-"
CONFIGS = ("navfn-mppi", "rrt-mppi", "navfn-dwb")
OUT = Path(__file__).with_name("replay.json")


def first_three(path):
    with path.open(encoding="utf8") as f:
        header = ""
        for line in f:
            header += line
            if '"records": [' in line:
                break
        assert json.loads(header + "]}")["commit"] == CODE
        for suffix in CONFIGS:
            block = ""
            for line in f:
                block += line
                if line.rstrip() in ("    },", "    }"):
                    break
            row = json.loads(block.strip().rstrip(","))
            assert row["id"] == PREFIX + suffix and row["split"] == "development"
            assert row["contact"] is False and not row["issues"]
            yield row


def extract(folder, row):
    task = json.loads((folder / "task.json").read_bytes())
    assert task["route_xy_yaw"] == row["route"] == [[-2.5, 0, 0], [2.4, 0, 0]]
    assert task["map"] == "M01" and task["seed"] == 101
    goal = json.loads((folder / "goals.jsonl").read_bytes())
    assert goal["goal"] == row["route"][1]
    start, duration = goal["start"], row["duration"]
    assert abs(goal["end"] - start - duration) < 1e-6
    assert row["success"] == (goal["result"] == "SUCCEEDED")
    geometry = [[b[k] for k in ("name", "x", "y", "w", "d")]
                for b in json.loads((folder / "geometry.json").read_bytes())]
    with (folder / "truth.csv").open() as f:
        poses = [r for r in csv.DictReader(f) if r["name"] == "rover01"]
    times = [float(r["t"]) for r in poses]
    assert times == sorted(times)
    samples = []
    for tick in range(math.ceil(duration * 10) + 1):
        t = min(tick / 10, duration)
        k = bisect.bisect_left(times, start + t)
        j = min([k - 1, k], key=lambda i: abs(times[i] - (start + t)))
        assert abs(times[j] - (start + t)) < .03
        pose = poses[j]
        yaw = 2 * math.atan2(float(pose["qz"]), float(pose["qw"]))
        samples.append([t, round(times[j] - start, 4), round(float(pose["x"]), 5),
                        round(float(pose["y"]), 5), round(yaw, 5)])
    plans = []
    with (folder / "timing.jsonl").open() as f:
        for line in f:
            topic, reception, _, _, points = json.loads(line)
            if topic == "plan" and start <= reception <= goal["end"]:
                plans.append([round(reception - start, 5), [[round(x, 4), round(y, 4)] for x, y in points]])
    assert plans and plans == sorted(plans, key=lambda e: e[0])
    hashes = {name: hashlib.sha256((folder / name).read_bytes()).hexdigest()
              for name in ("goals.jsonl", "geometry.json", "task.json", "truth.csv", "timing.jsonl")}
    print(folder.name, duration, len(samples), len(plans), samples[-1], goal["result"])
    return geometry, dict(id=row["id"], duration=duration, reached=row["success"],
                          result=goal["result"], poses=samples, plans=plans, sha256=hashes)


if __name__ == "__main__":
    root = Path(sys.argv[1])
    data = dict(commit=CODE, runs=[])
    for row in first_three(root / "environment/nav-live.json"):
        blocks, run = extract(root / "experiments/nav-v1" / row["id"], row)
        assert blocks == data.setdefault("blocks", blocks)
        data["route"] = row["route"]
        data["runs"].append(run)
    assert [r["reached"] for r in data["runs"]] == [True, True, False]
    OUT.write_bytes(json.dumps(data, separators=(",", ":"), allow_nan=False).encode())
