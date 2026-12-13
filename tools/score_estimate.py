#!/usr/bin/env python3
"""按官方公式给 estimate 输出打分，并按距离段 / From 端口是否见过 /
Gap Block 几何类别分组。

用法：
    python3 tools/score_estimate.py ANSWERS.csv RESULT.csv [SEEN.csv]

ANSWERS.csv 为 From,To,delay（例如 vtr_exact_label_gen 的输出），RESULT.csv
为 estimate 的 From,To,Delay 输出，两者逐行对应。可选的 SEEN.csv（例如
公开答案）用于把行分成 From 端口“已见 / 未见”两组。

单行得分 = 100 * (1 - tanh(4 * |估计 - 真值| / 真值))；真值为 0 时估计也
必须为 0 才得满分。

Block 类别取自 data/arch/SRB_Gap.json 中可水平穿越、不可竖直穿越的 Block：
  cross same band  两端分处 Block 两侧且都在同一 Block 的行范围内
  cross open rows  两端分处 Block 列两侧，但 y 区间内有空行
  in column        至少一端在 Block 列的 x 范围内
  other            其余
"""

import json
import math
import os
import sys

BANDS = ((0, "same SRB"), (2, "1-2"), (7, "3-7"), (31, "8-31"),
         (127, "32-127"), (10**9, ">=128"))


def row_score(estimate, truth):
    if truth == 0:
        return 100.0 if estimate == 0 else 0.0
    return 100.0 * (1.0 - math.tanh(4.0 * abs(estimate - truth) / truth))


def site(pin):
    instance, port = pin.split("/", 1)
    _, x, y = instance.split("_")
    return int(x), int(y), port


def band_of(distance):
    for limit, name in BANDS:
        if distance <= limit:
            return name
    return BANDS[-1][1]


def column_blocks(path):
    if not os.path.exists(path):
        return []
    with open(path, encoding="utf-8") as handle:
        blocks = json.load(handle)["Gap"]["Block"]
    return [(b["left"], b["right"], b["lower"], b["upper"]) for b in blocks
            if b["horizontal crossable"] and not b["vertical crossable"]]


def block_category(blocks, fx, fy, tx, ty):
    crossing = [b for b in blocks if min(fx, tx) < b[0] and max(fx, tx) > b[1]]
    for _, _, lower, upper in crossing:
        if lower <= fy <= upper and lower <= ty <= upper:
            return "cross same band"
    if crossing:
        return "cross open rows"
    for left, right, _, _ in blocks:
        if left <= fx <= right or left <= tx <= right:
            return "in column"
    return "other"


def seen_ports(path):
    ports = set()
    with open(path, encoding="utf-8") as handle:
        next(handle)
        for line in handle:
            ports.add(line.split(",", 1)[0].split("/", 1)[1])
    return ports


def main():
    if len(sys.argv) not in (3, 4):
        raise SystemExit(__doc__)
    seen = seen_ports(sys.argv[3]) if len(sys.argv) == 4 else None
    blocks = column_blocks(os.path.join(os.path.dirname(__file__), "..",
                                        "data", "arch", "SRB_Gap.json"))
    total = 0.0
    count = 0
    groups = {}
    with open(sys.argv[1], encoding="utf-8") as answers, \
            open(sys.argv[2], encoding="utf-8") as results:
        next(answers)
        next(results)
        for answer, result in zip(answers, results):
            from_pin, to_pin, truth = answer.rstrip("\r\n").split(",")
            result_from, result_to, estimate = result.rstrip("\r\n").split(",")
            if (from_pin, to_pin) != (result_from, result_to):
                raise SystemExit(f"row {count + 2}: pins differ between files")
            score = row_score(int(estimate), int(truth))
            total += score
            count += 1
            fx, fy, from_port = site(from_pin)
            tx, ty, _ = site(to_pin)
            keys = ["distance " + band_of(max(abs(fx - tx), abs(fy - ty)))]
            if seen is not None:
                keys.append("from " + ("seen" if from_port in seen else
                                       "unseen"))
            if blocks:
                keys.append("block " +
                            block_category(blocks, fx, fy, tx, ty))
            for key in keys:
                entry = groups.setdefault(key, [0, 0.0])
                entry[0] += 1
                entry[1] += score
    if count == 0:
        raise SystemExit("no rows")
    print(f"rows={count} score={total / count:.4f}")
    for key in sorted(groups):
        rows, score = groups[key]
        loss = (100.0 - score / rows) * rows / count
        print(f"  {key:<22} n={rows:<9d} avg={score / rows:8.3f} "
              f"loss={loss:.4f}")


if __name__ == "__main__":
    main()
