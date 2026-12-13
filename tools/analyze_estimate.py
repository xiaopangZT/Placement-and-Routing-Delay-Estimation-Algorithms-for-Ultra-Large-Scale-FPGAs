#!/usr/bin/env python3
"""按官方公式细分 estimate 的误差来源（离线分析，只用标准库）。

用法：
    python3 tools/analyze_estimate.py LABELS.csv RESULT.csv
        [--seen PUBLIC.csv] [--ti TI_TABLES.bin] [--arch-dir data/arch]
        [--ports N] [--cv] [--proxy VALP_LABELS.csv VALP_RESULT.csv]
        [--groups]

LABELS.csv 为 From,To,delay（例如 vtr_exact_label_gen 的输出），RESULT.csv
为 estimate 的 From,To,Delay 输出，两者逐行对应。输出：

  - 总分；
  - From 端口分组：--seen 给出公开答案时分见过 / 未见；--ti 给出未压缩的
    ti_tables.bin（格式 v2、v3 或 v4）时再按表的来源分：own（自己的平面与
    偏移）、hybrid-*（自己的平面与近场、借用偏移）、alias-*（平面与偏移都
    借用），* 为 twin（A/B 双胞胎 S 线、轮换 0）、lane（同类其它 lane）、
    site（站点输出）；none 为没有 TI 表（走剖面回退，或借用驱动端表的
    到达端口）；
  - Block 列几何（取自 SRB_Gap.json 中竖直不可穿越、水平可穿越的 Block 列）：
    同侧（按 Chebyshev 距离段）、列内、跨列（同一行带 / 两端在不同行带 /
    一端在行带并按它到列边的水平距离 h 分段 / 两端都在空行），每类给出
    行占比、平均分、对总分的损失、低估 / 高估比例与平均相对误差；
  - --ports N：损失最大的 N 个 From 端口；
  - --cv：按几何细类取中位数相对修正、按 From pin 两折交叉验证的预期收益；
  - --groups：From 端口族 × To 端口族的平均分矩阵（决赛口径，配合 VAL-A）：
    From 分 Z（--seen 时再分公开 / 未见）、site（同上）、I、IQ、ZQ，To 分
    site、Z、I、IQ、ZQ（ZQ / IQ 单列，其余 Z* / I* 合在 Z / I）；
  - --proxy：正式代理 = 0.77 × VAL-P 总分 + 0.23 × 本集合中未见 From 端口
    的分数（需要 --seen；系数来自打榜集"另一半"的拆解，见
    task_doc/optimization_plan.md）。

单行得分 = 100 * (1 - tanh(4 * |估计 - 真值| / 真值))；真值为 0 时估计也必须
为 0 才得满分。
"""

import argparse
import collections
import json
import math
import os
import re
import statistics
import struct
import sys
import zlib

DISTANCE_BANDS = ((7, "<8"), (15, "8-15"), (31, "16-31"), (63, "32-63"),
                  (127, "64-127"), (10**9, ">=128"))
H_BANDS = ((4, "h<=4"), (12, "h5-12"), (30, "h13-30"), (10**9, "h>30"))
PROXY_SEEN_WEIGHT = 0.77
TWIN = re.compile(r"^ZS([NESW])([AB])\[(\d+)\]$")


def row_score(estimate, truth):
    if truth == 0:
        return 100.0 if estimate == 0 else 0.0
    return 100.0 * (1.0 - math.tanh(4.0 * abs(estimate - truth) / truth))


def site(pin):
    instance, port = pin.split("/", 1)
    _, x, y = instance.split("_")
    return int(x), int(y), port


def band_name(value, bands):
    for limit, name in bands:
        if value <= limit:
            return name
    return bands[-1][1]


def read_rows(labels, result):
    """逐行产出 (from_pin, to_pin, estimate, truth)。"""
    with open(labels, encoding="utf-8") as truth_file, \
            open(result, encoding="utf-8") as estimate_file:
        truth_file.readline()
        estimate_file.readline()
        for number, (truth_line, estimate_line) in enumerate(
                zip(truth_file, estimate_file), start=2):
            truth_fields = truth_line.rstrip("\r\n").split(",")
            estimate_fields = estimate_line.rstrip("\r\n").split(",")
            if truth_fields[:2] != estimate_fields[:2]:
                sys.exit(f"line {number}: labels and result rows differ")
            yield (truth_fields[0], truth_fields[1], int(estimate_fields[2]),
                   int(truth_fields[2]))


def seen_ports(path):
    ports = set()
    with open(path, encoding="utf-8") as handle:
        handle.readline()
        for line in handle:
            ports.add(line.split(",", 1)[0].split("/", 1)[1])
    return ports


def ti_sources(path, arch_dir):
    """未压缩 ti_tables.bin 的 {端口名: 来源类别} 与 {端口名: 说明}。

    类别：own（自己的平面与偏移）；hybrid-twin / hybrid-lane / hybrid-site
    （自己的平面，借用双胞胎 / 其它线 / 站点输出的偏移）；alias-*（平面与
    偏移都借用）。格式 v2 只有 own 与 alias-*。
    """
    with open(os.path.join(arch_dir, "SRB_Port.json"),
              encoding="utf-8") as handle:
        names = [port["Name"] for port in json.load(handle)["Port"]]
    with open(path, "rb") as handle:
        header = handle.read(128)
        if header[:8] != b"VTRTINV\0":
            sys.exit(f"{path}: not a TI image")
        version = struct.unpack_from("<I", header, 8)[0]
        if version == 2:
            from_count = struct.unpack_from("<I", header, 32)[0]
            alias_count = struct.unpack_from("<I", header, 76)[0]
            table = handle.read(2 * from_count + 6 * alias_count)
            owners = [struct.unpack_from("<H", table, 2 * index)[0]
                      for index in range(from_count)]
            entries = [(port, index, 0, index, 0)
                       for index, port in enumerate(owners)]
            for index in range(alias_count):
                port, borrowed, rotation = struct.unpack_from(
                    "<HHH", table, 2 * from_count + 6 * index)
                entries.append((port, borrowed, rotation, borrowed, rotation))
            plane_owners = offset_owners = owners
        elif version in (3, 4):
            plane_count = struct.unpack_from("<I", header, 32)[0]
            source_count = struct.unpack_from("<I", header, 76)[0]
            offset_count = struct.unpack_from("<I", header, 104)[0]
            table = handle.read(10 * source_count + 6 * plane_count +
                                6 * offset_count)
            entries = [struct.unpack_from("<HHHHH", table, 10 * index)
                       for index in range(source_count)]
            base = 10 * source_count
            plane_owners = [struct.unpack_from("<H", table, base + 6 * index)[0]
                            for index in range(plane_count)]
            base += 6 * plane_count
            offset_owners = [
                struct.unpack_from("<H", table, base + 6 * index)[0]
                for index in range(offset_count)]
        else:
            sys.exit(f"{path}: unsupported TI format version {version}")
    kinds = {}
    notes = {}
    for port, plane, plane_rotation, offset, offset_rotation in entries:
        name = names[port]
        plane_owner = names[plane_owners[plane]]
        mate = names[offset_owners[offset]]
        if plane_owner == name and mate == name:
            kinds[name] = "own"
            notes[name] = "own table"
            continue
        twin = TWIN.match(name)
        if (twin and offset_rotation == 0 and
                mate == f"ZS{twin.group(1)}"
                f"{'B' if twin.group(2) == 'A' else 'A'}[{twin.group(3)}]"):
            what = "twin"
        elif name[:2] in ("A_", "S_"):
            what = "site"
        else:
            what = "lane"
        prefix = "hybrid" if plane_owner == name else "alias"
        kinds[name] = f"{prefix}-{what}"
        notes[name] = (f"{prefix}-{what} <- planes {plane_owner}@"
                       f"{plane_rotation}, offsets {mate}@{offset_rotation}")
    return kinds, notes


class Geometry:
    """相对 Block 列（竖直不可穿越、水平可穿越的 Block 组成的列）的几何类别。"""

    def __init__(self, arch_dir):
        with open(os.path.join(arch_dir, "SRB_Gap.json"),
                  encoding="utf-8") as handle:
            blocks = json.load(handle)["Gap"]["Block"]
        columns = collections.defaultdict(list)
        for block in blocks:
            if (block["horizontal crossable"] and
                    not block["vertical crossable"]):
                columns[(block["left"], block["right"])].append(
                    (block["lower"], block["upper"]))
        if not columns:
            self.left = self.right = None
            return
        (self.left, self.right), self.bands = max(
            columns.items(), key=lambda item: len(item[1]))

    def band(self, y):
        for index, (lower, upper) in enumerate(self.bands):
            if lower <= y <= upper:
                return index
        return None

    def edge_distance(self, y):
        """行带内到最近带边（空行）的竖直距离；不在行带内为 0。"""
        for lower, upper in self.bands:
            if lower <= y <= upper:
                return min(y - lower + 1, upper - y + 1)
        return 0

    def category(self, from_x, from_y, to_x, to_y, fine=False):
        distance = max(abs(to_x - from_x), abs(to_y - from_y))
        if self.left is None:
            return ("same side", band_name(distance, DISTANCE_BANDS))
        left_a, left_b = from_x < self.left, to_x < self.left
        right_a, right_b = from_x > self.right, to_x > self.right
        if (left_a and left_b) or (right_a and right_b):
            return ("same side", band_name(distance, DISTANCE_BANDS))
        if not ((left_a and right_b) or (right_a and left_b)):
            key = ("column", "both ends" if not (left_a or right_a or
                                                 left_b or right_b)
                   else "one end")
            return key + ((band_name(abs(to_y - from_y), DISTANCE_BANDS),)
                          if fine else ())
        band_a, band_b = self.band(from_y), self.band(to_y)

        def h(x):
            return self.left - x if x < self.left else x - self.right

        if band_a is not None and band_a == band_b:
            key = ("cross", "same band")
        elif band_a is not None and band_b is not None:
            key = ("cross", "both in bands",
                   band_name(min(h(from_x), h(to_x)), H_BANDS))
        elif band_a is not None or band_b is not None:
            x, y = (from_x, from_y) if band_a is not None else (to_x, to_y)
            key = ("cross", "one in band", band_name(h(x), H_BANDS))
            if fine:
                key += (min(self.edge_distance(y) // 8, 4),)
        else:
            key = ("cross", "both open rows")
        if fine:
            key += (band_name(abs(to_y - from_y), DISTANCE_BANDS),)
        return key


class Group:
    __slots__ = ("rows", "total", "under", "over", "relative")

    def __init__(self):
        self.rows = 0
        self.total = 0.0
        self.under = 0
        self.over = 0
        self.relative = 0.0

    def add(self, score, estimate, truth):
        self.rows += 1
        self.total += score
        self.under += estimate < truth
        self.over += estimate > truth
        if truth:
            self.relative += (estimate - truth) / truth


def print_groups(title, groups, rows, detail):
    print(title)
    for key in sorted(groups):
        group = groups[key]
        name = " / ".join(str(part) for part in key) \
            if isinstance(key, tuple) else key
        line = (f"  {name:<44} n={group.rows:<9} "
                f"share={100.0 * group.rows / rows:5.1f}% "
                f"avg={group.total / group.rows:8.3f} "
                f"loss={(100.0 * group.rows - group.total) / rows:.4f}")
        if detail:
            line += (f" under={100.0 * group.under / group.rows:5.1f}%"
                     f" over={100.0 * group.over / group.rows:5.1f}%"
                     f" rel={100.0 * group.relative / group.rows:+.3f}%")
        print(line)


def port_family(port, seen):
    """--groups 的端口族；seen 不为 None 时 Z / site 再分公开 / 未见。"""
    if port.startswith("ZQ"):
        return "ZQ"
    if port.startswith("IQ"):
        return "IQ"
    if port.startswith("I"):
        return "I"
    family = "Z" if port.startswith("Z") else "site"
    if seen is not None:
        family += "-seen" if port in seen else "-unseen"
    return family


def print_matrix(matrix, from_families, to_families):
    print("From \\ To:".ljust(14) +
          "".join(f"{family:>10}" for family in to_families) +
          f"{'all':>10}{'rows':>10}")
    for from_family in from_families:
        cells = [matrix.get((from_family, to_family))
                 for to_family in to_families]
        rows = sum(cell.rows for cell in cells if cell)
        if rows == 0:
            continue
        total = sum(cell.total for cell in cells if cell)
        line = f"  {from_family:<12}"
        for cell in cells:
            line += (f"{cell.total / cell.rows:10.3f}" if cell
                     else f"{'-':>10}")
        print(line + f"{total / rows:10.3f}{rows:10d}")


def cross_validated_gain(samples):
    """samples: [(fold, key, relative_error, estimate, truth)]。"""
    folds = (collections.defaultdict(list), collections.defaultdict(list))
    for fold, key, relative, _, _ in samples:
        folds[fold][key].append(relative)
    medians = [{key: statistics.median(values)
                for key, values in fold.items() if len(values) >= 200}
               for fold in folds]
    base = corrected = 0.0
    for fold, key, _, estimate, truth in samples:
        base += row_score(estimate, truth)
        shift = medians[1 - fold].get(key, 0.0)
        if key[0] != "same side" and shift < 0.0:
            estimate = round(estimate * (1.0 - shift))
        corrected += row_score(estimate, truth)
    return base / len(samples), corrected / len(samples)


def total_score(labels, result):
    rows = total = 0
    for _, _, estimate, truth in read_rows(labels, result):
        rows += 1
        total += row_score(estimate, truth)
    return total / rows if rows else 0.0


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("labels")
    parser.add_argument("result")
    parser.add_argument("--seen", help="public answers (From ports seen)")
    parser.add_argument("--ti", help="uncompressed ti_tables.bin")
    parser.add_argument("--arch-dir", default=os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "..", "data", "arch"))
    parser.add_argument("--ports", type=int, default=0)
    parser.add_argument("--cv", action="store_true")
    parser.add_argument("--proxy", nargs=2,
                        metavar=("VALP_LABELS", "VALP_RESULT"))
    parser.add_argument("--groups", action="store_true")
    arguments = parser.parse_args()
    if arguments.proxy and not arguments.seen:
        parser.error("--proxy needs --seen")

    seen = seen_ports(arguments.seen) if arguments.seen else None
    kinds, notes = (ti_sources(arguments.ti, arguments.arch_dir)
                    if arguments.ti else ({}, {}))
    geometry = Geometry(arguments.arch_dir)

    rows = 0
    total = 0.0
    origin = collections.defaultdict(Group)
    shapes = collections.defaultdict(Group)
    ports = collections.defaultdict(Group)
    matrix = collections.defaultdict(Group)
    samples = []
    for from_pin, to_pin, estimate, truth in read_rows(arguments.labels,
                                                       arguments.result):
        from_x, from_y, from_port = site(from_pin)
        to_x, to_y, to_port = site(to_pin)
        score = row_score(estimate, truth)
        rows += 1
        total += score
        parts = []
        if seen is not None:
            parts.append("seen" if from_port in seen else "unseen")
        if arguments.ti:
            parts.append(kinds.get(from_port, "none"))
        if parts:
            origin[" / ".join(parts)].add(score, estimate, truth)
        shapes[geometry.category(from_x, from_y, to_x, to_y)].add(
            score, estimate, truth)
        ports[from_port].add(score, estimate, truth)
        if arguments.groups:
            matrix[(port_family(from_port, seen),
                    port_family(to_port, None))].add(score, estimate, truth)
        if arguments.cv and truth:
            samples.append((zlib.crc32(from_pin.encode()) & 1,
                            geometry.category(from_x, from_y, to_x, to_y,
                                              fine=True),
                            (estimate - truth) / truth, estimate, truth))
    if rows == 0:
        sys.exit("no rows")

    print(f"rows={rows} score={total / rows:.4f}")
    if origin:
        print_groups("From ports:", origin, rows, detail=False)
    if arguments.groups:
        split = ("-seen", "-unseen") if seen is not None else ("",)
        print_matrix(matrix,
                     [family + part for family in ("Z", "site")
                      for part in split] + ["I", "IQ", "ZQ"],
                     ["site", "Z", "I", "IQ", "ZQ"])
    print_groups("Geometry (Block column x "
                 f"{geometry.left}..{geometry.right}):", shapes, rows,
                 detail=True)
    if arguments.ports:
        print(f"Worst {arguments.ports} From ports by loss:")
        worst = sorted(ports.items(),
                       key=lambda item: item[1].total - 100.0 * item[1].rows)
        for port, group in worst[:arguments.ports]:
            print(f"  {port:<10} n={group.rows:<8} "
                  f"avg={group.total / group.rows:8.3f} "
                  f"loss={(100.0 * group.rows - group.total) / rows:.4f} "
                  f"{notes.get(port, '')}")
    if arguments.cv:
        base, corrected = cross_validated_gain(samples)
        print(f"2-fold median correction by geometry: {base:.4f} -> "
              f"{corrected:.4f} ({corrected - base:+.4f})")
    if arguments.proxy:
        unseen = [group for key, group in origin.items()
                  if key.startswith("unseen")]
        unseen_rows = sum(group.rows for group in unseen)
        if unseen_rows == 0:
            sys.exit("--proxy: this set has no unseen From ports")
        unseen_score = sum(group.total for group in unseen) / unseen_rows
        public_score = total_score(*arguments.proxy)
        proxy = (PROXY_SEEN_WEIGHT * public_score +
                 (1.0 - PROXY_SEEN_WEIGHT) * unseen_score)
        print(f"formal proxy = {PROXY_SEEN_WEIGHT} * {public_score:.4f} "
              f"(VAL-P) + {1.0 - PROXY_SEEN_WEIGHT:.2f} * {unseen_score:.4f} "
              f"(unseen) = {proxy:.4f}")


if __name__ == "__main__":
    main()
