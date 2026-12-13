#!/usr/bin/env python3
"""生成未出现在公开百万请求集中的唯一 From,To 数据对。

默认（--from-source public）候选 From/To 端点分别取自排除文件对应的列。
脚本随机遍历两个端点集合的笛卡尔积，跳过排除文件中已有的数据对，因此
输出中的端点来自真实请求，且输出数据对既不会与排除文件重复，也不会在
输出文件内部重复。

--from-source arch 时 From 端点改为从架构的整个 SRB 阵列取：
SRB_Inst.json 的每个实例乘以合法的 From 端口。合法端口必须在 Arc 或 Net
上有出边（否则没有路径可走）；默认（--from-ports candidates）还要求其
拓扑类别出现在排除文件的 From 端口里（与 vtr_exact_label_gen 的
candidates 模式一致：Arc 出入边有无、Net 出入边及其位移完全相同，与端口名
无关），--from-ports all 则取所有有出边的端口。

--to-source arch 时 To 端点同样取自整个 SRB 阵列：合法 To 端口必须在 Arc
或 Net 上有入边；--to-ports candidates（默认）要求其拓扑类别出现在排除
文件的 To 端口里，all 取所有有入边的端口。两边都取 arch + all 即全端口
均匀的请求（决赛的端口分布）。输出数据对同样不与排除文件重复、内部不重复。
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import multiprocessing
import random
import shutil
import sys
from collections.abc import Sequence
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_EXCLUDE = REPO_ROOT / "data" / "data" / "delay_estimate_1_million.csv"
DEFAULT_ARCH_DIR = REPO_ROOT / "data" / "arch"
PROGRESS_EVERY = 1_000_000
PACK_SHIFT = 32
PACK_MASK = (1 << PACK_SHIFT) - 1


def parse_arguments(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "生成唯一的 From,To CSV；所有数据对均不在指定的排除 CSV 中。"
        )
    )
    parser.add_argument(
        "--count",
        required=True,
        type=int,
        help="生成的数据行数（不含表头，必须为正整数）",
    )
    parser.add_argument(
        "--output",
        required=True,
        type=Path,
        help="输出 CSV 的保存路径；父目录不存在时会自动创建",
    )
    parser.add_argument(
        "--exclude",
        type=Path,
        default=DEFAULT_EXCLUDE,
        help=(
            "需要排除的数据对 CSV（默认："
            "data/data/delay_estimate_1_million.csv）"
        ),
    )
    parser.add_argument(
        "--arch-dir",
        type=Path,
        default=DEFAULT_ARCH_DIR,
        help="架构目录，用于校验并编码端点（默认：data/arch）",
    )
    parser.add_argument(
        "--from-source",
        choices=("public", "arch"),
        default="public",
        help=(
            "From 端点来源：public 取自排除文件的 From 列（默认）；"
            "arch 取自架构中全部 SRB 实例与合法 From 端口"
        ),
    )
    parser.add_argument(
        "--from-ports",
        choices=("candidates", "all"),
        default="candidates",
        help=(
            "仅对 --from-source arch 有效：candidates 为拓扑类别与排除文件"
            "From 端口相同且有出边的端口（默认）；all 为所有有出边的端口"
        ),
    )
    parser.add_argument(
        "--to-source",
        choices=("public", "arch"),
        default="public",
        help=(
            "To 端点来源：public 取自排除文件的 To 列（默认）；"
            "arch 取自架构中全部 SRB 实例与合法 To 端口"
        ),
    )
    parser.add_argument(
        "--to-ports",
        choices=("candidates", "all"),
        default="candidates",
        help=(
            "仅对 --to-source arch 有效：candidates 为拓扑类别与排除文件"
            "To 端口相同且有入边的端口（默认）；all 为所有有入边的端口"
        ),
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=None,
        help="随机种子；指定后可复现相同输出",
    )
    parser.add_argument(
        "--jobs",
        type=int,
        default=1,
        help=(
            "并行进程数（默认 1）。每个进程写自己的一段再按顺序并入，输出只取决于"
            "--seed 与 --jobs；需要 fork（Linux）"
        ),
    )
    parser.add_argument(
        "--force",
        action="store_true",
        help="允许覆盖已经存在的输出文件",
    )
    return parser.parse_args(argv)


def fail(message: str, code: int = 1) -> None:
    print(f"error: {message}", file=sys.stderr)
    raise SystemExit(code)


def load_records(path: Path, root_key: str) -> list:
    if not path.is_file():
        fail(f"architecture file not found: {path}", 2)
    try:
        with path.open("r", encoding="utf-8") as input_file:
            root = json.load(input_file)
    except (OSError, UnicodeError, json.JSONDecodeError) as error:
        fail(f"cannot read {path}: {error}", 2)

    records = root.get(root_key) if isinstance(root, dict) else None
    if not isinstance(records, list) or not records:
        fail(f"{path}: expected a non-empty '{root_key}' array", 2)
    return records


def load_named_records(path: Path, root_key: str, name_key: str) -> list[str]:
    records = load_records(path, root_key)
    names: list[str] = []
    seen: set[str] = set()
    for index, record in enumerate(records):
        name = record.get(name_key) if isinstance(record, dict) else None
        if not isinstance(name, str) or not name:
            fail(f"{path}: {root_key}[{index}].{name_key} must be a string", 2)
        if name in seen:
            fail(f"{path}: duplicate {name_key} '{name}'", 2)
        seen.add(name)
        names.append(name)
    return names


def load_architecture_names(arch_dir: Path) -> tuple[list[str], list[str]]:
    instances = load_named_records(arch_dir / "SRB_Inst.json", "Inst", "name")
    ports = load_named_records(arch_dir / "SRB_Port.json", "Port", "Name")
    return instances, ports


def encode_pin(
    text: str,
    instance_ids: dict[str, int],
    port_ids: dict[str, int],
    port_count: int,
    path: Path,
    line_number: int,
) -> int:
    instance_name, separator, port_name = text.partition("/")
    if not separator or not instance_name or not port_name:
        fail(f"{path}:{line_number}: invalid pin '{text}'")
    instance_id = instance_ids.get(instance_name)
    if instance_id is None:
        fail(f"{path}:{line_number}: unknown instance '{instance_name}'")
    port_id = port_ids.get(port_name)
    if port_id is None:
        fail(f"{path}:{line_number}: unknown port '{port_name}'")
    return instance_id * port_count + port_id


def pack_pair(from_node: int, to_node: int) -> int:
    if from_node > PACK_MASK or to_node > PACK_MASK:
        fail("architecture has too many nodes for the compact pair encoding")
    return (from_node << PACK_SHIFT) | to_node


def load_topology(
    arch_dir: Path, port_ids: dict[str, int]
) -> tuple[list[tuple], set[int], set[int]]:
    """返回每个端口的拓扑键（用于归类）以及有出边、有入边的端口集合。"""
    arcs = load_records(arch_dir / "SRB_Arc.json", "Arcs")
    nets = load_records(arch_dir / "SRB_Net.json", "Nets")
    port_count = len(port_ids)
    out_arc = [0] * port_count
    in_arc = [0] * port_count
    signatures: list[list[tuple[int, int, int]]] = [
        [] for _ in range(port_count)
    ]
    out_edge: set[int] = set()
    in_edge: set[int] = set()

    def port_of(record: dict, key: str, path: str) -> int:
        port = port_ids.get(record.get(key)) if isinstance(record, dict) else None
        if port is None:
            fail(f"{arch_dir / path}: unknown port in '{key}': {record}", 2)
        return port

    for arc in arcs:
        source = port_of(arc, "from", "SRB_Arc.json")
        sink = port_of(arc, "to", "SRB_Arc.json")
        out_arc[source] = 1
        in_arc[sink] = 1
        out_edge.add(source)
        in_edge.add(sink)
    for net in nets:
        source = port_of(net, "from", "SRB_Net.json")
        sink = port_of(net, "to", "SRB_Net.json")
        try:
            delta = (int(net["delta x"]), int(net["delta y"]))
        except (KeyError, TypeError, ValueError):
            fail(f"{arch_dir / 'SRB_Net.json'}: invalid net delta: {net}", 2)
        signatures[source].append((1, *delta))
        signatures[sink].append((2, *delta))
        out_edge.add(source)
        in_edge.add(sink)

    keys = [
        (out_arc[port], in_arc[port], tuple(sorted(signatures[port])))
        for port in range(port_count)
    ]
    return keys, out_edge, in_edge


class ArchNodeSpace:
    """全部 SRB 实例 x 给定端口集合，按下标计算节点，不物化列表。"""

    def __init__(self, instance_count: int, port_count: int, ports: list[int]):
        self.instance_count = instance_count
        self.port_count = port_count
        self.ports = ports

    def __len__(self) -> int:
        return self.instance_count * len(self.ports)

    def __getitem__(self, index: int) -> int:
        instance_id, slot = divmod(index, len(self.ports))
        return instance_id * self.port_count + self.ports[slot]


def select_ports(
    keys: list[tuple],
    valid: set[int],
    public_ports: set[int],
    mode: str,
) -> list[int]:
    """valid 中的端口：all 全取，candidates 只取与 public_ports 同类的。"""
    if mode == "all":
        return sorted(valid)
    public_keys = {keys[port] for port in public_ports}
    return sorted(port for port in valid if keys[port] in public_keys)


def count_excluded_in_universe(
    excluded_pairs: set[int],
    from_member,
    to_member,
) -> int:
    return sum(
        1
        for pair in excluded_pairs
        if from_member(pair >> PACK_SHIFT) and to_member(pair & PACK_MASK)
    )


def load_exclusions(
    path: Path,
    instance_ids: dict[str, int],
    port_ids: dict[str, int],
) -> tuple[list[int], list[int], set[int], int]:
    if not path.is_file():
        fail(f"exclude CSV not found: {path}", 2)

    from_nodes: list[int] = []
    to_nodes: list[int] = []
    seen_from: set[int] = set()
    seen_to: set[int] = set()
    excluded_pairs: set[int] = set()
    source_rows = 0
    port_count = len(port_ids)

    try:
        with path.open("r", encoding="utf-8-sig", newline="") as input_file:
            reader = csv.reader(input_file)
            try:
                header = next(reader)
            except StopIteration:
                fail(f"{path}: empty CSV")
            if header != ["From", "To"]:
                fail(f"{path}: expected exact header From,To")

            for line_number, row in enumerate(reader, start=2):
                if not row or (len(row) == 1 and not row[0].strip()):
                    continue
                if len(row) != 2:
                    fail(f"{path}:{line_number}: expected exactly From,To")
                from_text = row[0].strip()
                to_text = row[1].strip()
                if not from_text or not to_text:
                    fail(f"{path}:{line_number}: From/To must not be empty")

                from_node = encode_pin(
                    from_text,
                    instance_ids,
                    port_ids,
                    port_count,
                    path,
                    line_number,
                )
                to_node = encode_pin(
                    to_text,
                    instance_ids,
                    port_ids,
                    port_count,
                    path,
                    line_number,
                )
                source_rows += 1
                if from_node not in seen_from:
                    seen_from.add(from_node)
                    from_nodes.append(from_node)
                if to_node not in seen_to:
                    seen_to.add(to_node)
                    to_nodes.append(to_node)
                excluded_pairs.add(pack_pair(from_node, to_node))
    except (OSError, UnicodeError, csv.Error) as error:
        fail(f"cannot read {path}: {error}")

    if not from_nodes or not to_nodes:
        fail(f"{path}: no data rows")
    return from_nodes, to_nodes, excluded_pairs, source_rows


def choose_coprime_step(rng: random.Random, modulus: int) -> int:
    if modulus == 1:
        return 0
    while True:
        step = rng.randrange(1, modulus)
        if math.gcd(step, modulus) == 1:
            return step


def format_pin(node: int, instances: list[str], ports: list[str]) -> str:
    instance_id, port_id = divmod(node, len(ports))
    return f"{instances[instance_id]}/{ports[port_id]}"


class SegmentError(Exception):
    pass


class Plan:
    """一次生成共用的只读数据；fork 的工作进程直接继承，不重复构建。"""

    def __init__(
        self,
        instances: list[str],
        ports: list[str],
        from_nodes: Sequence[int],
        to_nodes: Sequence[int],
        excluded_pairs: set[int],
        first_candidate: int,
        step: int,
    ):
        self.instances = instances
        self.ports = ports
        self.from_nodes = from_nodes
        self.to_nodes = to_nodes
        self.excluded_pairs = excluded_pairs
        self.universe_size = len(from_nodes) * len(to_nodes)
        self.first_candidate = first_candidate
        self.step = step


_PLAN: Plan | None = None


def write_segment(
    path: Path,
    mode: str,
    header: bool,
    count: int,
    skip: int,
    limit: int,
    label: str,
) -> None:
    """从遍历序列的第 skip 个位置起写 count 行，最多检查 limit 个位置。"""
    plan = _PLAN
    assert plan is not None
    to_count = len(plan.to_nodes)
    candidate = (plan.first_candidate + skip * plan.step) % plan.universe_size
    written = 0
    visited = 0
    try:
        with path.open(mode, encoding="utf-8", newline="") as output_file:
            if header:
                output_file.write("From,To\n")
            while written < count:
                from_index, to_index = divmod(candidate, to_count)
                from_node = plan.from_nodes[from_index]
                to_node = plan.to_nodes[to_index]
                if pack_pair(from_node, to_node) not in plan.excluded_pairs:
                    output_file.write(
                        f"{format_pin(from_node, plan.instances, plan.ports)},"
                        f"{format_pin(to_node, plan.instances, plan.ports)}\n"
                    )
                    written += 1
                    if written % PROGRESS_EVERY == 0:
                        print(
                            f"progress{label}={written}/{count}",
                            file=sys.stderr,
                        )

                visited += 1
                if visited >= limit and written < count:
                    raise SegmentError(
                        "candidate space exhausted before reaching --count"
                        " (use fewer --jobs)"
                    )
                candidate = (candidate + plan.step) % plan.universe_size
    except OSError as error:
        raise SegmentError(f"cannot write {path}: {error}") from error


def _segment_worker(task: tuple) -> str | None:
    try:
        write_segment(*task)
    except SegmentError as error:
        return str(error)
    return None


def append_file(source: Path, target: Path) -> None:
    with source.open("rb") as source_file, target.open("ab") as target_file:
        shutil.copyfileobj(source_file, target_file, 16 << 20)


def write_output(
    output: Path,
    count: int,
    jobs: int,
    plan: Plan,
    excluded_in_universe: int,
) -> None:
    available_pairs = plan.universe_size - excluded_in_universe
    if count > available_pairs:
        fail(
            f"--count={count} exceeds the {available_pairs} available new pairs",
            2,
        )

    global _PLAN
    _PLAN = plan
    mode = "w" if output.exists() else "x"
    if jobs == 1:
        try:
            write_segment(
                output, mode, True, count, 0, plan.universe_size, ""
            )
        except SegmentError as error:
            fail(str(error))
        return

    # 每个工作进程从遍历序列中互不相交的一段起步；序列各位置两两不同，所以
    # 各段之间不会重复。段的行数固定，输出只取决于 seed 与 jobs。
    spacing = plan.universe_size // jobs
    parts = [output.with_name(f"{output.name}.part{index}") for index in range(jobs)]
    tasks = []
    for index, part in enumerate(parts):
        rows = count // jobs + (1 if index < count % jobs else 0)
        tasks.append((part, "w", index == 0, rows, index * spacing, spacing, f"[{index}]"))
    try:
        with multiprocessing.get_context("fork").Pool(jobs) as pool:
            errors = [error for error in pool.map(_segment_worker, tasks) if error]
        if errors:
            fail(errors[0])
        # 逐段并入并立即删除，磁盘峰值约为输出大小加一段。
        with output.open("wb"):
            pass
        for part in parts:
            append_file(part, output)
            part.unlink()
    except OSError as error:
        fail(f"cannot write {output}: {error}")
    finally:
        for part in parts:
            part.unlink(missing_ok=True)


def main(argv: list[str]) -> int:
    args = parse_arguments(argv)
    if args.count <= 0:
        fail("--count must be a positive integer", 2)
    if args.jobs <= 0:
        fail("--jobs must be a positive integer", 2)
    if args.jobs > 1 and "fork" not in multiprocessing.get_all_start_methods():
        fail("--jobs > 1 needs the fork start method (Linux)", 2)

    output = args.output.expanduser().resolve()
    exclude = args.exclude.expanduser().resolve()
    arch_dir = args.arch_dir.expanduser().resolve()
    if output == exclude:
        fail("--output must be different from --exclude", 2)
    if output.exists() and not args.force:
        fail(f"output already exists (pass --force to overwrite): {output}", 2)
    try:
        output.parent.mkdir(parents=True, exist_ok=True)
    except OSError as error:
        fail(f"cannot create output directory {output.parent}: {error}", 2)
    if not output.parent.is_dir():
        fail(f"output parent is not a directory: {output.parent}", 2)

    instances, ports = load_architecture_names(arch_dir)
    instance_ids = {name: index for index, name in enumerate(instances)}
    port_ids = {name: index for index, name in enumerate(ports)}
    from_nodes, to_nodes, excluded_pairs, source_rows = load_exclusions(
        exclude, instance_ids, port_ids
    )

    port_count = len(ports)
    excluded_in_universe = len(excluded_pairs)
    if args.from_source == "arch" or args.to_source == "arch":
        keys, out_edge, in_edge = load_topology(arch_dir, port_ids)
        # 排除文件中落在新端点全集里的数据对（arch 一侧按端口判断，因为
        # 全部实例都在全集中）。
        from_set = set(from_nodes)
        to_set = set(to_nodes)
        from_member = from_set.__contains__
        to_member = to_set.__contains__
        if args.from_source == "arch":
            public_ports = {node % port_count for node in from_nodes}
            arch_ports = select_ports(keys, out_edge, public_ports, args.from_ports)
            if not arch_ports:
                fail("no valid From port found in the architecture", 2)
            arch_set = set(arch_ports)
            from_member = lambda node: node % port_count in arch_set  # noqa: E731
            from_nodes = ArchNodeSpace(len(instances), port_count, arch_ports)
            print(
                f"from_source=arch from_ports={len(arch_ports)} "
                f"({args.from_ports}, public={len(public_ports)}, "
                f"unseen={len(arch_set - public_ports)}) "
                f"instances={len(instances)}",
                file=sys.stderr,
            )
        if args.to_source == "arch":
            public_ports = {node % port_count for node in to_nodes}
            arch_to = select_ports(keys, in_edge, public_ports, args.to_ports)
            if not arch_to:
                fail("no valid To port found in the architecture", 2)
            to_arch_set = set(arch_to)
            to_member = lambda node: node % port_count in to_arch_set  # noqa: E731
            to_nodes = ArchNodeSpace(len(instances), port_count, arch_to)
            print(
                f"to_source=arch to_ports={len(arch_to)} "
                f"({args.to_ports}, public={len(public_ports)}, "
                f"unseen={len(to_arch_set - public_ports)}) "
                f"instances={len(instances)}",
                file=sys.stderr,
            )
        excluded_in_universe = count_excluded_in_universe(
            excluded_pairs, from_member, to_member
        )

    universe_size = len(from_nodes) * len(to_nodes)
    print(f"exclude={exclude}", file=sys.stderr)
    print(
        f"source_rows={source_rows} unique_excluded_pairs={len(excluded_pairs)}",
        file=sys.stderr,
    )
    print(
        f"from_endpoints={len(from_nodes)} to_endpoints={len(to_nodes)} "
        f"available_new_pairs={universe_size - excluded_in_universe}",
        file=sys.stderr,
    )
    print(f"output={output} target_rows={args.count}", file=sys.stderr)

    rng = random.Random(args.seed)
    first_candidate = rng.randrange(universe_size)
    step = choose_coprime_step(rng, universe_size)
    plan = Plan(
        instances,
        ports,
        from_nodes,
        to_nodes,
        excluded_pairs,
        first_candidate,
        step,
    )
    write_output(output, args.count, args.jobs, plan, excluded_in_universe)
    print(f"done rows={args.count} bytes={output.stat().st_size}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main(sys.argv[1:]))
    except BrokenPipeError:
        raise SystemExit(1)
