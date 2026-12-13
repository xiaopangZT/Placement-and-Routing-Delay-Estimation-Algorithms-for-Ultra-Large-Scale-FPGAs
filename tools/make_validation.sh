#!/usr/bin/env bash
# 生成本项目的标准精确标签验证集（离线，单源全图精确最短路；源点在不同
# 种子之间互不相交，也与构建期 3003 号种子的校准标签不重叠）：
#
#   p  VAL-P  public 400 5000 101      公开答案的端口频率（已见端口，主口径，
#                                      约 15 分钟）
#   b  VAL-B  unseen 60 3000 2002      公开答案里没出现过的同类 From 端口
#   c  VAL-C  candidates 176 3000 4004 176 个候选 From 端口与 256 个 To 端口
#                                      均匀（泛化口径）
#   a  VAL-A  observed 480 2500 7007   全部 368 个可作 From 的端口与 448 个
#                                      可作 To 的端口均匀（决赛口径：含 ZQ*、
#                                      I*；端口集合来自合成的
#                                      allports_answers.csv，约 7 分钟）
#
#   ./tools/make_validation.sh <out-dir> [threads] [p] [b] [c] [a]
#
# 不指定集合时生成 p、b、c、a。每个集合写 val_<x>.csv（From,To,delay）与
# req_<x>.csv（From,To）。之后例如：
#   ./build/bin/estimate -in <out>/req_c.csv -out <out>/out_c.csv
#   python3 tools/analyze_estimate.py <out>/val_c.csv <out>/out_c.csv \
#       --seen data/data/delay_estimate_ans.csv --ti data/labels/ti_tables_all.bin \
#       --proxy <out>/val_p.csv <out>/out_p.csv

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
LABEL_GEN="${REPO_ROOT}/build/bin/vtr_exact_label_gen"

usage() {
    echo "usage: $(basename -- "$0") <out-dir> [threads] [p] [b] [c] [a]" >&2
}

if (("$#" < 1)); then
    usage
    exit 2
fi
out_dir="$1"
shift
threads=8
if (($#)) && [[ "$1" =~ ^[0-9]+$ ]]; then
    threads="$1"
    shift
fi
sets=("$@")
if ((${#sets[@]} == 0)); then
    sets=(p b c a)
fi
if [[ ! -x "${LABEL_GEN}" ]]; then
    echo "error: ${LABEL_GEN} not found; build it first" >&2
    exit 1
fi
mkdir -p -- "${out_dir}"

# VAL-A 的端口集合：observed 模式取答案里出现的 From 端口作源、与答案 To
# 端口同类的端口作目标。合成一份答案，From 列是全部有出边的端口，To 列
# 是全部有入边的端口（同一个实例，延时占位）。
write_allports_answers() {
    python3 - "${REPO_ROOT}/data/arch" "$1" <<'PYTHON'
import json
import sys
from pathlib import Path

arch = Path(sys.argv[1])
ports = [p["Name"] for p in json.loads((arch / "SRB_Port.json").read_text())["Port"]]
edges = json.loads((arch / "SRB_Arc.json").read_text())["Arcs"]
edges += json.loads((arch / "SRB_Net.json").read_text())["Nets"]
sources = {edge["from"] for edge in edges}
sinks = {edge["to"] for edge in edges}
from_ports = [port for port in ports if port in sources]
to_ports = [port for port in ports if port in sinks]
pin = "SRB_84_356/"
with open(sys.argv[2], "w", encoding="utf-8") as output:
    output.write("From,To,delay\n")
    for index in range(max(len(from_ports), len(to_ports))):
        output.write(f"{pin}{from_ports[index % len(from_ports)]},"
                     f"{pin}{to_ports[index % len(to_ports)]},100\n")
PYTHON
}

for name in "${sets[@]}"; do
    answers="${REPO_ROOT}/data/data/delay_estimate_ans.csv"
    case "${name}" in
        p) arguments=(public 400 5000 101) ;;
        b) arguments=(unseen 60 3000 2002) ;;
        c) arguments=(candidates 176 3000 4004) ;;
        a)
            arguments=(observed 480 2500 7007)
            answers="${out_dir}/allports_answers.csv"
            write_allports_answers "${answers}"
            ;;
        *) echo "error: unknown set '${name}'" >&2; usage; exit 2 ;;
    esac
    labels="${out_dir}/val_${name}.csv"
    echo "VAL-${name^^}: ${arguments[*]} -> ${labels}"
    "${LABEL_GEN}" "${REPO_ROOT}/data/arch" "${answers}" "${labels}" \
        "${arguments[@]}" "${threads}"
    cut -d, -f1,2 -- "${labels}" >"${out_dir}/req_${name}.csv"
done
