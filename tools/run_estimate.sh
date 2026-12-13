#!/usr/bin/env bash
# 包装 build/bin/estimate：官方接口加上必填的 -count。
# 运行时监控 RSS，超过 2 GiB 立即杀死并报错。
# 全部次数结束后打印平均用时、单次最长用时与峰值内存。
#
#   ./tools/run_estimate.sh -count <n> -in <request.csv> -out <result.csv>
#
# -count 5 -out data/result/out_improve.csv 会写出：
#   out_improve.csv, out_improve_1.csv, out_improve_2.csv,
#   out_improve_3.csv, out_improve_4.csv
#
# 可用环境变量 ESTIMATE_BIN 覆盖可执行文件路径。

set -euo pipefail

readonly MEMORY_LIMIT_BYTES=$((2048 * 1024 * 1024))
readonly POLL_SEC=0.01

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
ESTIMATE_BIN="${ESTIMATE_BIN:-${REPO_ROOT}/build/bin/estimate}"

usage() {
    echo "usage: $(basename -- "$0") -count <n> -in <request.csv> -out <result.csv>" >&2
}

bytes_to_mib() {
    awk -v bytes="$1" 'BEGIN { printf "%.1f", bytes / 1024 / 1024 }'
}

elapsed_sec() {
    awk -v start="$1" -v end="$2" 'BEGIN { printf "%.3f", end - start }'
}

add_float() {
    awk -v a="$1" -v b="$2" 'BEGIN { printf "%.9f", a + b }'
}

max_float() {
    awk -v a="$1" -v b="$2" 'BEGIN { printf "%.3f", (a > b) ? a : b }'
}

mean_float() {
    awk -v sum="$1" -v n="$2" 'BEGIN { printf "%.3f", sum / n }'
}

# 第 1 次用原路径；第 i 次在扩展名前插入 _$((i-1))。
output_path_for_run() {
    local base="$1"
    local run="$2"
    if ((run == 1)); then
        printf '%s\n' "${base}"
        return
    fi
    local dir file stem ext suffix
    dir="$(dirname -- "${base}")"
    file="$(basename -- "${base}")"
    suffix=$((run - 1))
    if [[ "${file}" == *.* ]]; then
        stem="${file%.*}"
        ext=".${file##*.}"
    else
        stem="${file}"
        ext=""
    fi
    if [[ "${dir}" == "." ]]; then
        printf '%s\n' "${stem}_${suffix}${ext}"
    else
        printf '%s\n' "${dir}/${stem}_${suffix}${ext}"
    fi
}

rss_bytes() {
    local pid="$1"
    local status="/proc/${pid}/status"
    local rss_kb
    if [[ ! -r "${status}" ]]; then
        echo 0
        return 0
    fi
    rss_kb="$(awk '/^VmRSS:/ { print $2; exit }' "${status}" 2>/dev/null || true)"
    if [[ -z "${rss_kb}" ]]; then
        echo 0
        return 0
    fi
    echo $((rss_kb * 1024))
}

count=""
in_csv=""
out_csv=""
while (("$#")); do
    case "$1" in
        -count | -in | -out)
            if (("$#" < 2)); then
                echo "error: $1 requires a value" >&2
                usage
                exit 2
            fi
            case "$1" in
                -count) count="$2" ;;
                -in) in_csv="$2" ;;
                -out) out_csv="$2" ;;
            esac
            shift 2
            ;;
        -h | --help)
            usage
            exit 0
            ;;
        *)
            echo "error: unknown option '$1'" >&2
            usage
            exit 2
            ;;
    esac
done

if [[ -z "${count}" ]]; then
    echo "error: -count is required" >&2
    usage
    exit 2
fi
if [[ ! "${count}" =~ ^[1-9][0-9]*$ ]]; then
    echo "error: -count must be a positive integer, got '${count}'" >&2
    usage
    exit 2
fi
if [[ -z "${in_csv}" ]]; then
    echo "error: -in is required" >&2
    usage
    exit 2
fi
if [[ -z "${out_csv}" ]]; then
    echo "error: -out is required" >&2
    usage
    exit 2
fi

if [[ ! -x "${ESTIMATE_BIN}" ]]; then
    echo "error: estimate executable not found: ${ESTIMATE_BIN}" >&2
    echo "build it with: cmake --build build --target estimate" >&2
    exit 1
fi

if [[ -z "${EPOCHREALTIME+x}" ]]; then
    echo "error: bash 5.0+ is required (EPOCHREALTIME)" >&2
    exit 1
fi

pid=""
run_runtime=0
run_peak_rss=0
run_exit_code=0
killed_for_memory=0

cleanup() {
    if [[ -n "${pid}" ]] && kill -0 "${pid}" 2>/dev/null; then
        kill -KILL "${pid}" 2>/dev/null || true
        wait "${pid}" 2>/dev/null || true
    fi
}

trap 'cleanup; echo "error: interrupted" >&2; exit 130' INT TERM

run_once() {
    local out_path="$1"
    local start end current_rss final_rss
    run_peak_rss=0
    killed_for_memory=0
    run_exit_code=0

    start="${EPOCHREALTIME}"
    "${ESTIMATE_BIN}" -in "${in_csv}" -out "${out_path}" &
    pid=$!

    while kill -0 "${pid}" 2>/dev/null; do
        current_rss="$(rss_bytes "${pid}")"
        if ((current_rss > run_peak_rss)); then
            run_peak_rss="${current_rss}"
        fi
        if ((current_rss > MEMORY_LIMIT_BYTES)); then
            killed_for_memory=1
            kill -KILL "${pid}" 2>/dev/null || true
            break
        fi
        sleep "${POLL_SEC}"
    done

    wait "${pid}" 2>/dev/null || run_exit_code=$?
    end="${EPOCHREALTIME}"
    run_runtime="$(elapsed_sec "${start}" "${end}")"
    final_rss="$(rss_bytes "${pid}")"
    if ((final_rss > run_peak_rss)); then
        run_peak_rss="${final_rss}"
    fi
    pid=""
}

sum_runtime="0"
max_runtime="0"
peak_rss=0

for ((i = 1; i <= count; i++)); do
    run_once "$(output_path_for_run "${out_csv}" "${i}")"

    if ((killed_for_memory)); then
        echo "error: estimate exceeded 2 GiB RSS ($(bytes_to_mib "${run_peak_rss}") MiB), killed" >&2
        exit 1
    fi
    if ((run_exit_code == 137 || run_exit_code == 9)); then
        echo "error: estimate was killed (exit ${run_exit_code})" >&2
        exit 1
    fi
    if ((run_exit_code != 0)); then
        echo "error: estimate exited with status ${run_exit_code}" >&2
        exit "${run_exit_code}"
    fi

    sum_runtime="$(add_float "${sum_runtime}" "${run_runtime}")"
    max_runtime="$(max_float "${max_runtime}" "${run_runtime}")"
    if ((run_peak_rss > peak_rss)); then
        peak_rss="${run_peak_rss}"
    fi
done

echo "avg_runtime_sec=$(mean_float "${sum_runtime}" "${count}")"
echo "max_runtime_sec=${max_runtime}"
echo "peak_rss_mib=$(bytes_to_mib "${peak_rss}")"
