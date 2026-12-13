#!/usr/bin/env bash
# 按官方口径测 estimate 的 CPU 时间（user + sys）：在比赛镜像里运行，
# 内存限制 2 GB（不允许 swap），可选每次运行前清空页缓存、关闭透明大页、
# 用占满内存带宽的陪跑进程模拟共享服务器。每次运行打印 rusage 与输出
# md5，最后按可执行文件分别打印 CPU 时间中位数。
#
#   ./tools/bench_cpu.sh [-count <n>] [-cold] [-nothp] [-memory <size>]
#       [-hogs <n>] [-cpu <id>] [-image <image> | -host]
#       -bin <estimate> [-bin <estimate> ...] -in <request.csv>
#       -out <result.csv>
#
#   -count   每个可执行文件的运行次数，默认 3；多个 -bin 时逐轮交替运行
#   -cold    每次运行前 `sync; echo 1 > /proc/sys/vm/drop_caches`（需要 root）
#   -nothp   子进程先 prctl(PR_SET_THP_DISABLE) 再 exec，模拟没有大页的机器
#   -memory  容器内存上限，默认 2g
#   -hogs    运行期间在另外 n 个物理核上各跑一个顺序读写 1 GB 数组的进程
#            （主机上运行，内存带宽竞争；本机实测每行 CPU 约翻 2.3 倍）
#   -cpu     把被测进程绑到这个逻辑 CPU（-hogs 时默认第二个物理核）
#   -image   容器镜像，默认 fpga-ziguang:latest
#   -host    不用容器，直接在本机运行（没有内存限制）
#
# 计时只在同一时段交替比较才有意义：本机波动可达 ±30%。每个目录在容器里
# 挂到各自的 /mnt/vtr<i>（同一路径挂载多个目录在本机的 Docker 上会失效）。

set -euo pipefail

usage() {
    echo "usage: $(basename -- "$0") [-count <n>] [-cold] [-nothp] [-memory <size>] [-hogs <n>] [-cpu <id>] [-image <image> | -host] -bin <estimate> [-bin <estimate> ...] -in <request.csv> -out <result.csv>" >&2
}

count=3
cold=0
nothp=0
memory=2g
hogs=0
cpu=""
image=fpga-ziguang:latest
host=0
binaries=()
input=""
output=""
while (($#)); do
    case "$1" in
        -count) count="$2"; shift 2 ;;
        -cold) cold=1; shift ;;
        -nothp) nothp=1; shift ;;
        -memory) memory="$2"; shift 2 ;;
        -hogs) hogs="$2"; shift 2 ;;
        -cpu) cpu="$2"; shift 2 ;;
        -image) image="$2"; shift 2 ;;
        -host) host=1; shift ;;
        -bin) binaries+=("$2"); shift 2 ;;
        -in) input="$2"; shift 2 ;;
        -out) output="$2"; shift 2 ;;
        -h | --help) usage; exit 0 ;;
        *) echo "error: unknown option '$1'" >&2; usage; exit 2 ;;
    esac
done
if ((${#binaries[@]} == 0)) || [[ -z "${input}" || -z "${output}" ]] ||
    ! [[ "${count}" =~ ^[1-9][0-9]*$ ]] || ! [[ "${hogs}" =~ ^[0-9]+$ ]] ||
    ! [[ -z "${cpu}" || "${cpu}" =~ ^[0-9]+$ ]]; then
    usage
    exit 2
fi

for index in "${!binaries[@]}"; do
    binaries[index]="$(realpath -- "${binaries[index]}")"
done
input="$(realpath -- "${input}")"
mkdir -p -- "$(dirname -- "${output}")"
output="$(realpath -m -- "${output}")"

# 逻辑 CPU -> 物理核（lscpu -p 的 CPU,CORE 两列）。
declare -A core_of=()
cpus_in_order=()
while IFS=, read -r logical core; do
    core_of["${logical}"]="${core}"
    cpus_in_order+=("${logical}")
done < <(lscpu -p=CPU,CORE | grep -v '^#')
if ((hogs > 0)) && [[ -z "${cpu}" ]]; then
    # 默认避开 0 号物理核（中断较多）。
    for logical in "${cpus_in_order[@]}"; do
        if [[ "${core_of[${logical}]}" != "${core_of[${cpus_in_order[0]}]}" ]]; then
            cpu="${logical}"
            break
        fi
    done
    cpu="${cpu:-${cpus_in_order[0]}}"
fi
if [[ -n "${cpu}" && -z "${core_of[${cpu}]:-}" ]]; then
    echo "error: logical CPU ${cpu} does not exist" >&2
    exit 2
fi

work="$(mktemp -d)"
hog_pids=()
cleanup() {
    if ((${#hog_pids[@]})); then
        kill "${hog_pids[@]}" 2>/dev/null || true
        wait "${hog_pids[@]}" 2>/dev/null || true
    fi
    rm -rf -- "${work}"
}
trap cleanup EXIT

if ((hogs > 0)); then
    # 每个陪跑进程独占一个物理核（且不与被测进程同核），顺序读写 1 GB。
    cat >"${work}/hog.c" <<'C'
#include <stdlib.h>
#include <string.h>

int main(int argc, char** argv) {
    const size_t bytes = (size_t)atol(argc > 1 ? argv[1] : "1024") << 20;
    unsigned long* data = malloc(bytes);
    if (data == NULL) return 1;
    memset(data, 1, bytes);
    const size_t count = bytes / sizeof *data;
    unsigned long sum = 0;
    for (;;) {
        for (size_t index = 0; index < count; index += 8) {
            data[index] += sum;
            sum += data[index];
        }
        if (sum == 42) break;
    }
    return (int)sum;
}
C
    "${CC:-cc}" -O2 -o "${work}/hog" "${work}/hog.c"
    declare -A used_cores=()
    if [[ -n "${cpu}" ]]; then
        used_cores["${core_of[${cpu}]}"]=1
    fi
    hog_cpus=()
    for logical in "${cpus_in_order[@]}"; do
        if ((${#hog_cpus[@]} == hogs)); then
            break
        fi
        if [[ -z "${used_cores[${core_of[${logical}]}]:-}" ]]; then
            used_cores["${core_of[${logical}]}"]=1
            hog_cpus+=("${logical}")
        fi
    done
    if ((${#hog_cpus[@]} < hogs)); then
        echo "error: only ${#hog_cpus[@]} free physical cores for ${hogs} hogs" >&2
        exit 2
    fi
    for logical in "${hog_cpus[@]}"; do
        taskset -c "${logical}" "${work}/hog" 1024 &
        hog_pids+=("$!")
    done
    echo "hogs on CPUs ${hog_cpus[*]}; estimate on CPU ${cpu}"
    sleep 2
fi

# 子进程的 rusage；可选先关透明大页（PR_SET_THP_DISABLE = 41）。
read -r -d '' runner <<'PY' || true
import ctypes, os, sys, time
nothp = sys.argv[1] == "1"
command = sys.argv[2:]
start = time.time()
pid = os.fork()
if pid == 0:
    if nothp:
        libc = ctypes.CDLL(None, use_errno=True)
        if libc.prctl(41, 1, 0, 0, 0) != 0:
            os._exit(127)
    os.execv(command[0], command)
_, status, usage = os.wait4(pid, 0)
wall = time.time() - start
cpu = usage.ru_utime + usage.ru_stime
print(f"exit={os.waitstatus_to_exitcode(status)} user={usage.ru_utime:.2f} "
      f"sys={usage.ru_stime:.2f} cpu={cpu:.2f} wall={wall:.2f} "
      f"maxrss={usage.ru_maxrss // 1024}MB")
PY

# 每个目录挂到容器里各自的 /mnt/vtr<i>。
declare -A mount_of=()
mounts=()
register_dir() {
    local dir="$1"
    if [[ -z "${mount_of[${dir}]:-}" ]]; then
        mount_of["${dir}"]="/mnt/vtr${#mount_of[@]}"
        mounts+=(-v "${dir}:${mount_of[${dir}]}")
    fi
}
for path in "${binaries[@]}" "${input}" "${output}"; do
    register_dir "$(dirname -- "${path}")"
done
in_container() {
    printf '%s/%s' "${mount_of[$(dirname -- "$1")]}" "$(basename -- "$1")"
}

run_once() {
    local binary="$1"
    if ((host)); then
        local -a pin=()
        if [[ -n "${cpu}" ]]; then
            pin=(taskset -c "${cpu}")
        fi
        "${pin[@]}" python3 -I -c "${runner}" "${nothp}" "${binary}" \
            -in "${input}" -out "${output}"
        return
    fi
    local -a pin=()
    if [[ -n "${cpu}" ]]; then
        pin=(--cpuset-cpus="${cpu}")
    fi
    docker run --rm --memory="${memory}" --memory-swap="${memory}" \
        "${pin[@]}" "${mounts[@]}" "${image}" \
        python3 -I -c "${runner}" "${nothp}" "$(in_container "${binary}")" \
        -in "$(in_container "${input}")" -out "$(in_container "${output}")"
}

declare -A cpu_times=()
for ((run = 1; run <= count; ++run)); do
    for binary in "${binaries[@]}"; do
        if ((cold)); then
            sync
            if ! echo 1 >/proc/sys/vm/drop_caches 2>/dev/null; then
                echo "warning: cannot drop page caches (need root)" >&2
            fi
        fi
        line="$(run_once "${binary}")"
        digest="$(md5sum -- "${output}" | cut -d' ' -f1)"
        if ((${#binaries[@]} > 1)); then
            echo "run ${run} ${binary}: ${line} md5=${digest}"
        else
            echo "run ${run}: ${line} md5=${digest}"
        fi
        cpu_times["${binary}"]+="$(sed -n 's/.* cpu=\([0-9.]*\) .*/\1/p' <<<"${line}") "
    done
done
for binary in "${binaries[@]}"; do
    prefix=""
    if ((${#binaries[@]} > 1)); then
        prefix="${binary}: "
    fi
    tr ' ' '\n' <<<"${cpu_times[${binary}]}" | grep -v '^$' | sort -g |
        awk -v prefix="${prefix}" '
        { values[NR] = $1 }
        END {
            if (NR % 2) middle = values[(NR + 1) / 2]
            else middle = (values[NR / 2] + values[NR / 2 + 1]) / 2
            printf "%scpu median=%.2f min=%.2f max=%.2f (%d runs)\n", prefix, middle, values[1], values[NR], NR
        }'
done
