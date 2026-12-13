#!/usr/bin/env bash
# 在比赛镜像里编译某个 git 版本的 estimate（离线对照：重现以前提交的
# 二进制、与当前版本交替计时）。源码用 git archive 导出，不动工作区。
#
#   ./tools/build_revision.sh <rev> <out-dir> [--LABELS=<csv>]
#       [--TI_TABLES=<bin> | --NO_TI_TABLES] [--image <image>]
#       [--target <target>]
#
# 产物在 <out-dir>/build/bin/。标签与 TI 表先复制进 <out-dir>/inputs，
# 容器只挂载 <out-dir> 一个目录（/work）。TI 表的格式版本必须与该版本的
# 代码一致：17367fe 及以前是 v1（data/labels/ti_tables_v1.bin），9fff0a8
# 是 v2（data/labels/ti_tables.bin）。不给 --LABELS / --TI_TABLES 时会现场
# 生成（约 30 / 15 分钟）。
#
# 例：重现第三轮提交（md5 0d4910a4…）
#   ./tools/build_revision.sh 17367fe /tmp/rev-17367fe \
#       --LABELS=data/labels/exact_labels_1200x8000_s3003.csv \
#       --TI_TABLES=data/labels/ti_tables_v1.bin

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

usage() {
    echo "usage: $(basename -- "$0") <rev> <out-dir> [--LABELS=<csv>] [--TI_TABLES=<bin> | --NO_TI_TABLES] [--image <image>] [--target <target>]" >&2
}

if (("$#" < 2)); then
    usage
    exit 2
fi
revision="$1"
out_dir="$2"
shift 2
labels=""
ti_tables=""
no_ti=0
image=fpga-ziguang:latest
target=estimate
while (($#)); do
    case "$1" in
        --LABELS=*) labels="${1#--LABELS=}"; shift ;;
        --TI_TABLES=*) ti_tables="${1#--TI_TABLES=}"; shift ;;
        --NO_TI_TABLES) no_ti=1; shift ;;
        --image) image="$2"; shift 2 ;;
        --target) target="$2"; shift 2 ;;
        -h | --help) usage; exit 0 ;;
        *) echo "error: unknown option '$1'" >&2; usage; exit 2 ;;
    esac
done
if [[ -n "${ti_tables}" ]] && ((no_ti)); then
    echo "error: --TI_TABLES and --NO_TI_TABLES are exclusive" >&2
    exit 2
fi

commit="$(git -C "${REPO_ROOT}" rev-parse --verify "${revision}^{commit}")"
mkdir -p -- "${out_dir}"
out_dir="$(realpath -- "${out_dir}")"
if [[ -e "${out_dir}/src" ]]; then
    echo "error: ${out_dir}/src already exists; use a fresh directory" >&2
    exit 1
fi
mkdir -p -- "${out_dir}/src" "${out_dir}/inputs"
git -C "${REPO_ROOT}" archive "${commit}" | tar -x -C "${out_dir}/src"

cmake_args=(-DCMAKE_BUILD_TYPE=Release)
if [[ -n "${labels}" ]]; then
    cp -- "${labels}" "${out_dir}/inputs/labels.csv"
    cmake_args+=(-DVTR_EXACT_LABELS_CSV=/work/inputs/labels.csv)
fi
if [[ -n "${ti_tables}" ]]; then
    cp -- "${ti_tables}" "${out_dir}/inputs/ti_tables.bin"
    cmake_args+=(-DVTR_EXACT_TI_TABLES=ON
        -DVTR_EXACT_TI_TABLES_BIN=/work/inputs/ti_tables.bin)
elif ((no_ti)); then
    cmake_args+=(-DVTR_EXACT_TI_TABLES=OFF)
fi

echo "building ${target} of ${commit} in ${image}"
docker run --rm -v "${out_dir}:/work" "${image}" bash -c '
    set -e
    cmake -S /work/src -B /work/build -G Ninja "${@:2}" > /work/configure.log
    cmake --build /work/build --target "$1" > /work/build.log
' bash "${target}" "${cmake_args[@]}"

binary="${out_dir}/build/bin/${target}"
echo "${binary}: $(stat -c %s -- "${binary}") bytes," \
    "md5 $(md5sum -- "${binary}" | cut -d' ' -f1)"
