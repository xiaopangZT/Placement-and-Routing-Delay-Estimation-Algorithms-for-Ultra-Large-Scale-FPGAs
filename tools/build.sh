#!/usr/bin/env bash
# 配置并编译本项目。
#
#   ./tools/build.sh
#       编译，并在构建期生成并嵌入前瞻表
#
#   ./tools/build.sh --BUILD_LOOKAHEAD
#       同上，显式开启前瞻表预构建
#
#   ./tools/build.sh --NO_BUILD_LOOKAHEAD
#       编译时不生成前瞻表，改为 estimate 启动时构建
#
#   ./tools/build.sh --LABELS=data/labels/exact_labels_1200x8000_s3003.csv
#       使用预先生成的精确标签（同一架构），跳过数十分钟的标签生成
#
#   ./tools/build.sh --TI_TABLES=data/labels/ti_tables_all.bin
#       使用预先生成的平移不变精确表（同一架构，格式 v4，ports=all），跳过约
#       二十五分钟的 TI 表生成
#
#   ./tools/build.sh --NO_TI_TABLES
#       不生成也不嵌入 TI 表，全部请求走剖面 + 校准模型（对照用）
#
#   ./tools/build.sh --clean
#       删除 build 目录
#
#   ./tools/build.sh --clean --BUILD_LOOKAHEAD
#       先清再按指定方式编译
#
# 默认不带参数时编译项目（预构建并嵌入前瞻表与 TI 表）。预构建时首次编译会用
# vtr_exact_label_gen 生成精确最短路校准标签（build/generated/exact_labels.csv，
# 1200 个源点，约数十分钟），并用 vtr_exact_build_ti 生成 TI 表
# （build/generated/ti_tables.bin，8 线程约十五到二十分钟），之后的增量编译复用
# 缓存。

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
BUILD_DIR="${REPO_ROOT}/build"

usage() {
    echo "usage: $(basename -- "$0") [--clean] [--BUILD_LOOKAHEAD | --NO_BUILD_LOOKAHEAD] [--LABELS=<csv>] [--TI_TABLES=<bin> | --NO_TI_TABLES]" >&2
}

do_clean=0
prebuild_lookahead=1
label_args=()
ti_args=()
for arg in "$@"; do
    case "${arg}" in
        --clean)
            do_clean=1
            ;;
        --BUILD_LOOKAHEAD)
            prebuild_lookahead=1
            ;;
        --NO_BUILD_LOOKAHEAD)
            prebuild_lookahead=0
            ;;
        --LABELS=*)
            label_args=("-DVTR_EXACT_LABELS_CSV=${arg#--LABELS=}")
            ;;
        --TI_TABLES=*)
            ti_args=("-DVTR_EXACT_TI_TABLES=ON"
                "-DVTR_EXACT_TI_TABLES_BIN=${arg#--TI_TABLES=}")
            ;;
        --NO_TI_TABLES)
            ti_args=("-DVTR_EXACT_TI_TABLES=OFF")
            ;;
        -h | --help)
            usage
            exit 0
            ;;
        *)
            echo "error: unknown option '${arg}'" >&2
            usage
            exit 2
            ;;
    esac
done

if ((do_clean)); then
    echo "removing ${BUILD_DIR}"
    rm -rf "${BUILD_DIR}"
fi

# 只传 --clean 时到此结束；其余情况都编译。
if ((do_clean)) && (("$#" == 1)); then
    exit 0
fi

if ((prebuild_lookahead)); then
    lookahead=ON
else
    lookahead=OFF
fi

if command -v ninja >/dev/null 2>&1; then
    generator=Ninja
else
    generator="Unix Makefiles"
    echo "ninja not found; using Unix Makefiles" >&2
fi

echo "configuring VTR_EXACT_PREBUILD_LOOKAHEAD=${lookahead}"
cmake -S "${REPO_ROOT}" -B "${BUILD_DIR}" -G "${generator}" \
    -DCMAKE_BUILD_TYPE=Release \
    -DVTR_EXACT_PREBUILD_LOOKAHEAD="${lookahead}" \
    "${label_args[@]}" "${ti_args[@]}"
cmake --build "${BUILD_DIR}"
