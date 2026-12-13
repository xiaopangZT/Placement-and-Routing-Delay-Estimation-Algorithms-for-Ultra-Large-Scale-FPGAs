#!/usr/bin/env bash
# 按评测提交规范打包 bin/estimate。
#
#   ./tools/pack.sh
#       把 build/bin/estimate 打进 submission.zip
#
#   ./tools/pack.sh /path/to/estimate
#       打包指定可执行文件
#
# 压缩包内容必须是：
#   submission.zip
#   └── bin/estimate

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
DEFAULT_ESTIMATE="${REPO_ROOT}/build/bin/estimate"
OUTPUT_ZIP="${REPO_ROOT}/submission.zip"

usage() {
    echo "usage: $(basename -- "$0") [estimate]" >&2
}

if (("$#" > 1)); then
    usage
    exit 2
fi

estimate="${1:-${DEFAULT_ESTIMATE}}"
if [[ ! -f "${estimate}" ]]; then
    echo "error: estimate executable not found: ${estimate}" >&2
    echo "build it first with: ./tools/build.sh" >&2
    exit 1
fi

# 提交规范：可执行文件不得超过 100 MB。按较严的十进制口径
# 100,000,000 字节检查（而不是 100 MiB），体积预算也按这个数算。
readonly MAX_ESTIMATE_BYTES=100000000
estimate_bytes="$(stat -c %s -- "${estimate}")"
if ((estimate_bytes > MAX_ESTIMATE_BYTES)); then
    echo "error: ${estimate} is ${estimate_bytes} bytes" \
        "(limit ${MAX_ESTIMATE_BYTES} bytes)" >&2
    exit 1
fi
echo "estimate: ${estimate_bytes} bytes," \
    "$((MAX_ESTIMATE_BYTES - estimate_bytes)) bytes below the limit"

# 默认路径打包时确认是预构建前瞻表的版本；关闭预构建的 estimate 每次
# 启动都要现场建表（数十秒 CPU、约 1 GB 内存），不应提交。
if [[ "${estimate}" == "${DEFAULT_ESTIMATE}" ]]; then
    cache="${REPO_ROOT}/build/CMakeCache.txt"
    if ! grep -q '^VTR_EXACT_PREBUILD_LOOKAHEAD:BOOL=ON$' "${cache}" 2>/dev/null; then
        echo "error: build/ is not configured with VTR_EXACT_PREBUILD_LOOKAHEAD=ON" >&2
        echo "rebuild with: ./tools/build.sh" >&2
        exit 1
    fi
fi

write_zip() {
    local staging_dir="$1"
    if command -v zip >/dev/null 2>&1; then
        (
            cd "${staging_dir}"
            zip -r "${OUTPUT_ZIP}" bin/estimate
        )
        return
    fi
    if ! command -v python3 >/dev/null 2>&1; then
        echo "error: need zip or python3 to create submission.zip" >&2
        exit 1
    fi
    python3 - "${staging_dir}" "${OUTPUT_ZIP}" <<'PY'
import pathlib
import sys
import zipfile

staging = pathlib.Path(sys.argv[1])
output = pathlib.Path(sys.argv[2])
with zipfile.ZipFile(output, "w", compression=zipfile.ZIP_DEFLATED) as archive:
    archive.write(staging / "bin" / "estimate", arcname="bin/estimate")
PY
}

list_zip() {
    if command -v unzip >/dev/null 2>&1; then
        unzip -l "${OUTPUT_ZIP}"
        return
    fi
    python3 - "${OUTPUT_ZIP}" <<'PY'
import sys
import zipfile

with zipfile.ZipFile(sys.argv[1]) as archive:
    print(f"Archive:  {sys.argv[1]}")
    print("  Length      Name")
    print("---------     ----")
    total = 0
    for info in archive.infolist():
        total += info.file_size
        print(f"{info.file_size:9d}     {info.filename}")
    print("---------     ----")
    print(f"{total:9d}     {len(archive.infolist())} file")
PY
}

staging="$(mktemp -d)"
cleanup() {
    rm -rf "${staging}"
}
trap cleanup EXIT

mkdir -p "${staging}/bin"
cp -f "${estimate}" "${staging}/bin/estimate"
chmod +x "${staging}/bin/estimate"

rm -f "${OUTPUT_ZIP}"
write_zip "${staging}"

echo "wrote ${OUTPUT_ZIP}"
list_zip
ldd "${estimate}" || true
