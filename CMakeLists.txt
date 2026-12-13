cmake_minimum_required(VERSION 3.20)

# -----------------------------------------------------------------------------
# 工程与语言标准
# -----------------------------------------------------------------------------
project(vtr_exact_solver LANGUAGES C CXX ASM)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# -----------------------------------------------------------------------------
# 路径与产物目录
# 可执行文件输出到 build/bin，库输出到 build/lib。
# 生成 compile_commands.json，并在源码根目录放一份 clangd 可识别的符号链接。
# -----------------------------------------------------------------------------
set(REPOSITORY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}")
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")

# CMake 把编译数据库写在构建目录；clangd 默认在源码根目录查找该文件。
set(_vtr_exact_compile_commands "${CMAKE_BINARY_DIR}/compile_commands.json")
set(_vtr_exact_compile_commands_link "${REPOSITORY_ROOT}/compile_commands.json")
if(EXISTS "${_vtr_exact_compile_commands_link}"
        OR IS_SYMLINK "${_vtr_exact_compile_commands_link}")
    file(REMOVE "${_vtr_exact_compile_commands_link}")
endif()
file(CREATE_LINK
    "${_vtr_exact_compile_commands}"
    "${_vtr_exact_compile_commands_link}"
    RESULT _vtr_exact_compile_commands_link_status
    SYMBOLIC)
if(_vtr_exact_compile_commands_link_status)
    message(WARNING
        "failed to create clangd compile_commands.json link: "
        "${_vtr_exact_compile_commands_link_status}")
endif()
unset(_vtr_exact_compile_commands)
unset(_vtr_exact_compile_commands_link)
unset(_vtr_exact_compile_commands_link_status)

# -----------------------------------------------------------------------------
# 架构 JSON：构建前校验必需文件是否存在
# -----------------------------------------------------------------------------
set(VTR_EXACT_ARCH_DIR "${REPOSITORY_ROOT}/data/arch")
set(VTR_EXACT_ARCH_FILES
    "${VTR_EXACT_ARCH_DIR}/SRB_Port.json"
    "${VTR_EXACT_ARCH_DIR}/SRB_Inst.json"
    "${VTR_EXACT_ARCH_DIR}/SRB_Arc.json"
    "${VTR_EXACT_ARCH_DIR}/SRB_Net.json"
    "${VTR_EXACT_ARCH_DIR}/SRB_Gap.json"
)
foreach(ARCH_FILE IN LISTS VTR_EXACT_ARCH_FILES)
    if(NOT EXISTS "${ARCH_FILE}")
        message(FATAL_ERROR "required architecture file is missing: ${ARCH_FILE}")
    endif()
endforeach()

# -----------------------------------------------------------------------------
# 预计算产物与校准 CSV
# 二进制写入 build/generated/；校准数据来自 data/data/
# -----------------------------------------------------------------------------
option(VTR_EXACT_PREBUILD_LOOKAHEAD
    "Generate and embed router_lookahead.bin at build time" ON)
option(VTR_EXACT_NATIVE_ARCH
    "Tune binaries for the build-machine CPU with -march=native" OFF)
option(VTR_EXACT_STATIC_LIBSTDCPP
    "Statically link libgcc/libstdc++ into the estimate binary" ON)
option(VTR_EXACT_EXACT_LABELS
    "Calibrate the prebuilt lookahead with offline exact shortest-path labels"
    ON)
# 精确标签规模：源点数 × 每源点目标数。生成耗时与源点数成正比
# （12 线程机器上约 0.5 源点/秒），结果缓存在 build/generated/。
set(VTR_EXACT_LABEL_SOURCES 1200 CACHE STRING "Exact-label source pins")
set(VTR_EXACT_LABEL_TARGETS 8000 CACHE STRING "Exact-label targets per source")
set(VTR_EXACT_LABEL_SEED 3003 CACHE STRING "Exact-label sampling seed")
# 可选：直接使用预先生成的精确标签 CSV（必须由同一架构生成），跳过生成。
set(VTR_EXACT_LABELS_CSV "" CACHE FILEPATH
    "Precomputed exact-label CSV; empty generates build/generated/exact_labels.csv")
# 平移不变精确表（ti_tables.bin，格式 v4）：全部候选 From 端口的按 lane
# 分组的精确平面 + 逐线近场 + 逐线远场偏移（A/B 双胞胎存残差），偏移按
# 公开答案中的 To 端口无损规范化；这些 To 端口可查。生成约需二十五到三十
# 分钟（8 线程），结果缓存在 build/generated/；也可直接使用预先生成的文件
# （必须由同一架构与公开答案生成，加载时校验架构指纹）。
option(VTR_EXACT_TI_TABLES
    "Generate and embed translation-invariant exact tables (needs prebuild)"
    ON)
set(VTR_EXACT_TI_TABLES_BIN "" CACHE FILEPATH
    "Precomputed ti_tables.bin; empty generates build/generated/ti_tables.bin")

set(VTR_EXACT_GENERATED_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
set(VTR_EXACT_ARCHITECTURE_BIN
    "${VTR_EXACT_GENERATED_DIR}/architecture.bin")
set(VTR_EXACT_LOOKAHEAD_BIN
    "${VTR_EXACT_GENERATED_DIR}/router_lookahead.bin")
set(VTR_EXACT_ANSWER_CSV
    "${REPOSITORY_ROOT}/data/data/delay_estimate_ans.csv")
if(NOT EXISTS "${VTR_EXACT_ANSWER_CSV}")
    message(FATAL_ERROR
        "required calibration CSV is missing: ${VTR_EXACT_ANSWER_CSV}")
endif()
file(MAKE_DIRECTORY "${VTR_EXACT_GENERATED_DIR}")

# -----------------------------------------------------------------------------
# 内置 zstd（lib/zstd，BSD）：estimate 只链接解码器，离线工具另链接压缩器
# -----------------------------------------------------------------------------
set(VTR_EXACT_ZSTD_DIR "${REPOSITORY_ROOT}/lib/zstd/lib")
add_library(vtr_exact_zstd_decompress STATIC
    "${VTR_EXACT_ZSTD_DIR}/common/debug.c"
    "${VTR_EXACT_ZSTD_DIR}/common/entropy_common.c"
    "${VTR_EXACT_ZSTD_DIR}/common/error_private.c"
    "${VTR_EXACT_ZSTD_DIR}/common/fse_decompress.c"
    "${VTR_EXACT_ZSTD_DIR}/common/xxhash.c"
    "${VTR_EXACT_ZSTD_DIR}/common/zstd_common.c"
    "${VTR_EXACT_ZSTD_DIR}/decompress/huf_decompress.c"
    "${VTR_EXACT_ZSTD_DIR}/decompress/zstd_ddict.c"
    "${VTR_EXACT_ZSTD_DIR}/decompress/zstd_decompress.c"
    "${VTR_EXACT_ZSTD_DIR}/decompress/zstd_decompress_block.c"
)
# x86-64 汇编 Huffman 解码器使启动解压约快一倍；其它平台用 C 实现。
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64)$" AND NOT MSVC)
    target_sources(vtr_exact_zstd_decompress PRIVATE
        "${VTR_EXACT_ZSTD_DIR}/decompress/huf_decompress_amd64.S")
else()
    target_compile_definitions(vtr_exact_zstd_decompress PUBLIC
        ZSTD_DISABLE_ASM=1)
endif()
target_include_directories(vtr_exact_zstd_decompress SYSTEM PUBLIC
    "${VTR_EXACT_ZSTD_DIR}"
)

find_package(Threads REQUIRED)
add_library(vtr_exact_zstd_compress STATIC
    "${VTR_EXACT_ZSTD_DIR}/common/pool.c"
    "${VTR_EXACT_ZSTD_DIR}/common/threading.c"
    "${VTR_EXACT_ZSTD_DIR}/compress/fse_compress.c"
    "${VTR_EXACT_ZSTD_DIR}/compress/hist.c"
    "${VTR_EXACT_ZSTD_DIR}/compress/huf_compress.c"
    "${VTR_EXACT_ZSTD_DIR}/compress/zstd_compress.c"
    "${VTR_EXACT_ZSTD_DIR}/compress/zstd_compress_literals.c"
    "${VTR_EXACT_ZSTD_DIR}/compress/zstd_compress_sequences.c"
    "${VTR_EXACT_ZSTD_DIR}/compress/zstd_compress_superblock.c"
    "${VTR_EXACT_ZSTD_DIR}/compress/zstd_double_fast.c"
    "${VTR_EXACT_ZSTD_DIR}/compress/zstd_fast.c"
    "${VTR_EXACT_ZSTD_DIR}/compress/zstd_lazy.c"
    "${VTR_EXACT_ZSTD_DIR}/compress/zstd_ldm.c"
    "${VTR_EXACT_ZSTD_DIR}/compress/zstd_opt.c"
    "${VTR_EXACT_ZSTD_DIR}/compress/zstdmt_compress.c"
)
target_compile_definitions(vtr_exact_zstd_compress PRIVATE ZSTD_MULTITHREAD=1)
target_link_libraries(vtr_exact_zstd_compress PUBLIC
    vtr_exact_zstd_decompress
    Threads::Threads
)

# -----------------------------------------------------------------------------
# 静态库：架构运行时与 lookahead 格式（estimate 不链接 JSON 解析器）
# -----------------------------------------------------------------------------
add_library(vtr_exact_arch_core STATIC
    src/architecture.cpp
    src/architecture_format.cpp
    src/compressed_image.cpp
    src/lookahead_format.cpp
    src/ti_format.cpp
    src/ti_tables.cpp
)
target_include_directories(vtr_exact_arch_core PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)
target_link_libraries(vtr_exact_arch_core PUBLIC vtr_exact_zstd_decompress)

add_library(vtr_exact_arch_json STATIC
    src/architecture_json.cpp
)
target_include_directories(vtr_exact_arch_json PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${REPOSITORY_ROOT}/lib"
)
target_link_libraries(vtr_exact_arch_json PUBLIC vtr_exact_arch_core)

add_library(vtr_exact_lookahead_builder STATIC
    src/calibration.cpp
    src/csv.cpp
    src/lookahead_builder.cpp
)
target_include_directories(vtr_exact_lookahead_builder PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)
target_link_libraries(vtr_exact_lookahead_builder PUBLIC vtr_exact_arch_core)

# -----------------------------------------------------------------------------
# 一次性工具：从架构 JSON + 校准 CSV 生成 architecture.bin / lookahead.bin
# -----------------------------------------------------------------------------
add_executable(vtr_exact_build_lookahead
    src/lookahead_builder_main.cpp
    src/lookahead.cpp
)
target_link_libraries(vtr_exact_build_lookahead PRIVATE
    vtr_exact_arch_json
    vtr_exact_lookahead_builder
)

# 构建期压缩工具：把生成的镜像压成 zstd 帧后再嵌入 estimate。
add_executable(vtr_exact_compress_image
    src/compress_image_main.cpp
    src/compressed_image_writer.cpp
)
target_link_libraries(vtr_exact_compress_image PRIVATE
    vtr_exact_arch_core
    vtr_exact_zstd_compress
)

# 平移不变精确表：每个 From 端口在虚拟网格上做精确搜索，按 lane 分组
# 生成平面，保存逐线近场并拟合逐线远场偏移，最后规范化偏移
# （ti_tables.bin）。
add_executable(vtr_exact_build_ti
    src/ti_builder_main.cpp
    src/ti_builder.cpp
    src/lookahead.cpp
)
target_link_libraries(vtr_exact_build_ti PRIVATE
    vtr_exact_arch_json
    vtr_exact_lookahead_builder
    vtr_exact_ti_image
    Threads::Threads
)

# 离线精确标签：单源全图 Dijkstra，按拓扑类别扩展端点端口。
add_executable(vtr_exact_label_gen
    src/label_gen_main.cpp
    src/single_source.cpp
)
target_link_libraries(vtr_exact_label_gen PRIVATE
    vtr_exact_arch_json
    vtr_exact_lookahead_builder
    Threads::Threads
)

# Offline evaluation is opt-in and never runs in ordinary CTest/builds.
add_executable(vtr_exact_calibration_eval EXCLUDE_FROM_ALL
    src/calibration_eval_main.cpp
    src/lookahead.cpp
)
target_link_libraries(vtr_exact_calibration_eval PRIVATE
    vtr_exact_lookahead_builder
)

# 离线实验工具（不进入 estimate）：原始 TI 镜像的检查与改写（各段压缩体积、
# 残差编码体积、混合表），以及用原始镜像文件跑与 estimate 相同流水线的
# 实验版（换 TI 镜像、分块大小，按阶段统计 CPU）。
add_library(vtr_exact_ti_image STATIC
    src/ti_image.cpp
)
target_link_libraries(vtr_exact_ti_image PUBLIC vtr_exact_arch_core)

add_executable(vtr_exact_image_tool
    src/image_tool_main.cpp
    src/compressed_image_writer.cpp
)
target_link_libraries(vtr_exact_image_tool PRIVATE
    vtr_exact_ti_image
    vtr_exact_zstd_compress
)

add_executable(vtr_exact_estimate_lab
    src/estimate_lab_main.cpp
    src/csv.cpp
    src/lookahead.cpp
)
target_link_libraries(vtr_exact_estimate_lab PRIVATE vtr_exact_arch_core)

# 嵌入 TI 表时它覆盖全部候选 From 端口（及其驱动的到达端口），剖面模型
# 只作回退：前瞻表去掉短程表与距离校准表（--ti-fallback，约省 4.9 MB）。
set(VTR_EXACT_ENABLE_TI_TABLES OFF)
if(VTR_EXACT_PREBUILD_LOOKAHEAD AND VTR_EXACT_TI_TABLES)
    set(VTR_EXACT_ENABLE_TI_TABLES ON)
endif()
set(VTR_EXACT_TABLE_OUTPUTS "${VTR_EXACT_ARCHITECTURE_BIN}")
set(VTR_EXACT_BUILDER_ARGS "")
if(VTR_EXACT_ENABLE_TI_TABLES)
    list(APPEND VTR_EXACT_BUILDER_ARGS --ti-fallback)
endif()
list(APPEND VTR_EXACT_BUILDER_ARGS
    "${VTR_EXACT_ARCH_DIR}"
    "${VTR_EXACT_ANSWER_CSV}"
    "${VTR_EXACT_ARCHITECTURE_BIN}"
)
set(VTR_EXACT_LABEL_DEPENDS "")
if(VTR_EXACT_PREBUILD_LOOKAHEAD)
    list(APPEND VTR_EXACT_TABLE_OUTPUTS "${VTR_EXACT_LOOKAHEAD_BIN}")
    list(APPEND VTR_EXACT_BUILDER_ARGS "${VTR_EXACT_LOOKAHEAD_BIN}")
    if(VTR_EXACT_EXACT_LABELS AND VTR_EXACT_LABELS_CSV)
        get_filename_component(VTR_EXACT_LABEL_CSV "${VTR_EXACT_LABELS_CSV}"
            ABSOLUTE BASE_DIR "${REPOSITORY_ROOT}")
        if(NOT EXISTS "${VTR_EXACT_LABEL_CSV}")
            message(FATAL_ERROR
                "VTR_EXACT_LABELS_CSV does not exist: ${VTR_EXACT_LABEL_CSV}")
        endif()
        list(APPEND VTR_EXACT_BUILDER_ARGS "${VTR_EXACT_LABEL_CSV}")
        list(APPEND VTR_EXACT_LABEL_DEPENDS "${VTR_EXACT_LABEL_CSV}")
    elseif(VTR_EXACT_EXACT_LABELS)
        # 标签只依赖架构 JSON、公开答案、生成器源码与参数；生成器重新
        # 链接不会触发重算（COMMAND 中的生成器只带来目标级依赖）。
        set(VTR_EXACT_LABEL_CSV "${VTR_EXACT_GENERATED_DIR}/exact_labels.csv")
        add_custom_command(
            OUTPUT "${VTR_EXACT_LABEL_CSV}"
            COMMAND $<TARGET_FILE:vtr_exact_label_gen>
                "${VTR_EXACT_ARCH_DIR}" "${VTR_EXACT_ANSWER_CSV}"
                "${VTR_EXACT_LABEL_CSV}" candidates
                "${VTR_EXACT_LABEL_SOURCES}" "${VTR_EXACT_LABEL_TARGETS}"
                "${VTR_EXACT_LABEL_SEED}"
            DEPENDS
                ${VTR_EXACT_ARCH_FILES}
                "${VTR_EXACT_ANSWER_CSV}"
                "${CMAKE_CURRENT_SOURCE_DIR}/src/label_gen_main.cpp"
                "${CMAKE_CURRENT_SOURCE_DIR}/src/single_source.cpp"
                "${CMAKE_CURRENT_SOURCE_DIR}/include/vtr_exact/single_source.hpp"
                "${CMAKE_CURRENT_SOURCE_DIR}/src/architecture_json.cpp"
                "${CMAKE_CURRENT_SOURCE_DIR}/src/calibration.cpp"
            COMMENT "Generating exact shortest-path calibration labels"
            VERBATIM
        )
        list(APPEND VTR_EXACT_BUILDER_ARGS "${VTR_EXACT_LABEL_CSV}")
        list(APPEND VTR_EXACT_LABEL_DEPENDS "${VTR_EXACT_LABEL_CSV}")
    endif()
endif()

add_custom_command(
    OUTPUT ${VTR_EXACT_TABLE_OUTPUTS}
    COMMAND $<TARGET_FILE:vtr_exact_build_lookahead> ${VTR_EXACT_BUILDER_ARGS}
    DEPENDS
        vtr_exact_build_lookahead
        ${VTR_EXACT_ARCH_FILES}
        "${VTR_EXACT_ANSWER_CSV}"
        ${VTR_EXACT_LABEL_DEPENDS}
        "${CMAKE_CURRENT_SOURCE_DIR}/src/lookahead_builder_main.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/lookahead_builder.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/lookahead.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/include/vtr_exact/lookahead.hpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/calibration.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/include/vtr_exact/calibration.hpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/include/vtr_exact/lookahead_builder.hpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/include/vtr_exact/lookahead_format.hpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/lookahead_format.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/include/vtr_exact/architecture_format.hpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/architecture_format.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/include/vtr_exact/architecture.hpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/architecture.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/architecture_json.cpp"
    COMMENT "Building embedded architecture tables"
    VERBATIM
)

# 嵌入的是 zstd 帧：预构建 lookahead 原始 138 MB，压缩后约 3 MB（位移表
# 行差分，--ti-fallback 去掉短程表与距离校准表）；TI 表（格式 v4）原始约
# 1.15 GB，压缩后约 85 MB（平面行差分并拆字节、双胞胎残差、偏移规范化后
# 单元差分、近场差分）。提交上限按 100,000,000 字节计（tools/pack.sh 检查），加大表之前
# 先用 vtr_exact_image_tool ti-sizes 估计体积。
set(VTR_EXACT_ARCHITECTURE_BLOB "${VTR_EXACT_ARCHITECTURE_BIN}.zst")
# 有 TI 表时嵌入 v7 瘦身 lookahead（去掉剖面模型的位移表与端口对 / 方向 /
# 距离校准，压缩后约 −2.8 MB，常驻约 −135 MB）；完整的 v6 镜像留给测试与
# 离线工具。
set(VTR_EXACT_EMBEDDED_LOOKAHEAD_BIN "${VTR_EXACT_LOOKAHEAD_BIN}")
if(VTR_EXACT_PREBUILD_LOOKAHEAD AND VTR_EXACT_ENABLE_TI_TABLES)
    set(VTR_EXACT_EMBEDDED_LOOKAHEAD_BIN
        "${VTR_EXACT_GENERATED_DIR}/router_lookahead_slim.bin")
    add_custom_command(
        OUTPUT "${VTR_EXACT_EMBEDDED_LOOKAHEAD_BIN}"
        COMMAND $<TARGET_FILE:vtr_exact_image_tool> lookahead-slim
            "${VTR_EXACT_LOOKAHEAD_BIN}" "${VTR_EXACT_EMBEDDED_LOOKAHEAD_BIN}"
        DEPENDS vtr_exact_image_tool "${VTR_EXACT_LOOKAHEAD_BIN}"
        COMMENT "Slimming the embedded lookahead image"
        VERBATIM
    )
endif()
set(VTR_EXACT_LOOKAHEAD_BLOB "${VTR_EXACT_EMBEDDED_LOOKAHEAD_BIN}.zst")
set(VTR_EXACT_BLOB_OUTPUTS "${VTR_EXACT_ARCHITECTURE_BLOB}")
add_custom_command(
    OUTPUT "${VTR_EXACT_ARCHITECTURE_BLOB}"
    COMMAND $<TARGET_FILE:vtr_exact_compress_image>
        "${VTR_EXACT_ARCHITECTURE_BIN}" "${VTR_EXACT_ARCHITECTURE_BLOB}"
    DEPENDS vtr_exact_compress_image "${VTR_EXACT_ARCHITECTURE_BIN}"
    COMMENT "Compressing embedded architecture image"
    VERBATIM
)
if(VTR_EXACT_PREBUILD_LOOKAHEAD)
    list(APPEND VTR_EXACT_BLOB_OUTPUTS "${VTR_EXACT_LOOKAHEAD_BLOB}")
    add_custom_command(
        OUTPUT "${VTR_EXACT_LOOKAHEAD_BLOB}"
        COMMAND $<TARGET_FILE:vtr_exact_compress_image>
            "${VTR_EXACT_EMBEDDED_LOOKAHEAD_BIN}" "${VTR_EXACT_LOOKAHEAD_BLOB}"
        DEPENDS vtr_exact_compress_image "${VTR_EXACT_EMBEDDED_LOOKAHEAD_BIN}"
        COMMENT "Compressing embedded lookahead image"
        VERBATIM
    )
endif()
# TI 表只依赖架构 JSON、公开答案（确定端口集合）与生成相关源码；与校准、
# 精确标签无关，改动校准不会触发重算。
if(VTR_EXACT_ENABLE_TI_TABLES)
    if(VTR_EXACT_TI_TABLES_BIN)
        get_filename_component(VTR_EXACT_TI_BIN "${VTR_EXACT_TI_TABLES_BIN}"
            ABSOLUTE BASE_DIR "${REPOSITORY_ROOT}")
        if(NOT EXISTS "${VTR_EXACT_TI_BIN}")
            message(FATAL_ERROR
                "VTR_EXACT_TI_TABLES_BIN does not exist: ${VTR_EXACT_TI_BIN}")
        endif()
    else()
        set(VTR_EXACT_TI_BIN "${VTR_EXACT_GENERATED_DIR}/ti_tables.bin")
        add_custom_command(
            OUTPUT "${VTR_EXACT_TI_BIN}"
            COMMAND $<TARGET_FILE:vtr_exact_build_ti>
                "${VTR_EXACT_ARCH_DIR}" "${VTR_EXACT_ANSWER_CSV}"
                "${VTR_EXACT_TI_BIN}" ports=all
            DEPENDS
                ${VTR_EXACT_ARCH_FILES}
                "${VTR_EXACT_ANSWER_CSV}"
                "${CMAKE_CURRENT_SOURCE_DIR}/src/ti_builder_main.cpp"
                "${CMAKE_CURRENT_SOURCE_DIR}/src/ti_builder.cpp"
                "${CMAKE_CURRENT_SOURCE_DIR}/include/vtr_exact/ti_builder.hpp"
                "${CMAKE_CURRENT_SOURCE_DIR}/src/ti_image.cpp"
                "${CMAKE_CURRENT_SOURCE_DIR}/include/vtr_exact/ti_image.hpp"
                "${CMAKE_CURRENT_SOURCE_DIR}/src/ti_format.cpp"
                "${CMAKE_CURRENT_SOURCE_DIR}/include/vtr_exact/ti_format.hpp"
                "${CMAKE_CURRENT_SOURCE_DIR}/src/calibration.cpp"
                "${CMAKE_CURRENT_SOURCE_DIR}/include/vtr_exact/calibration.hpp"
                "${CMAKE_CURRENT_SOURCE_DIR}/src/lookahead_format.cpp"
                "${CMAKE_CURRENT_SOURCE_DIR}/include/vtr_exact/lookahead_format.hpp"
                "${CMAKE_CURRENT_SOURCE_DIR}/src/lookahead_builder.cpp"
                "${CMAKE_CURRENT_SOURCE_DIR}/src/architecture.cpp"
                "${CMAKE_CURRENT_SOURCE_DIR}/src/architecture_json.cpp"
                "${CMAKE_CURRENT_SOURCE_DIR}/include/vtr_exact/architecture.hpp"
            COMMENT "Building translation-invariant exact tables"
            VERBATIM
        )
    endif()
    set(VTR_EXACT_TI_BLOB "${VTR_EXACT_GENERATED_DIR}/ti_tables.bin.zst")
    list(APPEND VTR_EXACT_BLOB_OUTPUTS "${VTR_EXACT_TI_BLOB}")
    add_custom_command(
        OUTPUT "${VTR_EXACT_TI_BLOB}"
        COMMAND $<TARGET_FILE:vtr_exact_compress_image>
            "${VTR_EXACT_TI_BIN}" "${VTR_EXACT_TI_BLOB}" window=30 chain=28
            hash=26 search=10 ldmbucket=6 ldmhash=27
        DEPENDS vtr_exact_compress_image "${VTR_EXACT_TI_BIN}"
        COMMENT "Compressing embedded TI tables"
        VERBATIM
    )
endif()

add_custom_target(vtr_exact_tables
    DEPENDS ${VTR_EXACT_TABLE_OUTPUTS} ${VTR_EXACT_BLOB_OUTPUTS})
add_dependencies(vtr_exact_tables
    vtr_exact_build_lookahead
    vtr_exact_compress_image
)
if(VTR_EXACT_ENABLE_TI_TABLES AND NOT VTR_EXACT_TI_TABLES_BIN)
    add_dependencies(vtr_exact_tables vtr_exact_build_ti)
endif()
if(VTR_EXACT_PREBUILD_LOOKAHEAD AND VTR_EXACT_ENABLE_TI_TABLES)
    add_dependencies(vtr_exact_tables vtr_exact_image_tool)
endif()

# -----------------------------------------------------------------------------
# 将 architecture.bin 与可选 lookahead.bin / 校准 CSV 嵌入到汇编
# -----------------------------------------------------------------------------
set(VTR_EXACT_LOOKAHEAD_SECTION "")
set(VTR_EXACT_CALIBRATION_CSV_SECTION "")
set(VTR_EXACT_EMBEDDED_DEPENDS ${VTR_EXACT_BLOB_OUTPUTS})
if(VTR_EXACT_PREBUILD_LOOKAHEAD)
    set(VTR_EXACT_LOOKAHEAD_SECTION
".balign 16
.global vtr_exact_lookahead_start
.global vtr_exact_lookahead_end
vtr_exact_lookahead_start:
    .incbin \"${VTR_EXACT_LOOKAHEAD_BLOB}\"
vtr_exact_lookahead_end:
")
    if(VTR_EXACT_ENABLE_TI_TABLES)
        string(APPEND VTR_EXACT_LOOKAHEAD_SECTION
"
.balign 16
.global vtr_exact_ti_tables_start
.global vtr_exact_ti_tables_end
vtr_exact_ti_tables_start:
    .incbin \"${VTR_EXACT_TI_BLOB}\"
vtr_exact_ti_tables_end:
")
    endif()
else()
    set(VTR_EXACT_CALIBRATION_CSV_SECTION
".balign 16
.global vtr_exact_calibration_csv_start
.global vtr_exact_calibration_csv_end
vtr_exact_calibration_csv_start:
    .incbin \"${VTR_EXACT_ANSWER_CSV}\"
vtr_exact_calibration_csv_end:
")
    list(APPEND VTR_EXACT_EMBEDDED_DEPENDS "${VTR_EXACT_ANSWER_CSV}")
endif()
configure_file(
    src/embedded_architecture.S.in
    "${VTR_EXACT_GENERATED_DIR}/embedded_architecture.S"
    @ONLY
)
set_source_files_properties(
    "${VTR_EXACT_GENERATED_DIR}/embedded_architecture.S"
    PROPERTIES OBJECT_DEPENDS "${VTR_EXACT_EMBEDDED_DEPENDS}"
)

# -----------------------------------------------------------------------------
# 主可执行文件 estimate：对外接口
# -----------------------------------------------------------------------------
add_executable(estimate
    "${VTR_EXACT_GENERATED_DIR}/embedded_architecture.S"
    src/csv.cpp
    src/lookahead.cpp
    src/main.cpp
)
add_dependencies(estimate vtr_exact_tables)
target_link_libraries(estimate PRIVATE vtr_exact_arch_core)
if(VTR_EXACT_PREBUILD_LOOKAHEAD)
    target_compile_definitions(estimate PRIVATE VTR_EXACT_PREBUILD_LOOKAHEAD=1)
    if(VTR_EXACT_ENABLE_TI_TABLES)
        target_compile_definitions(estimate PRIVATE VTR_EXACT_TI_TABLES=1)
    endif()
else()
    target_sources(estimate PRIVATE src/lookahead_builder.cpp src/calibration.cpp)
endif()
if(VTR_EXACT_STATIC_LIBSTDCPP AND NOT MSVC)
    target_link_options(estimate PRIVATE -static-libgcc -static-libstdc++)
endif()
# Release 版去掉符号表（约 0.4 MB），离线工具与测试保留符号。
if(NOT MSVC)
    target_link_options(estimate PRIVATE $<$<CONFIG:Release>:-s>)
endif()

# -----------------------------------------------------------------------------
# 编译选项：MSVC /W4；其它平台开启严格告警，Release 下 -O3
# 评测二进制默认静态链接 libgcc/libstdc++，默认不加 -march=native
# -----------------------------------------------------------------------------
set(VTR_EXACT_TARGETS
    vtr_exact_arch_core
    vtr_exact_compress_image
    vtr_exact_build_ti
    vtr_exact_label_gen
    vtr_exact_arch_json
    vtr_exact_lookahead_builder
    vtr_exact_build_lookahead
    vtr_exact_calibration_eval
    vtr_exact_ti_image
    vtr_exact_image_tool
    vtr_exact_estimate_lab
    estimate
)
if(MSVC)
    foreach(TARGET_NAME IN LISTS VTR_EXACT_TARGETS)
        target_compile_options(${TARGET_NAME} PRIVATE /W4 /permissive-)
    endforeach()
else()
    set(VTR_EXACT_WARNINGS
        -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion)
    if(VTR_EXACT_NATIVE_ARCH)
        set(VTR_EXACT_RELEASE
            $<$<OR:$<CONFIG:Release>,$<CONFIG:RelWithDebInfo>>:-O3;-march=native>)
    else()
        set(VTR_EXACT_RELEASE
            $<$<OR:$<CONFIG:Release>,$<CONFIG:RelWithDebInfo>>:-O3>)
    endif()
    foreach(TARGET_NAME IN LISTS VTR_EXACT_TARGETS)
        target_compile_options(${TARGET_NAME} PRIVATE
            ${VTR_EXACT_WARNINGS} ${VTR_EXACT_RELEASE})
    endforeach()
    # estimate 只保留用到的函数（体积预算）：按函数分节，链接时去掉没被
    # 引用的节（静态 libstdc++ 本身已按函数分节）。
    target_compile_options(estimate PRIVATE
        $<$<CONFIG:Release>:-ffunction-sections;-fdata-sections>)
    target_link_options(estimate PRIVATE $<$<CONFIG:Release>:-Wl,--gc-sections>)
endif()

# -----------------------------------------------------------------------------
# 测试：官方 estimate 接口
# -----------------------------------------------------------------------------
include(CTest)
if(BUILD_TESTING AND VTR_EXACT_PREBUILD_LOOKAHEAD)
    # 依赖生成的镜像：请求读取、pin 快路径、zstd 帧、平面与第一跳展开。
    add_executable(vtr_exact_test_runtime
        tests/test_runtime.cpp
        src/lookahead.cpp
        src/single_source.cpp
    )
    target_link_libraries(vtr_exact_test_runtime PRIVATE
        vtr_exact_lookahead_builder
        vtr_exact_ti_image
    )
    target_compile_options(vtr_exact_test_runtime PRIVATE
        ${VTR_EXACT_WARNINGS} ${VTR_EXACT_RELEASE})
    add_dependencies(vtr_exact_test_runtime vtr_exact_tables)
    set(VTR_EXACT_TEST_TI_ARGS "")
    set(VTR_EXACT_TEST_SLIM_ARGS "")
    if(VTR_EXACT_ENABLE_TI_TABLES)
        set(VTR_EXACT_TEST_TI_ARGS "${VTR_EXACT_TI_BIN}")
        set(VTR_EXACT_TEST_SLIM_ARGS "${VTR_EXACT_EMBEDDED_LOOKAHEAD_BIN}")
    endif()
    add_test(
        NAME runtime_modules
        COMMAND vtr_exact_test_runtime
            "${VTR_EXACT_ARCHITECTURE_BIN}"
            "${VTR_EXACT_LOOKAHEAD_BIN}"
            "${REPOSITORY_ROOT}/data/data/delay_estimate_check.csv"
            "${CMAKE_CURRENT_BINARY_DIR}/test_runtime"
            ${VTR_EXACT_TEST_TI_ARGS} ${VTR_EXACT_TEST_SLIM_ARGS}
    )
    # 实验版从原始镜像读表，输出必须与 estimate 逐字节相同。
    add_test(
        NAME estimate_lab_matches_estimate
        COMMAND "${CMAKE_COMMAND}"
            -DESTIMATE=$<TARGET_FILE:estimate>
            -DLAB=$<TARGET_FILE:vtr_exact_estimate_lab>
            -DARCH=${VTR_EXACT_ARCHITECTURE_BIN}
            -DLOOKAHEAD=${VTR_EXACT_EMBEDDED_LOOKAHEAD_BIN}
            -DTI=${VTR_EXACT_TEST_TI_ARGS}
            -DANSWERS=${VTR_EXACT_ANSWER_CSV}
            -DWORK=${CMAKE_CURRENT_BINARY_DIR}/test_estimate_lab
            -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/estimate_lab.cmake"
    )
endif()
if(BUILD_TESTING)
    # 离线 TI 镜像工具库：合成的小镜像，不依赖生成的表。
    add_executable(vtr_exact_test_ti_image
        tests/test_ti_image.cpp
    )
    target_link_libraries(vtr_exact_test_ti_image PRIVATE vtr_exact_ti_image)
    target_compile_options(vtr_exact_test_ti_image PRIVATE
        ${VTR_EXACT_WARNINGS} ${VTR_EXACT_RELEASE})
    add_test(
        NAME ti_image_tools
        COMMAND vtr_exact_test_ti_image
            "${CMAKE_CURRENT_BINARY_DIR}/test_ti_image"
    )
    add_test(
        NAME official_estimate_interface
        COMMAND "${CMAKE_COMMAND}"
            -DSOLVER=$<TARGET_FILE:estimate>
            -DREQUEST_CSV=${CMAKE_CURRENT_BINARY_DIR}/check_request.csv
            -DRESULT_CSV=${CMAKE_CURRENT_BINARY_DIR}/check_result.csv
            -P "${CMAKE_CURRENT_SOURCE_DIR}/CMakeFiles/verify_check.cmake"
    )
endif()
