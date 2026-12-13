[English](README.md) | 简体中文

# 超大规模 FPGA 布局布线延时估算

一个基于 C++20 / CMake 的工具，用于估算大规模瓦片式 FPGA 布线网络中任意两个
引脚之间的布线延时。它不对每条查询做图搜索，而是用少量有界的查表操作回答每条
`From,To` 请求：单线程约一分半钟的 CPU 时间即可处理 10^9 量级的请求，同时结果
非常接近精确最短路延时。

## 主要特点

- **隐式布线图。** 布线节点为 `(实例, 端口)`，实例是开关块网格
  （`SRB_<x>_<y>/<port>`）。Arc 是块内的有向连接，Net 是块间的有向连接。
  Gap Line 延时以水平、垂直前缀和存储（每次查询 O(1)）；Gap Block（可跨越或
  不可跨越）在加载架构时一次性解析。
- **精确标签。** `vtr_exact_label_gen` 用一对多的 Dial Dijkstra 计算精确最短路
  延时，用于校准和离线验证。
- **平移不变（TI）表。** 对每个源端口，在虚拟网格上运行 Dijkstra，保存按 lane
  分组的到达平面、每条线的精确近场，以及每条线的远场偏移。偏移表经过无损规范化，
  孪生端口以彼此的残差存储，压缩后体积约减半。查询时：

  ```text
  T = min_{w in Arr(to)} plane[from][D][lane(w)] + offset[from][cell(D)][w]
                         + arrival[to][w]
      （+ Gap Block 绕行候选）  + Gap Line 前缀和延时
  ```

- **Lookahead 兜底。** VTR 风格的 map lookahead（线位移图加校准表）回答 TI 表
  未覆盖的少量请求，因此任何请求都不需要图搜索。
- **自包含可执行文件。** 所有表在编译期生成，用 zstd（22 级、长距离匹配）压缩后
  嵌入 `estimate` 可执行文件（小于 100 MB），启动时解压。
- **吞吐优化。** 分块 `read(2)` 与 O_DIRECT、带无冲突端口哈希的 SWAR / AVX2 CSV
  解析、解析时按源端口分桶、带软件预取的 AVX2 / SSE2 批量求最小值内核，以及
  使用非临时存储、少分支的 CSV 写出。输出结果是确定的。

## 目录结构

| 路径 | 内容 |
| --- | --- |
| `src/main.cpp` | 命令行入口与分块请求循环 |
| `src/architecture*.cpp` | 架构 JSON 解析、二进制镜像与加载 |
| `src/lookahead*.cpp` | map lookahead 的生成、加载与批量估算 |
| `src/ti_*.cpp`、`src/ti_batch_rows.inc` | TI 表的生成、格式与运行时查询 |
| `src/csv.cpp` | 请求读取与结果写出 |
| `src/single_source.cpp`、`src/label_gen_main.cpp` | 精确标签生成器 |
| `src/compressed_image*.cpp` | zstd 帧的嵌入与校验 |
| `src/estimate_lab_main.cpp`、`src/image_tool_main.cpp` | 离线实验工具 |
| `include/vtr_exact/` | 公共头文件 |
| `lib/` | 内置第三方代码（nlohmann/json、zstd） |
| `tests/`、`CMakeFiles/verify_check.cmake` | 单元测试与端到端测试 |
| `tools/` | 构建、性能测试、验证与打分脚本 |

## 环境要求

- Linux x86-64、CMake >= 3.20、Ninja（推荐）、支持 C++20 的 GCC 11+
- Python 3（运行 `tools/` 下的脚本）
- 生成表时约需 3-6 GB 内存；运行时内存低于 2 GB

### 输入数据（未包含）

架构描述和参考延时数据**不在**本仓库中，请放到 CMake 期望的位置：

```text
data/arch/SRB_Arc.json   SRB_Gap.json   SRB_Inst.json   SRB_Net.json   SRB_Port.json
data/data/delay_estimate_ans.csv      # From,To,delay 参考数据
data/data/delay_estimate_check.csv    # 端到端测试使用
```

## 构建

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

或直接运行 `./tools/build.sh`。首次干净构建会在 `build/generated/` 下生成架构
镜像、精确标签（约 30 分钟）、lookahead 和 TI 表（约 25-35 分钟、约 3 GB 内存），
并嵌入 `build/bin/estimate`；之后的构建会复用它们。

常用选项：

| 选项 | 默认值 | 作用 |
| --- | --- | --- |
| `VTR_EXACT_PREBUILD_LOOKAHEAD` | ON | 编译期生成并嵌入表（OFF：启动时生成，较慢） |
| `VTR_EXACT_TI_TABLES` | ON | 生成并嵌入 TI 表 |
| `VTR_EXACT_EXACT_LABELS` | ON | 校准时加入精确标签 |
| `VTR_EXACT_LABELS_CSV` | – | 复用已生成的标签 CSV |
| `VTR_EXACT_TI_TABLES_BIN` | – | 复用已生成的 `ti_tables.bin` |
| `VTR_EXACT_NATIVE_ARCH` | OFF | 使用 `-march=native` 编译 |

`./tools/build.sh --LABELS=<csv> --TI_TABLES=<bin>` 复用已有产物；
`./tools/build.sh --clean` 删除 `build/`。

## 使用方法

```bash
./build/bin/estimate -in requests.csv -out result.csv
```

只接受 `-in` 和 `-out` 两个参数，顺序任意。输入文件表头必须为 `From,To`，输出
文件表头为 `From,To,Delay`：

```text
# requests.csv
From,To
SRB_84_356/ZLE[0],SRB_46_116/ZSSB[6]
SRB_109_8/ZSNB[3],SRB_71_483/A_H5

# result.csv
From,To,Delay
SRB_84_356/ZLE[0],SRB_46_116/ZSSB[6],3587
SRB_109_8/ZSNB[3],SRB_71_483/A_H5,6078
```

退出码 2 表示命令行用法错误，1 表示数据或运行时错误。

## 离线工具

```bash
# 生成验证用的精确标签（模式：observed | unseen | candidates | public）
./build/bin/vtr_exact_label_gen data/arch data/data/delay_estimate_ans.csv \
    build/val.csv candidates 176 3000 4004
./build/bin/estimate -in <(cut -d, -f1,2 build/val.csv) -out build/out.csv
python3 tools/score_estimate.py build/val.csv build/out.csv \
    data/data/delay_estimate_ans.csv

# 标准验证集与误差分解
./tools/make_validation.sh build/val 8
python3 tools/analyze_estimate.py build/val/val_a.csv build/val/out_a.csv --groups

# 在原始镜像上运行相同流程，并输出各阶段 CPU 时间
./build/bin/vtr_exact_estimate_lab -arch build/generated/architecture.bin \
    -lookahead build/generated/router_lookahead_slim.bin \
    -ti build/generated/ti_tables.bin -in requests.csv -out out.csv -timing

# 查看 TI 镜像及其压缩体积
./build/bin/vtr_exact_image_tool ti-info build/generated/ti_tables.bin
```

`tools/bench_cpu.sh` 在 2 GB 内存限制下测量 CPU 时间（可选冷页缓存、关闭透明
大页或加入内存带宽干扰进程），并可交替运行多个可执行文件做 A/B 对比。

## 测试

```bash
ctest --test-dir build --output-on-failure
```

- `runtime_modules`：CSV 读写、zstd 帧、lookahead 与 TI 解码、批量估算与逐行
  估算一致、近场与独立 Dijkstra 一致。
- `ti_image_tools`：在合成镜像上测试 TI 镜像格式、编码器和规范化。
- `estimate_lab_matches_estimate` 与 `official_estimate_interface`
  （`CMakeFiles/verify_check.cmake`）：命令行接口与输出确定性的端到端检查。

## 第三方代码

- [nlohmann/json](https://github.com/nlohmann/json)（MIT），`lib/nlohmann/`
- [Zstandard](https://github.com/facebook/zstd) v1.5.6（BSD），`lib/zstd/`
