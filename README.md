English | [简体中文](README.zh-CN.md)

# Placement and Routing Delay Estimation for Ultra-Large-Scale FPGAs

A C++20 / CMake tool that estimates the routing delay between two pins of a
large tiled FPGA routing fabric. Instead of running a graph search per query,
it answers each `From,To` request with a few bounded table lookups, so it can
process on the order of 10^9 requests in about a minute and a half of
single-threaded CPU time while staying close to the exact shortest-path
delay.

## Highlights

- **Implicit routing graph.** A routing node is `(instance, port)` on a grid
  of switch blocks (`SRB_<x>_<y>/<port>`). Arcs are directed connections
  inside one block, Nets are directed connections between blocks. Gap Line
  delays are stored as horizontal and vertical prefix sums (O(1) per query);
  Gap Blocks (crossable or not) are resolved once while loading the
  architecture.
- **Exact labels.** `vtr_exact_label_gen` computes exact shortest-path delays
  with a one-to-all Dial Dijkstra. The labels drive calibration and offline
  validation.
- **Translation-invariant (TI) tables.** For every source port, the builder
  runs a Dijkstra on a virtual grid and stores lane-grouped arrival planes,
  the exact per-wire near field, and per-wire far-field offsets. Offsets are
  canonicalized losslessly and twin ports are stored as residuals of each
  other, which roughly halves their compressed size. At query time:

  ```text
  T = min_{w in Arr(to)} plane[from][D][lane(w)] + offset[from][cell(D)][w]
                         + arrival[to][w]
      (+ Gap Block detour candidates)  + Gap Line prefix-sum delay
  ```

- **Lookahead fallback.** A VTR-style map lookahead (wire displacement maps
  with calibration tables) answers the rare requests the TI tables do not
  cover, so no request ever needs a graph search.
- **Self-contained binary.** All tables are built at compile time,
  compressed with zstd (level 22, long-distance matching) and embedded into
  the `estimate` executable (under 100 MB). They are decompressed at startup.
- **Throughput engineering.** Chunked `read(2)` with O_DIRECT, a SWAR / AVX2
  CSV parser with a collision-free port hash, parse-time bucketing by source
  port, a batched AVX2 / SSE2 minimum kernel with software prefetch, and a
  branch-light CSV writer with non-temporal stores. Output is deterministic.

## Repository Layout

| Path | Contents |
| --- | --- |
| `src/main.cpp` | Command-line entry point and the chunked request loop |
| `src/architecture*.cpp` | Architecture JSON parsing, binary image, loader |
| `src/lookahead*.cpp` | Map lookahead builder, loader, batch estimator |
| `src/ti_*.cpp`, `src/ti_batch_rows.inc` | TI table builder, format, runtime lookup |
| `src/csv.cpp` | Request reader and result writer |
| `src/single_source.cpp`, `src/label_gen_main.cpp` | Exact label generator |
| `src/compressed_image*.cpp` | zstd frame embedding and verification |
| `src/estimate_lab_main.cpp`, `src/image_tool_main.cpp` | Offline experiment tools |
| `include/vtr_exact/` | Public headers |
| `lib/` | Bundled third-party code (nlohmann/json, zstd) |
| `tests/`, `CMakeFiles/verify_check.cmake` | Unit and end-to-end tests |
| `tools/` | Build, benchmark, validation and scoring scripts |

## Requirements

- Linux x86-64, CMake >= 3.20, Ninja (recommended), GCC 11+ with C++20
- Python 3 for the scripts in `tools/`
- About 3-6 GB of RAM to build the tables; the runtime stays below 2 GB

### Input data (not included)

The architecture description and the reference delays are **not** part of
this repository. Put them where CMake expects them:

```text
data/arch/SRB_Arc.json   SRB_Gap.json   SRB_Inst.json   SRB_Net.json   SRB_Port.json
data/data/delay_estimate_ans.csv      # From,To,delay reference rows
data/data/delay_estimate_check.csv    # used by the end-to-end test
```

## Build

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

or simply `./tools/build.sh`. A clean build generates the architecture
image, exact labels (~30 min), the lookahead and the TI tables (~25-35 min,
about 3 GB) under `build/generated/` and embeds them into
`build/bin/estimate`. Later builds reuse them.

Useful options:

| Option | Default | Effect |
| --- | --- | --- |
| `VTR_EXACT_PREBUILD_LOOKAHEAD` | ON | Build and embed the tables at compile time (OFF: build at startup, slow) |
| `VTR_EXACT_TI_TABLES` | ON | Generate and embed the TI tables |
| `VTR_EXACT_EXACT_LABELS` | ON | Add exact labels to the calibration |
| `VTR_EXACT_LABELS_CSV` | – | Reuse a previously generated label CSV |
| `VTR_EXACT_TI_TABLES_BIN` | – | Reuse a previously generated `ti_tables.bin` |
| `VTR_EXACT_NATIVE_ARCH` | OFF | Compile with `-march=native` |

`./tools/build.sh --LABELS=<csv> --TI_TABLES=<bin>` reuses earlier outputs;
`./tools/build.sh --clean` removes `build/`.

## Usage

```bash
./build/bin/estimate -in requests.csv -out result.csv
```

Only `-in` and `-out` are accepted, in either order. The input must have the
header `From,To`; the output has the header `From,To,Delay`:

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

Exit code 2 means command-line misuse, 1 means a data or runtime error.

## Offline Tools

```bash
# Exact labels for validation (modes: observed | unseen | candidates | public)
./build/bin/vtr_exact_label_gen data/arch data/data/delay_estimate_ans.csv \
    build/val.csv candidates 176 3000 4004
./build/bin/estimate -in <(cut -d, -f1,2 build/val.csv) -out build/out.csv
python3 tools/score_estimate.py build/val.csv build/out.csv \
    data/data/delay_estimate_ans.csv

# Standard validation sets and a loss breakdown
./tools/make_validation.sh build/val 8
python3 tools/analyze_estimate.py build/val/val_a.csv build/val/out_a.csv --groups

# Same pipeline on raw images, with per-phase CPU timing
./build/bin/vtr_exact_estimate_lab -arch build/generated/architecture.bin \
    -lookahead build/generated/router_lookahead_slim.bin \
    -ti build/generated/ti_tables.bin -in requests.csv -out out.csv -timing

# Inspect TI images and their compressed sizes
./build/bin/vtr_exact_image_tool ti-info build/generated/ti_tables.bin
```

`tools/bench_cpu.sh` measures CPU time under a 2 GB memory limit (optionally
with a cold page cache, without transparent huge pages, or with
memory-bandwidth co-runners) and interleaves A/B runs of several binaries.

## Tests

```bash
ctest --test-dir build --output-on-failure
```

- `runtime_modules`: CSV reader / writer, zstd frames, lookahead and TI
  decoding, batch vs. per-row estimates, near fields against an independent
  Dijkstra.
- `ti_image_tools`: TI image format, encoders and canonicalization on
  synthetic images.
- `estimate_lab_matches_estimate` and `official_estimate_interface`
  (`CMakeFiles/verify_check.cmake`): end-to-end checks of the command-line
  interface and deterministic output.

## Third-Party Code

- [nlohmann/json](https://github.com/nlohmann/json) (MIT), `lib/nlohmann/`
- [Zstandard](https://github.com/facebook/zstd) v1.5.6 (BSD), `lib/zstd/`
