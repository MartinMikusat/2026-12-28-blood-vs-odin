# NVS 0.3.1 and LLVM Odin on Apple Silicon

This is an optional one-worker comparison. NVS rewrites the E32 layer kernels and identifies repeated motion ranges. Odin still owns STL loading, the path walk, regions, walls, G-code formatting and the lookahead planner. The existing Blood, Odin and showdown sources are unchanged.

## Verify from a clean checkout

Use Apple Silicon macOS with native arm64 Python 3.9 or later, Git, the Xcode command line tools and upstream Odin on `PATH`. From the repository root, run

```sh
python3 scripts/nvs_compare.py --verify-only
```

The runner verifies the bundled archive against its SHA-256 file before extracting it in a temporary build directory. It checks the compiler version, runs the NVS unit tests, compiles both capsules directly to ARM64 objects and builds four comparison programs. It does not need Blood, a compiler checkout, a system NVS install or a download.

If an Odin wrapper masks upstream LLVM Odin, use the same `ODIN_ROOT` and `ODIN_BIN` settings as the [main quick start](../README.md). The runner prefers `$ODIN_ROOT/odin` when available and rejects a compiler identifying itself as Asgard.

Expect six `PASS` lines and exit status 0. For Su, the expected line is

```text
PASS Su_Laegildah_Low.stl  104,121,966 bytes  3,692,214 planner records
```

## Measure

```sh
mkdir -p build
python3 scripts/nvs_compare.py --rounds 8 --out-dir build/nvs-run >build/nvs.csv
```

`--out-dir` must be a new directory. Omit it to remove the extracted compiler, objects, source copies and programs automatically. The CSV goes to stdout and the medians to stderr. With the command above you can also run the retained hybrid yourself.

```sh
build/nvs-run/nvs-fused --stl models/Su_Laegildah_Low.stl --gcode --threads 1 --iters 3
```

| Build | Layer operations | Emission and planning |
|---|---|---|
| `LLVM` | Original Odin | Original Odin |
| `nvs-layer` | NVS | Original Odin |
| `odin-fused` | Original Odin | Shared rounded tokens, Odin range scan |
| `nvs-fused` | NVS | Shared rounded tokens, NVS range scan |

The [layer capsule](layer/capsule.nvs) clusters endpoints, ranks vertices and remaps edges into the host's buffers. The [layer patch](host/layer.patch) retains Odin's fallback path walk. The [motion capsule](motion/capsule.nvs) splits borrowed windows of up to 1,024 moves on changes in kind, layer, Z or feed. The [Odin control](motion/control.odin) uses the same window and split rules.

The [fusion patch](host/fusion.patch) passes the formatter's rounded integers to the [planar move helper](motion/submit.odin) for eligible repeated extrusion moves. The formatter still emits the entire G-code stream and folds its hash. The original parser handles modal changes and resumes at the last consumed byte on fallback. This handoff is an explicit host change. The Odin-only control measures how much it contributes.

## What gets checked

- The runner applies the patches to disposable copies of `odin_cmp`. A separate [verification patch](host/verify.patch) captures the offset and binary64 end time of **every** planner commit in both commit paths. Comparison requires identical G-code files, record counts and record bytes across all four builds. Each record occupies 16 bytes.
- The [showdown signature](../scripts/showdown.py) checks the deterministic counts, simulated time and hashes. E32 compares the first two builds. Full G-code compares all four. Verification covers all six bundled meshes. Timed runs recheck signatures and use binaries without the verification patch.
- The compiler flags are `-o:speed -no-bounds-check -lto:thin -microarch:native -linker:default` for LLVM Odin and `--exports --a64 --os macos` for NVS. Each E32 process reports the median of five iterations following warm-up. G-code uses three iterations. The comparison rotates process order each round. The default is four rounds. Use multiples of four for balanced order.
- Use `comb_us` for E32 and `total_us` for G-code, converted to milliseconds in the CSV. Fusion moves planner work into the emission interval, so comparing the original stage timers individually is misleading. Input loading and writing files are outside the timed interval. The cycle, instruction and peak RSS columns from `/usr/bin/time -l` cover the entire process.

## One local run

[Raw samples](../data/nvs-031.csv) from eight rounds on an Apple M4 Pro running macOS 26.6.2 with native Python 3.9.6, Odin `dev-2026-12-nightly:0cb00f8` and the bundled NVS compiler. Each entry is the median time in milliseconds for one worker. Only the two layer builds run E32.

| Model and mode | LLVM | nvs-layer | odin-fused | nvs-fused |
|---|---:|---:|---:|---:|
| Su Laegildah Low · E32 | 79.68 | 69.70 | — | — |
| Benchy · E32 | 12.51 | 11.69 | — | — |
| Su Laegildah Low · full G-code | 391.97 | 385.95 | 352.29 | 338.40 |
| Benchy · full G-code | 60.55 | 60.25 | 53.42 | 52.74 |

On Su, the hybrid took **13.67% less time** than the original LLVM Odin build over the full pipeline. Sharing rounded values between the formatter and planner accounts for most of that gain. With that handoff in both builds, the NVS layer kernels and range scan together reduced time by **3.94%** compared with the Odin-only control. The hybrid finished ahead of both in all eight Su rounds. These results cover one machine and one worker.

Across the six meshes, each of the four verification builds produced the same 203,247,444 bytes of G-code and 7,175,754 planner records.

## Compiler provenance

The [Apple Silicon archive](../bin/nvs-0.3.1-aarch64-apple-darwin.tar.gz) is the macOS ARM64 build of the NVS 0.3.1 preview from revision `97453b9bfa169d9ffc30f097cf5e1f3cf4211fb5`. It includes the compiler, its required data files, standard library, `build.json` and [MIT license](../bin/nvs-0.3.1.LICENSE). To inspect the archive manually before running the comparison, use

```sh
shasum -a 256 -c bin/nvs-0.3.1.sha256
tar -xOf bin/nvs-0.3.1-aarch64-apple-darwin.tar.gz nvs-0.3.1-aarch64-apple-darwin/build.json
```
