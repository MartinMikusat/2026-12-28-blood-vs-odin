# AGENTS.md — Setup & Validation Guide

Use this checklist to clone, build, compare output hashes and counts, and reproduce benchmarks in `2026-12-28-blood-vs-odin`.

## Prerequisites

- **OS/Arch:** Apple Silicon macOS (`darwin_arm64`) to run the bundled `bin/asgard-odin` binary.
  - On macOS, if Gatekeeper blocks the downloaded binary, clear quarantine with `xattr -d com.apple.quarantine bin/asgard-odin` (or inspect `bin/asgard-odin.sha256` first).
- **Upstream Odin:** `odin` in `PATH` (tested with `dev-2026-12:09c878a3e`). Must provide `base/`, `core/`, and `vendor/` at `$(odin root)`.
- **Blood:** `blood` `0.0.19` in `PATH` (tested with `#54f5e63e, store vintage #c0ae8ad1`).
- **Xcode CLI tools:** `xcrun llvm-profdata` (only needed for Blood PGO builds) and `/usr/bin/time -l` (for Apple Silicon retired instructions, cycles, and peak RSS).

## 1. Check Toolchain & Binary Integrity

```bash
shasum -a 256 -c bin/asgard-odin.sha256
# Resolve upstream Odin+LLVM explicitly; prefer "$ODIN_ROOT/odin" when present so
# wrapper shims (e.g. hw-odin -> asgard-odin) do not mask the LLVM baseline.
export ODIN_ROOT="$(odin root)"
export ODIN_BIN="$([ -x "$ODIN_ROOT/odin" ] && printf '%s' "$ODIN_ROOT/odin" || command -v odin)"
"$ODIN_BIN" version   # must NOT print asgard-odin
ODIN_ROOT="$ODIN_ROOT" ./bin/asgard-odin version
blood --version
```

Note: `bin/asgard-odin` requires `ODIN_ROOT` to locate the Odin standard library (`base:`, `core:`, `vendor:`). If `command -v odin` resolves to `hw-odin` (which delegates to `asgard-odin`), `"$ODIN_ROOT/odin"` points to the real upstream Odin+LLVM binary.

## 2. Build All 8 Variants (Optional: Skip PGO for Quick Check)

```bash
mkdir -p build

# Upstream Odin + LLVM
"$ODIN_BIN" build odin_cmp -out:build/f_llvm_safe   -o:speed -lto:thin -microarch:native
"$ODIN_BIN" build odin_cmp -out:build/f_llvm_nb_lto -o:speed -no-bounds-check -lto:thin -microarch:native

# Bundled asgard-odin (a3f5cf331)
ODIN_ROOT="$ODIN_ROOT" ./bin/asgard-odin build odin_cmp -out:build/f_asg_safe   -o:speed -lto:thin -microarch:native
ODIN_ROOT="$ODIN_ROOT" ./bin/asgard-odin build odin_cmp -out:build/f_asg_nb_lto -o:speed -no-bounds-check -lto:thin -microarch:native

# Blood 0.0.19 (bounds checks always ON)
blood build --release -o build/f_blood_safe
blood build --release --opt=3 --lto=full -o build/f_blood_opt3lto
```

To also build the PGO variants (`f_asg_nb_pgolto`, `f_blood_pgolto`):

```bash
rm -rf build/pgo_asg build/pgo_blood build/f_blood_pgo.profdata
mkdir -p build/pgo_asg build/pgo_blood

ODIN_ROOT="$ODIN_ROOT" ./bin/asgard-odin build odin_cmp -out:build/f_asg_pgo_gen \
  -o:speed -no-bounds-check -lto:thin -microarch:native -pgo:generate=build/pgo_asg
blood build --release --opt=3 --lto=full --pgo=generate=build/pgo_blood -o build/f_blood_pgo_gen

train_all() {
  local bin="$1"
  local SU=models/Su_Laegildah_Low.stl
  local BE=models/benchy.stl
  "$bin" --stl "$SU" --fused --threads 8 --iters 1 >/dev/null
  "$bin" --stl "$SU" --e32 --threads 1 --iters 1 >/dev/null
  "$bin" --stl "$SU" --e32 --threads 8 --iters 1 >/dev/null
  "$bin" --stl "$SU" --gcode --threads 1 --iters 1 >/dev/null
  "$bin" --stl "$SU" --gcode --threads 8 --iters 1 >/dev/null
  "$bin" --stl "$SU" --direct --threads 8 --iters 1 >/dev/null
  "$bin" --stl "$SU" --tp-par --threads 8 --iters 1 >/dev/null
  "$bin" --stl "$SU" --tp-par --no-hash --threads 8 --iters 1 >/dev/null
  "$bin" --stl "$BE" --tp-par --no-hash --threads 8 --iters 1 >/dev/null
  "$bin" --stl "$SU" --simplify --simp-algo 0 --gcode --threads 8 --iters 1 >/dev/null
  "$bin" --stl "$SU" --simplify --simp-algo 1 --gcode --threads 8 --iters 1 >/dev/null
  "$bin" --stl "$SU" --simplify --simp-algo 0 --tp-par --no-hash --threads 8 --iters 1 >/dev/null
  "$bin" --stl "$SU" --simplify --simp-algo 1 --tp-par --no-hash --threads 8 --iters 1 >/dev/null
  "$bin" --m3-bench --iters 20 >/dev/null
  "$bin" --stl "$BE" --m3-real --iters 5 >/dev/null
}

train_all ./build/f_asg_pgo_gen
train_all ./build/f_blood_pgo_gen

ODIN_ROOT="$ODIN_ROOT" ./bin/asgard-odin build odin_cmp -out:build/f_asg_nb_pgolto \
  -o:speed -no-bounds-check -lto:thin -microarch:native -pgo:use=build/pgo_asg
xcrun llvm-profdata merge -output=build/f_blood_pgo.profdata build/pgo_blood/*.profraw
blood build --release --opt=3 --lto=full --pgo=use=build/f_blood_pgo.profdata -o build/f_blood_pgolto
```

## 3. Run Unit Tests & 3-Compiler Parity Matrix

```bash
blood test

# Bundled 6-model x 6-mode + M3 parity check (114 runs total; 0 mismatches expected)
python3 scripts/parity.py
```

## 4. Run 8-Variant × 15-Mode Showdown

```bash
python3 scripts/showdown.py --out build/repro-bench.csv
# Or skip PGO variants: python3 scripts/showdown.py --no-pgo
```

## 5. Optional geometry verifier

After building the PGO variants, run the smaller verifier for E32 and fused geometry at one and eight threads. It compares six builds on six models plus a synthetic fixture. It does not cover G-code or toolpaths.

```bash
"$ODIN_BIN" build bench_cmp -out:build/bench_cmp
./build/bench_cmp --verify
```

## 6. Known Expected Quirks

- **CLI flags:** `--stl <path>` is required (not positional). `--simp-algo 0` selects RDP; `--simp-algo 1` selects VW.
- **Blood `--lto=thin`:** Do not substitute `--lto=thin` for `--lto=full` when reproducing numbers — `0.0.19` regresses heavily on `GCODE-8T` with thin LTO.
- **macOS `/usr/bin/time -l`:** Never wrap `/usr/bin/time -l` inside `timeout` (it breaks stdout/counter capture on macOS).
- **Binary STLs only:** The STL loader expects binary STL files (ASCII STLs fail intentionally).
- **Excluded large models:** `RESULTS.md` also includes `SaltyMcCreedy_V2.stl`, `Su_Laegildah_High.stl`, `snakeman_high.stl`, and `Diaggihl_the_Master.stl` (95–245 MB), which are omitted here due to GitHub file size limits.
