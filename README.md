# 2026-12-28 — Blood `0.0.19` vs Odin (`LLVM` & `asgard-odin`) Slicing Engine Benchmark

Source, fixtures and measurements from the 130-wave overnight optimization sprint comparing **Blood `0.0.19`**, **upstream Odin + LLVM**, and **`asgard-odin`** on the core `hw_printer` vertical slice (`STL → G-code → Toolpath`) on Apple Silicon ARM64 macOS.

## What's Inside

- `src/` + `main.blood` + `package.blood` — Blood `0.0.19` implementation (M1 + M2 + simplification + regions + M3 boolean/Vatti + walls/skins/infill + Klipper G-code emitter + full lookahead toolpath planner + `--direct` + `--tp-par` + `--no-hash`).
- `odin_cmp/` — Parallel implementation in Odin (compiled with both upstream Odin+LLVM and `asgard-odin`).
- `bench_cmp/` — Optional E32 and fused geometry verifier for six builds. See [setup](AGENTS.md#5-optional-geometry-verifier).
- `scripts/parity.py` — 114 checks across three builds and six bundled models.
- `scripts/showdown.py` — Repeatable 8-variant × 15-core-mode showdown runner comparing against `data/w130-bench.csv`.
- `bin/asgard-odin` — Prebuilt standalone macOS ARM64 `asgard-odin` binary (see build provenance below), plus `bin/asgard-odin.build.json` and `bin/asgard-odin.sha256`. *(The `hw_asgard` compiler source remains in a private repository; `asgard-odin` needs `ODIN_ROOT` pointing at an upstream Odin standard-library checkout.)*
- `models/` — 6 binary STL fixtures that fit cleanly under GitHub's file limits (`Su_Laegildah_Low.stl`, `benchy.stl`, `all-in-one-test.stl`, `spiral-vase-smooth.stl`, `spiral-vase.stl`, `stanford-bunny.stl`).
- `RESULTS.md` — Authoritative W130 8-variant × 15-mode + `245 MB Diaggihl` showdown tables, W111–W130 progression log, reverted experiments, and known compiler gaps.
- `data/w130-bench.csv` & `data/w46-w130-history.csv` — Structured CSV data for the final showdown and 11-checkpoint single-thread history.
- `transcript/transcript.jsonl` — Compact Antigravity (`agy`) conversation transcript (**6,251 JSONL lines**) with personal email and account credit balance fields redacted (`[REDACTED_EMAIL]`, `[REDACTED]`).
- `transcript/wave-log.txt` — Full commit log with diffstats for all 165 commits on `exp/blood-slice`.

## Optional NVS comparison

On Apple Silicon, run `python3 scripts/nvs_compare.py --verify-only` with upstream Odin on `PATH`. The [NVS 0.3.1 experiment](nvs/README.md) includes the compiler and checks the one-worker hybrid against LLVM Odin on all six models, including every G-code byte and planner record. It runs separately from the eight-variant showdown.

## Tested Environment

- **Host:** Apple Silicon ARM64 macOS (Darwin)
- **Blood:** `blood 0.0.19 (#54f5e63e, store vintage #c0ae8ad1)`
- **Upstream Odin + LLVM:** `odin version dev-2026-12:09c878a3e`
- **Asgard Odin:** `bin/asgard-odin` (SHA-256 `e74970663b4c207a0d8a894265509a2207a22fdb0a1123776e174277470b01a1`)

### Build provenance

The packaged executable matches the local Asgard executable used for this review. The original build manifest reports revision `a3f5cf331` and a different digest (`ca7cd967…`). The manifest alone cannot establish the exact source revision of these bytes. Use `bin/asgard-odin.sha256` to check the packaged file.

## Not Included

- `hw_asgard` compiler source (private repo; prebuilt macOS ARM64 `bin/asgard-odin` is included instead).
- Four large external binary STL fixtures (`Diaggihl_the_Master.stl` 245 MB, `Su_Laegildah_High.stl` 160 MB, `SaltyMcCreedy_V2.stl` 95 MB, `snakeman_high.stl` 95 MB) due to GitHub's 100 MB file limit. Every bundled test and parity check runs without them; pass your own binary STLs via `--stl <path>` to extend the matrix.

## Quick Start

For AI agents automating setup and validation, see [AGENTS.md](AGENTS.md).

```bash
# 1. Verify bundled asgard-odin checksum (macOS ARM64 only)
shasum -a 256 -c bin/asgard-odin.sha256

# 2. Point ODIN_ROOT at your upstream Odin installation root (the folder containing base/, core/, vendor/)
#    Prefer "$ODIN_ROOT/odin" when present so wrapper shims (e.g. hw-odin -> asgard-odin) do not mask upstream Odin+LLVM.
export ODIN_ROOT="$(odin root)"
export ODIN_BIN="$([ -x "$ODIN_ROOT/odin" ] && printf '%s' "$ODIN_ROOT/odin" || command -v odin)"
"$ODIN_BIN" version   # must NOT print asgard-odin

# 3. Build the slicer with all three compilers (into gitignored build/)
mkdir -p build
"$ODIN_BIN" build odin_cmp -out:build/f_llvm_nb_lto -o:speed -no-bounds-check -lto:thin -microarch:native
ODIN_ROOT="$ODIN_ROOT" ./bin/asgard-odin build odin_cmp -out:build/f_asg_nb_lto -o:speed -no-bounds-check -lto:thin -microarch:native
blood build --release --opt=3 --lto=full -o build/f_blood_opt3lto

# 4. Run a smoke check and compare the reported hashes
./build/f_llvm_nb_lto     --stl models/Su_Laegildah_Low.stl --gcode --threads 8 --iters 1
./build/f_asg_nb_lto      --stl models/Su_Laegildah_Low.stl --gcode --threads 8 --iters 1
./build/f_blood_opt3lto   --stl models/Su_Laegildah_Low.stl --gcode --threads 8 --iters 1
```

Expected hashes on `models/Su_Laegildah_Low.stl --gcode`:

```text
geom_hash=0x8a9a66786ae30264
reg_hash=0x4188935b021933c1
wall_hash=0xca7811b39d4d8b7d
infill_hash=0x17f270a610c34ecd
gcode_hash=0x02468b0ed8d6ee09
tp_hash=0x9ef15575aceec662
```

After the quick start, run `python3 scripts/parity.py`. For all eight variants, follow [the build steps](AGENTS.md#2-build-all-8-variants-optional-skip-pgo-for-quick-check), then run `python3 scripts/showdown.py --out build/repro-bench.csv`. Use Python 3.9 or later. These checks compare reported output hashes and counts. They cannot establish equality of every intermediate floating-point value.

## Headline Results (W130, `RESULTS.md`)

| Metric | Winner | Details |
|---|---|---|
| `--e32 1T` vs unmodified `hw_printer` M1+M2 | Three selected builds below half | `0.406×–0.436×` insns (`5.54B–5.95B` I), `0.302×–0.430×` cycles (`1.86B–2.64B` C) for LLVM-nb-lto, ASG-nb-pgolto and BLOOD-pgolto |
| Instructions (15 core modes) | `LLVM-nb-lto` (`10/15`) | `ASG` `#1` in `4/15` (`SIMP-RDP-TPPAR-NH` `0.974×`, `M3-REAL-BE` `0.992×`, `T2-FUSED-8T` `0.995×`, `TPPAR-HASH` `0.998×`); `BLOOD-safe` `#1` in `1/15` (`DIRECT-8T`) |
| Cycles (15 core modes + Diaggihl) | `LLVM` (`8/15` combined) | `BLOOD-pgolto` `#1` in `4/15` (`E32-1T` `1.86B` C, `-22.9%` vs LLVM); `ASG` `#1` in `3/15` + `Diaggihl` (`2.97B` C) |
| Peak RSS (15 core modes + Diaggihl) | `BLOOD` (13 wins, one tie + stress) | Always bounds-checks ON; `1,409M` vs `1,504–1,513M` on `245 MB Diaggihl` |
| Slice time (10 modes reporting `total_us` + Diaggihl) | `BLOOD` (6/10 + stress) | `205.9 ms` vs `240.3 ms` on `245 MB Diaggihl` |
| Original parity checks including omitted models | `0` mismatches | `128/128` showdown, `171/171` 3-compiler parity matrix, `13/13` `blood test` |

## Reproduction on the same host

A [second run](data/review-rerun.csv) of the eight existing builds passed all 120 core comparisons. The largest absolute changes from W130 were 2.55% in instructions and 18.76% in cycles. On single-thread G-code, LLVM Odin recorded the lowest median at 426.9 ms. Blood had the lowest median in the original run at 508.7 ms. Machine load varied, so these measurements do not establish a repeatable speed ranking. The separate quick-start build passed all 114 bundled parity checks.

## Credits & Licensing

- **3D Models (`models/`):** Licensed separately from code and binaries. Full attribution, sources, SHA-256 checksums, and license texts live in [models/LICENSES.md](models/LICENSES.md) and `models/licenses/`:
  - `Su_Laegildah_Low.stl` — **Ben Dansie** ([Printables #57506](https://www.printables.com/model/57506-su-laegildah)), CC0 1.0 / Public Domain.
  - `benchy.stl` — **Creative Tools** (Daniel Norée & Paulo Kiefe; public domain via NTI Group, 2025), CC0 1.0.
  - `all-in-one-test.stl` — **Marián Trpkoš (`majda107`)**, [CC BY 4.0](models/licenses/CC-BY-4.0.txt).
  - `stanford-bunny.stl` — **MakerBot Industries** (based on the 1994 scan by **Greg Turk & Marc Levoy**, Stanford Computer Graphics Laboratory), [CC BY 3.0](models/licenses/CC-BY-3.0.txt).
  - `spiral-vase.stl` & `spiral-vase-smooth.stl` — `hw_printer` project, CC0 1.0.
- **Prebuilt `bin/asgard-odin`:** Provided as a standalone macOS ARM64 snapshot solely to reproduce these benchmark results. The `hw_asgard` compiler source remains private.
- **External Compilers:** Upstream Odin (`dev-2026-12:09c878a3e`) and Blood (`0.0.19`) are not bundled and retain their respective upstream licenses.

## Transcript Redaction Note

`transcript/transcript.jsonl` is the verbatim compact `agy` conversation log up to the moment this repository was packaged, with only the operator's email address (`[REDACTED_EMAIL]`) and provider credit balance values (`[REDACTED]`) scrubbed.
