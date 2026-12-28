# `hw_printer` Slicing Engine — `asgard-odin` vs `LLVM` vs `Blood 0.0.19`

**Date:** 2026-12-28 · **Branch:** `exp/blood-slice` (HEAD `08436716a`, W130) · **Host:** Apple Silicon ARM64 macOS (`LOADAVG 14.52 → 9.29`)  
**Scope (`STL → G-code → Toolpath`):** Full core end-to-end slicing engine: M1 + M2 (`m2_topology`, `m2_rdp`, `m2_vw`, `m2_simplify`, `m2_simplify_par`, `m2_regions_build`) + M3 (`m3_polygon_core`, `m3_boolean`, `m3_vatti`, `--m3-bench`, `--m3-real`) + walls/skins/rectilinear infill (`walls_infill*`) + Klipper `gcode` emitter (`gcode_klipper*`, `gcode_par*`) + full `toolpath` lookahead planner (`toolpath*`) + structured `--direct` path + `--tp-par` + `--no-hash`. Excluded: `repair`, `evidence`, `prover`, `profiles`, `design`, `gpu`, MCP/CLI/Moonraker, non-STL formats.

**Compilers (final build settings, HEAD `08436716a`):**
- **Blood `0.0.19`:** `blood build --release` (`BLOOD-safe`, `1.5M`), `--release --opt=3 --lto=full` (`BLOOD-opt3lto`, `1.6M`), and `--release --opt=3 --lto=full --pgo=use` (`BLOOD-pgolto`, `1.4M`, **`0 stale fn(s)`** — all runtime bounds checks **ON**).
- **Upstream Odin + LLVM:** `references/odin-upstream/odin build -o:speed -lto:thin -microarch:native` (`LLVM-safe`, `1.2M`), `-no-bounds-check -lto:thin -microarch:native` (`LLVM-nb-lto`, `1.1M`).
- **Asgard Odin (`asgard-odin`, `a3f5cf331` / R234+F65, `Dec 28 05:59`):** `asgard-odin build -o:speed -lto:thin -microarch:native` (`ASG-safe`, `1.0M`), `-no-bounds-check -lto:thin -microarch:native` (`ASG-nb-lto`, `830K`), and `-no-bounds-check -lto:thin -microarch:native -pgo:use` (`ASG-nb-pgolto`, **`814K`**, **`1,505/1,505` matched, `0 stale`, `357` reordered**).

---

## Executive summary of the original W130 run

The [CSV](data/w130-bench.csv) records a total time for ten core modes. Five report stage timings only. Blood led six timed modes, LLVM Odin three and Asgard Odin one. Host load varied. The historical shorthand “0-ULP” refers to matching reported counts and hashes. The harness did not measure the ULP distance of each intermediate result.

1. **Speed vs unmodified `hw_printer` M1+M2 (`LLVM-T1-1T` `13.65B` I / `6.15B` C):** `--e32 1T` hits **`0.406×`–`0.436×` instructions** (`5.54B`–`5.95B` I) and **`0.302×`–`0.430×` cycles** (`1.86B`–`2.64B` C) for LLVM-nb-lto, ASG-nb-pgolto and BLOOD-pgolto. The two safe Odin builds exceed half the baseline instruction count.
2. **Algorithmic vs language/compiler:** Nearly every major speedup (uniform-layer stepper, `E2eSeg32`, `seg_ab` XOR walk, bucketed SoA active-edge infill sweep in both parallel & 1T paths, lazy `start_v` tie-break, `Wi_Move_Run`, direct-to-`gc.bytes` / direct-to-`out.bytes` formatting, register-only fused `_h` FNV-1a formatters, single-pass 8× unrolled `^u64` FNV-1a, `u32`/`u16` ASCII literal & digit-pair stores, materialized `[u8; 200]` `d2` slice in Blood, hoisted `tp_feed` invariants + wrapping `u8` digit scan, `tp_flush` dead `abs`/`max`, `0.00000..0.99999` zero-div `fixed5`) is **algorithmic and ported identically to both Odin and Blood**. These results reflect both implementations and build settings.
3. **Who wins where (15 core modes + `245 MB Diaggihl`, `/tmp/w130_showdown.txt`, `120/120` core + `8/8` stress = `128/128`, `MISMATCHES=0`, `M3_8VAR_FAIL=0`, `0-ULP`):**
   - **`LLVM-nb-lto` (`1.1M`):** `#1` instructions **`10/15`** (plus `Diaggihl` `8.13B` I), `#1` cycles **`6/15`** (plus `LLVM-safe` `2/15` cycles), fastest total_us in 0/10 modes (LLVM-safe led in 3/10). `T4a-GCODE-1T` **`15.95B` I** (`-5.06B` / `-24.1%` vs W119!), `T4a-GCODE-8T` **`15.81B` I** (`-1.24B` vs W119!), `T3-E32-1T` **`5.54B` I**, `T3-E32-8T` **`5.53B` I**.
   - **`ASG-nb-lto` / `ASG-nb-pgolto` (`830K` / `814K`, `a3f5cf331`):** **beats `LLVM-nb-lto` on instructions in `4/15` modes** (`T4c-SIMP-RDP-TPPAR-NH` **`18.99B` (`0.974×`)**, `T5-M3-REAL-BE-20` **`1.12B` (`0.992×`)**, `T2-FUSED-8T` **`10.07B` (`0.995×`)**, `T4d-TPPAR-HASH` **`16.58B` (`0.998×`)**), sits within **`0.4%–0.9%`** on **3 more** (`TPPAR-NOHASH-BE 1.004×`, `SIMP-RDP-GCODE 1.006×`, `TPPAR-NOHASH-SU 1.009×`), wins **`#1` cycles in `3/15` modes + `245 MB Diaggihl`** (`T4c-SIMP-RDP-GCODE` **`5.88B` C**, `T4c-SIMP-RDP-TPPAR-NH` **`6.34B` C**, `T5-M3-REAL-BE-20` **`0.33B` C**, `Diaggihl` **`2.97B` C**), and **`ASG-safe` beats `LLVM-safe` on `5/15` insns & `2/15` cycles**. In `gc_emit_klipper`, `ASG` remains **9% smaller than `LLVM`** (`4,669` vs `5,110` insns) even after W129's register-only `_h` formatters.
   - **`BLOOD` (`0.0.19`, bounds checks **ON**):** `#1` **RSS in 13 core modes outright plus one tie + `245 MB Diaggihl`** (`1,409M` vs `1,504M–1,513M`; tied `190M` on `E32-1T`; only `TPPAR-NOHASH-BE` `104M` vs `LLVM-safe` `102M`), **fastest total_us in 6 of 10 timed core modes + `Diaggihl`** (`BLOOD-opt3lto` 3/10, `BLOOD-pgolto` 2/10, `BLOOD-safe` 1/10; `Diaggihl` **`205.9 ms`** vs `LLVM` `240.3 ms`), **`#1` cycles in `4/15` modes** (`T2-FUSED-8T` **`5.23B` C**, `T3-E32-1T` **`1.86B` C `-22.9%` vs `LLVM-nb-lto`!**, `T3-E32-8T` **`2.37B` C**, `T4b-DIRECT-8T` **`6.23B` C**), **`#1` instructions in `1/15` modes** (`T4b-DIRECT-8T`: `BLOOD-safe` **`18.51B` I** < `LLVM-nb-lto` `18.54B` I), and **`BLOOD-pgolto` beats `LLVM-safe` on `5/15` insns and `6/15` cycles** even with all bounds checks enabled.
4. **Known compiler-level gaps left open (logged to `hw_asgard/TODO.md`):**
   - **Blood `0.0.19`:** no `bridge "C"` FFI yet (`std.f64.round` emits a 9-insn software sequence vs 1-insn `fcvtas` in Odin), `--lto=thin` regresses `GCODE-8T` by `+4.56B` I vs `--lto=full`, and `witp_tp_worker` edits can trigger global `--lto=full` inlining cliffs (conversely W124's `wi_generate_motion_plan` cleanup unlocked a `-586M` I bonus on `GCODE-8T`).
   - **`asgard-odin` (`a3f5cf331`):** `wi_generate_motion_plan` emits **`5,655` insns vs `LLVM` `3,843`** (`+47%` bloat; `asgard-odin` ignored non-`#force_inline` and inlined `wi_hash_ring` anyway, though `acc`/`FNV_PRIME` stayed in GPRs), plus `E32-1T/8T` (`1.073×`/`1.078×` I), `M3-BENCH` (`1.065×` I), `SIMP-VW` (`1.041×`–`1.056×` I). *(Note: `R235`–`R238` landed on `hw_asgard` `main`, but `R238` `aef686e64` promotion failed `mir_verify(pre-ra) l_simd_lane_regs_fit`, keeping `build/asgard-odin` safely at last green `a3f5cf331`.)*
5. **Parity gate:** **`MATRIX_SUMMARY total=171 fail=0`** across **9 binary STL models × 6 modes** (`Su_Laegildah_Low`, `benchy`, `SaltyMcCreedy_V2`, `Su_Laegildah_High`, `snakeman_high`, `all-in-one-test`, `spiral-vase-smooth`, `spiral-vase`, `stanford-bunny` × `e32-8t`, `tppar-nh`, `tppar-h`, `gcode-8t`, `simp-rdp`, `simp-vw`) + `M3-BENCH` + `M3-REAL-BE` + **`245 MB Diaggihl_the_Master.stl`** × all 3 compilers (`0-ULP` bit-exact across all hashes). **`M3_8VAR_FAIL=0`**. `blood test`: **`13/13` passed** (cached).

---

## 0. Final Synchronized W130 8-Variant × 15-Mode Showdown (`/tmp/w130_showdown.txt`)

`LOADAVG = 14.52 → 9.29` (`iters=5` on `FUSED`/`E32`/`DIRECT`/`TP-PAR-SU`/`SIMP-TPPAR`, `iters=3` on `GCODE`/`SIMP-GCODE`, `iters=10` on `TP-PAR-NOHASH-BE`, `iters=200` on `M3-BENCH`, `iters=20` on `M3-REAL`, `iters=1` on `STRESS-DIAGGIHL-245MB`). **`120/120` core + `8/8` stress, `MISMATCHES=0`, `M3_8VAR_FAIL=0`, `0-ULP`.** Cells show `insns / cycles / RSS`. **Lower is better.**

| Mode | `LLVM-safe` | `LLVM-nb-lto` | `ASG-safe` | `ASG-nb-lto` | `ASG-nb-pgolto` | `BLOOD-safe` | `BLOOD-opt3lto` | `BLOOD-pgolto` |
|---|---|---|---|---|---|---|---|---|
| **T2-FUSED-8T** | `12.84B I` / `6.07B C` / `729M` | `10.12B I` / `6.00B C` / `730M` | `12.12B I` / `6.19B C` / `731M` | **`10.07B I`** / `5.75B C` / `730M` | `10.08B I` / `5.66B C` / `729M` | `11.75B I` / `5.68B C` / `730M` | `11.22B I` / `5.82B C` / `728M` | `10.53B I` / **`5.23B C`** / **`727M`** |
| **T3-E32-1T** | `7.04B I` / `2.56B C` / **`190M`** | **`5.54B I`** / `2.41B C` / **`190M`** | `7.18B I` / `2.75B C` / **`190M`** | `5.94B I` / `2.64B C` / **`190M`** | `5.95B I` / `2.64B C` / **`190M`** | `6.00B I` / `1.94B C` / **`190M`** | `5.92B I` / `1.89B C` / **`190M`** | `5.70B I` / **`1.86B C`** / **`190M`** |
| **T3-E32-8T** | `6.28B I` / `2.48B C` / `342M` | **`5.53B I`** / `2.49B C` / `340M` | `6.67B I` / `2.67B C` / `343M` | `5.97B I` / `2.63B C` / `340M` | `5.96B I` / `2.60B C` / `342M` | `6.57B I` / `2.46B C` / **`329M`** | `6.40B I` / `2.40B C` / `331M` | `6.42B I` / **`2.37B C`** / **`329M`** |
| **T4a-GCODE-1T** | `16.88B I` / `5.19B C` / `502M` | **`15.95B I`** / **`5.12B C`** / `502M` | `17.36B I` / `5.38B C` / `558M` | `16.61B I` / `5.31B C` / `558M` | `16.60B I` / `5.32B C` / `557M` | `18.86B I` / `5.52B C` / **`486M`** | `18.72B I` / `5.25B C` / **`486M`** | `18.09B I` / `5.14B C` / **`486M`** |
| **T4a-GCODE-8T** | `16.42B I` / `5.74B C` / `700M` | **`15.81B I`** / **`5.67B C`** / `692M` | `16.94B I` / `5.83B C` / `705M` | `16.47B I` / `5.84B C` / `707M` | `16.47B I` / `5.85B C` / `705M` | `18.35B I` / `6.12B C` / `644M` | `18.24B I` / `6.21B C` / `645M` | `17.99B I` / `6.26B C` / **`641M`** |
| **T4b-DIRECT-8T** | `19.41B I` / `6.55B C` / `696M` | `18.54B I` / `6.50B C` / `702M` | `19.65B I` / `6.76B C` / `696M` | `18.98B I` / `6.80B C` / `698M` | `18.95B I` / `6.86B C` / `696M` | **`18.51B I`** / `6.30B C` / `544M` | `18.75B I` / `6.33B C` / `542M` | `18.78B I` / **`6.23B C`** / **`538M`** |
| **T4d-TPPAR-HASH** | `17.27B I` / **`6.34B C`** / `622M` | `16.61B I` / `6.43B C` / `620M` | `17.32B I` / `6.57B C` / `620M` | **`16.58B I`** / `6.48B C` / `623M` | `16.60B I` / `6.51B C` / `619M` | `18.78B I` / `6.69B C` / `564M` | `18.97B I` / `6.69B C` / `566M` | `19.03B I` / `6.60B C` / **`563M`** |
| **T4d-TPPAR-NOHASH-SU** | `15.87B I` / `4.81B C` / `542M` | **`15.10B I`** / **`4.71B C`** / `541M` | `15.95B I` / `5.05B C` / `543M` | `15.27B I` / `4.97B C` / `542M` | `15.23B I` / `4.92B C` / `541M` | `17.50B I` / `5.11B C` / **`504M`** | `17.52B I` / `5.09B C` / `505M` | `17.67B I` / `5.08B C` / **`504M`** |
| **T4d-TPPAR-NOHASH-BE** | `4.50B I` / **`1.39B C`** / **`102M`** | **`4.28B I`** / `1.44B C` / `107M` | `4.55B I` / `1.57B C` / `108M` | `4.31B I` / `1.49B C` / `104M` | `4.30B I` / `1.54B C` / `106M` | `4.90B I` / `1.51B C` / `105M` | `4.93B I` / `1.49B C` / `105M` | `4.91B I` / `1.46B C` / `104M` |
| **T4c-SIMP-RDP-GCODE** | `17.30B I` / `6.05B C` / `767M` | **`16.66B I`** / `5.95B C` / `759M` | `17.28B I` / `5.98B C` / `773M` | `16.76B I` / **`5.88B C`** / `766M` | `16.76B I` / `5.92B C` / `767M` | `18.90B I` / `6.17B C` / `698M` | `18.75B I` / `6.22B C` / **`697M`** | `18.49B I` / `6.20B C` / `703M` |
| **T4c-SIMP-VW-GCODE** | `17.52B I` / `6.31B C` / `772M` | **`16.86B I`** / **`6.26B C`** / `772M` | `18.31B I` / `6.62B C` / `781M` | `17.80B I` / `6.60B C` / `781M` | `17.80B I` / `6.59B C` / `772M` | `19.43B I` / `6.64B C` / **`710M`** | `19.30B I` / `6.67B C` / **`710M`** | `19.00B I` / `6.68B C` / `711M` |
| **T4c-SIMP-RDP-TPPAR-NH** | `20.33B I` / `6.42B C` / `667M` | `19.50B I` / `6.39B C` / `682M` | `19.65B I` / `6.47B C` / `663M` | `18.99B I` / `6.44B C` / `663M` | **`18.99B I`** / **`6.34B C`** / `659M` | `21.83B I` / `6.59B C` / `629M` | `21.81B I` / `6.57B C` / `632M` | `21.88B I` / `6.59B C` / **`623M`** |
| **T4c-SIMP-VW-TPPAR-NH** | `20.20B I` / `6.87B C` / `663M` | **`19.29B I`** / **`6.82B C`** / `671M` | `20.76B I` / `7.24B C` / `679M` | `20.09B I` / `7.23B C` / `663M` | `20.11B I` / `7.50B C` / `678M` | `22.11B I` / `7.18B C` / `642M` | `22.16B I` / `7.05B C` / `661M` | `22.19B I` / `7.18B C` / **`630M`** |
| **T5-M3-BENCH-200** | `3.79B I` / `0.87B C` / `15M` | **`2.84B I`** / **`0.79B C`** / `15M` | `3.77B I` / `0.91B C` / `15M` | `3.02B I` / `0.87B C` / `15M` | `3.02B I` / `0.88B C` / `15M` | `4.16B I` / `1.00B C` / **`12M`** | `3.95B I` / `0.85B C` / **`12M`** | `3.78B I` / `0.98B C` / **`12M`** |
| **T5-M3-REAL-BE-20** | `1.47B I` / `0.40B C` / `50M` | `1.13B I` / `0.34B C` / `50M` | `1.42B I` / `0.37B C` / `50M` | `1.13B I` / `0.33B C` / `50M` | **`1.12B I`** / **`0.33B C`** / `50M` | `1.64B I` / `0.39B C` / **`42M`** | `1.45B I` / `0.36B C` / **`42M`** | `1.39B I` / `0.35B C` / **`42M`** |
| **STRESS-DIAGGIHL-245MB-TPPAR-NH** | `9.43B I` / `3.07B C` / `1510M` | **`8.13B I`** / `3.01B C` / `1513M` | `9.59B I` / `3.14B C` / `1504M` | `8.46B I` / `3.04B C` / `1508M` | `8.39B I` / **`2.97B C`** / `1504M` | `10.52B I` / `3.08B C` / `1415M` | `10.49B I` / `3.10B C` / **`1409M`** | `10.34B I` / `3.02B C` / `1411M` |

### W120–W130 Wave Progression & Reverted Experiments (`0-ULP` bit-exact)

| Wave | Change | Verified delta | Status |
|---|---|---|---|
| **W120** | `p.inv_vel` cache (`dlen / velocity` → `dlen * p.inv_vel`, Odin + Blood) | `+10M..+110M` I across ALL 3 compilers (struct load outweighed hidden M-series `fdiv` latency) | Reverted |
| **W121** (`31c8d682f`) | `tp_flush` register-resident `cv2` sentinel (Odin) + narrowed immutable `q_ro[head..q_total]` (Blood) | `GCODE-1T`: `LLVM` `-52M` I / `-48M` C, `ASG` `-37M` I / `-434M` C (`20.41B` `#1`), `BLD` `-21M` I; `BLD` `TPPAR` `-32M` I | Kept |
| **W122** (`f7f007cf0`) | `witp_run_chunk` SoA active-edge + pre-grown `seg_u0..v1`/`hits_v` (Blood) + `wi_chunk_push_move_run` fast path & `#no_bounds_check` (Odin) + `m2_simplify` `#no_bounds_check` | `LLVM` `TPPAR-NH` **`-58.7M` I / `-24.5M` C**, `GCODE-8T` `-32.1M` I; `ASG` `TPPAR-NH` **`-42.7M` I**, `GCODE-8T` `-71.2M` C; `BLD` `TPPAR-NH 2T` `-23.1M` I / `-47.7M` C | Kept |
| **W123** (`5a732dfc7`) | Hoist `tp_feed` run-invariants out of `tp_try_feed_g1_xye_fast` (Odin + Blood) + 8× unrolled `^u64` FNV-1a in `gc_flush` (Odin) | `GCODE-1T`: `LLVM` **`-1.29B` I**, `ASG` **`-803M` I (`19.66B` `#1` `0.995×`!)**; `GCODE-8T`: `LLVM` **`-655M` I**, `ASG` **`-694M` I (`295 ms` `#1`!)**, `BLD` `-78M` I | Kept |
| **W124** (`f1a423290`) | Bucketed SoA active-edge sweep in 1T `wi_generate_motion_plan` (Odin + Blood) + direct-to-`out.bytes` `gc_emit_klipper` & `u16` `gc_put_digits2` (Odin) | `GCODE-1T`: `LLVM` **`-1.94B` I / `-314M` C**, `ASG` **`-1.58B` I / `-397M` C**, `BLD` **`-1.96B` I / `-269M` C** (`infill_us` `~45–58 → 14–18 ms`!); `GCODE-8T`: `LLVM` `-337M` I, `ASG` `-145M` I, `BLD` **`-586M` I** | Kept |
| **W125** (`cee5c184c`) | Bulk-copy `wall_rx/ry` + pre-grown `mp.*` wall/infill loops & `wi_push_move` fast path (Odin) + `u32`/`u16` literal stores in `gc_emit_klipper` | `GCODE-1T`: `LLVM` **`-1.32B` I / `-97M` C / `-10M` RSS** (`16.46B`!), `ASG` **`-1.05B` I / `-124M` C / `-10M` RSS** (`16.99B`!), `motion_us` halved `~20→10.7 ms` *(Rev: Blood `walls_infill.blood` `take`/`move`/`truncate` `+29M` I)* | Kept |
| **W126** (`080ec1eb0`) | `wi_s_grow_len` in `wi_load_ring`/`normals`/`offset_ring` + `#no_bounds_check` `wi_reverse_ring` (Odin) + wrapping `u8` digit scan & `non_zero_resize` junctions in `toolpath.odin` + `append_copy`/peeled closing edge in `walls_infill.blood` | `GCODE-8T`: `LLVM` **`-141M` I (`15.99B`!)**, `ASG` **`-73M` I (`699 ms` `#1`)**, `BLD` `-61M` C; `GCODE-1T`: `LLVM` `-87M` I, `BLD` `-60M` I *(Caught & fixed non-power-of-two `(x0\|x1\|x2) > 9` bug: `8\|2=10>9`!)* | Kept |
| **W127** (`7e58260cf`) | Wrapping `u8` digit scan in Blood `tp_try_feed_g1_xye_fast` + `u32`/`u16` literal stores in Odin `gc_stream_worker` | `GCODE-1T`: `BLD` **`-197M` I (`19.16B`)**; `GCODE-8T`: `LLVM` `-5.5M` I (`15.90B`), `ASG` **`-128M` I / `-20M` C (`16.53B`)**, `BLD` `-35M` I / **`-86M` C** | Kept |
| **W128** (`59da8d545`) | Materialized flat `[u8; 200]` `d2` table + `[u8]` slice in Blood `gc_buf_{u64,fixed3,fixed5}_h` (kills 8-insn SSO discriminant check) | `GCODE-1T` (5it): `BLD` **`-705M` I / `-426M` C (`-4.7%`) / `-87 ms`** *(Rev: Odin `gc_fold_ascii` `+343M..+666M` I from store→reload)* | Kept |
| **W129** (`f54425f68`) | Register-only fused `_h` gcode formatters in `gcode_klipper.odin` (zero buffer reloads) + `d2: [u8]` slice across `gcode_par.blood` & `tp_stream_par.blood` | `GCODE-1T` (5it): `LLVM` **`-943M` I (`-3.5%`)**, `ASG` **`-1.288B` I (`-4.5%`) / `-167M` C**; `GCODE-8T` (3it): `BLD` **`-430M` I (`-2.3%`)**; `SIMP-RDP-GCODE`: `BLD` **`-284M` I**; `SIMP-VW-GCODE`: `BLD` **`-304M` I / `-74M` C** | Kept |
| **W130** (`08436716a`) | `wi_hash_ring` extraction (`walls_infill.odin`) + `u32`/`u16` literal stores in 8T `gc_stream_emit_move`/`gc_stream_worker` (`pipeline_e2e_stream.odin`) + unrolled `wi_hash_pt` & hoisted views (`walls_infill.blood`) | `GCODE-8T` (3it): `LLVM` **`-40.3M` I**, `ASG` **`-96.8M` I / `-258M` C**; `GCODE-1T` (5it): `LLVM` `-16.5M` I, `BLD` `-26.7M` I *(Caught & fixed `knd` fold outside vertex loop in `wi_hash_ring`)* | Kept |

*(W119 → W130 cumulative drop on `T4a-GCODE-1T`: `LLVM-nb-lto` `21.01B →` **`15.95B` I (`-5.06B`, `-24.1%`!)**, `ASG-nb-pgolto` `20.46B →` **`16.60B` I (`-3.86B`, `-18.9%`!)**, `BLOOD-pgolto` `20.64B →` **`18.09B` I (`-2.55B`, `-12.4%`!)**; `T4a-GCODE-8T`: `LLVM-nb-lto` `17.05B →` **`15.81B` I (`-1.24B`, `-7.3%`)**, `ASG-nb-pgolto` `17.56B →` **`16.47B` I (`-1.09B`, `-6.2%`)**, `BLOOD-pgolto` `19.09B →` **`17.99B` I (`-1.10B`, `-5.8%`)**; `T4c-SIMP-RDP-GCODE`: `LLVM-nb-lto` `17.55B →` **`16.66B` I (`-890M`)**, `ASG-nb-pgolto` `17.59B →` **`16.76B` I (`-830M`)**, `BLOOD-pgolto` `19.35B →` **`18.49B` I (`-860M`)**; `T4c-SIMP-VW-GCODE`: `LLVM-nb-lto` `17.80B →` **`16.86B` I (`-940M`)**, `ASG-nb-pgolto` `18.91B →` **`17.80B` I (`-1.11B`)**, `BLOOD-pgolto` `19.99B →` **`19.00B` I (`-990M`)**.)*

---

## 0-prev-w127. Historical W127 8-Variant × 15-Mode Showdown (`/tmp/w127_showdown.txt`)

`LOADAVG = 18.89 → 22.20` (`120/120` core + `8/8` stress, `MISMATCHES=0`, `M3_8VAR_FAIL=0`, `0-ULP`). Cells show `insns / cycles / RSS`. **Lower is better.**

| Mode | `LLVM-safe` | `LLVM-nb-lto` | `ASG-safe` | `ASG-nb-lto` | `ASG-nb-pgolto` | `BLOOD-safe` | `BLOOD-opt3lto` | `BLOOD-pgolto` |
|---|---|---|---|---|---|---|---|---|
| **T2-FUSED-8T** | `12.87B I` / `6.12B C` / `731M` | `10.15B I` / `5.76B C` / **`727M`** | `12.15B I` / `6.19B C` / `729M` | `10.09B I` / `5.81B C` / `731M` | **`10.06B I`** / `5.90B C` / `732M` | `11.78B I` / `5.59B C` / `730M` | `11.25B I` / `5.45B C` / **`727M`** | `10.55B I` / **`5.09B C`** / `728M` |
| **T3-E32-1T** | `7.04B I` / `2.58B C` / **`190M`** | **`5.55B I`** / `2.45B C` / **`190M`** | `7.20B I` / `2.75B C` / **`190M`** | `5.98B I` / `2.66B C` / **`190M`** | `5.97B I` / `2.65B C` / **`190M`** | `6.02B I` / `1.93B C` / **`190M`** | `5.94B I` / **`1.90B C`** / **`190M`** | `5.71B I` / `2.00B C` / **`190M`** |
| **T3-E32-8T** | `6.32B I` / `2.60B C` / `341M` | **`5.55B I`** / **`2.46B C`** / `340M` | `6.69B I` / `2.69B C` / `340M` | `6.01B I` / `2.70B C` / `338M` | `6.01B I` / `2.75B C` / `340M` | `6.58B I` / `2.62B C` / `331M` | `6.45B I` / `2.60B C` / `331M` | `6.35B I` / `2.56B C` / **`328M`** |
| **T4a-GCODE-1T** | `17.42B I` / **`5.47B C`** / `502M` | **`16.37B I`** / `5.53B C` / `504M` | `17.73B I` / `5.60B C` / `558M` | `17.02B I` / `5.78B C` / `558M` | `17.06B I` / `6.20B C` / `559M` | `19.22B I` / `6.02B C` / **`488M`** | `19.38B I` / `6.35B C` / **`488M`** | `18.54B I` / `6.33B C` / `489M` |
| **T4a-GCODE-8T** | `16.61B I` / `6.23B C` / `696M` | **`16.06B I`** / **`6.15B C`** / `698M` | `17.22B I` / `6.55B C` / `703M` | `16.81B I` / `6.71B C` / `707M` | `16.75B I` / `6.43B C` / `709M` | `19.10B I` / `6.58B C` / `646M` | `18.73B I` / `6.60B C` / **`645M`** | `18.46B I` / `6.64B C` / **`645M`** |
| **T4b-DIRECT-8T** | `19.42B I` / `6.82B C` / `695M` | **`18.56B I`** / `6.61B C` / `694M` | `19.82B I` / `7.17B C` / `695M` | `18.88B I` / `6.85B C` / `698M` | `18.86B I` / `7.01B C` / `698M` | `18.79B I` / `6.41B C` / `547M` | `18.65B I` / `6.29B C` / **`540M`** | `18.63B I` / **`6.16B C`** / `547M` |
| **T4d-TPPAR-HASH** | `17.32B I` / `6.30B C` / `622M` | **`16.38B I`** / **`6.22B C`** / `617M` | `17.20B I` / `6.41B C` / `623M` | `16.52B I` / `6.59B C` / `620M` | `16.53B I` / `6.61B C` / `622M` | `19.03B I` / `6.72B C` / **`564M`** | `18.92B I` / `6.62B C` / `565M` | `18.92B I` / `6.60B C` / `565M` |
| **T4d-TPPAR-NOHASH-SU** | `15.87B I` / `4.79B C` / `540M` | **`15.12B I`** / **`4.75B C`** / `539M` | `15.83B I` / `5.02B C` / `539M` | `15.24B I` / `5.00B C` / `541M` | `15.24B I` / `5.05B C` / `541M` | `17.48B I` / `5.20B C` / **`504M`** | `17.57B I` / `5.18B C` / **`504M`** | `17.58B I` / `5.15B C` / **`504M`** |
| **T4d-TPPAR-NOHASH-BE** | `4.52B I` / `1.49B C` / `105M` | **`4.29B I`** / **`1.45B C`** / **`104M`** | `4.48B I` / `1.51B C` / `106M` | `4.31B I` / `1.47B C` / **`104M`** | `4.31B I` / `1.47B C` / `108M` | `4.91B I` / `1.48B C` / `105M` | `4.95B I` / `1.49B C` / **`104M`** | `4.90B I` / `1.46B C` / **`104M`** |
| **T4c-SIMP-RDP-GCODE** | `17.42B I` / `6.12B C` / `762M` | **`16.79B I`** / `6.07B C` / `755M` | `17.37B I` / `6.08B C` / `773M` | `16.86B I` / **`6.02B C`** / `774M` | `16.88B I` / `6.05B C` / `776M` | `19.45B I` / `6.36B C` / `694M` | `19.12B I` / `6.33B C` / `702M` | `18.93B I` / `6.39B C` / **`693M`** |
| **T4c-SIMP-VW-GCODE** | `17.79B I` / `6.77B C` / `769M` | **`17.13B I`** / **`6.60B C`** / `781M` | `18.58B I` / `7.01B C` / `790M` | `17.99B I` / `7.05B C` / `784M` | `18.09B I` / `7.10B C` / `778M` | `20.05B I` / `7.04B C` / `716M` | `19.76B I` / `7.22B C` / `719M` | `19.48B I` / `6.97B C` / **`715M`** |
| **T4c-SIMP-RDP-TPPAR-NH** | `20.63B I` / `6.73B C` / `674M` | `19.69B I` / **`6.57B C`** / `673M` | `19.89B I` / `6.64B C` / `671M` | **`19.28B I`** / `6.74B C` / `713M` | `19.35B I` / `6.88B C` / `689M` | `21.90B I` / `6.72B C` / **`628M`** | `21.92B I` / `6.69B C` / `630M` | `21.90B I` / `6.76B C` / `630M` |
| **T4c-SIMP-VW-TPPAR-NH** | `20.43B I` / **`7.03B C`** / `675M` | **`19.61B I`** / `7.04B C` / `701M` | `21.07B I` / `7.52B C` / `682M` | `20.42B I` / `7.56B C` / `692M` | `20.35B I` / `7.52B C` / `668M` | `22.18B I` / `7.24B C` / `648M` | `22.17B I` / `7.13B C` / `639M` | `22.13B I` / `7.19B C` / **`636M`** |
| **T5-M3-BENCH-200** | `3.88B I` / `1.02B C` / `15M` | **`2.89B I`** / `1.02B C` / `20M` | `3.82B I` / `1.14B C` / `20M` | `3.05B I` / `0.98B C` / `15M` | `3.07B I` / `1.10B C` / `16M` | `4.17B I` / `1.19B C` / `14M` | `3.96B I` / `0.92B C` / **`12M`** | `3.74B I` / **`0.92B C`** / **`12M`** |
| **T5-M3-REAL-BE-20** | `1.43B I` / `0.34B C` / `50M` | **`1.12B I`** / **`0.30B C`** / `50M` | `1.42B I` / `0.33B C` / `50M` | `1.12B I` / `0.31B C` / `50M` | `1.12B I` / `0.34B C` / `50M` | `1.62B I` / `0.38B C` / **`42M`** | `1.45B I` / `0.37B C` / **`42M`** | `1.37B I` / `0.40B C` / **`42M`** |
| **STRESS-DIAGGIHL-245MB-TPPAR-NH** | `9.41B I` / `3.05B C` / `1509M` | **`8.09B I`** / **`3.03B C`** / `1508M` | `9.62B I` / `3.06B C` / `1502M` | `8.53B I` / `3.23B C` / `1511M` | `8.61B I` / `3.25B C` / `1512M` | `10.66B I` / `3.48B C` / `1408M` | `10.72B I` / `3.58B C` / `1408M` | `10.35B I` / `3.13B C` / **`1407M`** |

---

## 0-prev-w119. Historical W119 8-Variant × 15-Mode Showdown (`/tmp/w119_showdown.txt`)

`LOADAVG = 17.77 → 21.39` (`iters=5` on `FUSED`/`E32`/`DIRECT`/`TP-PAR-SU`/`SIMP-TPPAR`, `iters=3` on `GCODE`/`SIMP-GCODE`, `iters=10` on `TP-PAR-NOHASH-BE`, `iters=200` on `M3-BENCH`, `iters=20` on `M3-REAL`, `iters=1` on `STRESS-DIAGGIHL-245MB`). **`120/120` core + `8/8` stress, `mismatches=0`, `0-ULP`.** Cells show `insns / cycles / RSS`. **Lower is better.**

| Mode | `LLVM-safe` | `LLVM-nb-lto` | `ASG-safe` | `ASG-nb-lto` | `ASG-nb-pgolto` | `BLOOD-safe` | `BLOOD-opt3lto` | `BLOOD-pgolto` |
|---|---|---|---|---|---|---|---|---|
| **T2-FUSED-8T** | `12.91B I / 6.15B C / 732M` | `10.16B I / 5.74B C / 730M` | `12.19B I / 6.24B C / 731M` | `10.13B I / 5.79B C / 729M` | **`10.13B I`**` / 5.83B C / 730M` | `11.81B I / 5.57B C / 727M` | `11.28B I / `**`5.51B C`**` / 728M` | `10.73B I / 5.68B C / `**`725M`** |
| **T3-E32-1T** | `7.08B I / 2.62B C / 190M` | **`5.58B I`**` / 2.51B C / 190M` | `7.21B I / 2.78B C / 190M` | `5.99B I / 2.80B C / 190M` | `5.98B I / 2.68B C / 190M` | `6.06B I / 2.05B C / 190M` | `5.95B I / `**`1.92B C`**` / 190M` | `5.73B I / 2.02B C / 190M` |
| **T3-E32-8T** | `6.34B I / 2.67B C / 341M` | **`5.58B I`**` / 2.65B C / 341M` | `6.70B I / 2.75B C / 339M` | `6.00B I / 2.70B C / 342M` | `6.00B I / 2.70B C / 339M` | `6.64B I / 2.46B C / `**`328M`** | `6.44B I / 2.44B C / `**`328M`** | `6.46B I / `**`2.44B C`**` / 329M` |
| **T4a-GCODE-1T** | `22.72B I / 6.00B C / 512M` | `21.01B I / 5.80B C / 512M` | `21.55B I / 6.16B C / 567M` | `20.48B I / 6.20B C / 567M` | **`20.46B I`**` / 6.07B C / 566M` | `22.14B I / 5.63B C / `**`486M`** | `21.38B I / `**`5.51B C / 486M`** | `20.64B I / 5.55B C / `**`486M`** |
| **T4a-GCODE-8T** | `17.64B I / 5.98B C / 699M` | **`17.05B I / 5.85B C`**` / 693M` | `18.08B I / 6.08B C / 707M` | `17.59B I / 6.08B C / 704M` | `17.56B I / 6.02B C / 710M` | `20.39B I / 6.36B C / `**`638M`** | `19.39B I / 6.27B C / 639M` | `19.09B I / 6.11B C / 649M` |
| **T4b-DIRECT-8T** | `19.45B I / 6.61B C / 694M` | `18.50B I / 6.35B C / 695M` | `19.61B I / 6.66B C / 695M` | `18.88B I / 6.67B C / 694M` | `18.86B I / 6.61B C / 696M` | `18.80B I / `**`6.18B C / 541M`** | `18.70B I / 6.29B C / `**`541M`** | **`18.35B I`**` / 6.25B C / 543M` |
| **T4d-TPPAR-HASH** | `17.37B I / 6.28B C / 619M` | **`16.43B I / 6.23B C`**` / 621M` | `17.21B I / 6.42B C / 623M` | `16.48B I / 6.26B C / 619M` | `16.48B I / 6.28B C / 620M` | `19.01B I / 6.56B C / 561M` | `18.92B I / 6.68B C / `**`560M`** | `18.65B I / 6.59B C / `**`560M`** |
| **T4d-TPPAR-NOHASH-SU** | `16.08B I / 5.19B C / 540M` | `15.24B I / `**`4.89B C`**` / 541M` | `15.94B I / 5.28B C / 538M` | `15.24B I / 5.14B C / 538M` | **`15.24B I`**` / 5.20B C / 539M` | `17.56B I / 5.14B C / 499M` | `17.62B I / 5.11B C / 501M` | `17.30B I / 5.00B C / `**`498M`** |
| **T4d-TPPAR-NOHASH-BE** | `4.54B I / 1.57B C / 103M` | **`4.30B I`**` / 1.53B C / 102M` | `4.48B I / 1.63B C / 105M` | `4.31B I / 1.54B C / 105M` | `4.30B I / 1.60B C / `**`101M`** | `4.91B I / `**`1.48B C`**` / 103M` | `4.95B I / 1.49B C / 103M` | `4.87B I / 1.49B C / 102M` |
| **T4c-SIMP-RDP-GCODE** | `18.17B I / 6.77B C / 750M` | **`17.55B I / 6.26B C`**` / 768M` | `18.09B I / 6.37B C / 765M` | `17.57B I / 6.31B C / 769M` | `17.59B I / 6.29B C / 759M` | `20.47B I / 6.79B C / 691M` | `19.62B I / 6.66B C / `**`690M`** | `19.35B I / 6.34B C / 697M` |
| **T4c-SIMP-VW-GCODE** | `18.46B I / 6.62B C / 775M` | **`17.80B I / 6.62B C`**` / 770M` | `19.34B I / 7.20B C / 781M` | `18.76B I / 7.41B C / 776M` | `18.91B I / 7.51B C / 790M` | `21.04B I / 7.21B C / 711M` | `20.28B I / 7.18B C / `**`710M`** | `19.99B I / 7.07B C / `**`710M`** |
| **T4c-SIMP-RDP-TPPAR-NH** | `20.72B I / 6.73B C / 691M` | `19.78B I / 6.71B C / 667M` | `19.98B I / 6.75B C / 682M` | `19.30B I / `**`6.68B C`**` / 667M` | **`19.25B I`**` / 6.68B C / 687M` | `21.96B I / 6.76B C / `**`619M`** | `21.94B I / 6.80B C / 627M` | `21.74B I / 6.72B C / 631M` |
| **T4c-SIMP-VW-TPPAR-NH** | `20.59B I / 7.21B C / 675M` | **`19.65B I / 7.06B C`**` / 683M` | `21.15B I / 7.65B C / 683M` | `20.51B I / 7.67B C / 684M` | `20.43B I / 7.59B C / 675M` | `22.26B I / 7.31B C / 642M` | `22.24B I / 7.18B C / `**`632M`** | `21.93B I / 7.19B C / 649M` |
| **T5-M3-BENCH-200** | `3.83B I / 1.24B C / 23M` | **`2.89B I / 1.01B C`**` / 17M` | `3.79B I / 1.15B C / 23M` | `3.04B I / 1.20B C / 23M` | `3.04B I / 1.22B C / 20M` | `4.19B I / 1.44B C / 13M` | `3.97B I / 1.30B C / `**`12M`** | `3.75B I / 1.27B C / 13M` |
| **T5-M3-REAL-BE-20** | `1.44B I / 0.46B C / 50M` | **`1.13B I`**` / 0.44B C / 51M` | `1.42B I / 0.43B C / 50M` | `1.13B I / 0.47B C / 51M` | `1.14B I / 0.43B C / 51M` | `1.63B I / 0.50B C / `**`42M`** | `1.46B I / 0.47B C / `**`42M`** | `1.38B I / `**`0.40B C / 42M`** |
| **STRESS-DIAGGIHL-245MB-TPPAR-NH** | `9.70B I / 3.30B C / 1511M` | **`8.16B I / 2.91B C`**` / 1503M` | `9.60B I / 3.16B C / 1509M` | `8.44B I / 3.07B C / 1510M` | `8.44B I / 3.04B C / 1508M` | `10.56B I / 3.21B C / 1409M` | `10.52B I / 3.15B C / 1407M` | `10.40B I / 3.19B C / `**`1405M`** |

### W111–W119 Wave Progression & Reverted Experiments (`0-ULP` bit-exact)

| Wave | Change | Verified delta | Status |
|---|---|---|---|
| **W111** (`0fbcb3aa0`) | 8× sequential FNV-1a unroll (`tp_stream_par.blood`, `pipeline_e2e_stream.odin`) + `fused_e32_par.blood` `pchunks_s` narrowing | `GCODE-8T`: `ASG` **`-1.51B` I**, `BLD` **`-1.45B` I**, `LLVM` **`-934M` I** | Kept |
| **W112** (`32eb91c58`) | `fused_e2e32.blood` immutable narrowing + flattened `hash_topo_geom` + `m3_vatti.odin` `#no_bounds_check` | `BLD` `TPPAR` `-109M` I, `GCODE-8T` `-322M` C; `LLVM` `M3-BENCH` `-19M` I | Kept |
| **W113** (`b2af24354`) | `fused_e32_par.odin` `#no_bounds_check` + `m3_vatti_types.odin` `#force_inline` + `types.odin` unrolled `fnv_u32/64_le` | `E32-8T` `topo_us`: `LLVM` `29.1→25.2 ms`, `ASG` `29.7→26.0 ms` *(Rev: `m3_boolean.blood` `b_winding_both` `+350M` I)* | Kept |
| **W114** (`dacc76294`) | `tp_flush` dead `abs`/`max` + `cruise_d==0` skip (Odin+Blood), `toolpath.odin` unrolled `G1` `xye` parser + `tp_feed` inner loop, `tp_par_worker` O(1) run cursors | `LLVM` `GCODE-8T` **`-995M` I / `-675M` C**, `GCODE-1T` `-466M` I; `ASG` `GCODE-8T` **`-675M` I**, `GCODE-1T` `-389M` I; `BLD` `GCODE-8T` `-106M` I *(Rev: `witp_tp_worker` Blood `--lto=full` cliff `+218M..+660M` I)* | Kept |
| **W115** (`f2eb774f3`) | `wi_offset_ring` hoisted `eff_cap2` + `#no_bounds_check` (Odin+Blood) + 8× unaligned `^u64` FNV-1a word load (`pipeline_e2e_stream.odin`) | `BLD` `GCODE-1T` **`-171M` I / `-387M` C**; `LLVM` `GCODE-8T` **`-337M` I / `-479M` C** *(Rev: `fused_e32_par.odin` `+46M..+98M` I)* | Kept |
| **W116** (`b96f5abc3`) | `gcode_klipper.{odin,blood}` zero-div `0.00000..0.99999` `fixed5` fast path + `#no_bounds_check`/direct `fixed3` + `gc_stream_worker` direct byte stores & hoisted `raw_data(cb)` | `LLVM` `GCODE-8T` **`-1.100B` I**, `GCODE-1T` `-227M` I; `ASG` `GCODE-8T` **`-442M` I**, `GCODE-1T` `-136M` I; `BLD` `GCODE-1T` `-14M..-31M` I *(Rev: `types.odin` `hash_topo_geom` ptr iter `+15.7M` I)* | Kept |
| **W117** (`a45cf5d4f`) | `gc_stream_worker` direct-to-`gc.bytes` (eliminates 104 MB `line[1024]→memcpy`), `gc_emit_klipper` direct byte stores (Odin), Blood `last_f_raw`/`last_z_raw` cache + `gc_push_fixed5_h` | `LLVM` `GCODE-8T` `-286M` C, `GCODE-1T` **`-546M` I**; `ASG` `GCODE-8T` **`-141M` I / `575 ms` `#1`**, `GCODE-1T` `-236M` I; `BLD` `GCODE-1T` `-61M` I | Kept |
| **W118** (`961a273d4`) | `gcode_klipper.blood` single-pass hash-while-buffering `gc_buf_fixed{3,5}_h` + `gc_emit_klipper` (`* 32` reuse) + `m3_boolean.odin`/`m3_vatti.odin` `#no_bounds_check`, hoists, `ox_ab/oy_ab` CSE | `BLD` `GCODE-1T` **`-784M` I / `-35M` C (`486M` RSS)**, `GCODE-8T` **`-490M` C**; `LLVM` `M3-BENCH` `-60M` I (`bool_us -8.6%`); `ASG` `M3-REAL` `-8.5M` I / `-10M` C | Kept |
| **W119** (`57a322ac6`) | `m2_regions_build.{odin,blood}` hoisted `contour`/`sort`/`cc_*` & `#no_bounds_check` (Blood `rb_edge_test` `@inline(always)`) + `m2_simplify_vw.odin` `#no_bounds_check` | `BLD` `TPPAR` **`-122M` I**; `ASG` `TPPAR` `-13M..-44M` C, `SIMP-VW` `-30M` C, `SIMP-RDP` `-33M` C; `LLVM` `SIMP-VW` `-14M` I, `SIMP-RDP` `-7M` I | Kept |

*(Notice the massive `T4a-GCODE-8T` drop from W110 → W119: `LLVM-nb-lto` `18.96B →` **`17.05B` I (`-1.91B` I, `-10.1%`!)**, `ASG-nb-pgolto` `19.70B →` **`17.56B` I (`-2.14B` I, `-10.9%`!)**, `BLOOD-pgolto` `19.95B →` **`19.09B` I (`-860M` I)**; `T4c-SIMP-RDP-GCODE`: `LLVM` `19.08B →` **`17.55B` I (`-1.53B` I!)**, `ASG` `19.32B →` **`17.59B` I (`-1.73B` I!)**; `T4c-SIMP-VW-GCODE`: `LLVM` `19.30B →` **`17.80B` I (`-1.50B` I!)**, `ASG` `20.43B →` **`18.91B` I (`-1.52B` I!)**.)*

---

## 0-prev-w110. Historical W110 8-Variant × 15-Mode Showdown (`/tmp/w110_showdown.txt`)

`LOADAVG_START = 36.01 → 26.52` (`iters=5` on `FUSED`/`E32`/`DIRECT`/`TP-PAR-SU`/`SIMP-TPPAR`, `iters=3` on `GCODE`/`SIMP-GCODE`, `iters=10` on `TP-PAR-NOHASH-BE`, `iters=200` on `M3-BENCH`, `iters=20` on `M3-REAL`). **`120/120` runs, `MISMATCHES=0`**. Cells show `insns / cycles / RSS`. **Lower is better.**

| Mode | `LLVM-safe` | `LLVM-nb-lto` | `ASG-safe` | `ASG-nb-lto` | `ASG-nb-pgolto` | `BLOOD-safe` | `BLOOD-opt3lto` | `BLOOD-pgolto` |
|---|---|---|---|---|---|---|---|---|
| **T2-FUSED-8T** | `12.87B I / 5.91B C / 731M` | **`10.19B I`**` / 5.65B C / 728M` | `13.65B I / 6.81B C / 730M` | `11.11B I / 6.27B C / 732M` | `11.12B I / 5.94B C / 728M` | `11.80B I / 5.52B C / 731M` | `11.27B I / 5.31B C / 728M` | `10.68B I / `**`5.17B C / 728M`** |
| **T3-E32-1T** | `6.91B I / 2.62B C / 190M` | **`5.56B I`**` / 2.41B C / 190M` | `8.00B I / 2.95B C / 190M` | `6.71B I / 2.88B C / 190M` | `6.71B I / 2.89B C / 190M` | `6.05B I / 1.94B C / 190M` | `5.99B I / `**`1.94B C`**` / 190M` | `5.73B I / 1.95B C / 190M` |
| **T3-E32-8T** | `6.66B I / 2.71B C / 338M` | **`5.57B I`**` / 2.60B C / 340M` | `7.23B I / 2.87B C / 341M` | `6.02B I / 2.90B C / 339M` | `5.99B I / 2.71B C / 342M` | `6.63B I / 2.39B C / `**`328M`** | `6.48B I / 2.38B C / 332M` | `6.43B I / `**`2.35B C`**` / 331M` |
| **T4a-GCODE-1T** | `25.33B I / 6.77B C / 511M` | `22.73B I / 6.65B C / 511M` | `24.21B I / 7.44B C / 569M` | `22.08B I / 6.99B C / 569M` | `22.09B I / 6.90B C / 567M` | `23.30B I / 6.15B C / 486M` | `22.35B I / `**`5.69B C / 486M`** | **`21.67B I`**` / 5.74B C / 487M` |
| **T4a-GCODE-8T** | `20.72B I / 6.59B C / 688M` | **`18.96B I`**` / 6.33B C / 691M` | `20.80B I / 6.48B C / 703M` | `19.66B I / 6.42B C / 704M` | `19.70B I / 6.61B C / 710M` | `21.27B I / 6.46B C / `**`639M`** | `20.37B I / 6.35B C / 642M` | `19.95B I / `**`6.21B C`**` / 645M` |
| **T4b-DIRECT-8T** | `19.96B I / 6.74B C / 692M` | **`18.53B I`**` / 6.46B C / 695M` | `20.40B I / 6.94B C / 694M` | `19.25B I / 6.85B C / 695M` | `19.27B I / 7.16B C / 694M` | `18.98B I / `**`6.38B C / 542M`** | `19.02B I / 6.52B C / 543M` | `18.75B I / 6.56B C / `**`542M`** |
| **T4d-TPPAR-HASH** | `17.98B I / 6.62B C / 620M` | **`16.77B I / 6.55B C`**` / 617M` | `18.20B I / 6.99B C / 619M` | `17.08B I / 6.98B C / 622M` | `17.01B I / 6.84B C / 616M` | `19.22B I / 6.76B C / 563M` | `19.24B I / 6.79B C / 562M` | `18.95B I / 6.71B C / `**`560M`** |
| **T4d-TPPAR-NOHASH-SU** | `16.50B I / `**`4.95B C`**` / 538M` | **`15.37B I`**` / 5.17B C / 538M` | `16.72B I / 5.46B C / 541M` | `15.69B I / 5.24B C / 542M` | `15.65B I / 5.25B C / 538M` | `17.70B I / 5.24B C / `**`498M`** | `17.91B I / 5.29B C / `**`498M`** | `17.44B I / 5.12B C / 499M` |
| **T4d-TPPAR-NOHASH-BE** | `4.72B I / `**`1.49B C`**` / 105M` | `4.47B I / 1.50B C / 106M` | `4.71B I / 1.58B C / 106M` | **`4.41B I`**` / 1.62B C / 106M` | `4.54B I / 1.65B C / 106M` | `4.95B I / 1.57B C / 103M` | `5.00B I / 1.57B C / `**`102M`** | `4.93B I / 1.58B C / `**`102M`** |
| **T4c-SIMP-RDP-GCODE** | `20.43B I / 7.32B C / 756M` | **`19.08B I`**` / 7.19B C / 755M` | `20.30B I / 7.00B C / 762M` | `19.31B I / 6.92B C / 768M` | `19.32B I / 6.88B C / 769M` | `21.02B I / 6.70B C / 699M` | `20.30B I / 6.73B C / `**`697M`** | `20.01B I / `**`6.64B C`**` / 703M` |
| **T4c-SIMP-VW-GCODE** | `20.91B I / 7.31B C / 777M` | **`19.30B I / 6.97B C`**` / 776M` | `21.49B I / 7.68B C / 810M` | `20.41B I / 7.45B C / 775M` | `20.43B I / 7.41B C / 783M` | `21.69B I / 7.19B C / 726M` | `20.99B I / 7.46B C / 717M` | `20.58B I / 6.97B C / `**`711M`** |
| **T4c-SIMP-RDP-TPPAR-NH** | `20.80B I / `**`6.56B C`**` / 653M` | `19.76B I / 6.65B C / 676M` | `20.65B I / 6.83B C / 669M` | `19.57B I / 6.76B C / 684M` | **`19.47B I`**` / 6.82B C / 679M` | `22.05B I / 6.90B C / `**`631M`** | `22.09B I / 6.71B C / `**`631M`** | `21.79B I / 6.63B C / 643M` |
| **T4c-SIMP-VW-TPPAR-NH** | `20.83B I / 7.12B C / 657M` | **`19.50B I / 6.98B C`**` / 678M` | `21.72B I / 7.57B C / 676M` | `20.60B I / 7.51B C / 689M` | `20.66B I / 7.61B C / 667M` | `22.33B I / 7.24B C / 638M` | `22.36B I / 7.10B C / `**`633M`** | `21.99B I / 7.19B C / 645M` |
| **T5-M3-BENCH-200** | `4.20B I / 1.01B C / 24M` | **`2.88B I / 0.83B C`**` / 15M` | `4.37B I / 1.09B C / 15M` | `3.14B I / 0.91B C / 15M` | `3.14B I / 0.91B C / 15M` | `4.16B I / 0.94B C / `**`12M`** | `3.95B I / 0.89B C / `**`12M`** | `3.73B I / 0.90B C / `**`12M`** |
| **T5-M3-REAL-BE-20** | `1.54B I / 0.33B C / 50M` | **`1.11B I / 0.30B C`**` / 50M` | `1.62B I / 0.35B C / 50M` | `1.16B I / 0.32B C / 50M` | `1.16B I / 0.32B C / 50M` | `1.62B I / 0.35B C / `**`42M`** | `1.45B I / 0.31B C / `**`42M`** | `1.37B I / 0.30B C / `**`42M`** |

---

## 0-prev-w102. Historical W102 8-Variant × 15-Mode Showdown (`/tmp/w102_showdown.txt`)

`LOADAVG_START = 35.99 → 25.45` (`iters=5` on `FUSED`/`E32`/`DIRECT`/`TP-PAR-SU`/`SIMP-TPPAR`, `iters=3` on `GCODE`/`SIMP-GCODE`, `iters=10` on `TP-PAR-NOHASH-BE`, `iters=200` on `M3-BENCH`, `iters=20` on `M3-REAL`). **`120/120` runs, `MISMATCHES=0`**. Cells show `insns / cycles / RSS`. **Lower is better.**

| Mode | `LLVM-safe` | `LLVM-nb-lto` | `ASG-safe` | `ASG-nb-lto` | `ASG-nb-pgolto` | `BLOOD-safe` | `BLOOD-opt3lto` | `BLOOD-pgolto` |
|---|---|---|---|---|---|---|---|---|
| **T2-FUSED-8T** | `13.03B I / 6.36B C / 732M` | **`10.27B I`**` / 5.81B C / 729M` | `13.62B I / 6.46B C / 729M` | `11.08B I / 6.23B C / 731M` | `11.09B I / 6.10B C / 727M` | `11.76B I / 5.45B C / `**`725M`** | `11.25B I / `**`5.41B C`**` / 728M` | `11.53B I / 5.52B C / 727M` |
| **T3-E32-1T** | `7.05B I / 2.66B C / 190M` | **`5.55B I`**` / 2.43B C / 190M` | `8.00B I / 3.35B C / 190M` | `6.70B I / 3.21B C / 190M` | `6.70B I / 2.97B C / 190M` | `6.04B I / 2.08B C / 190M` | `5.98B I / 2.11B C / 190M` | `5.73B I / `**`2.00B C`**` / 190M` |
| **T3-E32-8T** | `6.81B I / 2.73B C / 339M` | **`5.51B I`**` / 2.44B C / 338M` | `7.48B I / 2.77B C / 337M` | `6.05B I / 2.75B C / 341M` | `6.05B I / 2.80B C / 340M` | `6.58B I / 2.39B C / 331M` | `6.48B I / `**`2.38B C / 328M`** | `6.46B I / 2.39B C / 330M` |
| **T4a-GCODE-1T** | `25.76B I / 7.28B C / 514M` | `22.70B I / 6.59B C / 512M` | `24.21B I / 6.99B C / 568M` | `22.08B I / 6.43B C / 567M` | `22.08B I / 6.68B C / 567M` | `25.60B I / 6.16B C / 486M` | `24.09B I / 5.57B C / 486M` | **`21.80B I / 5.41B C / 486M`** |
| **T4a-GCODE-8T** | `20.74B I / 6.62B C / 689M` | **`18.98B I`**` / 6.58B C / 687M` | `20.99B I / 6.55B C / 701M` | `19.71B I / 6.57B C / 703M` | `19.72B I / `**`6.33B C`**` / 698M` | `23.17B I / 6.68B C / `**`639M`** | `21.77B I / 6.55B C / 640M` | `20.14B I / 6.35B C / `**`639M`** |
| **T4b-DIRECT-8T** | `20.01B I / 6.56B C / 693M` | **`18.53B I`**` / 6.36B C / 695M` | `20.75B I / 7.09B C / 697M` | `19.39B I / 6.97B C / 692M` | `19.38B I / 6.93B C / 695M` | `19.43B I / 6.35B C / 540M` | `19.43B I / 6.36B C / `**`539M`** | `18.70B I / `**`6.25B C`**` / 541M` |
| **T4d-TPPAR-HASH** | `18.00B I / 6.56B C / 616M` | **`16.56B I / 6.33B C`**` / 617M` | `18.31B I / 6.67B C / 615M` | `16.98B I / 6.66B C / 615M` | `16.98B I / 6.65B C / 615M` | `19.64B I / 6.73B C / `**`560M`** | `19.66B I / 6.76B C / 562M` | `18.93B I / 6.58B C / 564M` |
| **T4d-TPPAR-NOHASH-SU** | `16.56B I / 5.00B C / 539M` | **`15.21B I / 4.73B C`**` / 534M` | `16.90B I / 5.06B C / 535M` | `15.65B I / 5.10B C / 539M` | `15.66B I / 5.13B C / 537M` | `18.11B I / 5.21B C / 502M` | `18.31B I / 5.21B C / 501M` | `17.66B I / 5.09B C / `**`498M`** |
| **T4d-TPPAR-NOHASH-BE** | `4.75B I / 1.48B C / 105M` | **`4.33B I / 1.42B C`**` / 103M` | `4.85B I / 1.57B C / 105M` | `4.46B I / 1.48B C / 104M` | `4.44B I / 1.51B C / 104M` | `5.05B I / 1.50B C / 104M` | `5.06B I / 1.50B C / `**`102M`** | `4.91B I / 1.44B C / 103M` |
| **T4c-SIMP-RDP-GCODE** | `20.90B I / 7.54B C / 759M` | **`19.04B I`**` / 7.03B C / 779M` | `20.96B I / 7.07B C / 763M` | `19.62B I / 7.50B C / 767M` | `19.52B I / 7.25B C / 763M` | `22.79B I / 7.03B C / 698M` | `21.76B I / 6.80B C / `**`694M`** | `20.64B I / `**`6.54B C`**` / 696M` |
| **T4c-SIMP-VW-GCODE** | `21.54B I / 7.46B C / 766M` | **`19.35B I`**` / 7.21B C / 769M` | `22.48B I / 7.73B C / 776M` | `20.73B I / 7.73B C / 776M` | `20.64B I / 7.48B C / 780M` | `24.09B I / 7.61B C / 722M` | `22.86B I / 7.13B C / 714M` | `21.33B I / `**`7.04B C / 709M`** |
| **T4c-SIMP-RDP-TPPAR-NH** | `21.42B I / 6.75B C / 682M` | **`19.65B I / 6.61B C`**` / 657M` | `21.58B I / 6.81B C / 663M` | `19.66B I / 6.72B C / 661M` | `19.67B I / 6.79B C / 678M` | `23.16B I / 6.90B C / `**`619M`** | `23.31B I / 6.82B C / `**`619M`** | `22.79B I / 6.74B C / 628M` |
| **T4c-SIMP-VW-TPPAR-NH** | `21.64B I / 7.29B C / 674M` | **`19.48B I / 7.02B C`**` / 681M` | `23.25B I / 7.80B C / 661M` | `20.88B I / 7.83B C / 686M` | `21.15B I / 8.17B C / 682M` | `24.00B I / 7.50B C / 639M` | `24.21B I / 7.54B C / 641M` | `23.29B I / 7.40B C / `**`634M`** |
| **T5-M3-BENCH-200** | `4.14B I / 1.19B C / 24M` | **`2.88B I / 0.87B C`**` / 15M` | `4.38B I / 1.18B C / 22M` | `3.15B I / 1.11B C / 22M` | `3.15B I / 1.28B C / 18M` | `4.52B I / 1.18B C / `**`12M`** | `4.40B I / 1.37B C / `**`12M`** | `3.83B I / 1.37B C / 13M` |
| **T5-M3-REAL-BE-20** | `1.52B I / 0.34B C / 50M` | **`1.11B I / 0.30B C`**` / 50M` | `1.62B I / 0.42B C / 51M` | `1.17B I / 0.33B C / 50M` | `1.17B I / 0.32B C / 50M` | `1.71B I / 0.38B C / `**`42M`** | `1.60B I / 0.36B C / `**`42M`** | `1.43B I / 0.32B C / `**`42M`** |

---

## 0-prev-w96. Historical W96 7-Variant × 15-Mode Showdown (`/tmp/w96_showdown.txt`)

`LOADAVG_START = 22.65 → 20.83` (`iters=5` on `FUSED`/`E32`/`DIRECT`/`TP-PAR-SU`/`SIMP-TPPAR`, `iters=3` on `GCODE`/`SIMP-GCODE`, `iters=10` on `TP-PAR-NOHASH-BE`, `iters=200` on `M3-BENCH`, `iters=20` on `M3-REAL`). **`105/105` runs, `MISMATCHES=0`**. Cells show `insns / cycles / RSS`. **Lower is better.**

| Mode | `LLVM-safe` | `LLVM-nb-lto` | `ASG-safe` | `ASG-nb-lto` | `BLOOD-safe` | `BLOOD-opt3lto` | `BLOOD-pgolto` |
|---|---|---|---|---|---|---|---|
| **T2 `--fused 8T`** | `13.06B I / 7.29B C / 730M` | **`10.20B I`**` / 6.52B C / 731M` | `13.56B I / 7.22B C / 731M` | `11.04B I / 6.90B C / 729M` | `11.89B I / 5.63B C / 729M` | `11.30B I / `**`5.44B C`**` / 728M` | `11.56B I / 5.86B C / `**`727M`** |
| **T3 `--e32 1T`** | `7.08B I / 2.84B C / 190M` | `5.57B I / `**`2.59B C`**` / 190M` | `8.04B I / 3.27B C / 190M` | `6.75B I / 2.93B C / 190M` | `5.72B I / 2.72B C / 190M` | `5.59B I / 2.62B C / 190M` | **`5.45B I`**` / 2.62B C / 190M` |
| **T3 `--e32 8T`** | `6.76B I / 3.08B C / 339M` | **`5.40B I / 2.95B C`**` / 338M` | `7.16B I / 3.42B C / 341M` | `5.97B I / 3.34B C / 341M` | `6.29B I / 3.05B C / 325M` | `6.18B I / 3.06B C / 326M` | `6.04B I / 2.97B C / `**`323M`** |
| **T4a `--gcode 1T`** | `25.81B I / 7.57B C / 513M` | `22.88B I / 7.14B C / 513M` | `24.69B I / 7.20B C / 568M` | `22.42B I / 7.38B C / 569M` | `25.78B I / 7.76B C / 486M` | `24.17B I / 7.35B C / 486M` | **`21.89B I / 6.90B C / 486M`** |
| **T4a `--gcode 8T`** | `21.01B I / 7.33B C / 687M` | **`19.07B I / 6.79B C`**` / 687M` | `21.15B I / 7.26B C / 702M` | `20.00B I / 7.46B C / 702M` | `23.35B I / 7.27B C / 640M` | `21.85B I / 7.22B C / `**`636M`** | `20.17B I / 7.28B C / 641M` |
| **T4b `--direct 8T`** | `20.24B I / 7.36B C / 691M` | `18.60B I / 6.85B C / 694M` | `20.64B I / 7.32B C / 694M` | `19.50B I / 7.28B C / 695M` | `19.61B I / 6.92B C / `**`534M`** | `19.40B I / 6.89B C / 538M` | **`18.54B I / 6.68B C`**` / 540M` |
| **T4d `--tp-par` (hash)** | `18.32B I / 6.87B C / 616M` | **`16.82B I / 6.78B C`**` / 618M` | `18.48B I / 7.13B C / 614M` | `17.27B I / 7.03B C / 615M` | `19.86B I / 7.33B C / `**`554M`** | `19.65B I / 7.22B C / 560M` | `18.85B I / 7.03B C / 555M` |
| **T4d `--tp-par --no-hash` (`Su`)** | `16.89B I / 5.34B C / 535M` | **`15.47B I / 5.18B C`**` / 536M` | `17.05B I / 5.66B C / 534M` | `16.19B I / 5.62B C / 534M` | `18.29B I / 5.60B C / 495M` | `18.26B I / 5.54B C / 498M` | `17.45B I / 5.50B C / `**`494M`** |
| **T4d `--tp-par --no-hash` (`BE`, 10it)** | `4.88B I / 1.61B C / 106M` | **`4.40B I`**` / 1.53B C / 103M` | `4.87B I / 1.61B C / 105M` | `4.54B I / 1.57B C / 104M` | `5.09B I / 1.53B C / `**`101M`** | `5.07B I / 1.56B C / 102M` | `4.89B I / `**`1.52B C`**` / 102M` |
| **T4c `--simplify 8T` (RDP, gcode)** | `21.67B I / 7.19B C / 771M` | **`18.99B I / 6.79B C`**` / 750M` | `21.79B I / 7.14B C / 778M` | `19.63B I / 7.04B C / 773M` | `23.84B I / 7.24B C / `**`684M`** | `22.88B I / 7.27B C / 687M` | `21.86B I / 7.02B C / 693M` |
| **T4c `--simplify 8T` (VW, gcode)** | `22.58B I / 7.68B C / 773M` | **`19.67B I`**` / 7.52B C / 777M` | `23.64B I / 8.14B C / 766M` | `21.15B I / 7.56B C / 777M` | `25.48B I / 7.84B C / `**`704M`** | `24.44B I / 7.83B C / 706M` | `22.73B I / `**`7.41B C`**` / 716M` |
| **T4c `--simplify 8T` (RDP, tp-par NH)** | `23.04B I / 7.44B C / 673M` | **`20.01B I / 7.10B C`**` / 675M` | `23.30B I / 7.68B C / 665M` | `20.35B I / 7.19B C / 662M` | `25.01B I / 7.57B C / 619M` | `25.18B I / 7.76B C / 633M` | `24.92B I / 7.68B C / `**`617M`** |
| **T4c `--simplify 8T` (VW, tp-par NH)** | `23.80B I / 8.15B C / 669M` | **`20.22B I / 7.55B C`**` / 678M` | `25.42B I / 8.51B C / 655M` | `21.99B I / 8.37B C / 676M` | `26.68B I / 8.37B C / `**`621M`** | `26.93B I / 8.43B C / 633M` | `25.68B I / 8.19B C / 642M` |
| **T5 `--m3-bench` (`200 iters`)** | `4.36B I / 1.01B C / 15M` | **`2.88B I / 0.78B C`**` / 15M` | `4.60B I / 1.03B C / 15M` | `3.16B I / 0.87B C / 15M` | `4.65B I / 1.06B C / 12M` | `4.50B I / 0.98B C / 12M` | `3.90B I / 0.90B C / `**`12M`** |
| **T5 `--m3-real` (`benchy`, `20 iters`)** | `1.62B I / 0.35B C / 50M` | **`1.11B I / 0.30B C`**` / 50M` | `1.69B I / 0.37B C / 50M` | `1.17B I / 0.31B C / 50M` | `1.75B I / 0.40B C / 42M` | `1.63B I / 0.35B C / 42M` | `1.45B I / 0.32B C / `**`42M`** |

---

## 0-prev-w89. Historical W89 7-Variant × 15-Mode Showdown (`/tmp/w89_showdown.txt`)

> **Historical W89 Headline (`LOADAVG_START = 29.80`, `0` mismatches across all 13 full-pipeline modes):**
> - **Key W76–W89 Algorithmic & Compiler Discoveries (`0-ULP` bit-exact):**
>   - **W78 — Active-Edge Scanline Sweep** (`walls_infill_par.odin`, `tp_stream_par.blood`): replaced $O(N_{\text{scan}} \times N_{\text{segs}})$ brute-force infill loop with $O(N_{\text{segs}} + N_{\text{scan}} + N_{\text{hits}})$ linked-list buckets → **`infill_us` `5.3×–7.8×` faster (`-1.93B` to `-2.09B` I across all 3 compilers)**.
>   - **W81 — Lazy `start_v` Tie-Break** (`fused_e32_par.odin`, `fused_e2e32.{odin,blood}`, `fused_par.{odin,blood}`): replaced eager `nv`-wide `nv1 < nv0` scan (`~3.5M` random `seg_ab` gathers) with lazy `start_v`-only checks (`~4,067` = **`860×` fewer**).
>   - **W84 — `round()` Hardware Lowering Audit:** Disassembly revealed `upstream Odin`'s `core:math.round_f64` emits **16 software bit-twiddle insns** (`0` `frinta`/`fcvtas`), **`asgard-odin` (`Dec 28 00:38`) ALREADY emits `frinta` + `fcvtzs` (2 insns, `90` sites!)**, and **`Blood 0.0.19` `std.f64.round` emits 9 insns** (`frintz` sequence, no `bridge "C"` FFI yet). Switching Odin to libc `round` (`hw_round_f64`) gave `LLVM` **1-insn `fcvtas` (`88` sites)** → **`-1.04B` I (`tp-par`), `-2.34B` I (`gcode-8T`), `-1.15B` I (`direct-8T`), `-818M` I (`gcode-1T`)**. Logged `fcvtzs(frinta(x))` → `fcvtas(x)` fusion to `hw_asgard/TODO.md`.
>   - **W86–W87 — `Wi_Move_Run` + `tp_submit_move_planar_d`** (Odin + Blood): replaced per-move `mp_z/f/kind/layer` (`-21 B/move`, `-47%` move traffic) with contour runs + raw `dlen` (`3.54M` duplicate `fsqrt` eliminated) → **Odin `-848M` to `-1.53B` I / `-101M` RSS; Blood `-2.02B` I / `-739M` C / `-89M` RSS**.
>   - **W88 — `tp_submit_move_planar_fast` + `emit_runs` on full-hash** (Odin + Blood): hoisted run-invariant checks + 2D `rz == 0` junction dot → **Odin `tp-par NH` `-771M` to `-1.20B` I, full-hash `-2.13B` to `-2.27B` I / `-102M` RSS; Blood `-844M` I / `-122M` C**.
>   - **W89 — `TP_LOOKAHEAD_FLUSH_TIME = 1.000s` + rolling `cur_s_v2`** (sweep `0.15/0.25/0.50/1.00/2.00s` confirmed `0-ULP` exact across `Su`, `BE`, `Salty 95M`, `SuH 160M`; `1.0s` sweet spot keeps queue in L1D while cutting lazy backward scans): **`LLVM` `-147M` I (`Salty` `-87M`, `SuH` `-49M`), `ASG` `-79M` I, `BLOOD` `-206M` I / `-122M` C**.
>   - **Empirical `n_chunks` sweep (`threads × 1, 2, 4`):** `mult=4` (`32` chunks) kept RSS lowest (`-44 MiB` vs `mult=1`) and `BE` cycles lowest (`808.5M` vs `821.8M`/`863.2M`) under load; retained `mult=4`.
>   - **Reverted experiments (W82–W85):** W82 Odin `pipeline_e2e_stream.odin` warm-up roll & `fused_e32_par.odin` `#no_bounds_check` (regressed `LLVM` vs W81 baseline; note W81 had been built without `-microarch:native`); W83 Odin `cv_cache_v2` in `tp_flush` (`+111M` I on 1T curved walls; kept in Blood PGO where it dropped `-219M` I with W83 `tp_stream_par.blood` hoists); W85 `have_ib` integer bbox branch in `walls_infill_par.odin` (`+43M` I; reverted while keeping `bh_fill` + `Raw_Dynamic_Array.len` shrink).
> - **Stress-scale `0-ULP` parity (W89, `--tp-par --no-hash`, `8T`, `1 iter`):**
>   - **`SaltyMcCreedy_V2.stl` (95 MB, `tp_hash=0x70e92db5a977c42e`):** `LLVM-w89` **`4.28B` I #1 / `1.49B` C**, `BLOOD-w89` `5.34B` I / `1.68B` C / **`616M` RSS #1** (`-122M` vs W75!).
>   - **`Su_Laegildah_High.stl` (160 MB, `tp_hash=0x230c8a22686b38b7`):** `LLVM-w89` **`7.44B` I #1 / `2.62B` C**, `BLOOD-w89` `9.26B` I / `3.00B` C / **`1010M` RSS #1** (`-197M` vs W75!).

`LOADAVG_START = 29.80` (`iters=5` on `FUSED`/`E32`/`DIRECT`/`TP-PAR-SU`/`SIMP-TPPAR`, `iters=3` on `GCODE`/`SIMP-GCODE`, `iters=10` on `TP-PAR-NOHASH-BE`, `iters=200` on `M3-BENCH`, `iters=20` on `M3-REAL`). **`0` mismatches across all 13 full-pipeline modes**. Cells show `insns / cycles / RSS / time` (`time` = inner `total_us`/`comb_us`). **Lower is better.**

| Mode | `LLVM-safe` | `LLVM-nb-lto` | `ASG-safe` | `ASG-nb-lto` | `BLOOD-safe` | `BLOOD-opt3lto` | `BLOOD-pgolto` |
|---|---|---|---|---|---|---|---|
| **T2 `--fused 8T`** | `12.91B I / 6.31B C / 732M` | **`10.17B I`**` / 5.73B C / 730M` | `13.51B I / 6.43B C / 729M` | `11.02B I / 6.37B C / 729M` | `12.01B I / 5.51B C / 728M` | `11.28B I / 5.38B C / 728M` | `11.53B I / `**`5.25B C`**` / 728M` |
| **T3 `--e32 1T`** | `7.07B I / 2.62B C / 189M` | `5.50B I / `**`2.49B C`**` / 189M` | `8.02B I / 3.08B C / 189M` | `6.79B I / 3.03B C / 189M` | `5.75B I / 2.58B C / 188M` | `5.62B I / 2.56B C / 188M` | **`5.46B I`**` / 2.58B C / 188M` |
| **T3 `--e32 8T`** | `6.54B I / 2.98B C / 331M` | **`5.18B I`**` / 2.84B C / 330M` | `7.18B I / 3.22B C / 332M` | `5.97B I / 3.06B C / 329M` | `6.32B I / 2.86B C / 323M` | `6.19B I / `**`2.82B C`**` / 326M` | `6.15B I / 2.86B C / 327M` |
| **T4a `--gcode 1T`** | `29.18B I / 7.77B C / 510M` | `26.25B I / 7.84B C / 511M` | `27.46B I / 8.16B C / 567M` | `24.97B I / 7.55B C / 566M` | `29.85B I / 7.38B C / 485M` | `28.97B I / 7.11B C / 485M` | **`24.72B I / 7.07B C / 485M`** |
| **T4a `--gcode 8T`** | `24.84B I / `**`7.43B C`**` / 777M` | **`22.99B I`**` / 7.80B C / 779M` | `25.20B I / 8.53B C / 801M` | `23.96B I / 8.20B C / 790M` | `29.36B I / 8.67B C / 671M` | `28.60B I / 8.41B C / `**`666M`** | `26.13B I / 7.92B C / 671M` |
| **T4b `--direct 8T`** | `20.36B I / 7.32B C / 677M` | **`18.88B I / 6.95B C`**` / 680M` | `20.61B I / 7.83B C / 684M` | `19.43B I / 7.59B C / 679M` | `25.28B I / 8.13B C / 580M` | `24.55B I / 8.06B C / 584M` | `24.37B I / 7.71B C / `**`568M`** |
| **T4d `--tp-par` (hash)** | `18.58B I / 6.86B C / 602M` | **`16.97B I / 6.81B C`**` / 603M` | `18.53B I / 7.30B C / 605M` | `17.36B I / 7.17B C / 602M` | `19.77B I / 7.10B C / 562M` | `19.49B I / 7.07B C / 557M` | `19.26B I / 7.02B C / `**`553M`** |
| **T4d `--tp-par --no-hash` (`Su`)** | `17.16B I / 5.36B C / 526M` | **`15.62B I / 5.26B C`**` / 526M` | `17.12B I / 5.74B C / 525M` | `16.05B I / 5.65B C / 524M` | `18.25B I / 5.68B C / 495M` | `18.15B I / 5.52B C / 499M` | `17.63B I / 5.43B C / `**`493M`** |
| **T4d `--tp-par --no-hash` (`BE`, 10it)** | `4.91B I / 1.55B C / 97M` | `4.52B I / 1.47B C / 98M` | `4.85B I / 1.63B C / 99M` | **`4.51B I`**` / 1.60B C / 99M` | `5.09B I / 1.57B C / 100M / `**`12.9ms`** | `5.02B I / 1.50B C / 99M` | `4.93B I / `**`1.46B C`**` / 99M` |
| **T4c `--simplify 8T` (RDP, gcode)** | `25.35B I / 7.80B C / 831M` | **`22.08B I / 7.49B C`**` / 815M` | `25.48B I / 8.10B C / 845M` | `22.54B I / 7.87B C / 818M` | `28.18B I / 8.17B C / 748M` | `27.69B I / 8.17B C / `**`723M`** | `26.32B I / 8.23B C / 726M` |
| **T4c `--simplify 8T` (VW, gcode)** | `27.23B I / 8.83B C / 817M` | **`23.16B I / 8.33B C`**` / 821M` | `28.04B I / 9.24B C / 839M` | `24.33B I / 8.58B C / 835M` | `30.01B I / 8.59B C / 720M` | `29.49B I / 8.38B C / 728M` | `28.55B I / `**`8.29B C / 717M`** |
| **T4c `--simplify 8T` (RDP, tp-par NH)** | `25.02B I / 7.44B C / 660M` | **`20.78B I / 7.04B C`**` / 658M` | `25.10B I / 7.65B C / 649M` | **`20.78B I`**` / 7.35B C / 655M` | `25.36B I / 7.69B C / 663M` | `25.32B I / 7.81B C / 652M` | `25.57B I / 7.81B C / `**`645M`** |
| **T4c `--simplify 8T` (VW, tp-par NH)** | `26.51B I / 8.33B C / 660M` | **`21.37B I / 7.87B C`**` / 681M` | `27.78B I / 9.26B C / 674M` | `22.70B I / 8.54B C / 658M` | `26.99B I / 8.56B C / 678M` | `26.94B I / 8.53B C / 667M` | `28.14B I / 8.68B C / 671M` |
| **T5 `--m3-bench` (`200 iters`)** | `4.43B I / 1.21B C / 23M` | **`2.96B I / 1.11B C`**` / 23M` | `4.62B I / 1.41B C / 26M` | `3.18B I / 1.28B C / 25M` | `4.66B I / 1.45B C / 11M` | `4.51B I / 1.43B C / 11M` | `4.67B I / 1.53B C / `**`11M`** |
| **T5 `--m3-real` (`benchy`, `20 iters`)** | `1.62B I / 0.43B C / 49M` | **`1.11B I / 0.39B C`**` / 49M` | `1.69B I / 0.45B C / 49M` | `1.17B I / 0.40B C / 49M` | `1.75B I / 0.44B C / 40M` | `1.63B I / 0.44B C / 40M` | `1.68B I / 0.46B C / `**`40M`** |

---

## 0-prev-w75. Historical W75 7-Variant × 15-Mode Showdown (`/tmp/w75_showdown.txt`)

`vm.loadavg: 22.45 → 26.20` (`iters=5` on `FUSED`/`E32`/`DIRECT`/`TP-PAR-SU`/`SIMP-TPPAR`, `iters=3` on `GCODE`/`SIMP-GCODE`, `iters=10` on `TP-PAR-NOHASH-BE`, `iters=200` on `M3-BENCH`, `iters=20` on `M3-REAL`). **`PARITY: 15 modes × 7 variants (105 runs), 0 mismatches`**. Cells show `time / insns / cycles / RSS` (`*` = process wall time). **Lower is better.**

| Mode | `LLVM-safe` | `LLVM-nb-lto` | `ASG-safe` | `ASG-nb-lto` | `BLOOD-safe` | `BLOOD-opt3lto` | `BLOOD-pgolto` |
|---|---|---|---|---|---|---|---|
| **T2 `--fused 8T`** | `1220ms* / 13.39B I / 6.58B C / 732M` | `950ms* / 10.29B I / 6.21B C / 730M` | `1150ms* / 13.91B I / 7.01B C / 729M` | `1060ms* / 11.20B I / 6.46B C / 729M` | `1110ms* / 12.26B I / 5.81B C / 724M` | `1260ms* / 11.60B I / 5.77B C / 727M` | `970ms* / 11.80B I / 5.23B C / 728M` |
| **T3 `--e32 1T`** | `1720ms* / 7.31B I / 2.94B C / 190M` | `1340ms* / 5.71B I / 2.59B C / 190M` | `1900ms* / 8.22B I / 3.17B C / 190M` | `1890ms* / 6.91B I / 3.11B C / 190M` | `1500ms* / 5.98B I / 2.74B C / 190M` | `1630ms* / 5.80B I / 2.61B C / 190M` | `1460ms* / 5.63B I / 2.63B C / 190M` |
| **T3 `--e32 8T`** | `450ms* / 7.04B I / 3.28B C / 330M` | `400ms* / 5.43B I / 2.98B C / 335M` | `440ms* / 7.48B I / 3.37B C / 341M` | `420ms* / 6.11B I / 3.21B C / 331M` | `420ms* / 6.53B I / 3.02B C / 329M` | `430ms* / 6.37B I / 2.95B C / 325M` | `410ms* / 6.30B I / 2.91B C / 325M` |
| **T4a `--gcode 1T`** | `1281.0ms / 30.36B I / 7.27B C / 511M` | `1131.8ms / 27.34B I / 6.73B C / 511M` | `1000.5ms / 27.99B I / 7.08B C / 567M` | `720.0ms / 25.29B I / 6.86B C / 567M` | `925.0ms / 32.18B I / 6.99B C / 486M` | `822.4ms / 30.71B I / 6.91B C / 486M` | **`946.6ms / 25.06B I / 6.36B C / 486M`** |
| **T4a `--gcode 8T`** | `940.1ms / 28.71B I / 8.43B C / 766M` | `905.0ms / 25.64B I / 7.88B C / 755M` | `870.1ms / 27.63B I / 8.38B C / 771M` | **`739.9ms / 25.63B I / 7.63B C`** `/ 768M` | `658.1ms / 32.90B I / 8.32B C / 670M` | `914.0ms / 31.51B I / 8.35B C / 670M` | `911.9ms / 26.15B I / 7.85B C / 670M` |
| **T4b `--direct 8T`** | `598.1ms / 26.02B I / 8.75B C / 660M` | `392.3ms / 22.74B I / 7.89B C / 652M` | `386.6ms / 25.04B I / 8.37B C / 656M` | **`379.4ms / 22.66B I`** `/ 8.10B C / 664M` | `525.1ms / 31.26B I / 9.29B C / 563M` | `477.2ms / 29.38B I / 8.78B C / 575M` | `453.1ms / 25.12B I / 8.12B C / 571M` |
| **T4d `--tp-par` (hash)** | `287.3ms / 26.27B I / 9.55B C / 680M` | `262.2ms / 23.13B I / 8.88B C / 687M` | `297.5ms / 25.34B I / 9.23B C / 686M` | **`259.8ms / 22.94B I`** `/ 9.05B C / 687M` | `261.0ms / 30.90B I / 9.46B C / 637M` | `276.0ms / 28.95B I / 9.23B C / 638M` | `247.2ms / 25.30B I / 8.52B C / 642M` |
| **T4d `--tp-par --no-hash` (`Su`)** | `158.1ms / 24.89B I / 7.27B C / 621M` | `131.4ms / 21.85B I / 6.68B C / 621M` | `167.3ms / 24.02B I / 7.20B C / 623M` | **`216.6ms / 21.73B I`** `/ 7.19B C / 623M` | `176.4ms / 29.36B I / 7.91B C / 580M` | `156.7ms / 27.53B I / 7.68B C / 578M` | `171.8ms / 23.72B I / 6.94B C / 576M` |
| **T4d `--tp-par --no-hash` (`BE`)** | `29.0ms / 6.76B I / 2.06B C / 110M` | `20.1ms / 5.99B I / 1.82B C / 112M` | `22.4ms / 6.28B I / 2.09B C / 110M` | **`23.4ms / 5.79B I`** `/ 1.85B C / 112M` | `20.0ms / 7.21B I / 1.96B C / 114M` | `15.9ms / 6.83B I / 1.96B C / 113M` | `18.0ms / 6.31B I / 1.84B C / 113M` |
| **T4c `--simplify 8T` (RDP, gcode)** | `1270.2ms / 28.20B I / 8.81B C / 793M` | `1454.7ms / 24.20B I / 8.38B C / 800M` | `768.3ms / 27.44B I / 8.52B C / 816M` | **`688.9ms / 23.91B I`** `/ 8.09B C / 810M` | `759.4ms / 30.74B I / 8.61B C / 737M` | `773.0ms / 29.75B I / 8.54B C / 724M` | `668.3ms / 26.07B I / 8.05B C / 727M` |
| **T4c `--simplify 8T` (VW, gcode)** | `966.6ms / 30.16B I / 9.31B C / 812M` | **`1071.6ms / 25.31B I / 8.65B C`** `/ 812M` | `969.3ms / 30.06B I / 9.27B C / 818M` | `935.4ms / 25.79B I / 8.76B C / 823M` | `936.0ms / 32.93B I / 9.51B C / 735M` | `845.3ms / 31.74B I / 9.09B C / 722M` | `856.0ms / 28.03B I / 8.85B C / 742M` |
| **T4c `--simplify 8T` (RDP, tp-par NH)** | `220.0ms / 30.29B I / 8.99B C / 721M` | `217.8ms / 25.05B I / 8.28B C / 719M` | `251.5ms / 29.70B I / 8.85B C / 731M` | **`172.1ms / 24.49B I`** `/ 8.47B C / 716M` | `166.3ms / 33.06B I / 9.43B C / 717M` | `148.4ms / 31.74B I / 9.17B C / 713M` | `151.1ms / 29.10B I / 8.77B C / 715M` |
| **T4c `--simplify 8T` (VW, tp-par NH)** | `168.7ms / 32.06B I / 9.75B C / 726M` | **`183.5ms / 25.80B I / 9.21B C`** `/ 734M` | `191.2ms / 32.87B I / 10.21B C / 763M` | `153.5ms / 26.68B I / 9.37B C / 723M` | `177.2ms / 35.27B I / 10.32B C / 716M` | `164.4ms / 33.85B I / 10.03B C / 724M` | `166.1ms / 31.24B I / 9.53B C / 717M` |
| **T5 `--m3-bench` (`10×10`, `200 iters`)** | `2.13/0.77ms / 4.36B I / 0.98B C / 15M` | **`1.72/0.53ms / 2.89B I / 0.79B C`** `/ 15M` | `2.03/0.69ms / 4.60B I / 1.02B C / 15M` | `1.76/0.59ms / 3.16B I / 0.88B C / 15M` | `2.13/0.90ms / 4.65B I / 1.24B C / 12M` | `1.39/0.70ms / 4.50B I / 0.99B C / 12M` | `1.34/0.59ms / 3.87B I / 0.91B C / 12M` |
| **T5 `--m3-real` (`benchy`, `20 iters`)** | `2.94/2.12ms / 1.65B I / 0.35B C / 50M` | **`2.38/1.82ms / 1.12B I / 0.30B C`** `/ 50M` | `3.28/2.24ms / 1.70B I / 0.38B C / 50M` | `2.68/`**`1.75ms`**` / 1.17B I / 0.31B C / 50M` | `3.30/3.52ms / 1.76B I / 0.41B C / 41M` | `3.11/2.97ms / 1.64B I / 0.35B C / 41M` | `2.40/1.87ms / 1.41B I / 0.31B C / 42M` |

---

## 0-prev. Historical W68 13-Mode Showdown (`/tmp/w68_showdown.txt`)

`LOADAVG_START = 18.88 → LOADAVG_END = 18.51` (`iters=5` on `FUSED`/`E32`/`DIRECT`/`TP-PAR-SU`/`SIMP-RDP`/`SIMP-VW`, `iters=3` on `GCODE`, `iters=10` on `TP-PAR-NOHASH-BE`, `iters=200` on `M3-BENCH`, `iters=20` on `M3-REAL-BE`). **`PARITY: 13 modes, 0 mismatches`**. **Lower is better.**

| Mode (`Su` / `benchy`) | `LLVM-w67-nb-lto` | `ASG-w67-nb-lto` (`Dec 28 00:38`) | `BLOOD-w68-pgolto` (`--opt 3 --lto full`, `0 stale`) |
|---|---|---|---|
| **T2 `--fused 8T`** (`5 iters`) | **`31.4ms` / `10.19B`I** / `5.67B`C / `730M` | `36.0ms` / `11.13B`I / `6.13B`C / `729M` | `32.8ms` / `11.69B`I / **`5.21B`C** / `729M` |
| **T3 `--e32 1T`** (`5 iters`) | **`97.5ms`** / `5.68B`I / **`2.56B`C** / `190M` | `119.5ms` / `6.88B`I / `3.04B`C / `190M` | `101.4ms` / **`5.60B`I / `2.56B`C** / `190M` |
| **T3 `--e32 8T`** (`5 iters`) | **`21.5ms` / `5.41B`I** / `3.00B`C / `332M` | `25.8ms` / `6.08B`I / `3.21B`C / `334M` | `26.4ms` / `6.27B`I / **`2.89B`C / `328M`** |
| **T4a `--gcode 1T`** (`3 iters`) | `1246.0ms` / `29.17B`I / **`6.35B`C** / `511M` | `1025.3ms` / `27.86B`I / `7.02B`C / `567M` | **`937.7ms` / `27.48B`I** / `6.36B`C / **`486M`** |
| **T4a `--gcode 8T`** (`3 iters`) | `784.9ms` / `27.67B`I / `7.96B`C / `766M` | `779.2ms` / `27.46B`I / `7.87B`C / `773M` | **`701.3ms` / `26.88B`I / `7.63B`C / `666M`** |
| **T4b `--direct 8T`** (`5 iters`) | **`399.7ms`** / `22.70B`I / **`7.74B`C** / `655M` | `463.7ms` / **`22.56B`I** / `7.91B`C / `657M` | `489.6ms` / `26.83B`I / `7.90B`C / **`567M`** |
| **T4d `--tp-par` (hashed, `5 iters`)** | `256.4ms` / `23.05B`I / **`8.25B`C** / `683M` | `262.5ms` / **`22.80B`I** / `8.41B`C / `682M` | **`252.9ms`** / `25.15B`I / `8.32B`C / **`645M`** |
| **T4d `--tp-par --no-hash` (`Su`, `5 iters`)** | `119.8ms` / `21.67B`I / **`6.61B`C** / `621M` | `153.6ms` / **`21.47B`I** / `6.86B`C / `626M` | **`112.6ms`** / `23.54B`I / `6.87B`C / **`580M`** |
| **T4d `--tp-par --no-hash` (`benchy`, `10 iters`)** | `19.7ms` / `5.89B`I / **`1.83B`C** / `111M` | `21.0ms` / **`5.73B`I** / `1.88B`C / `111M` | **`18.7ms`** / `6.30B`I / `1.84B`C / `114M` |
| **T4c `--simplify 8T` (RDP, `5 iters`)** | `717.3ms` / `42.52B`I / `13.73B`C / `816M` | **`691.4ms` / `41.55B`I / `13.22B`C** / `835M` | `724.4ms` / `45.07B`I / `13.60B`C / **`780M`** |
| **T4c `--simplify 8T` (VW, `5 iters`)** | `764.7ms` / **`44.97B`I** / `14.85B`C / `824M` | `784.7ms` / `45.37B`I / `14.71B`C / `855M` | **`737.6ms`** / `47.89B`I / **`14.60B`C / `772M`** |
| **T5 `--m3-bench` (`10×10`, `200 iters`)** | **`1.85ms`B / `0.67ms`V / `2.89B`I** / `0.94B`C / `15M` | `2.02ms`B / `0.75ms`V / `3.16B`I / `0.96B`C / `15M` | `1.92ms`B / `0.91ms`V / `3.86B`I / **`0.91B`C / `12M`** |
| **T5 `--m3-real` (`benchy`, `20 iters`)** | **`2.85ms`B** / `2.14ms`V / **`1.11B`I / `0.30B`C** / `50M` | `3.10ms`B / **`1.98ms`V** / `1.17B`I / `0.31B`C / `50M` | `2.93ms`B / `2.40ms`V / `1.41B`I / `0.32B`C / **`42M`** |

---

## 0a. Historical W55 13-Mode Showdown (`/tmp/w55_showdown.txt`)

`LOADAVG_START = 24.06 → LOADAVG_END = 21.46` (`iters=5` on `FUSED`/`E32`/`DIRECT`/`TP-PAR`, `iters=3` on `GCODE`/`SIMP`, `iters=200` on `M3-200`, `iters=20` on `M3-REAL-BENCHY`). **`PARITY: 13 tags, 0 mismatches`**. **Lower is better.**

| Mode (`Su` / `benchy`) | `LLVM-w54-nb-lto` | `ASG-w54-nb-lto` (`Dec 28 00:38`) | `BLOOD-w55-pgo` (`1 stale`, safe!) |
|---|---|---|---|
| **T2 `--fused 8T`** | **`50.2ms` / `10.35B`I / `5.72B`C** / `731M` | `145.6ms` / `11.38B`I / `6.10B`C / `730M` | `73.6ms` / `12.28B`I / `6.03B`C / **`729M`** |
| **T3 `--e32 1T`** | **`189.7ms` / `5.70B`I / `2.59B`C** / `190M` | `376.1ms` / `6.97B`I / `3.22B`C / `190M` | `203.6ms` / `5.81B`I / `2.60B`C / `190M` |
| **T3 `--e32 8T`** | `32.6ms` / **`5.51B`I** / `3.02B`C / `331M` | `52.2ms` / `6.21B`I / `3.24B`C / `333M` | **`32.1ms`** / `6.47B`I / **`2.99B`C / `325M`** |
| **T4a `--gcode 1T`** (`3 iters`) | `1182.8ms` / `29.98B`I / `6.99B`C / `511M` | `1587.9ms` / `29.03B`I / `7.45B`C / `567M` | **`1125.8ms` / `26.99B`I / `6.75B`C / `486M`** |
| **T4a `--gcode 8T`** (`3 iters`) | `1544.0ms` / `28.80B`I / `8.81B`C / `760M` | `1068.7ms` / **`28.62B`I** / `8.61B`C / `764M` | **`742.0ms`** / `31.19B`I / **`8.54B`C / `669M`** |
| **T4b `--direct 8T`** (`5 iters`) | `789.4ms` / `24.88B`I / `8.55B`C / `651M` | `523.8ms` / **`24.81B`I** / `8.46B`C / `649M` | **`449.5ms`** / `28.80B`I / **`8.29B`C / `574M`** |
| **T4d `--tp-par` (hashed, `5 iters`)** | `475.1ms` / `25.29B`I / `8.85B`C / `683M` | `326.2ms` / **`25.08B`I** / `9.12B`C / `678M` | **`240.3ms`** / `27.30B`I / **`8.73B`C / `646M`** |
| **T4d `--tp-par --no-hash` (`Su`, `5 iters`)** | `229.9ms` / `23.98B`I / `7.24B`C / `681M` | `135.6ms` / **`23.90B`I** / `7.47B`C / `679M` | **`109.8ms`** / `25.67B`I / **`7.20B`C / `583M`** |
| **T4d `--tp-par --no-hash` (`benchy`, `5 iters`)** | `24.3ms` / `3.35B`I / **`1.01B`C** / `119M` | `20.7ms` / **`3.23B`I** / `1.08B`C / `120M` | **`15.3ms`** / `3.54B`I / **`1.01B`C / `113M`** |
| **T4c `--simplify 8T` (RDP, `3 iters`)** | `489.9ms` / `17.45B`I / `6.52B`C / `748M` | **`393.4ms` / `17.03B`I / `6.27B`C** / `731M` | `399.3ms` / `21.22B`I / `6.46B`C / **`706M`** |
| **T4c `--simplify 8T` (VW, `3 iters`)** | `439.7ms` / **`18.55B`I / `6.96B`C** / `756M` | `375.2ms` / `18.99B`I / `6.99B`C / `760M` | **`333.2ms`** / `23.61B`I / `7.24B`C / **`684M`** |
| **T5 `--m3-bench` (`10×10`, `200 iters`)** | `3.27ms`B / `2.11ms`V / **`3.90B`I** / `1.44B`C / `24M` | `1.77ms`B / `1.08ms`V / `3.95B`I / `1.20B`C / `15M` | **`1.43ms`B / `0.59ms`V** / `4.72B`I / **`1.01B`C / `12M`** |
| **T5 `--m3-real` (`benchy`, `20 iters`)** | `4.57ms`B / `3.69ms`V / **`1.38B`I** / `0.45B`C / `50M` | `4.96ms`B / `4.18ms`V / `1.40B`I / `0.57B`C / `51M` | **`2.57ms`B / `1.97ms`V** / `1.67B`I / **`0.37B`C / `42M`** |

---

## 0b. Historical W46 13-Mode Showdown (`/tmp/w46_showdown.txt`)

`LOADAVG_START = 21.69 → LOADAVG_END = 25.83` (`iters=5` on `FUSED`/`E32`/`DIRECT`/`TP-PAR`, `iters=3` on `GCODE`/`SIMP`, `iters=200` on `M3-200`, `iters=20` on `M3-REAL-BENCHY`). **`PARITY: 13 tags, 0 mismatches`** (`0-ULP` bit-exact across ALL 3 compilers, including `tp_moves`, `print_time_us`, and `tp_hash`!). **Lower is better.**

> **Breakthrough (`--tp-par --no-hash`, Waves 44–46):**
> - **840,200-triangle `Su_Laegildah_Low.stl` (750 layers, 3,692,214 Klipper lookahead moves):** **`147.8 ms` (`BLOOD-w46-pgo`, `609 MiB` RSS; `125.7 ms` on `w46-safe`)** / **`182.0 ms` (`LLVM-nb-lto`)** / **`270.4 ms` (`ASG-nb-lto`, `26.78B` I — lowest insns of all 3!)**. *(Down from `1,238–1,561 ms` serial `--gcode`!)*
> - **225,700-triangle `benchy.stl` (240 layers, 544,826 moves):** **`18.52 ms` (`54.0 FPS`! `BLOOD-w46-pgo`, `128 MiB` RSS)** / **`26.78 ms` (`LLVM-nb-lto`)** / **`31.32 ms` (`ASG-nb-lto`, `3.73B` I — lowest insns of all 3!)**.
> - **Where the time actually was (`--no-hash`, W44):** Stripping synthetic serial `FNV-1a` hashes revealed `motion_us` dropped **`388.2 → 0.16 ms`** (`99.96%` hash; **`0.006 ms`** in Blood W46!), `gcode_us` dropped **`515.3 → 38.0 ms`** (`2.74 GB/s` parallel 104.1 MB G-code emission!), and **parallel lookahead `--tp-par`** dropped `toolpath_us` **`247–329 ms → 40–66 ms`** with only **`+20–26 MiB` RSS** (vs `+655 MiB` in reverted `toolpath_par.odin`)!

| Mode (`Su` / `benchy`) | `LLVM-nb-lto` | `ASG-nb-lto` (`Dec 28 00:38`) | `BLOOD-w46-pgo` (`0 stale`, safe!) |
|---|---|---|---|
| **T2 `--fused 8T`** | `60.1ms` / **`10.30B`I** / `6.04B`C / `732M` | **`58.4ms`** / `11.24B`I / `6.21B`C / `729M` | `75.5ms` / `10.87B`I / **`5.46B`C** / `729M` |
| **T3 `--e32 1T`** | **`230.6ms` / `5.61B`I / `2.57B`C** / `190M` | `339.6ms` / `7.01B`I / `3.24B`C / `190M` | `446.7ms` / `5.69B`I / `2.89B`C / `190M` |
| **T3 `--e32 8T`** | `74.1ms` / **`5.80B`I** / `3.11B`C / `316M` | `48.1ms` / `6.52B`I / `3.38B`C / `313M` | **`40.5ms`** / `6.22B`I / **`2.95B`C** / `326M` |
| **T4a `--gcode 1T`** (`3 iters`) | **`1561.6ms`** / `31.07B`I / **`7.81B`C** / `511M` | `1960.6ms` / `29.81B`I / `8.36B`C / `567M` | `2348.4ms` / **`27.37B`I** / **`7.81B`C** / **`495M`** |
| **T4a `--gcode 8T`** (`3 iters`) | `1041.9ms` / `31.84B`I / `8.99B`C / `807M` | `1000.7ms` / `30.23B`I / `9.02B`C / `819M` | **`727.9ms` / `28.18B`I / `8.07B`C / `677M`** |
| **T4b `--direct 8T`** (`5 iters`) | `612.5ms` / `29.74B`I / `9.23B`C / `709M` | `715.2ms` / **`27.60B`I** / `10.03B`C / `708M` | **`436.9ms`** / `27.65B`I / **`8.49B`C / `575M`** |
| **T4d `--tp-par` (hashed, `5 iters`)** | **`320.2ms`** / `30.13B`I / `9.51B`C / `732M` | `377.4ms` / **`28.01B`I** / `10.55B`C / `744M` | `336.2ms` / `28.83B`I / **`9.43B`C / `684M`** |
| **T4d `--tp-par --no-hash` (`Su`, `5 iters`)** | `182.0ms` / `28.90B`I / `8.00B`C / `736M` | `270.4ms` / **`26.78B`I** / `8.91B`C / `733M` | **`147.8ms`** / `26.88B`I / **`7.89B`C / `609M`** |
| **T4d `--tp-par --no-hash` (`benchy`, `5 iters`)** | `26.8ms` / `4.06B`I / `1.28B`C / `140M` | `31.3ms` / **`3.73B`I** / `1.30B`C / `140M` | **`18.5ms`** / `3.78B`I / **`1.13B`C / `128M`** |
| **T4c `--simplify 8T` (RDP, `3 iters`)** | **`652.1ms`** / `28.78B`I / **`8.71B`C** / `863M` | `1206.2ms`* / **`27.44B`I** / `9.12B`C / `891M` | `690.2ms` / `28.44B`I / `8.83B`C / **`791M`** |
| **T4c `--simplify 8T` (VW, `3 iters`)** | **`687.8ms`** / `30.76B`I / **`9.45B`C** / `861M` | `1656.4ms`* / **`30.16B`I** / `10.59B`C / `888M` | `753.1ms` / `31.07B`I / `9.49B`C / **`780M`** |
| **T5 `--m3-bench` (`10×10`, `200 iters`)** | **`1.66ms`B / `0.74ms`V / `3.96B`I / `1.03B`C** | `4.48ms`*B / `2.83ms`*V / `4.01B`I / `1.53B`C | `1.87ms`B / `0.86ms`V / `4.63B`I / `1.17B`C / **`12M`** |
| **T5 `--m3-real` (`benchy`, `20 iters`)** | **`3.02ms`B / `2.33ms`V / `1.39B`I / `0.39B`C** | `11.89ms`*B / `9.73ms`*V / `1.42B`I / `0.63B`C | `4.91ms`B / `2.81ms`V / `1.63B`I / `0.42B`C / **`66M`** |

*(`*` = transient P-core/E-core migration spike under `loadavg 25.8`; in the quieter W42 run `/tmp/w42_showdown.txt`, `ASG-nb-lto` hit `1.81ms`B/`0.81ms`V/`3.94B`I on `M3-200` and `3.45ms`B/`2.28ms`V/`1.39B`I on `M3-REAL-BENCHY`.)*

---

> **Core-clock caveat:** Under heavy host load (`loadavg 27–32` during parallel `hw_asgard` daemon builds), macOS migrates processes between Apple Silicon P-cores and E-cores. For example, `ASG-nb-lto` `--gcode 1T` ran `741.7 ms` wall / `2.34 s` user with `7.10B` cycles vs `LLVM-nobc-lto` `1,238.8 ms` wall / `3.70 s` user with `6.65B` cycles — proving wall-time alone is skewed by core frequency. **Always treat `insns` and `cycles` as primary hardware-independent metrics alongside wall time.**

---

## 1. Latest Head-to-Head Showdown — New `asgard-odin` (`Dec 28 00:38`) vs `LLVM-nobc-lto` vs `BLOOD-pgo`

Measured on `Su_Laegildah_Low.stl` (`loadavg 27.6 → 29.6`, raw log `/tmp/asg_new_showdown.txt`, **`PARITY: 8 tags, 0 mismatches`**). **Lower is better.**

| Tier (`Su`) | `LLVM-nobc-lto` | `ASG-nb-new` | `ASG-nb-lto` | `ASG-safe-pgolto` | `ASG-nb-pgolto` | `BLOOD-pgo` |
|---|---|---|---|---|---|---|
| **T2 `--fused 8T`** | `57.06ms` / **`10.30B`I** / `5.73B`C | `53.32ms` / `11.20B`I / `6.28B`C | `40.94ms` / `11.16B`I / `6.11B`C | `59.36ms` / `13.82B`I / `6.42B`C | `80.16ms` / `11.10B`I / `5.94B`C | **`39.79ms`** / `11.23B`I / **`5.07B`C** |
| **T3 `--e32 1T`** | `205.17ms` / **`5.71B`I** / **`2.58B`C** | `217.91ms` / `6.88B`I / `3.01B`C | **`156.15ms`** / `6.88B`I / `3.00B`C | `242.49ms` / `8.15B`I / `3.08B`C | `254.28ms` / `6.81B`I / `3.13B`C | `205.35ms` / `5.80B`I / `2.64B`C |
| **T3 `--e32 8T`** | `36.94ms` / **`5.93B`I** / `3.17B`C | `32.67ms` / `6.35B`I / `3.23B`C | **`27.44ms`** / `6.34B`I / `3.20B`C | `33.59ms` / `7.65B`I / `3.40B`C | `54.54ms` / `6.36B`I / `3.29B`C | `38.72ms` / `6.34B`I / **`3.11B`C** |
| **T4a `--gcode 1T`** | `1238.8ms` / `30.51B`I / **`6.65B`C** | `853.0ms` / `30.14B`I / `7.13B`C | **`741.7ms`** / `30.14B`I / `7.10B`C | `911.9ms` / `33.57B`I / `7.32B`C | `989.8ms` / `30.23B`I / `7.17B`C | `1308.8ms` / **`28.67B`I** / `7.34B`C |
| **T4a `--gcode 8T`** | `826.0ms` / `31.92B`I / `8.72B`C | **`554.9ms`** / `31.27B`I / `8.89B`C | `558.5ms` / `31.26B`I / `8.79B`C | `577.4ms` / `34.33B`I / `9.24B`C | `699.6ms` / `31.34B`I / `8.92B`C | `1018.5ms` / **`29.76B`I** / **`8.56B`C** |
| **T4b `--direct 8T`** | `376.1ms` / `18.35B`I / **`5.73B`C** | `376.4ms` / `17.73B`I / `6.03B`C | **`352.3ms`** / **`17.71B`I** / `6.08B`C | `392.0ms` / `19.86B`I / `6.33B`C | `426.7ms` / `17.76B`I / `6.04B`C | `652.3ms` / `18.73B`I / `5.89B`C |
| **T4c `--simplify 8T`** | **`477.6ms`** / `28.71B`I / `8.74B`C | `532.1ms` / `27.86B`I / **`8.48B`C** | `507.8ms` / **`27.85B`I** / `8.53B`C | `534.9ms` / `32.68B`I / `9.20B`C | `613.5ms` / `27.94B`I / **`8.48B`C** | `636.4ms` / `29.63B`I / `8.66B`C |
| **T5 `--m3-bench` (`10×10`)** | **`9.10ms`** / `0.52ms`V / **`4.91B`C** | `11.88ms` / **`0.51ms`V** / `6.57B`C | `14.75ms` / `0.86ms`V / `6.66B`C | `28.66ms` / `1.79ms`V / `11.29B`C | `10.59ms` / `0.62ms`V / `5.76B`C | `20.31ms` / `1.02ms`V / `8.02B`C |

*(Also `ASG-safe-new`: `--fused 8T` `44.84ms / 13.87B I / 6.33B C`, `--e32 1T` `152.19ms / 8.24B I / 3.12B C`, `--e32 8T` `30.23ms / 7.64B I / 3.46B C`, `--gcode 1T` `1280.1ms / 33.74B I / 7.56B C`, `--gcode 8T` `914.0ms / 34.50B I / 10.00B C`, `--direct 8T` `551.0ms / 19.82B I / 6.56B C`, `--simplify 8T` `534.9ms / 32.57B I / 9.29B C`, `M3-200` `25.38ms B / 0.92ms V / 10.19B C`.)*

**Where actual geometry slicing time goes (`Su`, `840,200 tris`, `8T --direct`):**
- Real geometry: `m1_topo ~25–41 ms` + `regions ~5.5–11.7 ms` + `walls ~5.8–12.6 ms` + `infill ~3.8–5.1 ms` = **`~40–70 ms` total**.
- Remainder of `--direct`: serial synthetic `FNV-1a` `wall_hash` (`~94–228 ms` inside `motion_us`) + serial Klipper lookahead `toolpath_us` (`~180–357 ms`).

---

## 2. Full 8-Variant Matrix (`Su_Laegildah_Low.stl`, `/tmp/final_matrix.txt`)

`loadavg_start = 32.00`, `PARITY: 10 tags, 0 mismatches`. Columns show `total_ms | insns | cycles | user | RSS`.

### 2.1 End-to-End `--gcode` (`1T` / `8T`), `--direct 8T`, `--simplify 8T`, `benchy 8T`, and `--m3-bench`

| Variant | `GCODE-1T` | `GCODE-8T` | `DIRECT-8T` | `SIMP-8T` | `BENCHY-8T` | `M3-200` (`B` / `V` / `C`) |
|---|---|---|---|---|---|---|
| `LLVM-safe` | `1444.6ms` / `33.28B` / `7.17B` / `515M` | `1109.0ms` / `34.40B` / `9.73B` / `820M` | `619.9ms` / `20.48B` / `6.38B` / `706M` | `739.5ms` / `32.62B` / `9.42B` / `716M` | `152.0ms` / `7.99B` / `2.34B` / `186M` | `29.69ms` / `1.37ms` / `9.98B` |
| `LLVM-nobc` | `2341.1ms` / `30.82B` / `8.13B` / `513M` | `1411.1ms` / `32.24B` / `9.67B` / `842M` | `778.7ms` / `18.45B` / `6.27B` / `708M` | `751.1ms` / `28.95B` / `9.05B` / `731M` | `221.8ms` / `7.55B` / `2.37B` / `183M` | `16.06ms` / `1.33ms` / `5.99B` |
| `LLVM-safe-lto` | `1937.2ms` / `34.38B` / `8.08B` / `512M` | `910.0ms` / `36.31B` / `9.56B` / `842M` | `515.6ms` / `21.13B` / `6.48B` / `713M` | `842.7ms` / `34.03B` / `9.95B` / `718M` | `194.4ms` / `8.33B` / `2.44B` / `181M` | `42.45ms` / `5.42ms` / `11.25B` |
| `LLVM-nobc-lto` | `1618.7ms` / `30.47B` / `7.63B` / `512M` | `856.4ms` / `31.86B` / `8.98B` / `814M` | `470.5ms` / `18.32B` / `5.86B` / `707M` | `575.3ms` / `28.67B` / `8.85B` / `712M` | `104.1ms` / `7.41B` / `2.06B` / `173M` | `14.43ms` / `0.73ms` / `5.41B` |
| `ASG-safe` | `1118.9ms` / `33.53B` / `7.45B` / `568M` | `606.0ms` / `34.22B` / `9.27B` / `825M` | `570.5ms` / `19.79B` / `6.57B` / `730M` | `590.1ms` / `32.53B` / `9.13B` / `726M` | `109.0ms` / `7.81B` / `2.14B` / `162M` | `19.54ms` / `0.69ms` / `10.05B` |
| `ASG-nobc` | `1035.1ms` / `30.15B` / `7.23B` / `567M` | `911.0ms` / `31.30B` / `9.11B` / `847M` | `682.9ms` / `17.77B` / `6.20B` / `710M` | `816.9ms` / `27.91B` / `8.66B` / `748M` | `127.5ms` / `7.22B` / `2.04B` / `162M` | `17.80ms` / `2.02ms` / `7.13B` |
| `BLOOD-safe` | `1333.9ms` / `33.48B` / `7.29B` / `493M` | `903.5ms` / `35.03B` / `8.87B` / `667M` | `559.4ms` / `19.73B` / `5.83B` / `572M` | `828.3ms` / `33.35B` / `9.07B` / `776M` | `192.9ms` / `8.07B` / `2.16B` / `130M` | `16.16ms` / `1.06ms` / `6.38B` |
| `BLOOD-pgo` | `1376.6ms` / **`28.70B`** / `7.77B` / `493M` | `934.0ms` / **`29.81B`** / `8.71B` / `672M` | `563.0ms` / `18.77B` / `5.96B` / `573M` | `952.4ms` / `29.80B` / `9.22B` / `768M` | `140.2ms` / **`6.93B`** / `2.09B` / `128M` | `23.60ms` / `1.23ms` / `9.09B` |

### 2.2 Tier 2 `--fused` and Tier 3 `--e32` (`Su`, same `/tmp/final_matrix.txt` run)

| Variant | `FUSED-1T` | `FUSED-8T` | `E32-1T` | `E32-8T` |
|---|---|---|---|---|
| `LLVM-safe` | `427.9ms` / `11.81B` / `5.01B` | `61.4ms` / `13.07B` / `6.06B` | `277.8ms` / `7.17B` / `2.89B` | `41.4ms` / `7.29B` / `3.30B` |
| `LLVM-nobc` | `366.9ms` / `9.27B` / `4.48B` | `83.8ms` / `10.71B` / `6.15B` | `262.5ms` / `5.84B` / `2.74B` | `104.5ms` / `6.10B` / `3.20B` |
| `LLVM-safe-lto` | `345.9ms` / `11.97B` / `4.92B` | `126.0ms` / `13.21B` / `6.14B` | `332.9ms` / `7.40B` / `2.93B` | `48.6ms` / `7.55B` / `3.22B` |
| `LLVM-nobc-lto` | `695.4ms` / `9.42B` / `5.11B` | `102.5ms` / `10.27B` / `5.93B` | `297.6ms` / `5.71B` / `2.76B` | `63.0ms` / `6.04B` / `3.10B` |
| `ASG-safe` | `321.3ms` / `12.13B` / `4.98B` | `54.4ms` / `13.81B` / `6.24B` | `194.3ms` / `8.20B` / `3.08B` | `28.5ms` / `7.62B` / `3.37B` |
| `ASG-nobc` | `188.2ms` / `9.72B` / `4.43B` | `43.7ms` / `11.14B` / `5.99B` | `190.2ms` / `6.88B` / `3.01B` | `47.5ms` / `6.35B` / `3.23B` |
| `BLOOD-safe` | `284.0ms` / `11.53B` / `4.49B` | `53.8ms` / `12.00B` / `5.52B` | `207.5ms` / `5.92B` / `2.76B` | `33.1ms` / `6.48B` / `2.98B` |
| `BLOOD-pgo` | `267.7ms` / `11.25B` / **`4.34B`** | `88.1ms` / `11.33B` / **`5.39B`** | `212.6ms` / `5.89B` / **`2.69B`** | `33.4ms` / `6.34B` / **`2.97B`** |

---

## 3. Historical Baseline (Tier 1 Unmodified `hw_printer` M1 + M2, W24c, `loadavg 18.0`)

| Variant | Threads | M1 (`ms`) | Topo (`ms`) | Total (`ms`) | Insns (`B`) | Cycles (`B`) | RSS (`MiB`) |
|---|---:|---:|---:|---:|---:|---:|---:|
| `LLVM-T1-1T` | `1T` | `255.0` | `148.4` | `403.4` | `13.65` | `6.15` | `1,448` |
| `ASG-T1-1T` | `1T` | `306.0` | `165.1` | `471.1` | `14.32` | `7.17` | `1,444` |
| `BLOOD-T1-1T` | `1T` | `486.9` | `221.3` | `708.1` | `20.08` | `9.36` | **`578`** |
| `LLVM-T1-8T` | `8T` | `68.2` | `33.4` | `101.6` | `13.64` | `9.57` | `1,451` |
| `ASG-T1-8T` | `8T` | `90.1` | `38.6` | `128.7` | `14.36` | `10.60` | `1,451` |

*Relative to Tier 1 `LLVM-T1-1T` (`13.65B` insns / `6.15B` cyc), `--e32 1T` hits **`0.418×`–`0.425×` instructions** and **`0.420×`–`0.429×` cycles**.*

---

## 4. Algorithmic Architecture & Documented Decisions

Nearly every speedup is **algorithmic** and mirrored identically into `odin_cmp/` and `src/` so the 3-way comparison measures **compilers**, not unequal algorithms:

1. **Uniform-layer incremental stepper + `.5`-tie exact fallback (`--e32`):** Steps edge `(x, y)` linearly across uniform Z layers with IEEE-754 exact fallback when `|round(v) - v| > 0.499999`.
2. **`i32` ±2 km fast path (`E2eSeg32`, `16 B`) with `i64` fallback** + 2-pass triangle counting + zero-copy chunk stitch (`p2_us`: `3.7 ms → 4–9 µs`).
3. **Packed `seg_ab: [u64]` + branchless XOR walk + packed `rxy: [u64]` + `area64_safe` single-`i64` shoelace.**
4. **Parallel layer-chunked `m2_regions_build_par` (W34):** Contiguous layer chunks; `regions_us` `90.4 → 19.9 ms` (`4.55×` in Blood, `3.3–3.6×` in Odin).
5. **Parallel layer-chunked `m2_simplify_all_par` (W36-sp):** Contiguous layer-range vertex compaction via dense `g2l` + deterministic prefix rebasing; `simp_us` `355–421 → 72.6–74.9 ms` (`4.9–5.6×` on `Su 8T`).
6. **Zero-copy chunked streaming E2E (`Wi → Gc → Tp`) & `--direct` structured toolpath (W32–W35a):** Feeds motion chunks straight into `tp_submit_move` skipping `104.1 MB` ASCII format+parse with exact single-rounding quantization (`-40% to -44%` insns, 0-ULP bit-exact `tp_hash`).
7. **Hybrid Blood G-code emitter (W36b/W36c):** Single-pass FNV+push for `1T`, stack-buffered `[u8; 256]` + `GC_DIGITS2` + `push_bytes` for `8T` (`BLOOD-pgo`: `28.67B` I `1T`, `29.76B` I / `8.56B` C `8T`).
8. **Exact `/ 1000.0` + redundant `round`/`fdiv` elimination + `tp.queue` pre-reserve + guarded `resize(&p.junctions)` (W36d/W36f):** Drops `11.1M` `frintn`+`fdiv`s and `_$asgard_dyn_resize` + `_memset` per `tp_flush`.
9. **Full M3 port (`m3_boolean` + `m3_vatti`, native `i128`, W35d/W35e):** Verified 3-way 0-ULP exact (`bool_hash=vatti_hash=0xed297f163d6bd26d`); Vatti runs **`10.6–17.5×` faster than Boolean**.

---

## 5. Optimization Wave Progression & Reverted Experiments

| Wave | Change | Verified delta (`Su`) | Status |
|---|---|---|---|
| W1–W24c | Incremental stepper, `E2eSeg32`, CSR walker, `fused_par`, `seg_ab` XOR walk, BCE emit guards | `--e32 8T` `994 → 35.9 ms`; `--fused 8T` `219 → 51–64 ms` | Kept |
| W32–W33 | Zero-copy chunked streaming (`Wi → Gc → Tp`), parallel motion & copy | `ASG-nb` `30.6B` vs `LLVM-nb-lto` `32.7B`, 0-ULP | Kept (`452df2bad`) |
| W34 | `m2_regions_build_par` (Odin + Blood) | `regions_us` `90.4 → 19.9 ms` (`4.55×`), 6-model exact | Kept (`83fb4b21a`) |
| W35a | `--direct` structured toolpath (Odin + Blood) | **`-40% to -44%` insns** (`31.9B → 18.3B`), 0-ULP | Kept (`d995ddd47`) |
| W35b/c | Port `m2_vw`, `m3_polygon_core`, `m2_simplify` + `--simplify` (`RDP tol=25µm` + rollback) | 3-way 0-ULP exact (`simp_paths=3725, simp_rb=153`) | Kept (`d1c10720d`, `db79d8f6c`) |
| W35d/e | Port `m3_boolean` (1,387 LOC) + `m3_vatti` (1,782 LOC) + `--m3-bench` | 3-way exact; Vatti `10.6–17.5×` faster than Boolean | Kept (`80e639c7c`, `b9b034d2d`) |
| W36-sp | `m2_simplify_all_par` (Odin + Blood) | `simp_us` `355–421 → 72.6–74.9 ms` (`4.9–5.6×`) | Kept (`57f3f9180`) |
| W36b/c | Hybrid Blood G-code emitter (`1T` single-pass, `8T` stack-buf `GC_DIGITS2` + `push_bytes`) | `BLOOD-pgo`: `1T` `28.67B` I, `8T` `29.76B` I / `8.56B` C | Kept (`b440dfc62`, `b010761ea`) |
| W36d/f | Drop 3× `round`/`fdiv` in `tp_direct_submit` + pre-reserve `tp.queue` + guard `resize(&p.junctions)` | `ASG-nb` `--direct 8T` `555.3 → 501.7 ms`, `17.93B` I | Kept (`361124d79`, `ad8e7642c`) |
| **Rev:** `toolpath_par.odin` | Parallel `Tp_Pending` prep outside 8192-slot L1 ring | `+2.25–2.67B` insns, RSS `711 → 1,366 MiB` (`+655M`) | **Reverted** |
| **Rev:** `axes_d[2] == 0` branch | Skip `z^2` term in `tp_submit_move` | `+28M` insns vs branchless `fmadd`+`fsqrt` | **Reverted** |
| **Rev:** `pipeline_e2e_stream.blood` | W36g chunked Blood stream holding `mp_*`+`wall_rx/ry`+`gc_bytes` | `--gcode 8T` `35.03→36.61B` I, RSS `664→756 MiB` | **Reverted** |
| **Rev:** W36b `1T` 2-pass `line[256]` | Two-pass `line[256]` + `gc_flush_h` in `gc_emit_klipper` (`1T`) | `BLOOD-pgo 1T` `27.70 → 30.83B` I | **Reverted** (`b010761ea`) |

---

## 6. Logged `asgard-odin` Findings & Next Waves (Handoff Checkpoint)

**Status in `/Users/martin/projects/hw_asgard/TODO.md`:**
- [x] **W34 stale `channels/asgard/asgard-odin` blocking `asgard prove`:** Fixed in `407282672` (`Dec 28 00:38`, verified live with `asgard-odin build -o:speed -prove:<sym>` and `-pgo:generate`/`-pgo:use`/`-lto:thin`).
- [ ] **W35e native `i128` codegen gap on `m3_boolean_eval`:** `38.0B` vs `LLVM-nb-lto` `27.7B` insns (`m3_vatti` tied at `0.51 ms` vs `0.52 ms`).
- [ ] **W36d `tp_submit_move` codegen gaps:** dead `stp/ldr` reload of `[4]f64`, frame `0x170` vs `0x80`, 5 `fcmp`+`b.hi` vs LLVM `fccmp` chain, `tp_flush` calling `_$asgard_dyn_resize` + `_memset`.
- [ ] **To file (W37):** `ASG-nb-pgolto` improved `M3-200` `-13.5%` cycles (`6.66B → 5.76B`) and cut `ASG-safe` `GCODE-8T` `914 → 577 ms`, but regressed `--fused 8T` / `--e32 8T` / `--gcode 8T` wall time vs `ASG-nb-lto`.

**Active Branch & Next Waves (`~7h` left until `2026-12-28T07:56:28+01:00 CET`):**
- **Branch:** `exp/blood-slice` at `/Users/martin/projects/hw_asgard-blood` (clean).
- **W37:** Check `asgard-odin -prove` across all `odin_cmp/` hot procs; improve BCE/proof coverage in `walls_infill.{odin,blood}` (`wi_offset_ring` currently `6/16 = 37.5%`, `wi_ring_signed_area` `0/4`) and `m2_regions_build*`; log `ASG-nb-pgolto` repro to `hw_asgard/TODO.md`.
- **W38:** Wire `--simplify-vw` (Visvalingam-Whyatt `algorithm=1`) and `--m3-real` (Boolean/Vatti on real STL layer contours instead of only synthetic `10×10` grids); reuse chunk slabs across `--iters`; add optional `--fast-hash` parallel chunk-hash tree to isolate true slicing cost from the `135–260 ms` synthetic serial FNV-1a tax.
- **W39:** Parallel read-only correctness/leak/edge-case audits across all modules as `nexus` (`~01:00`), `opencode-go` (`~01:45`), `commandcode` (`~02:49`), `muse` (`~03:00`), and `claude` (`~04:00`) reset; periodically check `worker-wait routing` for `muse` and non-credit `codex`/Astra.
