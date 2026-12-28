package main

// === Direct E2E Vertical Slicer (i32 fast path) — Wave 8B/10C ===
//
// 1:1 Odin port of `experimental/blood_slice/src/fused_e2e32.blood`
// (+ `e2e_exact_seg` from `src/fused_e2e.blood`).
//
// For any mesh whose vertex XY fit within +-2,000,000 mm (+-2 km = +-2e9 um):
// 1. `E2e_Seg32` shrinks 32 B -> 16 B (4 segs/cache line).
// 2. `Ht_Slot32` shrinks 24 B -> 16 B (8,192 * 16 B = 128 KiB -> fits M4 L1D).
// 3. `ux32`/`uy32` shrink 8 B -> 4 B (2x better cache density).
// 4. `e32_topo_pure_layer` 4-way unrolls `ft_stable_id_child` and uses a
//    single-`i64` shoelace area for `|coord| <= 1,000,000 um` (bit-exact).
// 5. Meshes exceeding +-2 km fall back seamlessly to the `i64` slicer.
//
// Wave 14 extras (kept in lockstep with the Blood source):
// - Generation-stamped `vis` (`vis_gen`) instead of per-layer zeroing.
// - `e32_exact_emit_tri` cold out-of-line exact fallback (the hot run loop no
//   longer keeps all 12 vertex coordinates live).
// - `rxy` packed `(x, y)` in the dead `pack_keys` buffer for the pure walk.
// - `e32_topo_general_layer` CSR general-degree walker replaces the per-layer
//   `m2_ref_layer_from_segs32` allocations for open/non-manifold layers.
// - Packed endpoints: `seg_va` + `seg_vb` collapse into one `seg_ab: [dynamic]u64`
//   holding `(u64(va) << 32) | u64(vb)` (one 64-bit store in the cluster loop,
//   one load + branchless XOR walk in `e32_topo_pure_layer`).
//
// Bit-exactness notes vs Blood:
// - Blood's `std.f64.round` rounds halves AWAY FROM ZERO; Odin's `math.round`
//   is round-to-nearest-even, so every rounding goes through `round_half_away`.
// - `std.f64.fma` -> `math.fma`; simd lane divides are IEEE-identical to the
//   scalar divisions used here.
// - `i128` is a native Odin integer (replaces `common_i128.blood`).

import "base:intrinsics"
import "core:math"
import "core:math/bits"
import "core:time"

E2e_Seg32 :: struct {
	x0, y0, x1, y1: i32,
}

Ht_Slot32 :: struct {
	// Packed key `(u64(u32(x)) << 32) | u64(u32(y))`: one 64-bit compare instead
	// of two `i32` compares on the probe, still 16 B per slot.
	xy:    u64,
	val:   u32,
	stamp: u32,
}

E32_Workspace :: struct {
	tri_span:   [dynamic]u32,
	layer_diff: [dynamic]u64,
	layer_off:  [dynamic]u64,
	layer_cur:  [dynamic]u64,
	layer_cnt:  [dynamic]u32,
	seg_buf:    [dynamic]E2e_Seg32,
	ht:         [dynamic]Ht_Slot32,
	stamp:      u32,
	ux:         [dynamic]i32,
	uy:         [dynamic]i32,
	uord:       [dynamic]u32,
	uinv:       [dynamic]u32,
	adj0:       [dynamic]u32,
	adj1:       [dynamic]u32,
	// Packed endpoints `(u64(va) << 32) | u64(vb)` (Wave 20): one 64-bit store
	// per segment instead of two 32-bit stores, and the pure walk gets/sets both
	// endpoints from a single load.
	seg_ab:     [dynamic]u64,
	vis:        [dynamic]u8,
	vis_gen:    u8,
	pack_keys:  [dynamic]u64,
	pack_tmp:   [dynamic]u64,
	csr_off:    [dynamic]u32,
	csr_cur:    [dynamic]u32,
	csr_seg:    [dynamic]u32,
	csr_nb:     [dynamic]u32,
	csr_ws:     [dynamic]u32,
}

e32_workspace_destroy :: proc(ws: ^E32_Workspace) {
	delete(ws.tri_span)
	delete(ws.layer_diff)
	delete(ws.layer_off)
	delete(ws.layer_cur)
	delete(ws.layer_cnt)
	delete(ws.seg_buf)
	delete(ws.ht)
	delete(ws.ux)
	delete(ws.uy)
	delete(ws.uord)
	delete(ws.uinv)
	delete(ws.adj0)
	delete(ws.adj1)
	delete(ws.seg_ab)
	delete(ws.vis)
	delete(ws.pack_keys)
	delete(ws.pack_tmp)
	delete(ws.csr_off)
	delete(ws.csr_cur)
	delete(ws.csr_seg)
	delete(ws.csr_nb)
	delete(ws.csr_ws)
	ws^ = {}
}

// ---------------------------------------------------------------------------
// Small float helpers (bit-exact substitution for Blood's `std.f64` calls).
// ---------------------------------------------------------------------------

@(private = "file")
e32_f64_from_bits :: #force_inline proc(b: u64) -> f64 {
	return transmute(f64)b
}

// Blood `std.f64.round`: round half away from zero (IEEE roundTiesAway).
@(private = "file")
round_half_away :: #force_inline proc(x: f64) -> f64 {
	r := math.trunc(x)
	frac := math.abs(x - r)
	if frac >= 0.5 {
		if x >= 0.0 {
			r += 1.0
		} else {
			r -= 1.0
		}
	}
	return r
}

// ---------------------------------------------------------------------------
// Cold buffer growth helpers.
// ---------------------------------------------------------------------------

@(private = "file", cold)
e32_ensure :: proc(v: ^[dynamic]$T, n: u64) {
	cur := len(v^)
	if u64(cur) >= n {
		return
	}
	if resize(v, int(n)) != nil {
		return
	}
	for i in cur ..< int(n) {
		v[i] = T{}
	}
}

@(private = "file", cold)
e32_reset_stamps :: proc(ht: []Ht_Slot32) {
	for i in 0 ..< len(ht) {
		ht[i] = Ht_Slot32{}
	}
}

// ---------------------------------------------------------------------------
// Hashing / identity helpers.
// ---------------------------------------------------------------------------

@(private = "file")
e32_xy_hash_u64 :: #force_inline proc(xy: u64) -> u64 {
	// SplitMix-style finalizer on the packed `(x, y)` key: one 64-bit multiply
	// + one fold instead of two 32-bit multiplies, XOR and a 32-bit fold.
	h := xy * 0xbf58_476d_1ce4_e5b9
	return h ~ (h >> 32)
}

@(private = "file")
e32_vid4 :: #force_inline proc(lid_prefix: u64, base_vi: u64) -> (u64, u64, u64, u64) {
	p :: u64(1099511628211)
	seed := (lid_prefix ~ 11) * p
	v0 := base_vi
	v1 := base_vi + 1
	v2 := base_vi + 2
	v3 := base_vi + 3
	if v3 < 16_777_216 {
		h0 := (seed ~ (v0 & 0xff)) * p
		h1 := (seed ~ (v1 & 0xff)) * p
		h2 := (seed ~ (v2 & 0xff)) * p
		h3 := (seed ~ (v3 & 0xff)) * p
		h0 = (h0 ~ ((v0 >> 8) & 0xff)) * p
		h1 = (h1 ~ ((v1 >> 8) & 0xff)) * p
		h2 = (h2 ~ ((v2 >> 8) & 0xff)) * p
		h3 = (h3 ~ ((v3 >> 8) & 0xff)) * p
		h0 = (h0 ~ ((v0 >> 16) & 0xff)) * p
		h1 = (h1 ~ ((v1 >> 16) & 0xff)) * p
		h2 = (h2 ~ ((v2 >> 16) & 0xff)) * p
		h3 = (h3 ~ ((v3 >> 16) & 0xff)) * p
		h0 = h0 * FT_FNV_P5
		h1 = h1 * FT_FNV_P5
		h2 = h2 * FT_FNV_P5
		h3 = h3 * FT_FNV_P5
		return h0 == 0 ? 1 : h0, h1 == 0 ? 1 : h1, h2 == 0 ? 1 : h2, h3 == 0 ? 1 : h3
	}
	return ft_stable_id_child(lid_prefix, 11, v0), ft_stable_id_child(lid_prefix, 11, v1), ft_stable_id_child(lid_prefix, 11, v2), ft_stable_id_child(lid_prefix, 11, v3)
}

@(private = "file")
e32_i128_sign :: #force_inline proc(a: i128) -> i8 {
	if a < 0 {
		return -1
	}
	if a > 0 {
		return 1
	}
	return 0
}

// ---------------------------------------------------------------------------
// Exact fallback segment (ported from `e2e_exact_seg` in fused_e2e.blood).
// Returns (x0, y0, x1, y1, ok, max_err_um).
// ---------------------------------------------------------------------------

@(private = "file", cold)
e32_exact_seg :: proc(
	a0x, a0y, a0z, a1x, a1y, a1z,
	b0x, b0y, b0z, b1x, b1y, b1z: f64,
	lz_f: f64,
) -> (i64, i64, i64, i64, bool, f64) {
	a0d := intrinsics.fused_mul_add(a0z, 1000.0, -lz_f)
	a1d := intrinsics.fused_mul_add(a1z, 1000.0, -lz_f)
	b0d := intrinsics.fused_mul_add(b0z, 1000.0, -lz_f)
	b1d := intrinsics.fused_mul_add(b1z, 1000.0, -lz_f)
	bel_a := math.abs(a0d)
	abv_a := math.abs(a1d)
	ta := math.min(bel_a, abv_a) / (bel_a + abv_a)
	fx0: f64 = 0.0
	fy0: f64 = 0.0
	if abv_a < bel_a || (abv_a == bel_a && a0d > 0.0) {
		fx0 = (a1x + ta * (a0x - a1x)) + 0.0
		fy0 = (a1y + ta * (a0y - a1y)) + 0.0
	} else {
		fx0 = (a0x + ta * (a1x - a0x)) + 0.0
		fy0 = (a0y + ta * (a1y - a0y)) + 0.0
	}
	bel_b := math.abs(b0d)
	abv_b := math.abs(b1d)
	tb := math.min(bel_b, abv_b) / (bel_b + abv_b)
	fx1: f64 = 0.0
	fy1: f64 = 0.0
	if abv_b < bel_b || (abv_b == bel_b && b0d > 0.0) {
		fx1 = (b1x + tb * (b0x - b1x)) + 0.0
		fy1 = (b1y + tb * (b0y - b1y)) + 0.0
	} else {
		fx1 = (b0x + tb * (b1x - b0x)) + 0.0
		fy1 = (b0y + tb * (b1y - b0y)) + 0.0
	}
	if fx0 == fx1 && fy0 == fy1 {
		return 0, 0, 0, 0, false, 0.0
	}
	x0_um := fx0 * 1000.0
	y0_um := fy0 * 1000.0
	x1_um := fx1 * 1000.0
	y1_um := fy1 * 1000.0
	sx0 := i64(round_half_away(x0_um))
	sy0 := i64(round_half_away(y0_um))
	sx1 := i64(round_half_away(x1_um))
	sy1 := i64(round_half_away(y1_um))
	em := math.max(
		math.max(math.abs(f64(sx0) - x0_um), math.abs(f64(sy0) - y0_um)),
		math.max(math.abs(f64(sx1) - x1_um), math.abs(f64(sy1) - y1_um)),
	)
	if sx0 == sx1 && sy0 == sy1 {
		return 0, 0, 0, 0, false, em
	}
	if sx1 < sx0 || (sx1 == sx0 && sy1 < sy0) {
		return sx1, sy1, sx0, sy0, true, em
	}
	return sx0, sy0, sx1, sy1, true, em
}

// ---------------------------------------------------------------------------
// Cold exact fallback for one failing run sample. Kept out of `e32_emit_run`
// so the hot loop never keeps all 12 vertex coordinates live.
// ---------------------------------------------------------------------------

@(private = "file", cold)
e32_exact_emit_tri :: proc(
	vx_v, vy_v, vz_v: []f64,
	ia, ib, ic: u64,
	upper: bool,
	lz_f: f64,
	li: u64,
	cur_mut: []u64,
	seg_mut: []E2e_Seg32,
) -> bool {
	lx := vx_v[ia]
	ly := vy_v[ia]
	lz_p := vz_v[ia]
	mx := vx_v[ib]
	my := vy_v[ib]
	mz_p := vz_v[ib]
	hx := vx_v[ic]
	hy := vy_v[ic]
	hz_p := vz_v[ic]
	if mz_p < lz_p {
		tx := lx
		ty := ly
		tz := lz_p
		lx = mx
		ly = my
		lz_p = mz_p
		mx = tx
		my = ty
		mz_p = tz
	}
	if hz_p < mz_p {
		tx := mx
		ty := my
		tz := mz_p
		mx = hx
		my = hy
		mz_p = hz_p
		hx = tx
		hy = ty
		hz_p = tz
		if mz_p < lz_p {
			tx2 := lx
			ty2 := ly
			tz2 := lz_p
			lx = mx
			ly = my
			lz_p = mz_p
			mx = tx2
			my = ty2
			mz_p = tz2
		}
	}
	ex0: i64
	ex1: i64
	ex2: i64
	ex3: i64
	ex_ok: bool
	if upper {
		ex0, ex1, ex2, ex3, ex_ok, _ = e32_exact_seg(mx, my, mz_p, hx, hy, hz_p, lx, ly, lz_p, hx, hy, hz_p, lz_f)
	} else {
		ex0, ex1, ex2, ex3, ex_ok, _ = e32_exact_seg(lx, ly, lz_p, mx, my, mz_p, lx, ly, lz_p, hx, hy, hz_p, lz_f)
	}
	if ex_ok {
		dst := cur_mut[li]
		seg_mut[dst] = E2e_Seg32{x0 = i32(ex0), y0 = i32(ex1), x1 = i32(ex2), y1 = i32(ex3)}
		cur_mut[li] = dst + 1
		return true
	}
	return false
}

// ---------------------------------------------------------------------------
// Per-run emit (returns raw_inc, collapsed_inc, exact_fb_inc).
// ---------------------------------------------------------------------------

@(private = "file")
e32_emit_run :: #force_inline proc(
	cx_a0, cy_a0, cx_b0, cy_b0: f64,
	dxa, dya, dxb, dyb: f64,
	vx_v, vy_v, vz_v: []f64,
	ia, ib, ic: u64,
	upper: bool,
	lz_v: []i64,
	fl, el: u64,
	cur_mut: []u64,
	seg_mut: []E2e_Seg32,
) -> (u64, u64, u64) {
	raw_inc := u64(0)
	col_inc := u64(0)
	fb_inc := u64(0)
	cx_a := cx_a0
	cy_a := cy_a0
	cx_b := cx_b0
	cy_b := cy_b0
	round_magic: f64 = 6755399441055744.0
	half_lim: f64 = 0.499999
	neg_lim: f64 = -0.499999
	for li in fl ..< el {
		rx0 := (cx_a + round_magic) - round_magic
		ry0 := (cy_a + round_magic) - round_magic
		rx1 := (cx_b + round_magic) - round_magic
		ry1 := (cy_b + round_magic) - round_magic
		da0 := rx0 - cx_a; da1 := ry0 - cy_a
		db0 := rx1 - cx_b; db1 := ry1 - cy_b
		raw_inc += 1
		if !(da0 >= neg_lim && da0 <= half_lim && da1 >= neg_lim && da1 <= half_lim &&
		     db0 >= neg_lim && db0 <= half_lim && db1 >= neg_lim && db1 <= half_lim) {
			fb_inc += 1
			if !e32_exact_emit_tri(vx_v, vy_v, vz_v, ia, ib, ic, upper, f64(lz_v[li]), li, cur_mut, seg_mut) {
				col_inc += 1
			}
		} else {
			sx0 := i32(rx0)
			sy0 := i32(ry0)
			sx1 := i32(rx1)
			sy1 := i32(ry1)
			if sx0 == sx1 && sy0 == sy1 {
				col_inc += 1
			} else {
				dst := cur_mut[li]
				if sx1 < sx0 || (sx1 == sx0 && sy1 < sy0) {
					seg_mut[dst] = E2e_Seg32{x0 = sx1, y0 = sy1, x1 = sx0, y1 = sy0}
				} else {
					seg_mut[dst] = E2e_Seg32{x0 = sx0, y0 = sy0, x1 = sx1, y1 = sy1}
				}
				cur_mut[li] = dst + 1
			}
		}
		cx_a += dxa
		cy_a += dya
		cx_b += dxb
		cy_b += dyb
	}
	return raw_inc, col_inc, fb_inc
}

// ---------------------------------------------------------------------------
// Pass 2: slice triangles into i32 segments.
// ---------------------------------------------------------------------------

@(private = "file")
e32_pass2_slice :: proc(
	vx_v, vy_v, vz_v: []f64,
	ta_v, tb_v, tc_v: []u32,
	lz_v: []i64,
	ts_v: []u32,
	tri_n, layer_n: u64,
	step: i64,
	inv_step: f64,
	z1_l: i64,
	z1_f, z_last_f, step_f: f64,
	seq_mesh: bool,
	cur_mut: []u64,
	seg_mut: []E2e_Seg32,
) -> (i32, u64, u64, u64) {
	fc_u := e32_f64_from_bits(FUSED_U_BITS)
	fc_margin := (6.0 * 2.0 * 1_000_000_000_000.0) * fc_u
	fc_f64_min := e32_f64_from_bits(FUSED_MIN_NORMAL)
	fc_area_k := 8.0 * fc_u

	raw_total := u64(0)
	col_total := u64(0)
	fb_total := u64(0)

	for ti in 0 ..< tri_n {
		packed := ts_v[ti]
		if packed == 0 {
			continue
		}

		ia := u64(0)
		ib := u64(0)
		ic := u64(0)
		if seq_mesh {
			ia = ti * 3
			ib = ia + 1
			ic = ia + 2
		} else {
			ia = u64(ta_v[ti])
			ib = u64(tb_v[ti])
			ic = u64(tc_v[ti])
		}
		z0 := vz_v[ia]
		z1 := vz_v[ib]
		z2 := vz_v[ic]
		x0 := vx_v[ia]
		x1 := vx_v[ib]
		x2 := vx_v[ic]
		y0 := vy_v[ia]
		y1 := vy_v[ib]
		y2 := vy_v[ic]

		abx_f := x1 - x0
		aby_f := y1 - y0
		acx_f := x2 - x0
		acy_f := y2 - y0
		lxy_f := abx_f * acy_f
		rxy_f := aby_f * acx_f
		tri_has_area := math.abs(lxy_f - rxy_f) > math.max(fc_f64_min, fc_area_k * (math.abs(lxy_f) + math.abs(rxy_f)))
		if !tri_has_area {
			abz_f := z1 - z0
			acz_f := z2 - z0
			lyz_f := aby_f * acz_f
			ryz_f := abz_f * acy_f
			lzx_f := abz_f * acx_f
			rzx_f := abx_f * acz_f
			tri_has_area =
				(math.abs(lyz_f - ryz_f) > math.max(fc_f64_min, fc_area_k * (math.abs(lyz_f) + math.abs(ryz_f)))) ||
				(math.abs(lzx_f - rzx_f) > math.max(fc_f64_min, fc_area_k * (math.abs(lzx_f) + math.abs(rzx_f))))
		}

		fl := u64(0)
		el := u64(0)
		if packed < 0xffff_fffe {
			fl = u64(packed >> 12)
			el = fl + u64(packed & 0x0fff)
			if tri_has_area && step > 0 {
				lx := x0
				ly := y0
				lz_p := z0
				mx := x1
				my := y1
				mz_p := z1
				hx := x2
				hy := y2
				hz_p := z2
				if mz_p < lz_p {
					tx := lx
					ty := ly
					tz := lz_p
					lx = mx
					ly = my
					lz_p = mz_p
					mx = tx
					my = ty
					mz_p = tz
				}
				if hz_p < mz_p {
					tx := mx
					ty := my
					tz := mz_p
					mx = hx
					my = hy
					mz_p = hz_p
					hx = tx
					hy = ty
					hz_p = tz
					if mz_p < lz_p {
						tx2 := lx
						ty2 := ly
						tz2 := lz_p
						lx = mx
						ly = my
						lz_p = mz_p
						mx = tx2
						my = ty2
						mz_p = tz2
					}
				}
				sz_mid := mz_p * 1000.0
				mid_safe := false
				split := fl
				if sz_mid >= z1_f + 1.0 && sz_mid <= z_last_f - 1.0 {
					q_mid := i64((sz_mid - z1_f) * inv_step)
					lo_mid := f64(z1_l + q_mid * step)
					if sz_mid >= lo_mid + 1.0 && sz_mid <= lo_mid + step_f - 1.0 {
						mid_safe = true
						sp := u64(2 + q_mid)
						if sp < fl {
							split = fl
						} else if sp > el {
							split = el
						} else {
							split = sp
						}
					}
				} else if sz_mid < f64(lz_v[fl]) - 1.0 {
					mid_safe = true
					split = fl
				} else if sz_mid > f64(lz_v[el - 1]) + 1.0 {
					mid_safe = true
					split = el
				}
				if mid_safe {
					dz_lh := hz_p - lz_p
					if split > fl {
						inv_lh := 1.0 / dz_lh
						inv_lm := 1.0 / (mz_p - lz_p)
						sx_lh := (hx - lx) * inv_lh
						sy_lh := (hy - ly) * inv_lh
						sx_lm := (mx - lx) * inv_lm
						sy_lm := (my - ly) * inv_lm
						lz0_f := f64(lz_v[fl])
						dz0 := lz0_f - lz_p * 1000.0
						lx1000 := lx * 1000.0
						ly1000 := ly * 1000.0
						r0_0, r0_1, r0_2 := e32_emit_run(
							lx1000 + dz0 * sx_lm, ly1000 + dz0 * sy_lm,
							lx1000 + dz0 * sx_lh, ly1000 + dz0 * sy_lh,
							sx_lm * step_f, sy_lm * step_f, sx_lh * step_f, sy_lh * step_f,
							vx_v, vy_v, vz_v, ia, ib, ic, false,
							lz_v, fl, split, cur_mut, seg_mut,
						)
						raw_total += r0_0
						col_total += r0_1
						fb_total += r0_2
						if el > split {
							inv_mh := 1.0 / (hz_p - mz_p)
							sx_mh := (hx - mx) * inv_mh
							sy_mh := (hy - my) * inv_mh
							lzs_f := f64(lz_v[split])
							dz_a1 := lzs_f - mz_p * 1000.0
							dz_b1 := lzs_f - lz_p * 1000.0
							r1_0, r1_1, r1_2 := e32_emit_run(
								mx * 1000.0 + dz_a1 * sx_mh, my * 1000.0 + dz_a1 * sy_mh,
								lx1000 + dz_b1 * sx_lh, ly1000 + dz_b1 * sy_lh,
								sx_mh * step_f, sy_mh * step_f, sx_lh * step_f, sy_lh * step_f,
								vx_v, vy_v, vz_v, ia, ib, ic, true,
								lz_v, split, el, cur_mut, seg_mut,
							)
							raw_total += r1_0
							col_total += r1_1
							fb_total += r1_2
						}
					} else if el > split {
						inv_lh := 1.0 / dz_lh
						inv_mh := 1.0 / (hz_p - mz_p)
						sx_lh := (hx - lx) * inv_lh
						sy_lh := (hy - ly) * inv_lh
						sx_mh := (hx - mx) * inv_mh
						sy_mh := (hy - my) * inv_mh
						lzs_f := f64(lz_v[split])
						dz_a1 := lzs_f - mz_p * 1000.0
						dz_b1 := lzs_f - lz_p * 1000.0
						r1_0, r1_1, r1_2 := e32_emit_run(
							mx * 1000.0 + dz_a1 * sx_mh, my * 1000.0 + dz_a1 * sy_mh,
							lx * 1000.0 + dz_b1 * sx_lh, ly * 1000.0 + dz_b1 * sy_lh,
							sx_mh * step_f, sy_mh * step_f, sx_lh * step_f, sy_lh * step_f,
							vx_v, vy_v, vz_v, ia, ib, ic, true,
							lz_v, split, el, cur_mut, seg_mut,
						)
						raw_total += r1_0
						col_total += r1_1
						fb_total += r1_2
					}
					continue
				}
			}
		} else {
			sd0, sd1, sd2, _ := fm1_slow_span_decode(lz_v, layer_n, packed, x0, x1, x2, y0, y1, y2, z0, z1, z2)
			if sd2 != 0 {
				continue
			}
			fl = sd0
			el = sd1
		}

		for li in fl ..< el {
			lz := lz_v[li]
			lz_f := f64(lz)
			d0 := intrinsics.fused_mul_add(z0, 1000.0, -lz_f)
			d1 := intrinsics.fused_mul_add(z1, 1000.0, -lz_f)
			d2 := intrinsics.fused_mul_add(z2, 1000.0, -lz_f)
			fx0: f64 = 0.0
			fy0: f64 = 0.0
			fx1: f64 = 0.0
			fy1: f64 = 0.0
			emit := false
			if tri_has_area && math.abs(d0) > fc_margin && math.abs(d1) > fc_margin && math.abs(d2) > fc_margin {
				mask_f := u32(0)
				if d0 > 0.0 {
					mask_f |= 1
				}
				if d1 > 0.0 {
					mask_f |= 2
				}
				if d2 > 0.0 {
					mask_f |= 4
				}
				if mask_f == 0 || mask_f == 7 {
					continue
				}
				a0x := x0
				a0y := y0
				a0d := d0
				a1x := x1
				a1y := y1
				a1d := d1
				b0x := x2
				b0y := y2
				b0d := d2
				b1x := x0
				b1y := y0
				b1d := d0
				if mask_f == 2 || mask_f == 5 {
					b0x = x1
					b0y = y1
					b0d = d1
					b1x = x2
					b1y = y2
					b1d = d2
				} else if mask_f == 3 || mask_f == 4 {
					a0x = x1
					a0y = y1
					a0d = d1
					a1x = x2
					a1y = y2
					a1d = d2
				}
				bel_a := math.abs(a0d)
				abv_a := math.abs(a1d)
				ta := math.min(bel_a, abv_a) / (bel_a + abv_a)
				if abv_a < bel_a || (abv_a == bel_a && a0d > 0.0) {
					fx0 = (a1x + ta * (a0x - a1x)) + 0.0
					fy0 = (a1y + ta * (a0y - a1y)) + 0.0
				} else {
					fx0 = (a0x + ta * (a1x - a0x)) + 0.0
					fy0 = (a0y + ta * (a1y - a0y)) + 0.0
				}
				bel_b := math.abs(b0d)
				abv_b := math.abs(b1d)
				tb := math.min(bel_b, abv_b) / (bel_b + abv_b)
				if abv_b < bel_b || (abv_b == bel_b && b0d > 0.0) {
					fx1 = (b1x + tb * (b0x - b1x)) + 0.0
					fy1 = (b1y + tb * (b0y - b1y)) + 0.0
				} else {
					fx1 = (b0x + tb * (b1x - b0x)) + 0.0
					fy1 = (b0y + tb * (b1y - b0y)) + 0.0
				}
				if fx0 == fx1 && fy0 == fy1 {
					continue
				}
				emit = true
			} else {
				si0, si1, si2, si3, _, _, si6, _ := fm1_slow_intersect(x0, x1, x2, y0, y1, y2, z0, z1, z2, lz)
				if si6 == 1 {
					fx0 = si0
					fy0 = si1
					fx1 = si2
					fy1 = si3
					emit = true
				} else if si6 >= 254 {
					return -12, 0, 0, 0
				}
			}
			if !emit {
				continue
			}
			raw_total += 1
			sx0 := i32(round_half_away(fx0 * 1000.0))
			sy0 := i32(round_half_away(fy0 * 1000.0))
			sx1 := i32(round_half_away(fx1 * 1000.0))
			sy1 := i32(round_half_away(fy1 * 1000.0))
			if sx0 == sx1 && sy0 == sy1 {
				col_total += 1
				continue
			}
			dst := cur_mut[li]
			if sx1 < sx0 || (sx1 == sx0 && sy1 < sy0) {
				seg_mut[dst] = E2e_Seg32{x0 = sx1, y0 = sy1, x1 = sx0, y1 = sy0}
			} else {
				seg_mut[dst] = E2e_Seg32{x0 = sx0, y0 = sy0, x1 = sx1, y1 = sy1}
			}
			cur_mut[li] = dst + 1
		}
	}
	return 0, raw_total, col_total, fb_total
}

// ---------------------------------------------------------------------------
// Clustering (2x MLP hash probing into the i32 lattice table).
// ---------------------------------------------------------------------------

@(private = "file")
e32_cluster_layer :: proc(
	segs: []E2e_Seg32,
	base, cnt, mask: u64,
	cur_stamp: u32,
	ht: []Ht_Slot32,
	ux, uy: []i32,
	seg_ab: []u64,
) -> (u64, i32, i32, i32, i32) {
	end_src := base + cnt
	need_u := cnt * 2
	if u64(len(segs)) < end_src || u64(len(seg_ab)) < cnt || u64(len(ux)) < need_u || u64(len(uy)) < need_u || u64(len(ht)) <= mask {
		return 0xffff_ffff_ffff_ffff, 0, 0, 0, 0
	}
	nv_u32 := u32(0)
	if cnt == 0 {
		return 0, 0, 0, 0, 0
	}
	min_x := segs[base].x0
	max_x := min_x
	min_y := segs[base].y0
	max_y := min_y

	for k in 0 ..< cnt {
		sg := segs[base + k]
		x0 := sg.x0
		y0 := sg.y0
		x1 := sg.x1
		y1 := sg.y1
		// Keep both endpoints in registers for the whole iteration and pack them
		// into ONE 64-bit store at the bottom of the loop.
		va_out: u32 = 0
		vb_out: u32 = 0
		// Issue BOTH hashes and BOTH initial cache-line loads in parallel (2x MLP).
		xy0 := (u64(u32(x0)) << 32) | u64(u32(y0))
		xy1 := (u64(u32(x1)) << 32) | u64(u32(y1))
		slot := e32_xy_hash_u64(xy0) & mask
		slot1 := e32_xy_hash_u64(xy1) & mask
		s0 := ht[slot]
		s1 := ht[slot1]
		for {
			if s0.stamp != cur_stamp {
				va := nv_u32
				uid := u64(va)
				ux[uid] = x0
				uy[uid] = y0
				if x0 < min_x {
					min_x = x0
				} else if x0 > max_x {
					max_x = x0
				}
				if y0 < min_y {
					min_y = y0
				} else if y0 > max_y {
					max_y = y0
				}
				ht[slot] = Ht_Slot32{xy = xy0, val = va, stamp = cur_stamp}
				va_out = va
				nv_u32 = va + 1
				break
			}
			if s0.xy == xy0 {
				va_out = s0.val
				break
			}
			slot = (slot + 1) & mask
			s0 = ht[slot]
		}
		if slot1 == slot {
			s1 = ht[slot1]
		}
		for {
			if s1.stamp != cur_stamp {
				vb := nv_u32
				uid1 := u64(vb)
				ux[uid1] = x1
				uy[uid1] = y1
				if x1 < min_x {
					min_x = x1
				} else if x1 > max_x {
					max_x = x1
				}
				if y1 < min_y {
					min_y = y1
				} else if y1 > max_y {
					max_y = y1
				}
				ht[slot1] = Ht_Slot32{xy = xy1, val = vb, stamp = cur_stamp}
				vb_out = vb
				nv_u32 = vb + 1
				break
			}
			if s1.xy == xy1 {
				vb_out = s1.val
				break
			}
			slot1 = (slot1 + 1) & mask
			s1 = ht[slot1]
		}
		seg_ab[k] = (u64(va_out) << 32) | u64(vb_out)
	}
	return u64(nv_u32), min_x, max_x, min_y, max_y
}

// ---------------------------------------------------------------------------
// Vertex ranking: 256 / 1024 bucket radix scatter + insertion sort / qsort.
// ---------------------------------------------------------------------------

@(private = "file")
e32_pack_verts :: proc(
	uord, uinv: []u32,
	keys, tmp: []u64,
	ux, uy: []i32,
	nv: u64,
	min_x: i32,
	min_y: i32,
	x_span, y_span: u64,
) -> bool {
	if nv == 0 {
		return true
	}
	if nv > 16_777_215 || x_span > 1_048_575 || y_span > 1_048_575 {
		return false
	}
	if u64(len(keys)) < nv || u64(len(tmp)) < nv || u64(len(uord)) < nv || u64(len(uinv)) < nv || u64(len(ux)) < nv || u64(len(uy)) < nv {
		return false
	}
	for i in 0 ..< nv {
		xk := u64(i64(ux[i]) - i64(min_x))
		yk := u64(i64(uy[i]) - i64(min_y))
		keys[i] = (xk << 44) | (yk << 24) | i
	}
	if nv == 1 {
		uord[0] = 0
		uinv[0] = 0
		return true
	}
	if nv < 64 {
		for a in 1 ..< nv {
			kv := keys[a]
			kk := kv >> 24
			j := a
			for j > 0 && (keys[j - 1] >> 24) > kk {
				keys[j] = keys[j - 1]
				j -= 1
			}
			keys[j] = kv
		}
		for r in 0 ..< nv {
			u := u32(keys[r] & 0x00ff_ffff)
			uord[r] = u
			uinv[u64(u)] = u32(r)
		}
		return true
	}
	span40 := (x_span << 20) | y_span
	sig := u64(0)
	if span40 != 0 {
		sig = 64 - u64(bits.leading_zeros(span40))
	}
	if nv < 512 {
		sh8 := sig > 8 ? sig - 8 : u64(0)
		shift8 := 24 + sh8
		bcnt8: [256]u32
		for i in 0 ..< nv {
			b := (keys[i] >> shift8) & 255
			bcnt8[b] += 1
		}
		bpos8: [256]u32
		acc8 := u32(0)
		for b in 0 ..< 256 {
			bpos8[b] = acc8
			acc8 += bcnt8[b]
		}
		for i in 0 ..< nv {
			k := keys[i]
			b := (k >> shift8) & 255
			p := u64(bpos8[b])
			tmp[p] = k
			bpos8[b] += 1
		}
		lo_b := u64(0)
		for b in 0 ..< 256 {
			m := u64(bcnt8[b])
			hi_b := lo_b + m
			if m > 1 {
				if m <= 24 {
					for a in (lo_b + 1) ..< hi_b {
						kv := tmp[a]
						kk := kv >> 24
						j := a
						for j > lo_b && (tmp[j - 1] >> 24) > kk {
							tmp[j] = tmp[j - 1]
							j -= 1
						}
						tmp[j] = kv
					}
				} else {
					ft_qsort_u64_keys(tmp, lo_b, hi_b)
				}
			}
			lo_b = hi_b
		}
		for r in 0 ..< nv {
			u := u32(tmp[r] & 0x00ff_ffff)
			uord[r] = u
			uinv[u64(u)] = u32(r)
		}
		return true
	}
	sh := sig > 10 ? sig - 10 : u64(0)
	shift := 24 + sh
	bcnt: [1024]u32
	for i in 0 ..< nv {
		b := (keys[i] >> shift) & 1023
		bcnt[b] += 1
	}
	bpos: [1024]u32
	acc := u32(0)
	for b in 0 ..< 1024 {
		bpos[b] = acc
		acc += bcnt[b]
	}
	for i in 0 ..< nv {
		k := keys[i]
		b := (k >> shift) & 1023
		p := u64(bpos[b])
		tmp[p] = k
		bpos[b] += 1
	}
	lo_b := u64(0)
	for b in 0 ..< 1024 {
		m := u64(bcnt[b])
		hi_b := lo_b + m
		if m > 1 {
			if m <= 24 {
				for a in (lo_b + 1) ..< hi_b {
					kv := tmp[a]
					kk := kv >> 24
					j := a
					for j > lo_b && (tmp[j - 1] >> 24) > kk {
						tmp[j] = tmp[j - 1]
						j -= 1
					}
					tmp[j] = kv
				}
			} else {
				ft_qsort_u64_keys(tmp, lo_b, hi_b)
			}
		}
		lo_b = hi_b
	}
	for r in 0 ..< nv {
		u := u32(tmp[r] & 0x00ff_ffff)
		uord[r] = u
		uinv[u64(u)] = u32(r)
	}
	return true
}

@(private = "file", cold)
e32_sort_verts_fallback :: proc(uord: []u32, ux, uy: []i32, n: u64) {
	ix := make([]i64, int(n))
	defer delete(ix)
	iy := make([]i64, int(n))
	defer delete(iy)
	for k in 0 ..< n {
		ix[k] = i64(ux[k])
		iy[k] = i64(uy[k])
	}
	ft_sort_verts(uord, ix, iy, n)
}

// ---------------------------------------------------------------------------
// Rank-space remap into dense [0, nv) indices + adjacency build.
//
// ALWAYS remaps all `0..<cnt` entries before returning `false`, so a failed
// remap leaves `seg_ab` fully remapped (no partial-remap bug).
// ---------------------------------------------------------------------------

@(private = "file")
e32_remap_and_adj :: proc(
	nv, cnt: u64,
	sentinel: u32,
	uinv: []u32,
	seg_ab: []u64,
	adj0, adj1: []u32,
) -> bool {
	if u64(len(adj0)) < nv || u64(len(adj1)) < nv || u64(len(uinv)) < nv || u64(len(seg_ab)) < cnt {
		return false
	}
	for vi in 0 ..< nv {
		adj0[vi] = sentinel
		adj1[vi] = sentinel
	}
	ok := true
	for k in 0 ..< cnt {
		ab := seg_ab[k]
		va := u64(uinv[ab >> 32])
		vb := u64(uinv[ab & 0xffff_ffff])
		seg_ab[k] = (va << 32) | vb
		ku := u32(k)
		if ok {
			if adj0[va] == sentinel {
				adj0[va] = ku
			} else if adj1[va] == sentinel {
				adj1[va] = ku
			} else {
				ok = false
			}
		}
		if ok {
			if adj0[vb] == sentinel {
				adj0[vb] = ku
			} else if adj1[vb] == sentinel {
				adj1[vb] = ku
			} else {
				ok = false
			}
		}
	}
	if !ok {
		return false
	}
	for vi in 0 ..< nv {
		if adj1[vi] == sentinel {
			return false
		}
	}
	return true
}

// ---------------------------------------------------------------------------
// Pure degree-2 loop walk (rank space, 4-way id emit, i64 shoelace).
// ---------------------------------------------------------------------------

@(private = "file")
e32_topo_pure_layer :: proc(
	lid_prefix: u64,
	li_u32: u32,
	base, cnt, nv: u64,
	v_off, p_off: u64,
	area64_safe: bool,
	vis_mark: u8,
	ux, uy: []i32,
	uord: []u32,
	seg_ab: []u64,
	adj0, adj1: []u32,
	vis: []u8,
	rxy: []u64,
	out: ^Topo_Result,
) -> u64 {
	if u64(len(adj0)) < nv || u64(len(adj1)) < nv || u64(len(uord)) < nv ||
	   u64(len(rxy)) < nv || u64(len(ux)) < nv || u64(len(uy)) < nv ||
	   u64(len(seg_ab)) < cnt || u64(len(vis)) < cnt {
		return 0xffff_ffff_ffff_ffff
	}
	// 4-way unrolled vertex ID emit + pack rank-ordered (x, y) into the dead
	// `pack_keys` buffer as `rxy` (kills the `uord[next_v] -> ux/uy` double
	// indirection inside the walk loop below).
	vi := u64(0)
	for vi + 4 <= nv {
		o0 := u64(uord[vi])
		o1 := u64(uord[vi + 1])
		o2 := u64(uord[vi + 2])
		o3 := u64(uord[vi + 3])
		x0 := ux[o0]
		y0 := uy[o0]
		x1 := ux[o1]
		y1 := uy[o1]
		x2 := ux[o2]
		y2 := uy[o2]
		x3 := ux[o3]
		y3 := uy[o3]
		rxy[vi] = (u64(u32(x0)) << 32) | u64(u32(y0))
		rxy[vi + 1] = (u64(u32(x1)) << 32) | u64(u32(y1))
		rxy[vi + 2] = (u64(u32(x2)) << 32) | u64(u32(y2))
		rxy[vi + 3] = (u64(u32(x3)) << 32) | u64(u32(y3))
		id0, id1, id2, id3 := e32_vid4(lid_prefix, vi)
		append(&out.vertices, Topo_Vertex{id = id0, x = i64(x0), y = i64(y0), layer_index = li_u32, degree = 2})
		append(&out.vertices, Topo_Vertex{id = id1, x = i64(x1), y = i64(y1), layer_index = li_u32, degree = 2})
		append(&out.vertices, Topo_Vertex{id = id2, x = i64(x2), y = i64(y2), layer_index = li_u32, degree = 2})
		append(&out.vertices, Topo_Vertex{id = id3, x = i64(x3), y = i64(y3), layer_index = li_u32, degree = 2})
		vi += 4
	}
	for vi < nv {
		old := u64(uord[vi])
		vx := ux[old]
		vy := uy[old]
		rxy[vi] = (u64(u32(vx)) << 32) | u64(u32(vy))
		append(
			&out.vertices,
			Topo_Vertex {
				id = ft_stable_id_child(lid_prefix, 11, vi),
				x = i64(vx),
				y = i64(vy),
				layer_index = li_u32,
				degree = 2,
			},
		)
		vi += 1
	}
	// Compact rank-space tie-break (zero uinv loads, branchless packed endpoints)
	// is computed *lazily* for the loop start vertex only, right before each walk.
	// The walk's `a0 ~ a1 ~ cur_s` next-segment selection is order-agnostic (XOR is
	// commutative on interior degree-2 vertices), so only the first segment of each
	// loop needs the comparison; `adj1` is never mutated.
	degen_inc := u64(0)
	local_loop_id := u64(0)

	sentinel: u32 = 0xffff_ffff
	if area64_safe {
		for start_v in 0 ..< nv {
			first_s_u32 := adj0[start_v]
			if first_s_u32 == sentinel {
				continue
			}
			s0 := u64(first_s_u32)
			s1 := u64(adj1[start_v])
			ab0 := seg_ab[s0]
			ab1 := seg_ab[s1]
			nv0 := (ab0 >> 32) ~ (ab0 & 0xffff_ffff) ~ start_v
			nv1 := (ab1 >> 32) ~ (ab1 & 0xffff_ffff) ~ start_v
			cur_s := nv1 < nv0 ? s1 : s0
			adj0[start_v] = sentinel
			pv_off := u64(len(out.path_verts))
			ps_off := u64(len(out.path_segs))
			cur_v := start_v
			area64: i64 = 0
			seg_cnt: u32 = 0
			p0 := rxy[cur_v]
			px := i64(i32(u32(p0 >> 32)))
			py := i64(i32(u32(p0)))
			for {
				append(&out.path_verts, u32(v_off + cur_v))
				append(&out.path_segs, u32(base + cur_s))
				seg_cnt += 1
				ab := seg_ab[cur_s]
				next_v := (ab >> 32) ~ (ab & 0xffff_ffff) ~ cur_v
				pn := rxy[next_v]
				nx := i64(i32(u32(pn >> 32)))
				ny := i64(i32(u32(pn)))
				area64 += px * ny - py * nx
				px = nx
				py = ny
				if next_v == start_v {
					break
				}
				a0 := u64(adj0[next_v])
				a1 := u64(adj1[next_v])
				adj0[next_v] = sentinel
				cur_s = a0 ~ a1 ~ cur_s
				cur_v = next_v
			}
			pid := ft_stable_id_child(lid_prefix, 7, local_loop_id)
			local_loop_id += 1
			w: i8 = 0
			area_out: i128 = 0
			if seg_cnt >= 3 {
				area_out = i128(area64)
				if area64 < 0 {
					w = -1
				} else if area64 > 0 {
					w = 1
				} else {
					w = 0
				}
			}
			pkind: u8 = 1
			if w == 0 {
				degen_inc += 1
				pkind = 3
			}
			append(
				&out.paths,
				Topo_Path {
					area = area_out,
					id = pid,
					vertex_offset = pv_off,
					segment_offset = ps_off,
					layer_index = li_u32,
					vertex_count = seg_cnt,
					segment_count = seg_cnt,
					kind = pkind,
					winding = w,
				},
			)
		}
		append(
			&out.layers,
			Topo_Layer {
				vertex_offset = v_off,
				vertex_count = u32(nv),
				path_offset = p_off,
				path_count = u32(u64(len(out.paths)) - p_off),
			},
		)
		return degen_inc
	}

	for start_v in 0 ..< nv {
		first_s_u32 := adj0[start_v]
		if first_s_u32 == sentinel {
			continue
		}
		s0 := u64(first_s_u32)
		s1 := u64(adj1[start_v])
		ab0 := seg_ab[s0]
		ab1 := seg_ab[s1]
		nv0 := (ab0 >> 32) ~ (ab0 & 0xffff_ffff) ~ start_v
		nv1 := (ab1 >> 32) ~ (ab1 & 0xffff_ffff) ~ start_v
		cur_s := nv1 < nv0 ? s1 : s0
		adj0[start_v] = sentinel
		pv_off := u64(len(out.path_verts))
		ps_off := u64(len(out.path_segs))
		cur_v := start_v
		area: i128 = 0
		seg_cnt: u32 = 0
		p0 := rxy[cur_v]
		px := i64(i32(u32(p0 >> 32)))
		py := i64(i32(u32(p0)))
		for {
			append(&out.path_verts, u32(v_off + cur_v))
			append(&out.path_segs, u32(base + cur_s))
			seg_cnt += 1
			ab := seg_ab[cur_s]
			next_v := (ab >> 32) ~ (ab & 0xffff_ffff) ~ cur_v
			pn := rxy[next_v]
			nx := i64(i32(u32(pn >> 32)))
			ny := i64(i32(u32(pn)))
			area += i128(px) * i128(ny) - i128(py) * i128(nx)
			px = nx
			py = ny
			if next_v == start_v {
				break
			}
			a0 := u64(adj0[next_v])
			a1 := u64(adj1[next_v])
			adj0[next_v] = sentinel
			cur_s = a0 ~ a1 ~ cur_s
			cur_v = next_v
		}
		pid := ft_stable_id_child(lid_prefix, 7, local_loop_id)
		local_loop_id += 1
		w: i8 = 0
		if seg_cnt >= 3 {
			w = e32_i128_sign(area)
		} else {
			area = 0
			w = 0
		}
		pkind: u8 = 1
		if w == 0 {
			degen_inc += 1
			pkind = 3
		}
		append(
			&out.paths,
			Topo_Path {
				area = area,
				id = pid,
				vertex_offset = pv_off,
				segment_offset = ps_off,
				layer_index = li_u32,
				vertex_count = seg_cnt,
				segment_count = seg_cnt,
				kind = pkind,
				winding = w,
			},
		)
	}
	append(
		&out.layers,
		Topo_Layer {
			vertex_offset = v_off,
			vertex_count = u32(nv),
			path_offset = p_off,
			path_count = u32(u64(len(out.paths)) - p_off),
		},
	)
	return degen_inc
}

// ---------------------------------------------------------------------------
// General-degree layer walk (CSR adjacency). Replaces the per-layer
// `m2_ref_layer_from_segs32` allocation fallback for non-manifold/open layers.
// ---------------------------------------------------------------------------

@(private = "file")
e32_cross_term :: #force_inline proc(ax, ay, bx, by: i64) -> i128 {
	lim :: i64(1_000_000_000)
	if ax >= -lim && ax <= lim && ay >= -lim && ay <= lim &&
	   bx >= -lim && bx <= lim && by >= -lim && by <= lim {
		return i128(ax * by - ay * bx)
	}
	return i128(ax) * i128(by) - i128(ay) * i128(bx)
}

@(private = "file", cold)
e32_topo_general_layer :: proc(
	lid_prefix: u64,
	li_u32: u32,
	base, cnt, nv: u64,
	v_off, p_off: u64,
	vis_mark: u8,
	ux, uy: []i32,
	uord, uinv: []u32,
	seg_ab: []u64,
	deg, csr_off, csr_cur, csr_seg, csr_nb: []u32,
	walk_next, walk_seg: []u32,
	vis: []u8,
	rxy: []u64,
	out: ^Topo_Result,
) -> (i32, u64, u64, u64) {
	e2 := cnt * 2
	if nv > u64(len(uinv)) || nv + 1 > u64(len(csr_off)) || nv > u64(len(csr_cur)) ||
	   nv > u64(len(deg)) || nv > u64(len(walk_next)) || nv > u64(len(walk_seg)) ||
	   e2 > u64(len(csr_seg)) || e2 > u64(len(csr_nb)) || cnt > u64(len(seg_ab)) ||
	   cnt > u64(len(vis)) || nv > u64(len(uord)) ||
	   nv > u64(len(ux)) || nv > u64(len(uy)) || nv > u64(len(rxy)) {
		return -1, 0, 0, 0
	}
	for vi in 0 ..< nv {
		deg[vi] = 0
		walk_next[vi] = 0
		walk_seg[vi] = 0
	}
	for k in 0 ..< cnt {
		ab := seg_ab[k]
		va := u64(uinv[ab >> 32])
		vb := u64(uinv[ab & 0xffff_ffff])
		seg_ab[k] = (va << 32) | vb
		deg[va] += 1
		deg[vb] += 1
	}
	acc := u32(0)
	nm_inc := u64(0)
	for vi in 0 ..< nv {
		csr_off[vi] = acc
		csr_cur[vi] = acc
		d := deg[vi]
		if d > 2 {
			nm_inc += 1
		}
		acc += d
		old := u64(uord[vi])
		vx := ux[old]
		vy := uy[old]
		rxy[vi] = (u64(u32(vx)) << 32) | u64(u32(vy))
		append(
			&out.vertices,
			Topo_Vertex {
				id = ft_stable_id_child(lid_prefix, 11, vi),
				x = i64(vx),
				y = i64(vy),
				layer_index = li_u32,
				degree = d,
			},
		)
	}
	csr_off[nv] = acc
	for k in 0 ..< cnt {
		ab := seg_ab[k]
		va := ab >> 32
		vb := ab & 0xffff_ffff
		ku := u32(k)
		p := u64(csr_cur[va])
		csr_seg[p] = ku
		csr_nb[p] = u32(vb)
		csr_cur[va] = u32(p + 1)
		q := u64(csr_cur[vb])
		csr_seg[q] = ku
		csr_nb[q] = u32(va)
		csr_cur[vb] = u32(q + 1)
	}
	open_inc := u64(0)
	degen_inc := u64(0)
	segs_emitted := u64(0)
	local_loops := u64(0)
	local_chains := u64(0)
	cursor0 := u64(0)
	cursor1 := u64(0)
	for segs_emitted < cnt {
		start_v := u64(0)
		found_start := false
		for cursor0 < nv {
			if deg[cursor0] == 1 {
				s0 := u64(csr_seg[u64(csr_off[cursor0])])
				if vis[s0] != vis_mark {
					start_v = cursor0
					found_start = true
					break
				}
			}
			cursor0 += 1
		}
		if !found_start {
			for cursor1 < nv {
				os := u64(csr_off[cursor1])
				oe := u64(csr_off[cursor1 + 1])
				has_u := false
				for sc in os ..< oe {
					if vis[u64(csr_seg[sc])] != vis_mark {
						has_u = true
						break
					}
				}
				if has_u {
					start_v = cursor1
					found_start = true
					break
				}
				cursor1 += 1
			}
		}
		if !found_start {
			break
		}
		cur_v := start_v
		for {
			os := u64(csr_off[cur_v])
			oe := u64(csr_off[cur_v + 1])
			best_seg := u64(0)
			best_nv := u64(0)
			has_best := false
			for sc in os ..< oe {
				cs := u64(csr_seg[sc])
				if vis[cs] == vis_mark {
					continue
				}
				cnv := u64(csr_nb[sc])
				if !has_best || cnv < best_nv {
					best_seg = cs
					best_nv = cnv
					has_best = true
				}
			}
			if !has_best {
				if cur_v != start_v {
					pv_st := u64(len(out.path_verts))
					ps_st := u64(len(out.path_segs))
					ev := start_v
					for {
						append(&out.path_verts, u32(v_off + ev))
						wn := walk_next[ev]
						if wn == 0 {
							break
						}
						append(&out.path_segs, u32(base + u64(walk_seg[ev])))
						walk_next[ev] = 0
						walk_seg[ev] = 0
						ev = u64(wn - 1)
					}
					sc_c := u64(len(out.path_segs)) - ps_st
					segs_emitted += sc_c
					cid := ft_stable_id_child(lid_prefix, 12, local_chains)
					local_chains += 1
					open_inc += 1
					append(
						&out.paths,
						Topo_Path {
							area = 0,
							id = cid,
							vertex_offset = pv_st,
							segment_offset = ps_st,
							layer_index = li_u32,
							vertex_count = u32(u64(len(out.path_verts)) - pv_st),
							segment_count = u32(sc_c),
							kind = 2,
							winding = 0,
						},
					)
				}
				break
			}
			vis[best_seg] = vis_mark
			walk_next[cur_v] = u32(best_nv + 1)
			walk_seg[cur_v] = u32(best_seg)
			if walk_next[best_nv] != 0 {
				pv_st2 := u64(len(out.path_verts))
				ps_st2 := u64(len(out.path_segs))
				ev2 := best_nv
				area: i128 = 0
				fx: i64 = 0
				fy: i64 = 0
				px: i64 = 0
				py: i64 = 0
				first_pt := true
				for {
					append(&out.path_verts, u32(v_off + ev2))
					pp := rxy[ev2]
					vx := i64(i32(u32(pp >> 32)))
					vy := i64(i32(u32(pp)))
					if first_pt {
						fx = vx
						fy = vy
						px = vx
						py = vy
						first_pt = false
					} else {
						area += e32_cross_term(px, py, vx, vy)
						px = vx
						py = vy
					}
					wn2 := walk_next[ev2]
					if wn2 == 0 {
						break
					}
					append(&out.path_segs, u32(base + u64(walk_seg[ev2])))
					walk_next[ev2] = 0
					walk_seg[ev2] = 0
					ev2 = u64(wn2 - 1)
					if ev2 == best_nv {
						break
					}
				}
				pvc := u64(len(out.path_verts)) - pv_st2
				psc := u64(len(out.path_segs)) - ps_st2
				segs_emitted += psc
				w: i8 = 0
				if pvc >= 3 {
					area += e32_cross_term(px, py, fx, fy)
					w = e32_i128_sign(area)
				} else {
					area = 0
				}
				pid := ft_stable_id_child(lid_prefix, 7, local_loops)
				local_loops += 1
				pkind: u8 = 1
				if w == 0 {
					degen_inc += 1
					pkind = 3
				}
				append(
					&out.paths,
					Topo_Path {
						area = area,
						id = pid,
						vertex_offset = pv_st2,
						segment_offset = ps_st2,
						layer_index = li_u32,
						vertex_count = u32(pvc),
						segment_count = u32(psc),
						kind = pkind,
						winding = w,
					},
				)
				if best_nv == start_v {
					break
				}
			}
			cur_v = best_nv
		}
	}
	append(
		&out.layers,
		Topo_Layer {
			vertex_offset = v_off,
			vertex_count = u32(nv),
			path_offset = p_off,
			path_count = u32(u64(len(out.paths)) - p_off),
		},
	)
	return 0, open_inc, degen_inc, nm_inc
}

// ---------------------------------------------------------------------------
// Per-layer driver.
// ---------------------------------------------------------------------------

@(private = "file")
e32_topo_all :: proc(
	seg_mut: []E2e_Seg32,
	lo_mut: []u64,
	lc_mut: []u32,
	lids_v: []u64,
	layer_n: u64,
	ht: []Ht_Slot32,
	ux, uy: []i32,
	uord, uinv, adj0, adj1: []u32,
	seg_ab: []u64,
	vis: []u8,
	pk, pt: []u64,
	csr_off, csr_cur, csr_seg, csr_nb, csr_ws: []u32,
	init_stamp: u32,
	init_vis_gen: u8,
	out: ^Topo_Result,
) -> (i32, u32, u8) {
	cur_stamp := init_stamp
	cur_vis_gen := init_vis_gen
	open_total := u64(0)
	degen_total := u64(0)
	nm_total := u64(0)
	sentinel: u32 = 0xffff_ffff
	base_prefix := fnv_u32_le(FNV_OFFSET, 1)

	for li in 0 ..< layer_n {
		base := lo_mut[li]
		cnt := u64(lc_mut[li])
		v_off := u64(len(out.vertices))
		p_off := u64(len(out.paths))
		if cnt == 0 {
			append(
				&out.layers,
				Topo_Layer{vertex_offset = v_off, vertex_count = 0, path_offset = p_off, path_count = 0},
			)
			continue
		}
		lid := lids_v[li]
		lid_prefix := fnv_u64_le(base_prefix, lid)
		li_u32 := u32(li)
		if cur_stamp >= 0xffff_fffe {
			e32_reset_stamps(ht)
			cur_stamp = 1
		} else {
			cur_stamp += 1
		}
		cap := u64(16)
		target := cnt * 2 + cnt
		for cap < target {
			cap <<= 1
		}
		mask := cap - 1

		nv, min_x, max_x, min_y, max_y := e32_cluster_layer(seg_mut, base, cnt, mask, cur_stamp, ht, ux, uy, seg_ab)
		pure_deg2 := nv == cnt
		x_span := u64(i64(max_x) - i64(min_x))
		y_span := u64(i64(max_y) - i64(min_y))
		if !e32_pack_verts(uord, uinv, pk, pt, ux, uy, nv, min_x, min_y, x_span, y_span) {
			for i in 0 ..< nv {
				uord[i] = u32(i)
			}
			e32_sort_verts_fallback(uord, ux, uy, nv)
			for r in 0 ..< nv {
				uinv[u64(uord[r])] = u32(r)
			}
		}
		if pure_deg2 {
			pure_deg2 = e32_remap_and_adj(nv, cnt, sentinel, uinv, seg_ab, adj0, adj1)
		}
		if pure_deg2 {
			lim32: i32 = 1_000_000
			area64_safe := nv <= 2_000_000 &&
				min_x >= -lim32 && max_x <= lim32 && min_y >= -lim32 && max_y <= lim32
			dinc := e32_topo_pure_layer(
				lid_prefix, li_u32, base, cnt, nv, v_off, p_off, area64_safe, cur_vis_gen,
				ux, uy, uord, seg_ab, adj0, adj1, vis, pk, out,
			)
			if dinc == 0xffff_ffff_ffff_ffff {
				return -1, cur_stamp, cur_vis_gen
			}
			degen_total += dinc
		} else {
			// Generation-stamped `vis`: bump per layer, only zero on 255 -> 1 wrap.
			if cur_vis_gen == 255 {
				for i in 0 ..< len(vis) {
					vis[i] = 0
				}
				cur_vis_gen = 1
			} else {
				cur_vis_gen += 1
			}
			// If e32_remap_and_adj already ran (nv == cnt) and failed, seg_ab
			// is ALREADY fully remapped -> identity uinv.
			if nv == cnt {
				for r in 0 ..< nv {
					uinv[r] = u32(r)
				}
			}
			gr0, gr1, gr2, gr3 := e32_topo_general_layer(
				lid_prefix, li_u32, base, cnt, nv, v_off, p_off, cur_vis_gen,
				ux, uy, uord, uinv, seg_ab,
				adj1, csr_off, csr_cur, csr_seg, csr_nb,
				adj0, csr_ws, vis, pk, out,
			)
			if gr0 != 0 {
				return gr0, cur_stamp, cur_vis_gen
			}
			open_total += gr1
			degen_total += gr2
			nm_total += gr3
		}
	}
	out.open_chain_count = open_total
	out.degen_loop_count = degen_total
	out.non_manifold_count = nm_total
	return 0, cur_stamp, cur_vis_gen
}

// ---------------------------------------------------------------------------
// Public entry point.
// Returns (rc, p1_us, p2_us, topo_us, pair_count, raw_segs, kept, collapsed).
// ---------------------------------------------------------------------------

e32_slice_to_topo :: proc(
	m: Mesh,
	s: Schedule,
	ws: ^E32_Workspace,
	out: ^Topo_Result,
) -> (rc: i32, p1_us, p2_us, topo_us: f64, pairs, raw, kept, collapsed: u64) {
	t0 := time.tick_now()
	tri_n := u64(len(m.tri_ids))
	layer_n := u64(len(s.layer_z))
	v_n := u64(len(m.vertex_z))
	if layer_n == 0 || tri_n == 0 || v_n == 0 {
		return -1, 0, 0, 0, 0, 0, 0, 0
	}
	if u64(len(s.layer_ids)) != layer_n || u64(len(m.tri_a)) != tri_n || u64(len(m.tri_b)) != tri_n || u64(len(m.tri_c)) != tri_n {
		return -1, 0, 0, 0, 0, 0, 0, 0
	}
	if u64(len(m.vertex_x)) != v_n || u64(len(m.vertex_y)) != v_n {
		return -1, 0, 0, 0, 0, 0, 0, 0
	}

	lz_v := s.layer_z
	lids_v := s.layer_ids
	vx_v := m.vertex_x
	vy_v := m.vertex_y
	vz_v := m.vertex_z
	ta_v := m.tri_a
	tb_v := m.tri_b
	tc_v := m.tri_c
	tids_v := m.tri_ids

	prev_lz := lz_v[0]
	if prev_lz < -MAX_PLANAR_UM || prev_lz > MAX_PLANAR_UM {
		return -5, 0, 0, 0, 0, 0, 0, 0
	}
	for vli in 1 ..< layer_n {
		cur_lz := lz_v[vli]
		if cur_lz < -MAX_PLANAR_UM || cur_lz > MAX_PLANAR_UM || cur_lz <= prev_lz {
			return -5, 0, 0, 0, 0, 0, 0, 0
		}
		prev_lz = cur_lz
	}

	step: i64 = 0
	inv_step: f64 = 0.0
	if layer_n >= 2 {
		d0 := lz_v[1] - lz_v[0]
		if d0 > 0 {
			regular := true
			for li in 2 ..< layer_n {
				if (lz_v[li] - lz_v[li - 1]) != d0 {
					regular = false
					break
				}
			}
			if regular {
				step = d0
				inv_step = 1.0 / f64(d0)
			}
		}
	}
	z0_l := lz_v[0]
	z0_f := f64(z0_l)
	z_last_l := lz_v[layer_n - 1]
	z_last_f := f64(z_last_l)
	z1_l := layer_n >= 2 ? lz_v[1] : z0_l
	z1_f := f64(z1_l)
	step_f := f64(step)

	e32_ensure(&ws.tri_span, tri_n)
	e32_ensure(&ws.layer_diff, layer_n + 1)
	e32_ensure(&ws.layer_off, layer_n)
	e32_ensure(&ws.layer_cur, layer_n + 1)
	e32_ensure(&ws.layer_cnt, layer_n)

	ts_mut := ws.tri_span[:]
	diff_mut := ws.layer_diff[:]
	lo_mut := ws.layer_off[:]
	cur_mut := ws.layer_cur[:]
	lc_mut := ws.layer_cnt[:]

	p1_rc, seq_mesh, _ := fm1_pass1_count(
		vx_v, vy_v, vz_v, ta_v, tb_v, tc_v, tids_v, lz_v, v_n, tri_n, layer_n,
		step, inv_step, z0_f, z1_l, z1_f, z_last_f, step_f, false, ts_mut, diff_mut,
	)
	if p1_rc != 0 {
		return p1_rc, 0, 0, 0, 0, 0, 0, 0
	}

	running := u64(0)
	pair_total := u64(0)
	for lk in 0 ..< layer_n {
		running += diff_mut[lk]
		lo_mut[lk] = pair_total
		cur_mut[lk] = pair_total
		pair_total += running
	}

	e32_ensure(&ws.seg_buf, pair_total)
	seg_mut := ws.seg_buf[:]
	t1 := time.tick_now()

	p2_rc, p2_raw, p2_col, _ := e32_pass2_slice(
		vx_v, vy_v, vz_v, ta_v, tb_v, tc_v, lz_v, ts_mut,
		tri_n, layer_n, step, inv_step, z1_l, z1_f, z_last_f, step_f, seq_mesh,
		cur_mut, seg_mut,
	)
	if p2_rc != 0 {
		return p2_rc, 0, 0, 0, 0, 0, 0, 0
	}
	t2 := time.tick_now()

	kept_total := u64(0)
	max_cnt := u64(16)
	for li in 0 ..< layer_n {
		c := cur_mut[li] - lo_mut[li]
		lc_mut[li] = u32(c)
		kept_total += c
		if c > max_cnt {
			max_cnt = c
		}
	}

	clear(&out.layers)
	clear(&out.vertices)
	clear(&out.paths)
	clear(&out.path_verts)
	clear(&out.path_segs)
	out.open_chain_count = 0
	out.degen_loop_count = 0
	out.non_manifold_count = 0
	reserve(&out.layers, int(layer_n))
	reserve(&out.vertices, int(kept_total))
	reserve(&out.path_verts, int(kept_total))
	reserve(&out.path_segs, int(kept_total))

	max_cap := u64(16)
	target_max := max_cnt * 2 + max_cnt
	for max_cap < target_max {
		max_cap <<= 1
	}
	max_pts := max_cnt * 2

	e32_ensure(&ws.ht, max_cap)
	e32_ensure(&ws.ux, max_pts)
	e32_ensure(&ws.uy, max_pts)
	e32_ensure(&ws.uord, max_pts)
	e32_ensure(&ws.uinv, max_pts)
	e32_ensure(&ws.adj0, max_pts)
	e32_ensure(&ws.adj1, max_pts)
	e32_ensure(&ws.seg_ab, max_cnt)
	e32_ensure(&ws.vis, max_cnt)
	e32_ensure(&ws.pack_keys, max_pts)
	e32_ensure(&ws.pack_tmp, max_pts)
	e32_ensure(&ws.csr_off, max_pts + 1)
	e32_ensure(&ws.csr_cur, max_pts)
	e32_ensure(&ws.csr_seg, max_pts)
	e32_ensure(&ws.csr_nb, max_pts)
	e32_ensure(&ws.csr_ws, max_pts)

	ht := ws.ht[:]
	ux := ws.ux[:]
	uy := ws.uy[:]
	uord := ws.uord[:]
	uinv := ws.uinv[:]
	adj0 := ws.adj0[:]
	adj1 := ws.adj1[:]
	seg_ab := ws.seg_ab[:]
	vis := ws.vis[:]
	pk := ws.pack_keys[:]
	pt := ws.pack_tmp[:]
	csr_off := ws.csr_off[:]
	csr_cur := ws.csr_cur[:]
	csr_seg := ws.csr_seg[:]
	csr_nb := ws.csr_nb[:]
	csr_ws := ws.csr_ws[:]

	tr_rc, tr_stamp, tr_vis_gen := e32_topo_all(
		seg_mut, lo_mut, lc_mut, lids_v, layer_n,
		ht, ux, uy, uord, uinv, adj0, adj1,
		seg_ab, vis, pk, pt,
		csr_off, csr_cur, csr_seg, csr_nb, csr_ws,
		ws.stamp, ws.vis_gen, out,
	)
	if tr_rc != 0 {
		return tr_rc, 0, 0, 0, 0, 0, 0, 0
	}
	t3 := time.tick_now()

	ws.stamp = tr_stamp
	ws.vis_gen = tr_vis_gen

	return 0, f64(time.tick_diff(t0, t1)) / 1000.0, f64(time.tick_diff(t1, t2)) / 1000.0, f64(time.tick_diff(t2, t3)) / 1000.0, pair_total, p2_raw, kept_total, p2_col
}
