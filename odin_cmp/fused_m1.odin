package main

// === Fused M1 Slicer — Odin port of src/fused_m1.blood (1:1) ===
//
// Types/helpers (`Mesh`, `Schedule`, `FNV_*`, `FM1_FNV_P5`, `FUSED_U_BITS`,
// `FUSED_MIN_NORMAL`, `MAX_PLANAR_UM`, `round_half_away`, `fnv_u8`,
// `fnv_u32_le`, `fnv_u64_le`, `fnv_i64_le`) come from the sibling `types.odin`
// in `package main` and are NOT redefined here.
//
// Exact-predicate helpers (`plane_side_exact`, `tri_zero_area`,
// `tri_plane_intersect`, `I128`, ...) are local `@(private="file")` verbatim
// ports of `src/common_i128.blood` + `src/m1.blood` so the fused slicer is
// bit-exact without depending on the non-fused module.

import "base:intrinsics"
import "core:math"
import "core:math/bits"
import "core:time"

// --- constants local to this file (not part of the types.odin contract) ---

FM1_PACK_SPAN :: u64(1_048_575)
FM1_PACK_MAX_N :: u64(16_777_215)
FM1_I32_MIN_I64 :: i64(-2_147_483_648)
FM1_I32_MAX_I64 :: i64(2_147_483_647)
FM1_MAX_MM_F64 :: f64(1_000_000_000.0)

// === Local exact 128-bit integer port (src/common_i128.blood) ===

@(private = "file")
Fm1_I128 :: struct {
	lo: u64,
	hi: i64,
}

@(private = "file")
Fm1_PlaneSideRes :: struct {
	side: i8,
	path: u8,
}

@(private = "file")
Fm1_TriPlaneRes :: struct {
	ax: f64,
	ay: f64,
	bx: f64,
	by: f64,
	edge_a: u8,
	edge_b: u8,
	exact_preds: u8,
	kind: u8,
}

@(private = "file")
Fm1_Term128 :: struct {
	lo: u64,
	hi: i64,
	exp: i32,
}

@(private = "file")
fm1_i128_zero :: proc() -> Fm1_I128 {
	return Fm1_I128{lo = 0, hi = 0}
}

@(private = "file")
fm1_i128_neg :: proc(a: Fm1_I128) -> Fm1_I128 {
	if a.lo == 0 && a.hi == 0 {
		return a
	}
	nlo := 0 - a.lo
	carry := u64(0)
	if nlo != 0 {
		carry = 1
	}
	nhi := i64((0 - u64(a.hi)) - carry)
	return Fm1_I128{lo = nlo, hi = nhi}
}

@(private = "file")
fm1_i128_add :: proc(a: Fm1_I128, b: Fm1_I128) -> Fm1_I128 {
	lo := a.lo + b.lo
	carry := u64(0)
	if lo < a.lo {
		carry = 1
	}
	hi := i64((u64(a.hi) + u64(b.hi) + carry))
	return Fm1_I128{lo = lo, hi = hi}
}

@(private = "file")
fm1_i128_cmp :: proc(a: Fm1_I128, b: Fm1_I128) -> i8 {
	if a.hi < b.hi { return -1 }
	if a.hi > b.hi { return 1 }
	if a.lo < b.lo { return -1 }
	if a.lo > b.lo { return 1 }
	return 0
}

@(private = "file")
fm1_i128_mul_u64 :: proc(a: u64, b: u64) -> Fm1_I128 {
	a0 := a & 0xffff_ffff
	a1 := a >> 32
	b0 := b & 0xffff_ffff
	b1 := b >> 32
	p00 := a0 * b0
	p01 := a0 * b1
	p10 := a1 * b0
	p11 := a1 * b1
	mid1 := (p00 >> 32) + (p01 & 0xffff_ffff)
	mid2 := mid1 + (p10 & 0xffff_ffff)
	lo := (p00 & 0xffff_ffff) | (mid2 << 32)
	hi := p11 + (p01 >> 32) + (p10 >> 32) + (mid2 >> 32)
	return Fm1_I128{lo = lo, hi = i64(hi)}
}

@(private = "file")
fm1_i128_mul_i64 :: proc(a: i64, b: i64) -> Fm1_I128 {
	neg_a := a < 0
	neg_b := b < 0
	ua := u64(a)
	if neg_a { ua = 0 - ua }
	ub := u64(b)
	if neg_b { ub = 0 - ub }
	p := fm1_i128_mul_u64(ua, ub)
	if neg_a != neg_b && (p.lo != 0 || p.hi != 0) {
		return fm1_i128_neg(p)
	}
	return p
}

@(private = "file")
fm1_i128_shl :: proc(a: Fm1_I128, shift: u32) -> Fm1_I128 {
	if shift == 0 { return a }
	if shift >= 128 { return fm1_i128_zero() }
	sh := u64(shift)
	if shift >= 64 {
		s := sh - 64
		return Fm1_I128{lo = 0, hi = i64(a.lo << s)}
	}
	r := 64 - sh
	hi_u := (u64(a.hi) << sh) | (a.lo >> r)
	return Fm1_I128{lo = a.lo << sh, hi = i64(hi_u)}
}

@(private = "file")
fm1_i128_shr_s :: proc(a: Fm1_I128, shift: u32) -> Fm1_I128 {
	if shift == 0 { return a }
	if shift >= 128 {
		if a.hi < 0 {
			return Fm1_I128{lo = 0xffff_ffff_ffff_ffff, hi = -1}
		}
		return fm1_i128_zero()
	}
	sh := u64(shift)
	if shift >= 64 {
		s := uint(sh - 64)
		lo_s := a.hi >> s
		hi_s := i64(0)
		if a.hi < 0 { hi_s = -1 }
		return Fm1_I128{lo = u64(lo_s), hi = hi_s}
	}
	r := 64 - sh
	lo_u := (a.lo >> sh) | (u64(a.hi) << r)
	return Fm1_I128{lo = lo_u, hi = a.hi >> uint(sh)}
}

// === Local exact geometry predicates (src/m1.blood) ===

@(private = "file")
fm1_plane_side_mag_order :: proc(z_mag: f64, plane_mag_um: u64) -> i8 {
	b := transmute(u64)f64(z_mag)
	exp_bits := (b >> 52) & 0x7ff
	frac := b & 0x000f_ffff_ffff_ffff
	sig := frac
	if exp_bits != 0 {
		sig = frac | (u64(1) << 52)
	}
	exp: i32
	if exp_bits == 0 {
		exp = -1074
	} else {
		exp = i32(exp_bits) - 1023 - 52
	}
	left := fm1_i128_mul_u64(sig, 1000)
	right := Fm1_I128{lo = plane_mag_um, hi = 0}
	if exp >= 0 {
		left = fm1_i128_shl(left, u32(exp))
	} else {
		shift := -exp
		if shift > 63 { return -1 }
		right = fm1_i128_shl(right, u32(shift))
	}
	return fm1_i128_cmp(left, right)
}

@(private = "file")
fm1_plane_side_exact :: proc(z: f64, plane_um: i64) -> i8 {
	if z == 0.0 {
		if plane_um < 0 { return 1 }
		if plane_um > 0 { return -1 }
		return 0
	}
	if plane_um == 0 {
		if z < 0.0 { return -1 }
		return 1
	}
	if z < 0.0 && plane_um > 0 { return -1 }
	if z > 0.0 && plane_um < 0 { return 1 }
	z_mag := z
	if z < 0.0 { z_mag = -z }
	p_mag_u := u64(plane_um)
	if plane_um < 0 { p_mag_u = 0 - p_mag_u }
	ord := fm1_plane_side_mag_order(z_mag, p_mag_u)
	if z < 0.0 { return -ord }
	return ord
}

@(private = "file")
fm1_plane_side_classify :: proc(z: f64, plane_um: i64) -> Fm1_PlaneSideRes {
	if math.is_nan(z) || math.is_inf(z) {
		return Fm1_PlaneSideRes{side = 0, path = 2}
	}
	if math.abs(z) > FM1_MAX_MM_F64 || plane_um < -MAX_PLANAR_UM || plane_um > MAX_PLANAR_UM {
		return Fm1_PlaneSideRes{side = 0, path = 3}
	}
	scaled_z := z * 1000.0
	plane_val := f64(plane_um)
	diff := scaled_z - plane_val
	u := transmute(f64)u64(FUSED_U_BITS)
	err_bound := (4.0 * u) * (math.abs(scaled_z) + math.abs(plane_val))
	if math.abs(diff) > err_bound {
		s: i8 = 1
		if diff < 0.0 { s = -1 }
		return Fm1_PlaneSideRes{side = s, path = 0}
	}
	return Fm1_PlaneSideRes{side = fm1_plane_side_exact(z, plane_um), path = 1}
}

@(private = "file")
fm1_frexp_parts :: proc(x: f64) -> (i64, i32) {
	if x == 0.0 { return 0, 0 }
	b := transmute(u64)f64(x)
	sign := b >> 63
	exp_bits := i32((b >> 52) & 0x7ff)
	sig := b & 0x000f_ffff_ffff_ffff
	exp: i32
	if exp_bits == 0 {
		shift: i32 = 0
		for (sig & (u64(1) << 52)) == 0 {
			sig = sig << 1
			shift = shift + 1
		}
		exp = -1021 - shift
	} else {
		sig = sig | (u64(1) << 52)
		exp = exp_bits - 1022
	}
	mant: i64 = i64(sig)
	if sign != 0 { mant = 0 - mant }
	return mant, exp
}

@(private = "file")
fm1_proj_zero_area :: proc(x0, x1, x2: f64, y0, y1, y2: f64) -> bool {
	if (x0 == x1 && x1 == x2) || (y0 == y1 && y1 == y2) {
		return true
	}
	left := (x1 - x0) * (y2 - y0)
	right := (x2 - x0) * (y1 - y0)
	f64_min := transmute(f64)u64(FUSED_MIN_NORMAL)
	u := transmute(f64)u64(FUSED_U_BITS)
	bound := math.max(f64_min, (8.0 * u) * (math.abs(left) + math.abs(right)))
	if math.abs(left - right) > bound {
		return false
	}
	fx0, xe0 := fm1_frexp_parts(x0)
	fx1, xe1 := fm1_frexp_parts(x1)
	fx2, xe2 := fm1_frexp_parts(x2)
	fy0, ye0 := fm1_frexp_parts(y0)
	fy1, ye1 := fm1_frexp_parts(y1)
	fy2, ye2 := fm1_frexp_parts(y2)
	xs := [3]i64{fx0, fx1, fx2}
	xe := [3]i32{xe0, xe1, xe2}
	ys := [3]i64{fy0, fy1, fy2}
	ye := [3]i32{ye0, ye1, ye2}

	zterm := Fm1_Term128{lo = 0, hi = 0, exp = 0}
	terms := [6]Fm1_Term128{zterm, zterm, zterm, zterm, zterm, zterm}
	for i in 0 ..< 3 {
		nxt := i + 1
		if i + 1 == 3 { nxt = 0 }
		prv := i + 2
		if i + 2 >= 3 { prv = i + 2 - 3 }
		p_pos := fm1_i128_mul_i64(xs[i], ys[nxt])
		p_neg := fm1_i128_neg(fm1_i128_mul_i64(xs[i], ys[prv]))
		terms[2 * i] = Fm1_Term128{lo = p_pos.lo, hi = p_pos.hi, exp = xe[i] + ye[nxt]}
		terms[2 * i + 1] = Fm1_Term128{lo = p_neg.lo, hi = p_neg.hi, exp = xe[i] + ye[prv]}
	}
	for ii in 1 ..< 6 {
		key := terms[ii]
		jj := ii
		for jj > 0 && terms[jj - 1].exp > key.exp {
			terms[jj] = terms[jj - 1]
			jj = jj - 1
		}
		terms[jj] = key
	}
	sum := fm1_i128_zero()
	exp: i32 = 0
	for k in 0 ..< 6 {
		t := terms[k]
		if t.lo == 0 && t.hi == 0 { continue }
		if sum.lo != 0 || sum.hi != 0 {
			sh := t.exp - exp
			if sh >= 128 { return false }
			ush := u32(sh)
			shifted := fm1_i128_shr_s(sum, ush)
			back := fm1_i128_shl(shifted, ush)
			if back.lo != sum.lo || back.hi != sum.hi { return false }
			sum = shifted
		}
		sum = fm1_i128_add(sum, Fm1_I128{lo = t.lo, hi = t.hi})
		exp = t.exp
	}
	return sum.lo == 0 && sum.hi == 0
}

@(private = "file")
fm1_tri_zero_area :: proc(x0, x1, x2: f64, y0, y1, y2: f64, z0, z1, z2: f64) -> bool {
	if !fm1_proj_zero_area(x0, x1, x2, y0, y1, y2) { return false }
	if !fm1_proj_zero_area(y0, y1, y2, z0, z1, z2) { return false }
	return fm1_proj_zero_area(z0, z1, z2, x0, x1, x2)
}

@(private = "file")
fm1_tri_edge_from_verts :: proc(a, b: u64) -> u8 {
	mn := a
	mx := b
	if b < a {
		mn = b
		mx = a
	}
	if mn == 0 && mx == 1 { return 1 }
	if mn == 1 && mx == 2 { return 2 }
	if mn == 0 && mx == 2 { return 3 }
	return 0
}

@(private = "file")
fm1_tri_plane_intersect :: proc(
	x0, x1, x2: f64,
	y0, y1, y2: f64,
	z0, z1, z2: f64,
	plane_z: i64,
) -> Fm1_TriPlaneRes {
	plane_um := f64(plane_z)
	u := transmute(f64)u64(FUSED_U_BITS)
	margin := (6.0 * 2.0 * 1_000_000_000_000.0) * u
	xs := [3]f64{x0, x1, x2}
	ys := [3]f64{y0, y1, y2}
	zs := [3]f64{z0, z1, z2}
	sides := [3]i8{0, 0, 0}
	dists := [3]f64{0.0, 0.0, 0.0}
	on_cnt: u8 = 0
	above_cnt: u8 = 0
	below_cnt: u8 = 0
	exact_cnt: u8 = 0

	for vi in 0 ..< 3 {
		d := intrinsics.fused_mul_add(zs[vi], 1000.0, -plane_um)
		dists[vi] = d
		if d > margin {
			sides[vi] = 1
			above_cnt = above_cnt + 1
			continue
		}
		if d < -margin {
			sides[vi] = -1
			below_cnt = below_cnt + 1
			continue
		}
		ps := fm1_plane_side_classify(zs[vi], plane_z)
		if ps.path >= 2 {
			return Fm1_TriPlaneRes{ax = 0.0, ay = 0.0, bx = 0.0, by = 0.0, edge_a = 0, edge_b = 0, exact_preds = 0, kind = 255}
		}
		sides[vi] = ps.side
		if ps.path == 1 { exact_cnt = exact_cnt + 1 }
		if ps.side < 0 {
			below_cnt = below_cnt + 1
		} else if ps.side > 0 {
			above_cnt = above_cnt + 1
		} else {
			on_cnt = on_cnt + 1
		}
	}

	if on_cnt >= 2 && fm1_tri_zero_area(x0, x1, x2, y0, y1, y2, z0, z1, z2) {
		return Fm1_TriPlaneRes{ax = 0.0, ay = 0.0, bx = 0.0, by = 0.0, edge_a = 0, edge_b = 0, exact_preds = exact_cnt, kind = 5}
	}
	if on_cnt == 3 {
		return Fm1_TriPlaneRes{ax = 0.0, ay = 0.0, bx = 0.0, by = 0.0, edge_a = 0, edge_b = 0, exact_preds = exact_cnt, kind = 4}
	}
	if on_cnt == 2 {
		on_v0: u64 = 0
		on_v1: u64 = 0
		found: u64 = 0
		for oi in 0 ..< 3 {
			if sides[oi] == 0 {
				if found == 0 { on_v0 = u64(oi) } else { on_v1 = u64(oi) }
				found = found + 1
			}
		}
		pax := xs[on_v0]
		pay := ys[on_v0]
		pbx := xs[on_v1]
		pby := ys[on_v1]
		ec := fm1_tri_edge_from_verts(on_v0, on_v1)
		if pbx < pax || (pbx == pax && pby < pay) {
			tx := pax
			ty := pay
			pax = pbx
			pay = pby
			pbx = tx
			pby = ty
		}
		return Fm1_TriPlaneRes{ax = pax, ay = pay, bx = pbx, by = pby, edge_a = ec, edge_b = ec, exact_preds = exact_cnt, kind = 3}
	}
	if on_cnt == 1 && (above_cnt == 0 || below_cnt == 0) {
		return Fm1_TriPlaneRes{ax = 0.0, ay = 0.0, bx = 0.0, by = 0.0, edge_a = 0, edge_b = 0, exact_preds = exact_cnt, kind = 2}
	}
	if above_cnt == 0 || above_cnt == 3 {
		kind: u8 = 0
		if on_cnt == 1 { kind = 2 }
		return Fm1_TriPlaneRes{ax = 0.0, ay = 0.0, bx = 0.0, by = 0.0, edge_a = 0, edge_b = 0, exact_preds = exact_cnt, kind = kind}
	}

	mask: u32 = 0
	if sides[0] == 1 { mask = mask | 1 }
	if sides[1] == 1 { mask = mask | 2 }
	if sides[2] == 1 { mask = mask | 4 }

	e0: u64 = 0
	e1: u64 = 2
	if mask == 2 || mask == 5 {
		e0 = 0
		e1 = 1
	}
	if mask == 3 || mask == 4 {
		e0 = 1
		e1 = 2
	}

	ea_v0: u64 = 0
	ea_v1: u64 = 1
	ea_kind: u8 = 1
	if e0 == 1 {
		ea_v0 = 1
		ea_v1 = 2
		ea_kind = 2
	}
	if e0 == 2 {
		ea_v0 = 2
		ea_v1 = 0
		ea_kind = 3
	}

	eb_v0: u64 = 0
	eb_v1: u64 = 1
	eb_kind: u8 = 1
	if e1 == 1 {
		eb_v0 = 1
		eb_v1 = 2
		eb_kind = 2
	}
	if e1 == 2 {
		eb_v0 = 2
		eb_v1 = 0
		eb_kind = 3
	}

	ax_r: f64 = 0.0
	ay_r: f64 = 0.0
	if sides[ea_v0] == 0 {
		ax_r = xs[ea_v0]
		ay_r = ys[ea_v0]
	} else if sides[ea_v1] == 0 {
		ax_r = xs[ea_v1]
		ay_r = ys[ea_v1]
	} else {
		lo := ea_v0
		hi := ea_v1
		if sides[ea_v0] == 1 {
			lo = ea_v1
			hi = ea_v0
		}
		below := -dists[lo]
		above := dists[hi]
		if below <= 0.0 || above <= 0.0 {
			return Fm1_TriPlaneRes{ax = 0.0, ay = 0.0, bx = 0.0, by = 0.0, edge_a = 0, edge_b = 0, exact_preds = exact_cnt, kind = 254}
		}
		near := lo
		far := hi
		if above < below {
			near = hi
			far = lo
		}
		t := math.min(below, above) / (below + above)
		ax_r = (xs[near] + t * (xs[far] - xs[near])) + 0.0
		ay_r = (ys[near] + t * (ys[far] - ys[near])) + 0.0
	}

	bx_r: f64 = 0.0
	by_r: f64 = 0.0
	if sides[eb_v0] == 0 {
		bx_r = xs[eb_v0]
		by_r = ys[eb_v0]
	} else if sides[eb_v1] == 0 {
		bx_r = xs[eb_v1]
		by_r = ys[eb_v1]
	} else {
		lo2 := eb_v0
		hi2 := eb_v1
		if sides[eb_v0] == 1 {
			lo2 = eb_v1
			hi2 = eb_v0
		}
		below2 := -dists[lo2]
		above2 := dists[hi2]
		if below2 <= 0.0 || above2 <= 0.0 {
			return Fm1_TriPlaneRes{ax = 0.0, ay = 0.0, bx = 0.0, by = 0.0, edge_a = 0, edge_b = 0, exact_preds = exact_cnt, kind = 254}
		}
		near2 := lo2
		far2 := hi2
		if above2 < below2 {
			near2 = hi2
			far2 = lo2
		}
		t2 := math.min(below2, above2) / (below2 + above2)
		bx_r = (xs[near2] + t2 * (xs[far2] - xs[near2])) + 0.0
		by_r = (ys[near2] + t2 * (ys[far2] - ys[near2])) + 0.0
	}

	if bx_r < ax_r || (bx_r == ax_r && by_r < ay_r) {
		tx := ax_r
		ty := ay_r
		te := ea_kind
		ax_r = bx_r
		ay_r = by_r
		ea_kind = eb_kind
		bx_r = tx
		by_r = ty
		eb_kind = te
	}
	if (ax_r == bx_r && ay_r == by_r) || fm1_tri_zero_area(x0, x1, x2, y0, y1, y2, z0, z1, z2) {
		return Fm1_TriPlaneRes{ax = ax_r, ay = ay_r, bx = bx_r, by = by_r, edge_a = ea_kind, edge_b = eb_kind, exact_preds = exact_cnt, kind = 5}
	}
	return Fm1_TriPlaneRes{ax = ax_r, ay = ay_r, bx = bx_r, by = by_r, edge_a = ea_kind, edge_b = eb_kind, exact_preds = exact_cnt, kind = 1}
}

// === Data structures ===

// EXACTLY 32 bytes (2 per cache line).
Hot_Seg :: struct {
	x0: i64,
	y0: i64,
	dx: i32,
	dy: i32,
	tri_idx: u32,
	edge_a: u8,
	edge_b: u8,
	flags: u16,
}

// EXACTLY 32 bytes (cold error payload).
Seg_Err :: struct {
	ex0: f64,
	ey0: f64,
	ex1: f64,
	ey1: f64,
}

Large_Seg :: struct {
	x0: i64,
	y0: i64,
	x1: i64,
	y1: i64,
	tri_id: u64,
	seg_id: u64,
	tri_idx: u32,
	edge_a: u8,
	edge_b: u8,
}

Fused_Result :: struct {
	layer_off: [dynamic]u64,
	layer_cnt: [dynamic]u32,
	seg_layer_idx: [dynamic]u32,
	seg_tri_idx: [dynamic]u32,
	seg_ids: [dynamic]u64,
	seg_tri_ids: [dynamic]u64,
	seg_edge_a: [dynamic]u8,
	seg_edge_b: [dynamic]u8,
	seg_x0: [dynamic]i64,
	seg_y0: [dynamic]i64,
	seg_x1: [dynamic]i64,
	seg_y1: [dynamic]i64,
	seg_err_x0: [dynamic]f64,
	seg_err_y0: [dynamic]f64,
	seg_err_x1: [dynamic]f64,
	seg_err_y1: [dynamic]f64,
	kept_count: u64,
	collapsed_count: u64,
	seg_count: u64,
	pair_count: u64,
	planar_count: u64,
	tangent_count: u64,
	degen_count: u64,
	exact_pred_count: u64,
	max_err: f64,
	p1_us: f64,
	p2_us: f64,
	p3_us: f64,
}

Fused_M1_Workspace :: struct {
	tri_span: [dynamic]u32,
	layer_diff: [dynamic]u64,
	layer_cur: [dynamic]u64,
	layer_cap: [dynamic]u32,
	hot_buf: [dynamic]Hot_Seg,
	err_buf: [dynamic]Seg_Err,
	large_segs: [dynamic]Large_Seg,
	pack_keys: [dynamic]u64,
	pack_tmp: [dynamic]u64,
	idx_buf: [dynamic]u32,
}

fused_m1_workspace_destroy :: proc(ws: ^Fused_M1_Workspace) {
	delete(ws.tri_span)
	delete(ws.layer_diff)
	delete(ws.layer_cur)
	delete(ws.layer_cap)
	delete(ws.hot_buf)
	delete(ws.err_buf)
	delete(ws.large_segs)
	delete(ws.pack_keys)
	delete(ws.pack_tmp)
	delete(ws.idx_buf)
	ws^ = {}
}

fused_result_destroy :: proc(r: ^Fused_Result) {
	delete(r.layer_off)
	delete(r.layer_cnt)
	delete(r.seg_layer_idx)
	delete(r.seg_tri_idx)
	delete(r.seg_ids)
	delete(r.seg_tri_ids)
	delete(r.seg_edge_a)
	delete(r.seg_edge_b)
	delete(r.seg_x0)
	delete(r.seg_y0)
	delete(r.seg_x1)
	delete(r.seg_y1)
	delete(r.seg_err_x0)
	delete(r.seg_err_y0)
	delete(r.seg_err_x1)
	delete(r.seg_err_y1)
	r^ = {}
}

// === FNV segment-id helpers ===

@(private = "file")
fm1_fnv_seg_id :: proc(prefix: u64, tid: u64, lid: u64) -> u64 {
	p := FNV_PRIME
	x := prefix
	if tid < 16_777_216 {
		x = (x ~ (tid & 0xff)) * p
		x = (x ~ ((tid >> 8) & 0xff)) * p
		x = (x ~ ((tid >> 16) & 0xff)) * p
		x = x * FM1_FNV_P5
	} else {
		x = (x ~ (tid & 0xff)) * p
		x = (x ~ ((tid >> 8) & 0xff)) * p
		x = (x ~ ((tid >> 16) & 0xff)) * p
		x = (x ~ ((tid >> 24) & 0xff)) * p
		x = (x ~ ((tid >> 32) & 0xff)) * p
		x = (x ~ ((tid >> 40) & 0xff)) * p
		x = (x ~ ((tid >> 48) & 0xff)) * p
		x = (x ~ ((tid >> 56) & 0xff)) * p
	}
	x = (x ~ 6) * p
	x = (x ~ (lid & 0xff)) * p
	x = (x ~ ((lid >> 8) & 0xff)) * p
	x = (x ~ ((lid >> 16) & 0xff)) * p
	x = (x ~ ((lid >> 24) & 0xff)) * p
	x = (x ~ ((lid >> 32) & 0xff)) * p
	x = (x ~ ((lid >> 40) & 0xff)) * p
	x = (x ~ ((lid >> 48) & 0xff)) * p
	x = (x ~ ((lid >> 56) & 0xff)) * p
	if x == 0 { return 1 }
	return x
}

// 4-way independent FNV-1a with P5 zero-byte folding for tid < 2^24 (bit-exact).
@(private = "file")
fm1_fnv_seg_id4 :: proc(prefix: u64, t0: u64, t1: u64, t2: u64, t3: u64, lid: u64) -> (u64, u64, u64, u64) {
	p := FNV_PRIME
	x0 := prefix
	x1 := prefix
	x2 := prefix
	x3 := prefix
	x0 = (x0 ~ (t0 & 0xff)) * p
	x1 = (x1 ~ (t1 & 0xff)) * p
	x2 = (x2 ~ (t2 & 0xff)) * p
	x3 = (x3 ~ (t3 & 0xff)) * p
	x0 = (x0 ~ ((t0 >> 8) & 0xff)) * p
	x1 = (x1 ~ ((t1 >> 8) & 0xff)) * p
	x2 = (x2 ~ ((t2 >> 8) & 0xff)) * p
	x3 = (x3 ~ ((t3 >> 8) & 0xff)) * p
	x0 = (x0 ~ ((t0 >> 16) & 0xff)) * p
	x1 = (x1 ~ ((t1 >> 16) & 0xff)) * p
	x2 = (x2 ~ ((t2 >> 16) & 0xff)) * p
	x3 = (x3 ~ ((t3 >> 16) & 0xff)) * p
	if (t0 | t1 | t2 | t3) < 16_777_216 {
		x0 = x0 * FM1_FNV_P5
		x1 = x1 * FM1_FNV_P5
		x2 = x2 * FM1_FNV_P5
		x3 = x3 * FM1_FNV_P5
	} else {
		x0 = (x0 ~ ((t0 >> 24) & 0xff)) * p
		x1 = (x1 ~ ((t1 >> 24) & 0xff)) * p
		x2 = (x2 ~ ((t2 >> 24) & 0xff)) * p
		x3 = (x3 ~ ((t3 >> 24) & 0xff)) * p
		x0 = (x0 ~ ((t0 >> 32) & 0xff)) * p
		x1 = (x1 ~ ((t1 >> 32) & 0xff)) * p
		x2 = (x2 ~ ((t2 >> 32) & 0xff)) * p
		x3 = (x3 ~ ((t3 >> 32) & 0xff)) * p
		x0 = (x0 ~ ((t0 >> 40) & 0xff)) * p
		x1 = (x1 ~ ((t1 >> 40) & 0xff)) * p
		x2 = (x2 ~ ((t2 >> 40) & 0xff)) * p
		x3 = (x3 ~ ((t3 >> 40) & 0xff)) * p
		x0 = (x0 ~ ((t0 >> 48) & 0xff)) * p
		x1 = (x1 ~ ((t1 >> 48) & 0xff)) * p
		x2 = (x2 ~ ((t2 >> 48) & 0xff)) * p
		x3 = (x3 ~ ((t3 >> 48) & 0xff)) * p
		x0 = (x0 ~ ((t0 >> 56) & 0xff)) * p
		x1 = (x1 ~ ((t1 >> 56) & 0xff)) * p
		x2 = (x2 ~ ((t2 >> 56) & 0xff)) * p
		x3 = (x3 ~ ((t3 >> 56) & 0xff)) * p
	}
	x0 = (x0 ~ 6) * p
	x1 = (x1 ~ 6) * p
	x2 = (x2 ~ 6) * p
	x3 = (x3 ~ 6) * p
	l0 := lid & 0xff
	l1 := (lid >> 8) & 0xff
	l2 := (lid >> 16) & 0xff
	l3 := (lid >> 24) & 0xff
	l4 := (lid >> 32) & 0xff
	l5 := (lid >> 40) & 0xff
	l6 := (lid >> 48) & 0xff
	l7 := (lid >> 56) & 0xff
	x0 = (x0 ~ l0) * p
	x1 = (x1 ~ l0) * p
	x2 = (x2 ~ l0) * p
	x3 = (x3 ~ l0) * p
	x0 = (x0 ~ l1) * p
	x1 = (x1 ~ l1) * p
	x2 = (x2 ~ l1) * p
	x3 = (x3 ~ l1) * p
	x0 = (x0 ~ l2) * p
	x1 = (x1 ~ l2) * p
	x2 = (x2 ~ l2) * p
	x3 = (x3 ~ l2) * p
	x0 = (x0 ~ l3) * p
	x1 = (x1 ~ l3) * p
	x2 = (x2 ~ l3) * p
	x3 = (x3 ~ l3) * p
	x0 = (x0 ~ l4) * p
	x1 = (x1 ~ l4) * p
	x2 = (x2 ~ l4) * p
	x3 = (x3 ~ l4) * p
	x0 = (x0 ~ l5) * p
	x1 = (x1 ~ l5) * p
	x2 = (x2 ~ l5) * p
	x3 = (x3 ~ l5) * p
	x0 = (x0 ~ l6) * p
	x1 = (x1 ~ l6) * p
	x2 = (x2 ~ l6) * p
	x3 = (x3 ~ l6) * p
	x0 = (x0 ~ l7) * p
	x1 = (x1 ~ l7) * p
	x2 = (x2 ~ l7) * p
	x3 = (x3 ~ l7) * p
	r0 := x0
	if r0 == 0 { r0 = 1 }
	r1 := x1
	if r1 == 0 { r1 = 1 }
	r2 := x2
	if r2 == 0 { r2 = 1 }
	r3 := x3
	if r3 == 0 { r3 = 1 }
	return r0, r1, r2, r3
}

@(private = "file")
fm1_edge_tag :: proc(a: u8, b: u8) -> u8 {
	lo := a
	hi := b
	if b < a {
		lo = b
		hi = a
	}
	if lo == 0 && hi == 1 { return 1 }
	if lo == 1 && hi == 2 { return 2 }
	return 3
}

@(private = "file")
fm1_lower_bound_i64 :: proc(layers: []i64, key: i64) -> u64 {
	lo: u64 = 0
	hi: u64 = u64(len(layers))
	for lo < hi {
		mid := lo + ((hi - lo) >> 1)
		if layers[mid] < key {
			lo = mid + 1
		} else {
			hi = mid
		}
	}
	return lo
}

@(private = "file")
fm1_slow_span_count :: proc(
	lz: []i64, layer_n: u64, az: f64, bz: f64, cz: f64,
	min_s: f64, max_s: f64, diff: []u64,
) {
	if (max_s - min_s) <= 1.0 {
		pkey := i64(round_half_away(min_s))
		pkey_hi := i64(round_half_away(max_s))
		if pkey == pkey_hi {
			li2 := fm1_lower_bound_i64(lz, pkey)
			if li2 < layer_n && lz[li2] == pkey {
				diff[li2] = diff[li2] + 1
				diff[li2 + 1] = diff[li2 + 1] - 1
			}
			return
		}
	}
	min_k := i64(math.floor(min_s))
	max_k := i64(math.ceil(max_s))
	fl := fm1_lower_bound_i64(lz, min_k)
	el := fm1_lower_bound_i64(lz, max_k)
	if el < layer_n && lz[el] == max_k && max_s == f64(max_k) {
		max_z2 := math.max(az, math.max(bz, cz))
		if fm1_plane_side_exact(max_z2, max_k) == 1 { el = el + 1 }
	}
	if el > fl {
		diff[fl] = diff[fl] + 1
		diff[el] = diff[el] - 1
	}
}

fm1_slow_span_decode :: proc(
	lz: []i64, layer_n: u64, packed: u32,
	x0, x1, x2: f64, y0, y1, y2: f64, z0, z1, z2: f64,
) -> (u64, u64, u8, u64) {
	sz0 := z0 * 1000.0
	sz1 := z1 * 1000.0
	sz2 := z2 * 1000.0
	min_s := sz0
	if sz1 < min_s { min_s = sz1 }
	if sz2 < min_s { min_s = sz2 }
	max_s := sz0
	if sz1 > max_s { max_s = sz1 }
	if sz2 > max_s { max_s = sz2 }
	if packed == 0xffff_fffe && (max_s - min_s) <= 1.0 {
		pkey := i64(round_half_away(min_s))
		pkey_hi := i64(round_half_away(max_s))
		if pkey == pkey_hi {
			li2 := fm1_lower_bound_i64(lz, pkey)
			if li2 < layer_n && lz[li2] == pkey {
				min_z := math.min(z0, math.min(z1, z2))
				max_z := math.max(z0, math.max(z1, z2))
				crossing := false
				rep := z1
				if z0 == z1 || z0 == z2 { rep = z0 }
				if min_z != max_z && (z0 == z1 || z0 == z2 || z1 == z2) && fm1_plane_side_exact(rep, pkey) == 0 {
					crossing = true
				} else if (max_z - min_z) > 0.00001 && fm1_plane_side_exact(min_z, pkey) == -1 && fm1_plane_side_exact(max_z, pkey) == 1 {
					crossing = true
				}
				if !crossing {
					if fm1_tri_zero_area(x0, x1, x2, y0, y1, y2, z0, z1, z2) {
						return 0, 0, 1, 0
					}
					ex: u64 = 0
					if z0 == z1 && z0 == z2 { ex = 1 }
					return 0, 0, 2, ex
				}
				return li2, li2 + 1, 0, 0
			}
			return 0, 0, 0, 0
		}
	}
	min_k := i64(math.floor(min_s))
	max_k := i64(math.ceil(max_s))
	fl := fm1_lower_bound_i64(lz, min_k)
	el := fm1_lower_bound_i64(lz, max_k)
	if el < layer_n && lz[el] == max_k && max_s == f64(max_k) {
		max_z2 := math.max(z0, math.max(z1, z2))
		if fm1_plane_side_exact(max_z2, max_k) == 1 { el = el + 1 }
	}
	return fl, el, 0, 0
}

fm1_slow_intersect :: proc(
	x0, x1, x2: f64, y0, y1, y2: f64, z0, z1, z2: f64, lz: i64,
) -> (f64, f64, f64, f64, u8, u8, u8, u64) {
	res := fm1_tri_plane_intersect(x0, x1, x2, y0, y1, y2, z0, z1, z2, lz)
	return res.ax, res.ay, res.bx, res.by, res.edge_a, res.edge_b, res.kind, u64(res.exact_preds)
}

// === Sorting ===

@(private = "file")
fm1_hseg_less :: proc(
	segs: []Hot_Seg, large: []Large_Seg, tids: []u64,
	seq_tids: bool, fnv_prefix_1: u64, lid: u64, ia: u64, ib: u64,
) -> bool {
	a := segs[ia]
	b := segs[ib]
	if a.x0 != b.x0 { return a.x0 < b.x0 }
	if a.y0 != b.y0 { return a.y0 < b.y0 }
	ax1: i64
	if a.flags != 0 {
		ax1 = large[u64(a.tri_idx)].x1
	} else {
		ax1 = a.x0 + i64(a.dx)
	}
	bx1: i64
	if b.flags != 0 {
		bx1 = large[u64(b.tri_idx)].x1
	} else {
		bx1 = b.x0 + i64(b.dx)
	}
	if ax1 != bx1 { return ax1 < bx1 }
	ay1: i64
	if a.flags != 0 {
		ay1 = large[u64(a.tri_idx)].y1
	} else {
		ay1 = a.y0 + i64(a.dy)
	}
	by1: i64
	if b.flags != 0 {
		by1 = large[u64(b.tri_idx)].y1
	} else {
		by1 = b.y0 + i64(b.dy)
	}
	if ay1 != by1 { return ay1 < by1 }
	atid: u64
	if a.flags != 0 {
		atid = large[u64(a.tri_idx)].tri_id
	} else if seq_tids {
		atid = u64(a.tri_idx) + 1
	} else {
		atid = tids[u64(a.tri_idx)]
	}
	btid: u64
	if b.flags != 0 {
		btid = large[u64(b.tri_idx)].tri_id
	} else if seq_tids {
		btid = u64(b.tri_idx) + 1
	} else {
		btid = tids[u64(b.tri_idx)]
	}
	if atid != btid { return atid < btid }
	if a.edge_a != b.edge_a { return a.edge_a < b.edge_a }
	if a.edge_b != b.edge_b { return a.edge_b < b.edge_b }
	asid: u64
	if a.flags != 0 {
		asid = large[u64(a.tri_idx)].seg_id
	} else {
		asid = fm1_fnv_seg_id(fnv_prefix_1, atid, lid)
	}
	bsid: u64
	if b.flags != 0 {
		bsid = large[u64(b.tri_idx)].seg_id
	} else {
		bsid = fm1_fnv_seg_id(fnv_prefix_1, btid, lid)
	}
	return asid < bsid
}

@(private = "file")
fm1_pack_less :: proc(
	segs: []Hot_Seg, large: []Large_Seg, tids: []u64,
	seq_tids: bool, fnv_prefix_1: u64, lid: u64, base: u64, ka: u64, kb: u64,
) -> bool {
	xya := ka >> 24
	xyb := kb >> 24
	if xya != xyb { return xya < xyb }
	return fm1_hseg_less(segs, large, tids, seq_tids, fnv_prefix_1, lid, base + (ka & 0x00ff_ffff), base + (kb & 0x00ff_ffff))
}

@(private = "file")
fm1_sort_pack_range :: proc(
	keys: []u64, segs: []Hot_Seg, large: []Large_Seg, tids: []u64,
	seq_tids: bool, fnv_prefix_1: u64, lid: u64, base: u64, lo_in: u64, hi_in: u64,
) {
	st_lo: [32]u64
	st_hi: [32]u64
	sp: u64 = 1
	st_lo[0] = lo_in
	st_hi[0] = hi_in
	for sp > 0 {
		sp = sp - 1
		lo := st_lo[sp]
		hi := st_hi[sp]
		for (hi - lo) > 16 {
			mid := lo + ((hi - lo) >> 1)
			last := hi - 1
			if fm1_pack_less(segs, large, tids, seq_tids, fnv_prefix_1, lid, base, keys[mid], keys[lo]) {
				t := keys[mid]
				keys[mid] = keys[lo]
				keys[lo] = t
			}
			if fm1_pack_less(segs, large, tids, seq_tids, fnv_prefix_1, lid, base, keys[last], keys[lo]) {
				t := keys[last]
				keys[last] = keys[lo]
				keys[lo] = t
			}
			if fm1_pack_less(segs, large, tids, seq_tids, fnv_prefix_1, lid, base, keys[last], keys[mid]) {
				t := keys[last]
				keys[last] = keys[mid]
				keys[mid] = t
			}
			piv := keys[mid]
			i := lo
			j := last
			done_empty := false
			for {
				for fm1_pack_less(segs, large, tids, seq_tids, fnv_prefix_1, lid, base, keys[i], piv) {
					i = i + 1
				}
				for fm1_pack_less(segs, large, tids, seq_tids, fnv_prefix_1, lid, base, piv, keys[j]) {
					if j == 0 { break }
					j = j - 1
				}
				if i <= j {
					t := keys[i]
					keys[i] = keys[j]
					keys[j] = t
					i = i + 1
					if j == 0 {
						done_empty = true
						break
					}
					j = j - 1
				} else {
					break
				}
			}
			if done_empty {
				lo = i
				continue
			}
			l_lo := lo
			l_hi := j + 1
			r_lo := i
			r_hi := hi
			lsz: u64 = 0
			if l_hi > l_lo { lsz = l_hi - l_lo }
			rsz: u64 = 0
			if r_hi > r_lo { rsz = r_hi - r_lo }
			if lsz < rsz {
				if rsz > 1 {
					st_lo[sp] = r_lo
					st_hi[sp] = r_hi
					sp = sp + 1
				}
				lo = l_lo
				hi = l_hi
			} else {
				if lsz > 1 {
					st_lo[sp] = l_lo
					st_hi[sp] = l_hi
					sp = sp + 1
				}
				lo = r_lo
				hi = r_hi
			}
		}
		if hi > lo + 1 {
			for a in (lo + 1) ..< hi {
				kv := keys[a]
				b := a
				for b > lo && fm1_pack_less(segs, large, tids, seq_tids, fnv_prefix_1, lid, base, kv, keys[b - 1]) {
					keys[b] = keys[b - 1]
					b = b - 1
				}
				keys[b] = kv
			}
		}
	}
}

// Returns true if sorted order lives in `tmp`, false if in `keys`.
@(private = "file")
fm1_sort_pack :: proc(
	keys: []u64, tmp: []u64,
	segs: []Hot_Seg, large: []Large_Seg, tids: []u64,
	seq_tids: bool, fnv_prefix_1: u64, lid: u64, base: u64, n: u64, x_span: u64,
) -> bool {
	if n <= 1 { return false }
	if u64(len(keys)) < n || u64(len(tmp)) < n { return false }
	if n < 64 || x_span == 0 {
		fm1_sort_pack_range(keys, segs, large, tids, seq_tids, fnv_prefix_1, lid, base, 0, n)
		return false
	}
	sig_bits := 64 - u64(bits.leading_zeros(x_span))
	if n >= 256 {
		sh: u64 = 0
		if sig_bits > 10 { sh = sig_bits - 10 }
		shift := u64(44) + sh
		counts: [1024]u32
		cur: [1024]u32
		for i in 0 ..< n {
			bc := (keys[i] >> shift) & 0x3ff
			counts[bc] = counts[bc] + 1
		}
		run: u32 = 0
		for b in 0 ..< 1024 {
			cur[b] = run
			run = run + counts[b]
		}
		for i in 0 ..< n {
			kv := keys[i]
			bc := (kv >> shift) & 0x3ff
			d := cur[bc]
			tmp[u64(d)] = kv
			cur[bc] = d + 1
		}
		bs: u64 = 0
		for b in 0 ..< 1024 {
			c := u64(counts[b])
			if c > 1 {
				if c <= 16 {
					for a in (bs + 1) ..< (bs + c) {
						kv := tmp[a]
						j := a
						for j > bs && fm1_pack_less(segs, large, tids, seq_tids, fnv_prefix_1, lid, base, kv, tmp[j - 1]) {
							tmp[j] = tmp[j - 1]
							j = j - 1
						}
						tmp[j] = kv
					}
				} else {
					fm1_sort_pack_range(tmp, segs, large, tids, seq_tids, fnv_prefix_1, lid, base, bs, bs + c)
				}
			}
			bs = bs + c
		}
		return true
	}
	sh: u64 = 0
	if sig_bits > 8 { sh = sig_bits - 8 }
	shift := u64(44) + sh
	counts: [256]u32
	cur: [256]u32
	for i in 0 ..< n {
		bc := (keys[i] >> shift) & 0xff
		counts[bc] = counts[bc] + 1
	}
	run: u32 = 0
	for b in 0 ..< 256 {
		cur[b] = run
		run = run + counts[b]
	}
	for i in 0 ..< n {
		kv := keys[i]
		bc := (kv >> shift) & 0xff
		d := cur[bc]
		tmp[u64(d)] = kv
		cur[bc] = d + 1
	}
	bs: u64 = 0
	for b in 0 ..< 256 {
		c := u64(counts[b])
		if c > 1 {
			fm1_sort_pack_range(tmp, segs, large, tids, seq_tids, fnv_prefix_1, lid, base, bs, bs + c)
		}
		bs = bs + c
	}
	return true
}

@(private = "file")
fm1_sort_idx_fallback :: proc(
	idx: []u32, segs: []Hot_Seg, large: []Large_Seg, tids: []u64,
	seq_tids: bool, fnv_prefix_1: u64, lid: u64, lo_in: u64, hi_in: u64,
) {
	st_lo: [32]u64
	st_hi: [32]u64
	sp: u64 = 1
	st_lo[0] = lo_in
	st_hi[0] = hi_in
	for sp > 0 {
		sp = sp - 1
		lo := st_lo[sp]
		hi := st_hi[sp]
		for (hi - lo) > 16 {
			mid := lo + ((hi - lo) >> 1)
			last := hi - 1
			if fm1_hseg_less(segs, large, tids, seq_tids, fnv_prefix_1, lid, u64(idx[mid]), u64(idx[lo])) {
				t := idx[mid]
				idx[mid] = idx[lo]
				idx[lo] = t
			}
			if fm1_hseg_less(segs, large, tids, seq_tids, fnv_prefix_1, lid, u64(idx[last]), u64(idx[lo])) {
				t := idx[last]
				idx[last] = idx[lo]
				idx[lo] = t
			}
			if fm1_hseg_less(segs, large, tids, seq_tids, fnv_prefix_1, lid, u64(idx[last]), u64(idx[mid])) {
				t := idx[last]
				idx[last] = idx[mid]
				idx[mid] = t
			}
			piv_i := u64(idx[mid])
			i := lo
			j := last
			done_empty := false
			for {
				for fm1_hseg_less(segs, large, tids, seq_tids, fnv_prefix_1, lid, u64(idx[i]), piv_i) {
					i = i + 1
				}
				for fm1_hseg_less(segs, large, tids, seq_tids, fnv_prefix_1, lid, piv_i, u64(idx[j])) {
					if j == 0 { break }
					j = j - 1
				}
				if i <= j {
					t := idx[i]
					idx[i] = idx[j]
					idx[j] = t
					i = i + 1
					if j == 0 {
						done_empty = true
						break
					}
					j = j - 1
				} else {
					break
				}
			}
			if done_empty {
				lo = i
				continue
			}
			l_lo := lo
			l_hi := j + 1
			r_lo := i
			r_hi := hi
			lsz: u64 = 0
			if l_hi > l_lo { lsz = l_hi - l_lo }
			rsz: u64 = 0
			if r_hi > r_lo { rsz = r_hi - r_lo }
			if lsz < rsz {
				if rsz > 1 {
					st_lo[sp] = r_lo
					st_hi[sp] = r_hi
					sp = sp + 1
				}
				lo = l_lo
				hi = l_hi
			} else {
				if lsz > 1 {
					st_lo[sp] = l_lo
					st_hi[sp] = l_hi
					sp = sp + 1
				}
				lo = r_lo
				hi = r_hi
			}
		}
		if hi > lo + 1 {
			for a in (lo + 1) ..< hi {
				kv := idx[a]
				b := a
				for b > lo && fm1_hseg_less(segs, large, tids, seq_tids, fnv_prefix_1, lid, u64(kv), u64(idx[b - 1])) {
					idx[b] = idx[b - 1]
					b = b - 1
				}
				idx[b] = kv
			}
		}
	}
}

// === Grow-only length helpers (exported; used by fused_topo.odin / fused_e2e32.odin) ===

@(private = "file")
fm1_pad_u32 :: proc(v: ^[dynamic]u32, n: u64) {
	old := len(v)
	if old >= int(n) { return }
	resize(v, int(n))
	a := v^
	for i in old ..< int(n) { a[i] = 0 }
}

fm1_ensure_u32_len :: proc(v: ^[dynamic]u32, n: u64) {
	fm1_pad_u32(v, n)
}

fm1_ensure_u64_len :: proc(v: ^[dynamic]u64, n: u64) {
	old := len(v)
	if old >= int(n) { return }
	resize(v, int(n))
	a := v^
	for i in old ..< int(n) { a[i] = 0 }
}

fm1_ensure_i64_len :: proc(v: ^[dynamic]i64, n: u64) {
	old := len(v)
	if old >= int(n) { return }
	resize(v, int(n))
	a := v^
	for i in old ..< int(n) { a[i] = 0 }
}

fm1_ensure_u8_len :: proc(v: ^[dynamic]u8, n: u64) {
	old := len(v)
	if old >= int(n) { return }
	resize(v, int(n))
	a := v^
	for i in old ..< int(n) { a[i] = 0 }
}

@(private = "file")
fm1_ensure_f64_len :: proc(v: ^[dynamic]f64, n: u64) {
	old := len(v)
	if old >= int(n) { return }
	resize(v, int(n))
	a := v^
	for i in old ..< int(n) { a[i] = 0.0 }
}

@(private = "file")
fm1_ensure_hseg_len :: proc(v: ^[dynamic]Hot_Seg, n: u64) {
	old := len(v)
	if old >= int(n) { return }
	resize(v, int(n))
	a := v^
	for i in old ..< int(n) {
		a[i] = Hot_Seg{x0 = 0, y0 = 0, dx = 0, dy = 0, tri_idx = 0, edge_a = 0, edge_b = 0, flags = 0}
	}
}

@(private = "file")
fm1_ensure_err_len :: proc(v: ^[dynamic]Seg_Err, n: u64) {
	old := len(v)
	if old >= int(n) { return }
	resize(v, int(n))
	a := v^
	for i in old ..< int(n) {
		a[i] = Seg_Err{ex0 = 0.0, ey0 = 0.0, ex1 = 0.0, ey1 = 0.0}
	}
}

@(private = "file")
fm1_push_large_seg :: proc(
	large_segs: ^[dynamic]Large_Seg, hot: []Hot_Seg, dst: u64,
	sx0: i64, sy0: i64, sx1: i64, sy1: i64,
	tid: u64, li: u64, lids: []u64, fnv_prefix_1: u64,
	ti_u32: u32, ea: u8, eb: u8,
) {
	li_idx := u32(len(large_segs))
	lsid := fm1_fnv_seg_id(fnv_prefix_1, tid, lids[li])
	append(large_segs, Large_Seg {
		x0 = sx0,
		y0 = sy0,
		x1 = sx1,
		y1 = sy1,
		tri_id = tid,
		seg_id = lsid,
		tri_idx = ti_u32,
		edge_a = ea,
		edge_b = eb,
	})
	hot[dst] = Hot_Seg {
		x0 = sx0,
		y0 = sy0,
		dx = 0,
		dy = 0,
		tri_idx = li_idx,
		edge_a = ea,
		edge_b = eb,
		flags = 1,
	}
}

// === Pass 1 (span counting + seq_mesh / xy_safe detection) ===

@(private = "file")
fm1_span_one :: proc(
	az: f64, bz: f64, cz: f64,
	lz: []i64, layer_n: u64, ti: u64,
	step: i64, inv_step: f64,
	z0_f: f64, z1_l: i64, z1_f: f64, z_last_f: f64, step_f: f64,
	ts: []u32, diff: []u64,
) -> i32 {
	sz0 := az * 1000.0
	sz1 := bz * 1000.0
	sz2 := cz * 1000.0
	if !(sz0 >= -1_000_000_000_000.0 && sz0 <= 1_000_000_000_000.0 &&
	     sz1 >= -1_000_000_000_000.0 && sz1 <= 1_000_000_000_000.0 &&
	     sz2 >= -1_000_000_000_000.0 && sz2 <= 1_000_000_000_000.0) {
		return -6
	}
	min_s := sz0
	if sz1 < min_s { min_s = sz1 }
	if sz2 < min_s { min_s = sz2 }
	max_s := sz0
	if sz1 > max_s { max_s = sz1 }
	if sz2 > max_s { max_s = sz2 }
	if max_s < z0_f - 1.0 || min_s > z_last_f + 1.0 {
		ts[ti] = 0
		return 0
	}
	if step > 0 && min_s >= z1_f + 1.0 && max_s <= z_last_f - 1.0 {
		q_min := i64((min_s - z1_f) * inv_step)
		lo_min := f64(z1_l + q_min * step)
		if min_s >= lo_min + 1.0 && min_s <= lo_min + step_f - 1.0 {
			q_max := i64((max_s - z1_f) * inv_step)
			lo_max := f64(z1_l + q_max * step)
			if max_s >= lo_max + 1.0 && max_s <= lo_max + step_f - 1.0 {
				if q_min == q_max {
					ts[ti] = 0
					return 0
				}
				fl_r := u64(2 + q_min)
				el_r := u64(2 + q_max)
				if fl_r < layer_n && el_r <= layer_n && el_r > fl_r {
					cnt := el_r - fl_r
					if fl_r < 0x10_0000 && cnt < 0x0fff {
						ts[ti] = u32((fl_r << 12) | cnt)
					} else {
						ts[ti] = 0xffff_ffff
					}
					diff[fl_r] = diff[fl_r] + 1
					diff[el_r] = diff[el_r] - 1
					return 0
				}
			}
		}
	}
	ts[ti] = 0xffff_fffe
	fm1_slow_span_count(lz, layer_n, az, bz, cz, min_s, max_s, diff)
	return 0
}

fm1_pass1_count :: proc(
	vx: []f64, vy: []f64, vz: []f64,
	ta: []u32, tb: []u32, tc: []u32, tids: []u64, lz: []i64,
	v_n: u64, tri_n: u64, layer_n: u64,
	step: i64, inv_step: f64,
	z0_f: f64, z1_l: i64, z1_f: f64, z_last_f: f64, step_f: f64,
	check_xy: bool,
	ts: []u32, diff: []u64,
) -> (i32, bool, bool) {
	if u64(len(diff)) < layer_n + 1 || u64(len(ts)) < tri_n { return -1, false, false }
	for lk in 0 ..< (layer_n + 1) { diff[lk] = 0 }

	xy_safe := check_xy
	if u64(len(vx)) < v_n || u64(len(vy)) < v_n || u64(len(vz)) < v_n { return -1, false, false }
	if check_xy {
		for vi in 0 ..< v_n {
			if !(math.abs(vx[vi]) <= 999_999_999.0 && math.abs(vy[vi]) <= 999_999_999.0) {
				xy_safe = false
				break
			}
		}
	}

	seq_mesh := v_n == tri_n * 3
	if seq_mesh && u64(len(ta)) >= tri_n && u64(len(tb)) >= tri_n && u64(len(tc)) >= tri_n && u64(len(tids)) >= tri_n {
		for ti in 0 ..< tri_n {
			exp_a := u32(ti * 3)
			if ta[ti] != exp_a || tb[ti] != exp_a + 1 || tc[ti] != exp_a + 2 || tids[ti] != ti + 1 {
				seq_mesh = false
				break
			}
		}
	} else {
		seq_mesh = false
	}

	if seq_mesh {
		for ti in 0 ..< tri_n {
			ia := ti * 3
			az := vz[ia]
			bz := vz[ia + 1]
			cz := vz[ia + 2]
			rc := fm1_span_one(az, bz, cz, lz, layer_n, ti, step, inv_step, z0_f, z1_l, z1_f, z_last_f, step_f, ts, diff)
			if rc != 0 { return rc, false, false }
		}
		return 0, true, xy_safe
	}

	for ti in 0 ..< tri_n {
		ia := u64(ta[ti])
		ib := u64(tb[ti])
		ic := u64(tc[ti])
		if ia >= v_n || ib >= v_n || ic >= v_n { return -2, false, false }
		az := vz[ia]
		bz := vz[ib]
		cz := vz[ic]
		rc := fm1_span_one(az, bz, cz, lz, layer_n, ti, step, inv_step, z0_f, z1_l, z1_f, z_last_f, step_f, ts, diff)
		if rc != 0 { return rc, false, false }
	}
	return 0, false, xy_safe
}

// === Pass 2 fast per-layer emit ===

@(private = "file")
fm1_emit_fast_seg :: #force_inline proc(
	a0x: f64, a0y: f64, a0z: f64, a1x: f64, a1y: f64, a1z: f64, ea_in: u8,
	b0x: f64, b0y: f64, b0z: f64, b1x: f64, b1y: f64, b1z: f64, eb_in: u8,
	lz_f: f64, li: u64, ti_u32: u32, tid: u64, fnv_prefix_1: u64, lids: []u64,
	cur: []u64, hot: []Hot_Seg, err: []Seg_Err, large_segs: ^[dynamic]Large_Seg,
	collapsed_total: u64, deg_total: u64, raw_segs: u64, max_err: f64,
) -> (u64, u64, u64, f64) {
	a0d := intrinsics.fused_mul_add(a0z, 1000.0, -lz_f)
	b0d := intrinsics.fused_mul_add(b0z, 1000.0, -lz_f)
	a1d := intrinsics.fused_mul_add(a1z, 1000.0, -lz_f)
	b1d := intrinsics.fused_mul_add(b1z, 1000.0, -lz_f)

	bel_a := math.abs(a0d)
	abv_a := math.abs(a1d)
	bel_b := math.abs(b0d)
	abv_b := math.abs(b1d)
	ta := math.min(bel_a, abv_a) / (bel_a + abv_a)
	tb := math.min(bel_b, abv_b) / (bel_b + abv_b)

	flip_a := abv_a < bel_a || (abv_a == bel_a && a0d > 0.0)
	flip_b := abv_b < bel_b || (abv_b == bel_b && b0d > 0.0)

	nax := a0x
	nay := a0y
	fax := a1x
	fay := a1y
	if flip_a {
		nax = a1x
		nay = a1y
		fax = a0x
		fay = a0y
	}
	nbx := b0x
	nby := b0y
	fbx := b1x
	fby := b1y
	if flip_b {
		nbx = b1x
		nby = b1y
		fbx = b0x
		fby = b0y
	}

	fx0 := (nax + ta * (fax - nax)) + 0.0
	fy0 := (nay + ta * (fay - nay)) + 0.0
	fx1 := (nbx + tb * (fbx - nbx)) + 0.0
	fy1 := (nby + tb * (fby - nby)) + 0.0

	ea_f := ea_in
	eb_f := eb_in
	if fx1 < fx0 || (fx1 == fx0 && fy1 < fy0) {
		tfx := fx0
		tfy := fy0
		tfe := ea_f
		fx0 = fx1
		fy0 = fy1
		ea_f = eb_f
		fx1 = tfx
		fy1 = tfy
		eb_f = tfe
	}
	if fx0 == fx1 && fy0 == fy1 {
		return collapsed_total, deg_total + 1, raw_segs, max_err
	}

	x0_um := fx0 * 1000.0
	y0_um := fy0 * 1000.0
	x1_um := fx1 * 1000.0
	y1_um := fy1 * 1000.0
	round_magic: f64 = 6755399441055744.0
	half_lim: f64 = 0.499999
	neg_lim: f64 = -0.499999
	rx0 := (x0_um + round_magic) - round_magic
	ry0 := (y0_um + round_magic) - round_magic
	rx1 := (x1_um + round_magic) - round_magic
	ry1 := (y1_um + round_magic) - round_magic
	ex0 := rx0 - x0_um
	ey0 := ry0 - y0_um
	ex1 := rx1 - x1_um
	ey1 := ry1 - y1_um
	if !(ex0 >= neg_lim && ex0 <= half_lim && ey0 >= neg_lim && ey0 <= half_lim &&
	     ex1 >= neg_lim && ex1 <= half_lim && ey1 >= neg_lim && ey1 <= half_lim) {
		rx0 = round_half_away(x0_um); ry0 = round_half_away(y0_um)
		rx1 = round_half_away(x1_um); ry1 = round_half_away(y1_um)
		ex0 = rx0 - x0_um; ey0 = ry0 - y0_um
		ex1 = rx1 - x1_um; ey1 = ry1 - y1_um
	}
	sx0 := i64(rx0)
	sy0 := i64(ry0)
	sx1 := i64(rx1)
	sy1 := i64(ry1)
	if sx1 < sx0 || (sx1 == sx0 && sy1 < sy0) {
		tx := sx0
		ty := sy0
		sx0 = sx1
		sy0 = sy1
		sx1 = tx
		sy1 = ty
		te := ea_f
		ea_f = eb_f
		eb_f = te
		tex := ex0
		ex0 = ex1
		ex1 = tex
		tey := ey0
		ey0 = ey1
		ey1 = tey
	}
	em := math.max(
		math.max(math.abs(ex0), math.abs(ey0)),
		math.max(math.abs(ex1), math.abs(ey1)),
	)
	new_max_err := max_err
	if em > max_err { new_max_err = em }
	if sx0 == sx1 && sy0 == sy1 {
		return collapsed_total + 1, deg_total, raw_segs + 1, new_max_err
	}
	dx_i := sx1 - sx0
	dy_i := sy1 - sy0
	dst := cur[li]
	if dx_i >= FM1_I32_MIN_I64 && dx_i <= FM1_I32_MAX_I64 && dy_i >= FM1_I32_MIN_I64 && dy_i <= FM1_I32_MAX_I64 {
		hot[dst] = Hot_Seg {
			x0 = sx0,
			y0 = sy0,
			dx = i32(dx_i),
			dy = i32(dy_i),
			tri_idx = ti_u32,
			edge_a = ea_f,
			edge_b = eb_f,
			flags = 0,
		}
	} else {
		fm1_push_large_seg(
			large_segs, hot, dst, sx0, sy0, sx1, sy1,
			tid, li, lids, fnv_prefix_1, ti_u32, ea_f, eb_f,
		)
	}
	err[dst] = Seg_Err{ex0 = ex0, ey0 = ey0, ex1 = ex1, ey1 = ey1}
	cur[li] = dst + 1
	return collapsed_total, deg_total, raw_segs + 1, new_max_err
}

// === Pass 2 (slice + snap) ===

@(private = "file")
fm1_pass2_slice_snap :: proc(
	vx: []f64, vy: []f64, vz: []f64,
	ta: []u32, tb: []u32, tc: []u32, tids: []u64,
	lz: []i64, lids: []u64, ts: []u32,
	tri_n: u64, layer_n: u64,
	step: i64, inv_step: f64, z1_l: i64, z1_f: f64, z_last_f: f64, step_f: f64,
	seq_mesh: bool, xy_safe: bool,
	cur: []u64, hot: []Hot_Seg, err: []Seg_Err, large_segs: ^[dynamic]Large_Seg,
) -> (i32, u64, u64, u64, u64, u64, u64, u64, f64) {
	fc_u := transmute(f64)u64(FUSED_U_BITS)
	fc_margin := (6.0 * 2.0 * 1_000_000_000_000.0) * fc_u
	fc_f64_min := transmute(f64)u64(FUSED_MIN_NORMAL)
	fc_area_k := 8.0 * fc_u
	fnv_prefix_1 := fnv_u32_le(FNV_OFFSET, 1)

	raw_segs: u64 = 0
	planar_total: u64 = 0
	tan_total: u64 = 0
	deg_total: u64 = 0
	exact_total: u64 = 0
	collapsed_total: u64 = 0
	max_err: f64 = 0.0

	for ti in 0 ..< tri_n {
		packed := ts[ti]
		if packed == 0 { continue }

		ia: u64 = 0
		ib: u64 = 0
		ic: u64 = 0
		tid: u64 = 0
		if seq_mesh {
			ia = ti * 3
			ib = ia + 1
			ic = ia + 2
			tid = ti + 1
		} else {
			ia = u64(ta[ti])
			ib = u64(tb[ti])
			ic = u64(tc[ti])
			tid = tids[ti]
		}
		z0 := vz[ia]
		z1 := vz[ib]
		z2 := vz[ic]
		x0 := vx[ia]
		x1 := vx[ib]
		x2 := vx[ic]
		y0 := vy[ia]
		y1 := vy[ib]
		y2 := vy[ic]
		ti_u32 := u32(ti)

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

		fl: u64 = 0
		el: u64 = 0
		if packed < 0xffff_fffe {
			fl = u64(packed >> 12)
			el = fl + u64(packed & 0x0fff)
			// Ultra-fast branchless path when all 3 Z vertices sit strictly between uniform layers.
			if tri_has_area && xy_safe && step > 0 {
				lx := x0
				ly := y0
				lz_p := z0
				li_id: u8 = 0
				mx := x1
				my := y1
				mz_p := z1
				mi_id: u8 = 1
				hx := x2
				hy := y2
				hz_p := z2
				hi_id: u8 = 2
				if mz_p < lz_p {
					tx := lx
					ty := ly
					tz := lz_p
					td := li_id
					lx = mx
					ly = my
					lz_p = mz_p
					li_id = mi_id
					mx = tx
					my = ty
					mz_p = tz
					mi_id = td
				}
				if hz_p < mz_p {
					tx := mx
					ty := my
					tz := mz_p
					td := mi_id
					mx = hx
					my = hy
					mz_p = hz_p
					mi_id = hi_id
					hx = tx
					hy = ty
					hz_p = tz
					hi_id = td
					if mz_p < lz_p {
						tx2 := lx
						ty2 := ly
						tz2 := lz_p
						td2 := li_id
						lx = mx
						ly = my
						lz_p = mz_p
						li_id = mi_id
						mx = tx2
						my = ty2
						mz_p = tz2
						mi_id = td2
					}
				}
				sz_mid := mz_p * 1000.0
				mid_safe := false
				split: u64 = fl
				if sz_mid >= z1_f + 1.0 && sz_mid <= z_last_f - 1.0 {
					q_mid := i64((sz_mid - z1_f) * inv_step)
					lo_mid := f64(z1_l + q_mid * step)
					if sz_mid >= lo_mid + 1.0 && sz_mid <= lo_mid + step_f - 1.0 {
						mid_safe = true
						sp2 := u64(2 + q_mid)
						if sp2 < fl {
							split = fl
						} else if sp2 > el {
							split = el
						} else {
							split = sp2
						}
					}
				} else if sz_mid < f64(lz[fl]) - 1.0 {
					mid_safe = true
					split = fl
				} else if sz_mid > f64(lz[el - 1]) + 1.0 {
					mid_safe = true
					split = el
				}
				if mid_safe {
					e_lh := fm1_edge_tag(li_id, hi_id)
					if split > fl {
						e_lm := fm1_edge_tag(li_id, mi_id)
						for li in fl ..< split {
							lz_f := f64(lz[li])
							r0, r1, r2, r3 := fm1_emit_fast_seg(
								lx, ly, lz_p, mx, my, mz_p, e_lm,
								lx, ly, lz_p, hx, hy, hz_p, e_lh,
								lz_f, li, ti_u32, tid, fnv_prefix_1, lids,
								cur, hot, err, large_segs,
								collapsed_total, deg_total, raw_segs, max_err,
							)
							collapsed_total = r0
							deg_total = r1
							raw_segs = r2
							max_err = r3
						}
					}
					if el > split {
						e_mh := fm1_edge_tag(mi_id, hi_id)
						for li in split ..< el {
							lz_f := f64(lz[li])
							r0, r1, r2, r3 := fm1_emit_fast_seg(
								mx, my, mz_p, hx, hy, hz_p, e_mh,
								lx, ly, lz_p, hx, hy, hz_p, e_lh,
								lz_f, li, ti_u32, tid, fnv_prefix_1, lids,
								cur, hot, err, large_segs,
								collapsed_total, deg_total, raw_segs, max_err,
							)
							collapsed_total = r0
							deg_total = r1
							raw_segs = r2
							max_err = r3
						}
					}
					continue
				}
			}
		} else {
			sd_fl, sd_el, sd_kind, sd_ex := fm1_slow_span_decode(lz, layer_n, packed, x0, x1, x2, y0, y1, y2, z0, z1, z2)
			if sd_kind == 1 {
				deg_total = deg_total + 1
				continue
			}
			if sd_kind == 2 {
				exact_total = exact_total + sd_ex
				planar_total = planar_total + 1
				continue
			}
			fl = sd_fl
			el = sd_el
		}

		// General per-layer path.
		for li in fl ..< el {
			lz_i := lz[li]
			lz_f := f64(lz_i)
			d0 := intrinsics.fused_mul_add(z0, 1000.0, -lz_f)
			d1 := intrinsics.fused_mul_add(z1, 1000.0, -lz_f)
			d2 := intrinsics.fused_mul_add(z2, 1000.0, -lz_f)
			fx0: f64 = 0.0
			fy0: f64 = 0.0
			fx1: f64 = 0.0
			fy1: f64 = 0.0
			ea_f: u8 = 0
			eb_f: u8 = 0
			emit := false
			if tri_has_area && math.abs(d0) > fc_margin && math.abs(d1) > fc_margin && math.abs(d2) > fc_margin {
				mask_f: u32 = 0
				if d0 > 0.0 { mask_f = mask_f | 1 }
				if d1 > 0.0 { mask_f = mask_f | 2 }
				if d2 > 0.0 { mask_f = mask_f | 4 }
				if mask_f == 0 || mask_f == 7 { continue }
				ea_f = 1
				eb_f = 3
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
					ea_f = 1
					eb_f = 2
					b0x = x1
					b0y = y1
					b0d = d1
					b1x = x2
					b1y = y2
					b1d = d2
				} else if mask_f == 3 || mask_f == 4 {
					ea_f = 2
					eb_f = 3
					a0x = x1
					a0y = y1
					a0d = d1
					a1x = x2
					a1y = y2
					a1d = d2
				}
				bel_a := math.abs(a0d)
				abv_a := math.abs(a1d)
				ta_f := math.min(bel_a, abv_a) / (bel_a + abv_a)
				if abv_a < bel_a || (abv_a == bel_a && a0d > 0.0) {
					fx0 = (a1x + ta_f * (a0x - a1x)) + 0.0
					fy0 = (a1y + ta_f * (a0y - a1y)) + 0.0
				} else {
					fx0 = (a0x + ta_f * (a1x - a0x)) + 0.0
					fy0 = (a0y + ta_f * (a1y - a0y)) + 0.0
				}
				bel_b := math.abs(b0d)
				abv_b := math.abs(b1d)
				tb_f := math.min(bel_b, abv_b) / (bel_b + abv_b)
				if abv_b < bel_b || (abv_b == bel_b && b0d > 0.0) {
					fx1 = (b1x + tb_f * (b0x - b1x)) + 0.0
					fy1 = (b1y + tb_f * (b0y - b1y)) + 0.0
				} else {
					fx1 = (b0x + tb_f * (b1x - b0x)) + 0.0
					fy1 = (b0y + tb_f * (b1y - b0y)) + 0.0
				}
				if fx1 < fx0 || (fx1 == fx0 && fy1 < fy0) {
					tfx := fx0
					tfy := fy0
					tfe := ea_f
					fx0 = fx1
					fy0 = fy1
					ea_f = eb_f
					fx1 = tfx
					fy1 = tfy
					eb_f = tfe
				}
				if fx0 == fx1 && fy0 == fy1 {
					deg_total = deg_total + 1
					continue
				}
				emit = true
			} else {
				si_ax, si_ay, si_bx, si_by, si_ea, si_eb, si_kind, si_ex := fm1_slow_intersect(x0, x1, x2, y0, y1, y2, z0, z1, z2, lz_i)
				exact_total = exact_total + si_ex
				if si_kind == 1 {
					fx0 = si_ax
					fy0 = si_ay
					fx1 = si_bx
					fy1 = si_by
					ea_f = si_ea
					eb_f = si_eb
					emit = true
				} else if si_kind == 3 || si_kind == 4 {
					planar_total = planar_total + 1
				} else if si_kind == 2 {
					tan_total = tan_total + 1
				} else if si_kind == 5 {
					deg_total = deg_total + 1
				} else if si_kind >= 254 {
					return -12, 0, 0, 0, 0, 0, 0, 0, 0.0
				}
			}
			if !emit { continue }
			raw_segs = raw_segs + 1

			x0_um := fx0 * 1000.0
			y0_um := fy0 * 1000.0
			x1_um := fx1 * 1000.0
			y1_um := fy1 * 1000.0
			if !xy_safe && !(math.abs(x0_um) <= 1_000_000_000_000.0 &&
			     math.abs(y0_um) <= 1_000_000_000_000.0 &&
			     math.abs(x1_um) <= 1_000_000_000_000.0 &&
			     math.abs(y1_um) <= 1_000_000_000_000.0) {
				return -20, 0, 0, 0, 0, 0, 0, 0, 0.0
			}
			sx0 := i64(round_half_away(x0_um))
			sy0 := i64(round_half_away(y0_um))
			sx1 := i64(round_half_away(x1_um))
			sy1 := i64(round_half_away(y1_um))
			ex0 := f64(sx0) - x0_um
			ey0 := f64(sy0) - y0_um
			ex1 := f64(sx1) - x1_um
			ey1 := f64(sy1) - y1_um
			if sx1 < sx0 || (sx1 == sx0 && sy1 < sy0) {
				tx := sx0
				ty := sy0
				sx0 = sx1
				sy0 = sy1
				sx1 = tx
				sy1 = ty
				te := ea_f
				ea_f = eb_f
				eb_f = te
				tex := ex0
				ex0 = ex1
				ex1 = tex
				tey := ey0
				ey0 = ey1
				ey1 = tey
			}
			em := math.max(
				math.max(math.abs(ex0), math.abs(ey0)),
				math.max(math.abs(ex1), math.abs(ey1)),
			)
			max_err = math.max(max_err, em)
			if sx0 == sx1 && sy0 == sy1 {
				collapsed_total = collapsed_total + 1
				continue
			}
			dx_i := sx1 - sx0
			dy_i := sy1 - sy0
			dst := cur[li]
			if dx_i >= FM1_I32_MIN_I64 && dx_i <= FM1_I32_MAX_I64 && dy_i >= FM1_I32_MIN_I64 && dy_i <= FM1_I32_MAX_I64 {
				hot[dst] = Hot_Seg {
					x0 = sx0,
					y0 = sy0,
					dx = i32(dx_i),
					dy = i32(dy_i),
					tri_idx = ti_u32,
					edge_a = ea_f,
					edge_b = eb_f,
					flags = 0,
				}
			} else {
				fm1_push_large_seg(
					large_segs, hot, dst, sx0, sy0, sx1, sy1,
					tid, li, lids, fnv_prefix_1, ti_u32, ea_f, eb_f,
				)
			}
			err[dst] = Seg_Err{ex0 = ex0, ey0 = ey0, ex1 = ex1, ey1 = ey1}
			cur[li] = dst + 1
		}
	}
	return 0, raw_segs, planar_total, tan_total, deg_total, exact_total, collapsed_total, 0, max_err
}

// === Pass 3 emit ===

@(private = "file")
fm1_emit_layer_a :: proc(
	pk: []u64, hot: []Hot_Seg, large: []Large_Seg, tids: []u64,
	seq_tids: bool, no_large: bool,
	base: u64, write_off: u64, cnt: u64, li_u32: u32, lid: u64, fnv_prefix_1: u64,
	o_l: []u32, o_t: []u32, o_sid: []u64, o_tid: []u64, o_ea: []u8, o_eb: []u8,
) -> bool {
	end_dst := write_off + cnt
	end_src := base + cnt
	if u64(len(pk)) < cnt || u64(len(hot)) < end_src ||
	   u64(len(o_l)) < end_dst || u64(len(o_t)) < end_dst ||
	   u64(len(o_sid)) < end_dst || u64(len(o_tid)) < end_dst ||
	   u64(len(o_ea)) < end_dst || u64(len(o_eb)) < end_dst {
		return false
	}
	if no_large && seq_tids {
		k: u64 = 0
		for k + 4 <= cnt {
			d0 := write_off + k
			s0 := hot[base + (pk[k] & 0x00ff_ffff)]
			s1 := hot[base + (pk[k + 1] & 0x00ff_ffff)]
			s2 := hot[base + (pk[k + 2] & 0x00ff_ffff)]
			s3 := hot[base + (pk[k + 3] & 0x00ff_ffff)]
			t0 := u64(s0.tri_idx) + 1
			t1 := u64(s1.tri_idx) + 1
			t2 := u64(s2.tri_idx) + 1
			t3 := u64(s3.tri_idx) + 1
			sid0, sid1, sid2, sid3 := fm1_fnv_seg_id4(fnv_prefix_1, t0, t1, t2, t3, lid)
			o_l[d0] = li_u32
			o_l[d0 + 1] = li_u32
			o_l[d0 + 2] = li_u32
			o_l[d0 + 3] = li_u32
			o_ea[d0] = s0.edge_a
			o_ea[d0 + 1] = s1.edge_a
			o_ea[d0 + 2] = s2.edge_a
			o_ea[d0 + 3] = s3.edge_a
			o_eb[d0] = s0.edge_b
			o_eb[d0 + 1] = s1.edge_b
			o_eb[d0 + 2] = s2.edge_b
			o_eb[d0 + 3] = s3.edge_b
			o_t[d0] = s0.tri_idx
			o_t[d0 + 1] = s1.tri_idx
			o_t[d0 + 2] = s2.tri_idx
			o_t[d0 + 3] = s3.tri_idx
			o_tid[d0] = t0
			o_tid[d0 + 1] = t1
			o_tid[d0 + 2] = t2
			o_tid[d0 + 3] = t3
			o_sid[d0] = sid0
			o_sid[d0 + 1] = sid1
			o_sid[d0 + 2] = sid2
			o_sid[d0 + 3] = sid3
			k = k + 4
		}
		for k < cnt {
			dst := write_off + k
			sg := hot[base + (pk[k] & 0x00ff_ffff)]
			tid := u64(sg.tri_idx) + 1
			o_l[dst] = li_u32
			o_ea[dst] = sg.edge_a
			o_eb[dst] = sg.edge_b
			o_t[dst] = sg.tri_idx
			o_tid[dst] = tid
			o_sid[dst] = fm1_fnv_seg_id(fnv_prefix_1, tid, lid)
			k = k + 1
		}
		return true
	}
	for k in 0 ..< cnt {
		dst := write_off + k
		sg := hot[base + (pk[k] & 0x00ff_ffff)]
		o_l[dst] = li_u32
		o_ea[dst] = sg.edge_a
		o_eb[dst] = sg.edge_b
		if sg.flags == 0 {
			tid: u64
			if seq_tids {
				tid = u64(sg.tri_idx) + 1
			} else {
				tid = tids[u64(sg.tri_idx)]
			}
			o_t[dst] = sg.tri_idx
			o_tid[dst] = tid
			o_sid[dst] = fm1_fnv_seg_id(fnv_prefix_1, tid, lid)
		} else {
			lg := large[u64(sg.tri_idx)]
			o_t[dst] = lg.tri_idx
			o_tid[dst] = lg.tri_id
			o_sid[dst] = lg.seg_id
		}
	}
	return true
}

@(private = "file")
fm1_emit_layer_b :: proc(
	pk: []u64, hot: []Hot_Seg, err: []Seg_Err, large: []Large_Seg, no_large: bool,
	base: u64, write_off: u64, cnt: u64,
	o_x0: []i64, o_y0: []i64, o_x1: []i64, o_y1: []i64,
	o_ex0: []f64, o_ey0: []f64, o_ex1: []f64, o_ey1: []f64,
) -> bool {
	end_dst := write_off + cnt
	end_src := base + cnt
	if u64(len(pk)) < cnt || u64(len(hot)) < end_src || u64(len(err)) < end_src ||
	   u64(len(o_x0)) < end_dst || u64(len(o_y0)) < end_dst || u64(len(o_x1)) < end_dst || u64(len(o_y1)) < end_dst ||
	   u64(len(o_ex0)) < end_dst || u64(len(o_ey0)) < end_dst || u64(len(o_ex1)) < end_dst || u64(len(o_ey1)) < end_dst {
		return false
	}
	if no_large {
		k: u64 = 0
		for k + 4 <= cnt {
			d0 := write_off + k
			g0 := base + (pk[k] & 0x00ff_ffff)
			g1 := base + (pk[k + 1] & 0x00ff_ffff)
			g2 := base + (pk[k + 2] & 0x00ff_ffff)
			g3 := base + (pk[k + 3] & 0x00ff_ffff)
			s0 := hot[g0]
			s1 := hot[g1]
			s2 := hot[g2]
			s3 := hot[g3]
			e0 := err[g0]
			e1 := err[g1]
			e2 := err[g2]
			e3 := err[g3]
			o_x0[d0] = s0.x0
			o_x0[d0 + 1] = s1.x0
			o_x0[d0 + 2] = s2.x0
			o_x0[d0 + 3] = s3.x0
			o_y0[d0] = s0.y0
			o_y0[d0 + 1] = s1.y0
			o_y0[d0 + 2] = s2.y0
			o_y0[d0 + 3] = s3.y0
			o_x1[d0] = s0.x0 + i64(s0.dx)
			o_x1[d0 + 1] = s1.x0 + i64(s1.dx)
			o_x1[d0 + 2] = s2.x0 + i64(s2.dx)
			o_x1[d0 + 3] = s3.x0 + i64(s3.dx)
			o_y1[d0] = s0.y0 + i64(s0.dy)
			o_y1[d0 + 1] = s1.y0 + i64(s1.dy)
			o_y1[d0 + 2] = s2.y0 + i64(s2.dy)
			o_y1[d0 + 3] = s3.y0 + i64(s3.dy)
			o_ex0[d0] = e0.ex0
			o_ex0[d0 + 1] = e1.ex0
			o_ex0[d0 + 2] = e2.ex0
			o_ex0[d0 + 3] = e3.ex0
			o_ey0[d0] = e0.ey0
			o_ey0[d0 + 1] = e1.ey0
			o_ey0[d0 + 2] = e2.ey0
			o_ey0[d0 + 3] = e3.ey0
			o_ex1[d0] = e0.ex1
			o_ex1[d0 + 1] = e1.ex1
			o_ex1[d0 + 2] = e2.ex1
			o_ex1[d0 + 3] = e3.ex1
			o_ey1[d0] = e0.ey1
			o_ey1[d0 + 1] = e1.ey1
			o_ey1[d0 + 2] = e2.ey1
			o_ey1[d0 + 3] = e3.ey1
			k = k + 4
		}
		for k < cnt {
			dst := write_off + k
			idx := base + (pk[k] & 0x00ff_ffff)
			sg := hot[idx]
			er := err[idx]
			o_x0[dst] = sg.x0
			o_y0[dst] = sg.y0
			o_x1[dst] = sg.x0 + i64(sg.dx)
			o_y1[dst] = sg.y0 + i64(sg.dy)
			o_ex0[dst] = er.ex0
			o_ey0[dst] = er.ey0
			o_ex1[dst] = er.ex1
			o_ey1[dst] = er.ey1
			k = k + 1
		}
		return true
	}
	for k in 0 ..< cnt {
		dst := write_off + k
		idx := base + (pk[k] & 0x00ff_ffff)
		sg := hot[idx]
		er := err[idx]
		o_x0[dst] = sg.x0
		o_y0[dst] = sg.y0
		if sg.flags == 0 {
			o_x1[dst] = sg.x0 + i64(sg.dx)
			o_y1[dst] = sg.y0 + i64(sg.dy)
		} else {
			lg := large[u64(sg.tri_idx)]
			o_x1[dst] = lg.x1
			o_y1[dst] = lg.y1
		}
		o_ex0[dst] = er.ex0
		o_ey0[dst] = er.ey0
		o_ex1[dst] = er.ex1
		o_ey1[dst] = er.ey1
	}
	return true
}

// Fused A+B emit for the pure fast path (no large segs, seq tids): one gather
// pass writes all 14 output arrays, mirroring Blood's `fm1_emit_layer_ab`.
@(private = "file")
fm1_emit_layer_ab :: proc(
	pk: []u64, hot: []Hot_Seg, err: []Seg_Err,
	base: u64, write_off: u64, cnt: u64, li_u32: u32, lid: u64, fnv_prefix_1: u64,
	o_l: []u32, o_t: []u32, o_sid: []u64, o_tid: []u64, o_ea: []u8, o_eb: []u8,
	o_x0: []i64, o_y0: []i64, o_x1: []i64, o_y1: []i64,
	o_ex0: []f64, o_ey0: []f64, o_ex1: []f64, o_ey1: []f64,
) -> bool {
	end_dst := write_off + cnt
	end_src := base + cnt
	if u64(len(pk)) < cnt || u64(len(hot)) < end_src || u64(len(err)) < end_src ||
	   u64(len(o_l)) < end_dst || u64(len(o_t)) < end_dst ||
	   u64(len(o_sid)) < end_dst || u64(len(o_tid)) < end_dst ||
	   u64(len(o_ea)) < end_dst || u64(len(o_eb)) < end_dst ||
	   u64(len(o_x0)) < end_dst || u64(len(o_y0)) < end_dst ||
	   u64(len(o_x1)) < end_dst || u64(len(o_y1)) < end_dst ||
	   u64(len(o_ex0)) < end_dst || u64(len(o_ey0)) < end_dst ||
	   u64(len(o_ex1)) < end_dst || u64(len(o_ey1)) < end_dst {
		return false
	}
	k: u64 = 0
	for k + 4 <= cnt {
		d0 := write_off + k
		g0 := base + (pk[k] & 0x00ff_ffff)
		g1 := base + (pk[k + 1] & 0x00ff_ffff)
		g2 := base + (pk[k + 2] & 0x00ff_ffff)
		g3 := base + (pk[k + 3] & 0x00ff_ffff)
		s0 := hot[g0]
		s1 := hot[g1]
		s2 := hot[g2]
		s3 := hot[g3]
		e0 := err[g0]
		e1 := err[g1]
		e2 := err[g2]
		e3 := err[g3]
		t0 := u64(s0.tri_idx) + 1
		t1 := u64(s1.tri_idx) + 1
		t2 := u64(s2.tri_idx) + 1
		t3 := u64(s3.tri_idx) + 1
		sid0, sid1, sid2, sid3 := fm1_fnv_seg_id4(fnv_prefix_1, t0, t1, t2, t3, lid)
		o_l[d0] = li_u32
		o_l[d0 + 1] = li_u32
		o_l[d0 + 2] = li_u32
		o_l[d0 + 3] = li_u32
		o_ea[d0] = s0.edge_a
		o_ea[d0 + 1] = s1.edge_a
		o_ea[d0 + 2] = s2.edge_a
		o_ea[d0 + 3] = s3.edge_a
		o_eb[d0] = s0.edge_b
		o_eb[d0 + 1] = s1.edge_b
		o_eb[d0 + 2] = s2.edge_b
		o_eb[d0 + 3] = s3.edge_b
		o_t[d0] = s0.tri_idx
		o_t[d0 + 1] = s1.tri_idx
		o_t[d0 + 2] = s2.tri_idx
		o_t[d0 + 3] = s3.tri_idx
		o_tid[d0] = t0
		o_tid[d0 + 1] = t1
		o_tid[d0 + 2] = t2
		o_tid[d0 + 3] = t3
		o_sid[d0] = sid0
		o_sid[d0 + 1] = sid1
		o_sid[d0 + 2] = sid2
		o_sid[d0 + 3] = sid3
		o_x0[d0] = s0.x0
		o_x0[d0 + 1] = s1.x0
		o_x0[d0 + 2] = s2.x0
		o_x0[d0 + 3] = s3.x0
		o_y0[d0] = s0.y0
		o_y0[d0 + 1] = s1.y0
		o_y0[d0 + 2] = s2.y0
		o_y0[d0 + 3] = s3.y0
		o_x1[d0] = s0.x0 + i64(s0.dx)
		o_x1[d0 + 1] = s1.x0 + i64(s1.dx)
		o_x1[d0 + 2] = s2.x0 + i64(s2.dx)
		o_x1[d0 + 3] = s3.x0 + i64(s3.dx)
		o_y1[d0] = s0.y0 + i64(s0.dy)
		o_y1[d0 + 1] = s1.y0 + i64(s1.dy)
		o_y1[d0 + 2] = s2.y0 + i64(s2.dy)
		o_y1[d0 + 3] = s3.y0 + i64(s3.dy)
		o_ex0[d0] = e0.ex0
		o_ex0[d0 + 1] = e1.ex0
		o_ex0[d0 + 2] = e2.ex0
		o_ex0[d0 + 3] = e3.ex0
		o_ey0[d0] = e0.ey0
		o_ey0[d0 + 1] = e1.ey0
		o_ey0[d0 + 2] = e2.ey0
		o_ey0[d0 + 3] = e3.ey0
		o_ex1[d0] = e0.ex1
		o_ex1[d0 + 1] = e1.ex1
		o_ex1[d0 + 2] = e2.ex1
		o_ex1[d0 + 3] = e3.ex1
		o_ey1[d0] = e0.ey1
		o_ey1[d0 + 1] = e1.ey1
		o_ey1[d0 + 2] = e2.ey1
		o_ey1[d0 + 3] = e3.ey1
		k = k + 4
	}
	for k < cnt {
		dst := write_off + k
		idx := base + (pk[k] & 0x00ff_ffff)
		sg := hot[idx]
		er := err[idx]
		tid := u64(sg.tri_idx) + 1
		o_l[dst] = li_u32
		o_ea[dst] = sg.edge_a
		o_eb[dst] = sg.edge_b
		o_t[dst] = sg.tri_idx
		o_tid[dst] = tid
		o_sid[dst] = fm1_fnv_seg_id(fnv_prefix_1, tid, lid)
		o_x0[dst] = sg.x0
		o_y0[dst] = sg.y0
		o_x1[dst] = sg.x0 + i64(sg.dx)
		o_y1[dst] = sg.y0 + i64(sg.dy)
		o_ex0[dst] = er.ex0
		o_ey0[dst] = er.ey0
		o_ex1[dst] = er.ex1
		o_ey1[dst] = er.ey1
		k = k + 1
	}
	return true
}

@(private = "file")
fm1_emit_layer_fallback :: proc(
	ib: []u32, hot: []Hot_Seg, err: []Seg_Err, large: []Large_Seg, tids: []u64,
	seq_tids: bool, base: u64, write_off: u64, cnt: u64, li_u32: u32, lid: u64, fnv_prefix_1: u64,
	o_l: []u32, o_t: []u32, o_sid: []u64, o_tid: []u64, o_ea: []u8, o_eb: []u8,
	o_x0: []i64, o_y0: []i64, o_x1: []i64, o_y1: []i64,
	o_ex0: []f64, o_ey0: []f64, o_ex1: []f64, o_ey1: []f64,
) {
	for k in 0 ..< cnt { ib[k] = u32(base + k) }
	fm1_sort_idx_fallback(ib, hot, large, tids, seq_tids, fnv_prefix_1, lid, 0, cnt)
	for k in 0 ..< cnt {
		dst := write_off + k
		idx := u64(ib[k])
		sg := hot[idx]
		er := err[idx]
		o_l[dst] = li_u32
		o_ea[dst] = sg.edge_a
		o_eb[dst] = sg.edge_b
		o_x0[dst] = sg.x0
		o_y0[dst] = sg.y0
		o_ex0[dst] = er.ex0
		o_ey0[dst] = er.ey0
		o_ex1[dst] = er.ex1
		o_ey1[dst] = er.ey1
		if sg.flags == 0 {
			tid: u64
			if seq_tids {
				tid = u64(sg.tri_idx) + 1
			} else {
				tid = tids[u64(sg.tri_idx)]
			}
			o_t[dst] = sg.tri_idx
			o_tid[dst] = tid
			o_sid[dst] = fm1_fnv_seg_id(fnv_prefix_1, tid, lid)
			o_x1[dst] = sg.x0 + i64(sg.dx)
			o_y1[dst] = sg.y0 + i64(sg.dy)
		} else {
			lg := large[u64(sg.tri_idx)]
			o_t[dst] = lg.tri_idx
			o_tid[dst] = lg.tri_id
			o_sid[dst] = lg.seg_id
			o_x1[dst] = lg.x1
			o_y1[dst] = lg.y1
		}
	}
}

// === Entry point ===

fused_m1_build :: proc(m: Mesh, s: Schedule, ws: ^Fused_M1_Workspace, out: ^Fused_Result) -> i32 {
	t_start := time.tick_now()
	tri_n := u64(len(m.tri_ids))
	layer_n := u64(len(s.layer_z))
	v_n := u64(len(m.vertex_z))
	if layer_n == 0 || tri_n == 0 || v_n == 0 { return -1 }
	if u64(len(s.layer_ids)) != layer_n || u64(len(m.tri_a)) != tri_n || u64(len(m.tri_b)) != tri_n || u64(len(m.tri_c)) != tri_n {
		return -1
	}
	if u64(len(m.vertex_x)) != v_n || u64(len(m.vertex_y)) != v_n { return -1 }

	lz := s.layer_z
	lids := s.layer_ids
	vx := m.vertex_x
	vy := m.vertex_y
	vz := m.vertex_z
	ta := m.tri_a
	tb := m.tri_b
	tc := m.tri_c
	tids := m.tri_ids

	prev_lz := lz[0]
	if prev_lz < -MAX_PLANAR_UM || prev_lz > MAX_PLANAR_UM { return -5 }
	for vli in 1 ..< layer_n {
		cur_lz := lz[vli]
		if cur_lz < -MAX_PLANAR_UM || cur_lz > MAX_PLANAR_UM || cur_lz <= prev_lz { return -5 }
		prev_lz = cur_lz
	}

	step: i64 = 0
	inv_step: f64 = 0.0
	if layer_n >= 2 {
		d0 := lz[1] - lz[0]
		if d0 > 0 {
			regular := true
			for li in 2 ..< layer_n {
				if (lz[li] - lz[li - 1]) != d0 {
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
	z0_l := lz[0]
	z0_f := f64(z0_l)
	z_last_l := lz[layer_n - 1]
	z_last_f := f64(z_last_l)
	z1_l := z0_l
	if layer_n >= 2 { z1_l = lz[1] }
	z1_f := f64(z1_l)
	step_f := f64(step)

	fm1_ensure_u32_len(&ws.tri_span, tri_n)
	fm1_ensure_u64_len(&ws.layer_diff, layer_n + 1)
	fm1_ensure_u64_len(&ws.layer_cur, layer_n + 1)
	fm1_ensure_u32_len(&ws.layer_cap, layer_n)
	ts := ws.tri_span[:]
	diff := ws.layer_diff[:]
	cur := ws.layer_cur[:]
	capv := ws.layer_cap[:]

	p1_code, seq_mesh, xy_safe := fm1_pass1_count(
		vx, vy, vz, ta, tb, tc, tids, lz, v_n, tri_n, layer_n,
		step, inv_step, z0_f, z1_l, z1_f, z_last_f, step_f, true,
		ts, diff,
	)
	if p1_code != 0 { return p1_code }

	fm1_ensure_u64_len(&out.layer_off, layer_n)
	lo := out.layer_off[:]
	running: u64 = 0
	pair_total: u64 = 0
	for lk in 0 ..< layer_n {
		running = running + diff[lk]
		lo[lk] = pair_total
		capv[lk] = u32(running)
		cur[lk] = pair_total
		pair_total = pair_total + running
	}

	fm1_ensure_hseg_len(&ws.hot_buf, pair_total)
	fm1_ensure_err_len(&ws.err_buf, pair_total)
	hot := ws.hot_buf[:]
	err := ws.err_buf[:]
	clear(&ws.large_segs)
	t_p1 := time.tick_now()

	p2_code, p2_raw, p2_planar, p2_tan, p2_deg, p2_exact, p2_collapsed, _, p2_max_err := fm1_pass2_slice_snap(
		vx, vy, vz, ta, tb, tc, tids, lz, lids, ts,
		tri_n, layer_n, step, inv_step, z1_l, z1_f, z_last_f, step_f, seq_mesh, xy_safe,
		cur, hot, err, &ws.large_segs,
	)
	if p2_code != 0 { return p2_code }
	t_p2 := time.tick_now()

	kept_total: u64 = 0
	max_layer_cnt: u64 = 1
	for li in 0 ..< layer_n {
		c := cur[li] - lo[li]
		kept_total = kept_total + c
		if c > max_layer_cnt { max_layer_cnt = c }
	}

	fm1_ensure_u64_len(&ws.pack_keys, max_layer_cnt)
	fm1_ensure_u64_len(&ws.pack_tmp, max_layer_cnt)
	fm1_ensure_u32_len(&ws.idx_buf, max_layer_cnt)
	pk := ws.pack_keys[:]
	pt := ws.pack_tmp[:]
	ib := ws.idx_buf[:]

	fm1_ensure_u32_len(&out.layer_cnt, layer_n)
	fm1_ensure_u32_len(&out.seg_layer_idx, kept_total)
	fm1_ensure_u32_len(&out.seg_tri_idx, kept_total)
	fm1_ensure_u64_len(&out.seg_ids, kept_total)
	fm1_ensure_u64_len(&out.seg_tri_ids, kept_total)
	fm1_ensure_u8_len(&out.seg_edge_a, kept_total)
	fm1_ensure_u8_len(&out.seg_edge_b, kept_total)
	fm1_ensure_i64_len(&out.seg_x0, kept_total)
	fm1_ensure_i64_len(&out.seg_y0, kept_total)
	fm1_ensure_i64_len(&out.seg_x1, kept_total)
	fm1_ensure_i64_len(&out.seg_y1, kept_total)
	fm1_ensure_f64_len(&out.seg_err_x0, kept_total)
	fm1_ensure_f64_len(&out.seg_err_y0, kept_total)
	fm1_ensure_f64_len(&out.seg_err_x1, kept_total)
	fm1_ensure_f64_len(&out.seg_err_y1, kept_total)

	lc := out.layer_cnt[:]
	o_l := out.seg_layer_idx[:]
	o_t := out.seg_tri_idx[:]
	o_sid := out.seg_ids[:]
	o_tid := out.seg_tri_ids[:]
	o_ea := out.seg_edge_a[:]
	o_eb := out.seg_edge_b[:]
	o_x0 := out.seg_x0[:]
	o_y0 := out.seg_y0[:]
	o_x1 := out.seg_x1[:]
	o_y1 := out.seg_y1[:]
	o_ex0 := out.seg_err_x0[:]
	o_ey0 := out.seg_err_y0[:]
	o_ex1 := out.seg_err_x1[:]
	o_ey1 := out.seg_err_y1[:]

	large := ws.large_segs[:]
	no_large := len(large) == 0
	fnv_prefix_1 := fnv_u32_le(FNV_OFFSET, 1)

	write_off: u64 = 0
	for li in 0 ..< layer_n {
		base := lo[li]
		cnt := cur[li] - base
		lo[li] = write_off
		lc[li] = u32(cnt)
		if cnt == 0 { continue }
		lid := lids[li]
		li_u32 := u32(li)

		min_x := hot[base].x0
		max_x := min_x
		min_y := hot[base].y0
		max_y := min_y
		for k in 1 ..< cnt {
			s0 := hot[base + k]
			if s0.x0 < min_x {
				min_x = s0.x0
			} else if s0.x0 > max_x {
				max_x = s0.x0
			}
			if s0.y0 < min_y {
				min_y = s0.y0
			} else if s0.y0 > max_y {
				max_y = s0.y0
			}
		}
		x_span := u64(max_x - min_x)
		y_span := u64(max_y - min_y)
		if x_span <= FM1_PACK_SPAN && y_span <= FM1_PACK_SPAN && cnt <= FM1_PACK_MAX_N {
			for k in 0 ..< cnt {
				s0 := hot[base + k]
				xk := u64(s0.x0 - min_x)
				yk := u64(s0.y0 - min_y)
				pk[k] = (xk << 44) | (yk << 24) | k
			}
			in_tmp := fm1_sort_pack(pk, pt, hot, large, tids, seq_mesh, fnv_prefix_1, lid, base, cnt, x_span)
			if no_large && seq_mesh {
				if in_tmp {
					if !fm1_emit_layer_ab(pt, hot, err, base, write_off, cnt, li_u32, lid, fnv_prefix_1, o_l, o_t, o_sid, o_tid, o_ea, o_eb, o_x0, o_y0, o_x1, o_y1, o_ex0, o_ey0, o_ex1, o_ey1) { return -21 }
				} else {
					if !fm1_emit_layer_ab(pk, hot, err, base, write_off, cnt, li_u32, lid, fnv_prefix_1, o_l, o_t, o_sid, o_tid, o_ea, o_eb, o_x0, o_y0, o_x1, o_y1, o_ex0, o_ey0, o_ex1, o_ey1) { return -21 }
				}
			} else if in_tmp {
				if !fm1_emit_layer_a(pt, hot, large, tids, seq_mesh, no_large, base, write_off, cnt, li_u32, lid, fnv_prefix_1, o_l, o_t, o_sid, o_tid, o_ea, o_eb) { return -21 }
				if !fm1_emit_layer_b(pt, hot, err, large, no_large, base, write_off, cnt, o_x0, o_y0, o_x1, o_y1, o_ex0, o_ey0, o_ex1, o_ey1) { return -21 }
			} else {
				if !fm1_emit_layer_a(pk, hot, large, tids, seq_mesh, no_large, base, write_off, cnt, li_u32, lid, fnv_prefix_1, o_l, o_t, o_sid, o_tid, o_ea, o_eb) { return -21 }
				if !fm1_emit_layer_b(pk, hot, err, large, no_large, base, write_off, cnt, o_x0, o_y0, o_x1, o_y1, o_ex0, o_ey0, o_ex1, o_ey1) { return -21 }
			}
		} else {
			fm1_emit_layer_fallback(ib, hot, err, large, tids, seq_mesh, base, write_off, cnt, li_u32, lid, fnv_prefix_1, o_l, o_t, o_sid, o_tid, o_ea, o_eb, o_x0, o_y0, o_x1, o_y1, o_ex0, o_ey0, o_ex1, o_ey1)
		}
		write_off = write_off + cnt
	}

	t_p3 := time.tick_now()

	// Trim output lengths to the exact produced counts (grow-only buffers may over-retain).
	resize(&out.layer_off, int(layer_n))
	resize(&out.layer_cnt, int(layer_n))
	resize(&out.seg_layer_idx, int(kept_total))
	resize(&out.seg_tri_idx, int(kept_total))
	resize(&out.seg_ids, int(kept_total))
	resize(&out.seg_tri_ids, int(kept_total))
	resize(&out.seg_edge_a, int(kept_total))
	resize(&out.seg_edge_b, int(kept_total))
	resize(&out.seg_x0, int(kept_total))
	resize(&out.seg_y0, int(kept_total))
	resize(&out.seg_x1, int(kept_total))
	resize(&out.seg_y1, int(kept_total))
	resize(&out.seg_err_x0, int(kept_total))
	resize(&out.seg_err_y0, int(kept_total))
	resize(&out.seg_err_x1, int(kept_total))
	resize(&out.seg_err_y1, int(kept_total))

	out.kept_count = kept_total
	out.collapsed_count = p2_collapsed
	out.seg_count = p2_raw
	out.pair_count = pair_total
	out.planar_count = p2_planar
	out.tangent_count = p2_tan
	out.degen_count = p2_deg
	out.exact_pred_count = p2_exact
	out.max_err = p2_max_err
	out.p1_us = time.duration_microseconds(time.tick_diff(t_start, t_p1))
	out.p2_us = time.duration_microseconds(time.tick_diff(t_p1, t_p2))
	out.p3_us = time.duration_microseconds(time.tick_diff(t_p2, t_p3))
	return 0
}
