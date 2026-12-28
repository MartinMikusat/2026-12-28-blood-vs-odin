package main

// 1:1 port of `experimental/blood_slice/src/m3_vatti.blood` lines 1..756
// (`VattiCtx` + scratch pre-sizing + the `v_*` helper copies).
//
// The Blood unit keeps private copies of the `m3_boolean.blood` 128-bit helpers,
// predicates, sorts and edge/loop helpers so it stays self-contained. Under
// Odin those duplicates are unnecessary: native `i128` replaces the manual
// `U128`/`I128` arithmetic and the identical `b_*` units already live in
// `m3_boolean_types.odin` / `m3_boolean_sort.odin`. Every such duplicate is a
// thin `@(force_inline)` forwarding wrapper here, so `m3_vatti.odin` can call
// `v_*` directly without missing symbols.
//
// `Bool_Ctx` is the ported `BoolCtx` (same field names, same scratch pre-sizing).

VATT_MAX_AE :: u64(8192)
VATT_MAX_YS :: u64(24576)

Vatti_Ctx :: struct {
	// Bottom-to-top atomic vertical edges (y0 < y1).
	ae_x0:    [dynamic]i64,
	ae_y0:    [dynamic]i64,
	ae_x1:    [dynamic]i64,
	ae_y1:    [dynamic]i64,
	ae_slope: [dynamic]f64,
	ae_dws:   [dynamic]i32,
	ae_dwc:   [dynamic]i32,
	ae_order: [dynamic]u32,

	// Unique sorted scanline Y coordinates.
	ys: [dynamic]i64,

	// Active Edge List (AEL) arrays (len >= max atomic vertical edges).
	ael_idx:     [dynamic]u32,
	ael_xmid:    [dynamic]f64,
	ael_run_s:   [dynamic]u32,
	ael_verdict: [dynamic]i8,
}

// Mirrors `VattiCtx.new()`: every buffer is pre-sized to the caps the unit reads
// back through `len()` (`VATT_MAX_AE` / `VATT_MAX_YS`).
vatti_ctx_init :: proc(vctx: ^Vatti_Ctx) {
	for _ in u64(0) ..< VATT_MAX_AE {
		append(&vctx.ae_x0, i64(0))
		append(&vctx.ae_y0, i64(0))
		append(&vctx.ae_x1, i64(0))
		append(&vctx.ae_y1, i64(0))
		append(&vctx.ae_slope, f64(0.0))
		append(&vctx.ae_dws, i32(0))
		append(&vctx.ae_dwc, i32(0))
		append(&vctx.ae_order, u32(0))
		append(&vctx.ael_idx, u32(0))
		append(&vctx.ael_xmid, f64(0.0))
		append(&vctx.ael_run_s, u32(0))
		append(&vctx.ael_verdict, i8(0))
	}

	for _ in u64(0) ..< VATT_MAX_YS {
		append(&vctx.ys, i64(0))
	}
}

// Releases every `[dynamic]` field of `vctx` (mirrors `VattiCtx` ownership).
vatti_ctx_destroy :: proc(vctx: ^Vatti_Ctx) {
	delete(vctx.ae_x0)
	delete(vctx.ae_y0)
	delete(vctx.ae_x1)
	delete(vctx.ae_y1)
	delete(vctx.ae_slope)
	delete(vctx.ae_dws)
	delete(vctx.ae_dwc)
	delete(vctx.ae_order)

	delete(vctx.ys)

	delete(vctx.ael_idx)
	delete(vctx.ael_xmid)
	delete(vctx.ael_run_s)
	delete(vctx.ael_verdict)

	vctx^ = {}
}

// === 128-bit / predicate forwarders (private copies in the Blood source) ===

// `I128` -> f64 (the manual hi*2^64 + lo expansion is native `f64(i128)`).
v_i128_to_f64 :: #force_inline proc(a: i128) -> f64 {
	return f64(a)
}

v_round_coord :: #force_inline proc(origin, delta: i64, num, den: i128) -> i64 {
	return b_round_coord(origin, delta, num, den)
}

v_fill_inside :: #force_inline proc(w, rule: i32) -> bool {
	return b_fill_inside(w, rule)
}

v_eval_op :: #force_inline proc(in_s, in_c: bool, op: i32) -> bool {
	return b_eval_op(in_s, in_c, op)
}

// === Sorts and edge/loop helper forwarders ===

v_sort_segs :: proc(ctx: ^Bool_Ctx, n: u64) -> i32 #no_bounds_check {
	return b_sort_segs(ctx, n)
}

v_sort_b_edges :: proc(ctx: ^Bool_Ctx, n: u64) -> i32 {
	return b_sort_b_edges(ctx, n)
}

v_sort_raw :: proc(ctx: ^Bool_Ctx, n: u64) -> i32 {
	return b_sort_raw(ctx, n)
}

// Hot on every `Step 3` edge transition: the caller has already proven
// `n_kept <= len(ctx.ae_order)` and `b_find_edge_start` bounds its own scan, so
// inline it (no full `ctx` argument round trip) and drop the redundant checks.
v_find_edge_start :: #force_inline proc(ctx: ^Bool_Ctx, n_kept: u64, x: i64, y: i64) -> u64 #no_bounds_check {
	return b_find_edge_start(ctx, n_kept, x, y)
}

v_min_rot :: proc(ctx: ^Bool_Ctx, off: u64, cnt: u64) -> u64 {
	return b_min_rot(ctx, off, cnt)
}

v_path_area_2 :: proc(ctx: ^Bool_Ctx, off: u64, cnt: u64) -> i128 {
	return b_path_area_2(ctx, off, cnt)
}

v_cw_turn_less :: #force_inline proc(rx, ry, ax, ay, bx, by: i64) -> bool {
	return b_cw_turn_less(rx, ry, ax, ay, bx, by)
}

// === Section: Sorting & exact X comparison helpers ===

// Lexicographic key `(y0, x0, y1, x1)` of two atomic edges, as a 3-way compare so
// the exact key is expressed once and both the strict predicate and the
// total-order (index tie-broken) ordering below stay in lockstep.
v_ae_key_cmp :: #force_inline proc(ae_y0, ae_x0, ae_y1, ae_x1: []i64, ia, ib: u64) -> i32 {
	y0a := ae_y0[ia]
	y0b := ae_y0[ib]
	if y0a != y0b {return y0a < y0b ? -1 : 1}
	x0a := ae_x0[ia]
	x0b := ae_x0[ib]
	if x0a != x0b {return x0a < x0b ? -1 : 1}
	y1a := ae_y1[ia]
	y1b := ae_y1[ib]
	if y1a != y1b {return y1a < y1b ? -1 : 1}
	x1a := ae_x1[ia]
	x1b := ae_x1[ib]
	if x1a != x1b {return x1a < x1b ? -1 : 1}
	return 0
}

v_ae_less :: #force_inline proc(vctx: ^Vatti_Ctx, ia: u64, ib: u64) -> bool {
	return v_ae_key_cmp(vctx.ae_y0[:], vctx.ae_x0[:], vctx.ae_y1[:], vctx.ae_x1[:], ia, ib) < 0
}

// Total order used by `v_sort_ae`: the `(y0, x0, y1, x1)` key with an index
// tie-break so the produced permutation is fully deterministic (identical keys
// are merged by `(x0, y0, x1, y1)` right after the sort, so the tie-break only
// pins the permutation into a canonical, reproducible order).
v_ae_order_less :: #force_inline proc(ae_y0, ae_x0, ae_y1, ae_x1: []i64, ia, ib: u64) -> bool {
	c := v_ae_key_cmp(ae_y0, ae_x0, ae_y1, ae_x1, ia, ib)
	if c != 0 {return c < 0}
	return ia < ib
}

// Iterative median-of-3 Hoare quicksort over `vctx.ae_order[0 ..< n]` with an
// insertion-sort cutoff and a fixed explicit stack (always push the larger half
// and descend into the smaller one, so the depth stays <= log2(n) < 64).
// Replaces the former binary heapsort (cache-unfriendly), producing the same
// ascending order over the exact `v_ae_less` key.
// Bounds: every index below stays in `0 ..< n` with `n <= len(...)`; the Hoare
// partition guards (`i`/`j` start outside and advance before each access) and the
// insertion-sort `m >= lo` guard make the accesses provably in-bounds, so the
// checks are dropped while the exact comparison/tie-break order is unchanged.
v_sort_ae :: proc(vctx: ^Vatti_Ctx, n: u64) -> i32 #no_bounds_check {
	if n == 0 {return 0}
	ae_order := vctx.ae_order[:]
	ae_y0 := vctx.ae_y0[:]
	ae_x0 := vctx.ae_x0[:]
	ae_y1 := vctx.ae_y1[:]
	ae_x1 := vctx.ae_x1[:]
	for i in u64(0) ..< n {ae_order[i] = u32(i)}
	if n < 2 {return 0}

	stk_lo: [64]i64
	stk_hi: [64]i64
	stk_lo[0] = 0
	stk_hi[0] = i64(n - 1)
	sp := 1
	for sp > 0 {
		sp -= 1
		lo := stk_lo[sp]
		hi := stk_hi[sp]
		for hi - lo > 24 {
			mid := lo + (hi - lo) / 2
			if v_ae_order_less(ae_y0, ae_x0, ae_y1, ae_x1, u64(ae_order[mid]), u64(ae_order[lo])) {
				t := ae_order[mid]
				ae_order[mid] = ae_order[lo]
				ae_order[lo] = t
			}
			if v_ae_order_less(ae_y0, ae_x0, ae_y1, ae_x1, u64(ae_order[hi]), u64(ae_order[lo])) {
				t := ae_order[hi]
				ae_order[hi] = ae_order[lo]
				ae_order[lo] = t
			}
			if v_ae_order_less(ae_y0, ae_x0, ae_y1, ae_x1, u64(ae_order[hi]), u64(ae_order[mid])) {
				t := ae_order[hi]
				ae_order[hi] = ae_order[mid]
				ae_order[mid] = t
			}
			// `ae_order[lo] <= ae_order[mid] <= ae_order[hi]` now holds; the
			// median is the pivot value (guaranteed present in `lo .. hi`, so
			// both scans below terminate).
			piv := u64(ae_order[mid])
			i := lo - 1
			j := hi + 1
			for {
				i += 1
				for v_ae_order_less(ae_y0, ae_x0, ae_y1, ae_x1, u64(ae_order[i]), piv) {i += 1}
				j -= 1
				for v_ae_order_less(ae_y0, ae_x0, ae_y1, ae_x1, piv, u64(ae_order[j])) {j -= 1}
				if i >= j {break}
				t := ae_order[i]
				ae_order[i] = ae_order[j]
				ae_order[j] = t
			}
			// Subranges `[lo, j]` and `[j + 1, hi]`, both non-empty for `lo < hi`.
			// Push the larger half, continue with the smaller one.
			if j - lo < hi - j {
				stk_lo[sp] = j + 1
				stk_hi[sp] = hi
				sp += 1
				hi = j
			} else {
				stk_lo[sp] = lo
				stk_hi[sp] = j
				sp += 1
				lo = j + 1
			}
		}
		k := lo + 1
		for k <= hi {
			v := ae_order[k]
			m := k - 1
			for m >= lo && v_ae_order_less(ae_y0, ae_x0, ae_y1, ae_x1, u64(v), u64(ae_order[m])) {
				ae_order[m + 1] = ae_order[m]
				m -= 1
			}
			ae_order[m + 1] = v
			k += 1
		}
	}
	return 0
}

// Iterative median-of-3 Hoare quicksort over `vctx.ys[0 ..< n]` (ascending
// `i64`) with an insertion-sort cutoff and a fixed explicit stack; see
// `v_sort_ae` for the stack-bound argument. Replaces the former heapsort.
v_sort_ys :: proc(vctx: ^Vatti_Ctx, n: u64) -> i32 #no_bounds_check {
	if n < 2 {return 0}
	ys := vctx.ys[:]

	stk_lo: [64]i64
	stk_hi: [64]i64
	stk_lo[0] = 0
	stk_hi[0] = i64(n - 1)
	sp := 1
	for sp > 0 {
		sp -= 1
		lo := stk_lo[sp]
		hi := stk_hi[sp]
		for hi - lo > 24 {
			mid := lo + (hi - lo) / 2
			if ys[mid] < ys[lo] {
				t := ys[mid]
				ys[mid] = ys[lo]
				ys[lo] = t
			}
			if ys[hi] < ys[lo] {
				t := ys[hi]
				ys[hi] = ys[lo]
				ys[lo] = t
			}
			if ys[hi] < ys[mid] {
				t := ys[hi]
				ys[hi] = ys[mid]
				ys[mid] = t
			}
			pivot := ys[mid]
			i := lo - 1
			j := hi + 1
			for {
				i += 1
				for ys[i] < pivot {i += 1}
				j -= 1
				for pivot < ys[j] {j -= 1}
				if i >= j {break}
				t := ys[i]
				ys[i] = ys[j]
				ys[j] = t
			}
			if j - lo < hi - j {
				stk_lo[sp] = j + 1
				stk_hi[sp] = hi
				sp += 1
				hi = j
			} else {
				stk_lo[sp] = lo
				stk_hi[sp] = j
				sp += 1
				lo = j + 1
			}
		}
		k := lo + 1
		for k <= hi {
			v := ys[k]
			m := k - 1
			for m >= lo && v < ys[m] {
				ys[m + 1] = ys[m]
				m -= 1
			}
			ys[m + 1] = v
			k += 1
		}
	}
	return 0
}

v_dedup_ys :: proc(vctx: ^Vatti_Ctx, n: u64) -> u64 #no_bounds_check {
	if n == 0 {return 0}
	w := u64(1)
	for i in u64(1) ..< n {
		if vctx.ys[i] != vctx.ys[w - 1] {
			vctx.ys[w] = vctx.ys[i]
			w = w + 1
		}
	}
	return w
}

// Exact comparison of two bottom-to-top vertical edges at scanline height `twice_y / 2`.
// Compares (ax / ady) vs (bx / bdy) in exact i128; breaks ties by slope (adx/ady vs bdx/bdy).
v_mid_less_exact :: proc(vctx: ^Vatti_Ctx, ia: u64, ib: u64, twice_y: i64) -> bool {
	adx := vctx.ae_x1[ia] - vctx.ae_x0[ia]
	ady := vctx.ae_y1[ia] - vctx.ae_y0[ia]
	bdx := vctx.ae_x1[ib] - vctx.ae_x0[ib]
	bdy := vctx.ae_y1[ib] - vctx.ae_y0[ib]
	at := twice_y - (2 * vctx.ae_y0[ia])
	bt := twice_y - (2 * vctx.ae_y0[ib])
	// Exact `i64` fast path (mirrors `src/m3_vatti.blood:637-653`): with every
	// operand clamped to +-1_000_000 no intermediate can overflow, so the `i64`
	// verdict is bit-identical to the `i128` path below.
	//   |2 * ax0 * ady| <= 2e12, |adx * at| <= 1e12  -> |ax_num| <= 3e12
	//   |ax_num * bdy| <= 3e18 < 2^63-1 = 9.22e18   -> safe
	lim_s := i64(1_000_000)
	ax0a := vctx.ae_x0[ia]
	ax0b := vctx.ae_x0[ib]
	if ax0a >= -lim_s && ax0a <= lim_s && ax0b >= -lim_s && ax0b <= lim_s &&
	   adx >= -lim_s && adx <= lim_s && ady >= -lim_s && ady <= lim_s &&
	   bdx >= -lim_s && bdx <= lim_s && bdy >= -lim_s && bdy <= lim_s &&
	   at >= -lim_s && at <= lim_s && bt >= -lim_s && bt <= lim_s {
		ax_num64 := (2 * ax0a) * ady + adx * at
		bx_num64 := (2 * ax0b) * bdy + bdx * bt
		if ady == bdy {
			if ax_num64 != bx_num64 {return ax_num64 < bx_num64}
			return adx < bdx
		}
		lhs64 := ax_num64 * bdy
		rhs64 := bx_num64 * ady
		if lhs64 != rhs64 {return lhs64 < rhs64}
		sl64 := adx * bdy
		sr64 := bdx * ady
		return sl64 < sr64
	}
	ax0_num := i128(2 * vctx.ae_x0[ia]) * i128(ady)
	ax_num := ax0_num + i128(adx) * i128(at)
	bx0_num := i128(2 * vctx.ae_x0[ib]) * i128(bdy)
	bx_num := bx0_num + i128(bdx) * i128(bt)
	if ady == bdy {
		if ax_num != bx_num {return ax_num < bx_num}
		return adx < bdx
	}
	lhs := ax_num * i128(bdy)
	rhs := bx_num * i128(ady)
	if lhs != rhs {return lhs < rhs}
	s_l := i128(adx) * i128(bdy)
	s_r := i128(bdx) * i128(ady)
	return s_l < s_r
}

v_mid_less :: #force_inline proc(vctx: ^Vatti_Ctx, ia: u64, xm_a: f64, ib: u64, xm_b: f64, y_mid: f64, x_err: f64) -> bool {
	diff := xm_a - xm_b
	if diff < 0 {diff = -diff}
	if diff > x_err {return xm_a < xm_b}
	return v_mid_less_exact(vctx, ia, ib, i64(2.0 * y_mid))
}

// Called on every AEL verdict transition (Step 3e emit path): inlining keeps the
// whole `bctx`/`vctx`/verdict argument set in caller registers instead of
// spilling it out-of-line. Emit order is untouched (`verdict > 0` up, else down)
// so the output stays bit-identical.
v_emit_run :: #force_inline proc(
	bctx: ^Bool_Ctx,
	vctx: ^Vatti_Ctx,
	e_idx: u64,
	s_start: u64,
	s_end: u64,
	verdict: i8,
	n_kept: u64,
) -> i64 {
	if s_end <= s_start {return i64(n_kept)}
	max_out := u64(len(bctx.loop_px))
	if n_kept >= max_out {return -3}
	y_lo := vctx.ys[s_start]
	y_hi := vctx.ys[s_end]
	ey0 := vctx.ae_y0[e_idx]
	ey1 := vctx.ae_y1[e_idx]
	ex0 := vctx.ae_x0[e_idx]
	ex1 := vctx.ae_x1[e_idx]
	dx := ex1 - ex0
	dy := ey1 - ey0

	x_lo := ex0
	if y_lo != ey0 {
		num := i128(y_lo - ey0) * i128(1)
		x_lo = v_round_coord(ex0, dx, num, i128(dy))
	}
	x_hi := ex1
	if y_hi != ey1 {
		num := i128(y_hi - ey0) * i128(1)
		x_hi = v_round_coord(ex0, dx, num, i128(dy))
	}
	if x_lo == x_hi && y_lo == y_hi {return i64(n_kept)}
	// verdict > 0: interior is LEFT -> emit upward (lo -> hi).
	// verdict < 0: interior is RIGHT -> emit downward (hi -> lo).
	if verdict > 0 {
		bctx.loop_px[n_kept] = x_lo
		bctx.loop_py[n_kept] = y_lo
		bctx.clean_px[n_kept] = x_hi
		bctx.clean_py[n_kept] = y_hi
	} else {
		bctx.loop_px[n_kept] = x_hi
		bctx.loop_py[n_kept] = y_hi
		bctx.clean_px[n_kept] = x_lo
		bctx.clean_py[n_kept] = y_lo
	}
	return i64(n_kept + 1)
}

// Order horizontal edges by (y, x0 + x1, x0, x1) so Step 3e's two-pointer
// midpoint sweep stays monotone even without relying on Step 1 collinear splits.
// Safe in i64: inputs are clamped to +-1e12 so |x0 + x1| <= 2e12.
//
// 3-way compare over that key (single source of truth for both `v_h_less` and
// the total order used by `v_sort_h`).
v_h_key_cmp :: #force_inline proc(b_ay, b_ax, b_bx: []i64, ia, ib: u64) -> i32 {
	ya := b_ay[ia]
	yb := b_ay[ib]
	if ya != yb {return ya < yb ? -1 : 1}
	x0a := b_ax[ia]
	x1a := b_bx[ia]
	x0b := b_ax[ib]
	x1b := b_bx[ib]
	ma := x0a + x1a
	mb := x0b + x1b
	if ma != mb {return ma < mb ? -1 : 1}
	if x0a != x0b {return x0a < x0b ? -1 : 1}
	if x1a != x1b {return x1a < x1b ? -1 : 1}
	return 0
}

v_h_less :: #force_inline proc(bctx: ^Bool_Ctx, ia: u64, ib: u64) -> bool {
	return v_h_key_cmp(bctx.b_ay[:], bctx.b_ax[:], bctx.b_bx[:], ia, ib) < 0
}

// Total order used by `v_sort_h`: the `(y, x0 + x1, x0, x1)` key with an index
// tie-break, so the emitted permutation for equal keys is deterministic.
v_h_order_less :: #force_inline proc(b_ay, b_ax, b_bx: []i64, ia, ib: u64) -> bool {
	c := v_h_key_cmp(b_ay, b_ax, b_bx, ia, ib)
	if c != 0 {return c < 0}
	return ia < ib
}

// Iterative median-of-3 Hoare quicksort over `bctx.b_order[0 ..< n]` (ascending
// `v_h_less` key) with an insertion-sort cutoff and a fixed explicit stack; see
// `v_sort_ae` for the stack-bound argument. Replaces the former heapsort.
v_sort_h :: proc(bctx: ^Bool_Ctx, n: u64) -> i32 #no_bounds_check {
	if n == 0 {return 0}
	b_order := bctx.b_order[:]
	b_ay := bctx.b_ay[:]
	b_ax := bctx.b_ax[:]
	b_bx := bctx.b_bx[:]
	for i in u64(0) ..< n {b_order[i] = u32(i)}
	if n < 2 {return 0}

	stk_lo: [64]i64
	stk_hi: [64]i64
	stk_lo[0] = 0
	stk_hi[0] = i64(n - 1)
	sp := 1
	for sp > 0 {
		sp -= 1
		lo := stk_lo[sp]
		hi := stk_hi[sp]
		for hi - lo > 24 {
			mid := lo + (hi - lo) / 2
			if v_h_order_less(b_ay, b_ax, b_bx, u64(b_order[mid]), u64(b_order[lo])) {
				t := b_order[mid]
				b_order[mid] = b_order[lo]
				b_order[lo] = t
			}
			if v_h_order_less(b_ay, b_ax, b_bx, u64(b_order[hi]), u64(b_order[lo])) {
				t := b_order[hi]
				b_order[hi] = b_order[lo]
				b_order[lo] = t
			}
			if v_h_order_less(b_ay, b_ax, b_bx, u64(b_order[hi]), u64(b_order[mid])) {
				t := b_order[hi]
				b_order[hi] = b_order[mid]
				b_order[mid] = t
			}
			piv := u64(b_order[mid])
			i := lo - 1
			j := hi + 1
			for {
				i += 1
				for v_h_order_less(b_ay, b_ax, b_bx, u64(b_order[i]), piv) {i += 1}
				j -= 1
				for v_h_order_less(b_ay, b_ax, b_bx, piv, u64(b_order[j])) {j -= 1}
				if i >= j {break}
				t := b_order[i]
				b_order[i] = b_order[j]
				b_order[j] = t
			}
			if j - lo < hi - j {
				stk_lo[sp] = j + 1
				stk_hi[sp] = hi
				sp += 1
				hi = j
			} else {
				stk_lo[sp] = lo
				stk_hi[sp] = j
				sp += 1
				lo = j + 1
			}
		}
		k := lo + 1
		for k <= hi {
			v := b_order[k]
			m := k - 1
			for m >= lo && v_h_order_less(b_ay, b_ax, b_bx, u64(v), u64(b_order[m])) {
				b_order[m + 1] = b_order[m]
				m -= 1
			}
			b_order[m + 1] = v
			k += 1
		}
	}
	return 0
}
