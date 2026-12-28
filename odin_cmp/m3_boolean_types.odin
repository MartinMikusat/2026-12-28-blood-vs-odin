package main

// 1:1 port of `experimental/blood_slice/src/m3_boolean.blood` lines 1..394
// (`BoolCtx` + scratch pre-sizing + exact 128-bit `b_round_coord` + predicates).
// The `.an` unit took caller-allocated scratch/output slices; here every buffer
// lives in `Bool_Ctx` and is pre-sized by `bool_ctx_init`, exactly like
// `BoolCtx.new()`. `rb_orient_2d` / `rb_point_on_seg` (`m2_regions_build.odin`)
// are the shared exact predicates, so they are not redefined here.
//
// `b_round_coord` is written against native Odin `i128` / `u128`, so the manual
// `b_u128_mul_lo` / `b_u128_div_u128` / `b_i128_mul_i128_lo` helpers of the
// Blood source are not needed; the rounding decisions are identical
// (half ties toward +infinity, plus the i64 fast path).

BOOL_MAX_SEGS :: u64(2048)
BOOL_MAX_SPLITS :: u64(8192)
BOOL_MAX_EDGES :: u64(8192)
BOOL_MAX_RAW_PTS :: u64(65536)
BOOL_MAX_RAW_PATHS :: u64(4096)

Bool_Ctx :: struct {
	// Operation: 1=Intersection, 2=Union, 3=Difference, 4=Xor
	// Fill rule: 0=Even_Odd, 1=Non_Zero, 2=Positive, 3=Negative
	operation: i32,
	fill_rule: i32,

	// Subject polygon set
	subj_px:     [dynamic]i64,
	subj_py:     [dynamic]i64,
	subj_offset: [dynamic]u64,
	subj_count:  [dynamic]u64,

	// Clip polygon set
	clip_px:     [dynamic]i64,
	clip_py:     [dynamic]i64,
	clip_offset: [dynamic]u64,
	clip_count:  [dynamic]u64,

	// Scratch (raw segments, split lists, edges, loops)
	seg_ax:    [dynamic]i64,
	seg_ay:    [dynamic]i64,
	seg_bx:    [dynamic]i64,
	seg_by:    [dynamic]i64,
	seg_min_x: [dynamic]i64,
	seg_max_x: [dynamic]i64,
	seg_min_y: [dynamic]i64,
	seg_max_y: [dynamic]i64,
	seg_order: [dynamic]u32,
	split_seg: [dynamic]u32,
	split_t:   [dynamic]f64,
	split_px:  [dynamic]i64,
	split_py:  [dynamic]i64,
	split_order: [dynamic]u32,
	// Per-segment CSR split cursor scratch (len >= max_segs + 1)
	split_head: [dynamic]u32,
	split_cnt:  [dynamic]u32,
	// Split winding edges (subject then clip)
	w_ax: [dynamic]i64,
	w_ay: [dynamic]i64,
	w_bx: [dynamic]i64,
	w_by: [dynamic]i64,
	// Deduplicated undirected candidate edges -> kept directed boundary edges
	b_ax:    [dynamic]i64,
	b_ay:    [dynamic]i64,
	b_bx:    [dynamic]i64,
	b_by:    [dynamic]i64,
	b_used:  [dynamic]u8,
	b_order: [dynamic]u32,
	// Loop trace / split / cleanup scratch
	loop_px:   [dynamic]i64,
	loop_py:   [dynamic]i64,
	clean_px:  [dynamic]i64,
	clean_py:  [dynamic]i64,
	active_px: [dynamic]i64,
	active_py: [dynamic]i64,
	raw_px:      [dynamic]i64,
	raw_py:      [dynamic]i64,
	raw_off:     [dynamic]u64,
	raw_cnt:     [dynamic]u64,
	raw_area_lo: [dynamic]u64,
	raw_area_hi: [dynamic]i64,
	raw_rot:     [dynamic]u64,
	sort_idx:    [dynamic]u32,

	// Output canonical polygon set
	out_px:       [dynamic]i64,
	out_py:       [dynamic]i64,
	out_offset:   [dynamic]u64,
	out_count:    [dynamic]u64,
	out_n_points: u64,
	out_n_paths:  u64,
	out_error:    i32,
}

// Mirrors `BoolCtx.new()`: inputs stay empty (the caller pushes them), scratch
// buffers are pre-sized to the caps the `.an` unit reads back through `intr len()`.
bool_ctx_init :: proc(ctx: ^Bool_Ctx) {
	for _ in u64(0) ..< BOOL_MAX_SEGS {
		append(&ctx.seg_ax, i64(0))
		append(&ctx.seg_ay, i64(0))
		append(&ctx.seg_bx, i64(0))
		append(&ctx.seg_by, i64(0))
		append(&ctx.seg_min_x, i64(0))
		append(&ctx.seg_max_x, i64(0))
		append(&ctx.seg_min_y, i64(0))
		append(&ctx.seg_max_y, i64(0))
		append(&ctx.seg_order, u32(0))
		append(&ctx.split_cnt, u32(0))
	}

	for _ in u64(0) ..< (BOOL_MAX_SEGS + 1) {
		append(&ctx.split_head, u32(0))
	}

	for _ in u64(0) ..< BOOL_MAX_SPLITS {
		append(&ctx.split_seg, u32(0))
		append(&ctx.split_t, f64(0.0))
		append(&ctx.split_px, i64(0))
		append(&ctx.split_py, i64(0))
		append(&ctx.split_order, u32(0))
	}

	for _ in u64(0) ..< BOOL_MAX_EDGES {
		append(&ctx.w_ax, i64(0))
		append(&ctx.w_ay, i64(0))
		append(&ctx.w_bx, i64(0))
		append(&ctx.w_by, i64(0))
		append(&ctx.b_ax, i64(0))
		append(&ctx.b_ay, i64(0))
		append(&ctx.b_bx, i64(0))
		append(&ctx.b_by, i64(0))
		append(&ctx.b_used, u8(0))
		append(&ctx.b_order, u32(0))
		append(&ctx.loop_px, i64(0))
		append(&ctx.loop_py, i64(0))
		append(&ctx.clean_px, i64(0))
		append(&ctx.clean_py, i64(0))
		append(&ctx.active_px, i64(0))
		append(&ctx.active_py, i64(0))
	}

	for _ in u64(0) ..< BOOL_MAX_RAW_PTS {
		append(&ctx.raw_px, i64(0))
		append(&ctx.raw_py, i64(0))
		append(&ctx.out_px, i64(0))
		append(&ctx.out_py, i64(0))
	}

	for _ in u64(0) ..< BOOL_MAX_RAW_PATHS {
		append(&ctx.raw_off, u64(0))
		append(&ctx.raw_cnt, u64(0))
		append(&ctx.raw_area_lo, u64(0))
		append(&ctx.raw_area_hi, i64(0))
		append(&ctx.raw_rot, u64(0))
		append(&ctx.sort_idx, u32(0))
		append(&ctx.out_offset, u64(0))
		append(&ctx.out_count, u64(0))
	}
}

// Releases every `[dynamic]` field of `ctx` (mirrors `BoolCtx` ownership).
bool_ctx_destroy :: proc(ctx: ^Bool_Ctx) {
	delete(ctx.subj_px)
	delete(ctx.subj_py)
	delete(ctx.subj_offset)
	delete(ctx.subj_count)

	delete(ctx.clip_px)
	delete(ctx.clip_py)
	delete(ctx.clip_offset)
	delete(ctx.clip_count)

	delete(ctx.seg_ax)
	delete(ctx.seg_ay)
	delete(ctx.seg_bx)
	delete(ctx.seg_by)
	delete(ctx.seg_min_x)
	delete(ctx.seg_max_x)
	delete(ctx.seg_min_y)
	delete(ctx.seg_max_y)
	delete(ctx.seg_order)
	delete(ctx.split_seg)
	delete(ctx.split_t)
	delete(ctx.split_px)
	delete(ctx.split_py)
	delete(ctx.split_order)
	delete(ctx.split_head)
	delete(ctx.split_cnt)

	delete(ctx.w_ax)
	delete(ctx.w_ay)
	delete(ctx.w_bx)
	delete(ctx.w_by)

	delete(ctx.b_ax)
	delete(ctx.b_ay)
	delete(ctx.b_bx)
	delete(ctx.b_by)
	delete(ctx.b_used)
	delete(ctx.b_order)

	delete(ctx.loop_px)
	delete(ctx.loop_py)
	delete(ctx.clean_px)
	delete(ctx.clean_py)
	delete(ctx.active_px)
	delete(ctx.active_py)
	delete(ctx.raw_px)
	delete(ctx.raw_py)
	delete(ctx.raw_off)
	delete(ctx.raw_cnt)
	delete(ctx.raw_area_lo)
	delete(ctx.raw_area_hi)
	delete(ctx.raw_rot)
	delete(ctx.sort_idx)

	delete(ctx.out_px)
	delete(ctx.out_py)
	delete(ctx.out_offset)
	delete(ctx.out_count)

	ctx^ = {}
}

// === 128-bit helpers ===

// `I128` -> f64 (the manual hi*2^64 + lo expansion is native `f64(i128)`).
b_i128_to_f64 :: proc(a: i128) -> f64 {
	return f64(a)
}

// Assumes den > 0 and |delta * num| fits in i128. Round half ties toward +infinity.
b_round_coord :: proc(origin, delta: i64, num, den: i128) -> i64 {
	lim_i64 := i64(1_000_000_000)
	if (den >> 64) == 0 && u64(den) <= 0x3fff_ffff_ffff_ffff &&
	   delta >= -lim_i64 && delta <= lim_i64 &&
	   (((num >> 64) == 0 && u64(num) <= 4_000_000_000) ||
		    ((num >> 64) == -1 && u64(num) >= 0xffff_ffff_1194_d800)) {
		n_i64 := i64(num)
		d_i64 := i64(den)
		off_i64 := delta * n_i64
		q_i64 := off_i64 / d_i64
		r_i64 := off_i64 - q_i64 * d_i64
		if r_i64 < 0 {
			if (-(r_i64 * 2)) > d_i64 {return origin + (q_i64 - 1)}
			return origin + q_i64
		}
		if (r_i64 * 2) >= d_i64 {return origin + (q_i64 + 1)}
		return origin + q_i64
	}
	offset := i128(delta) * num
	neg := offset < 0
	abs_off := offset
	if neg {abs_off = -offset}
	q_u := u128(abs_off) / u128(den)
	prod := q_u * u128(den)
	rem_u := u128(abs_off) - prod
	twice_rem := rem_u + rem_u
	qi := i64(q_u)
	if neg {
		qi = 0 - qi
		if i128(twice_rem) > den {qi = qi - 1}
	} else {
		if i128(twice_rem) >= den {qi = qi + 1}
	}
	return origin + qi
}

// === Predicates ===

b_fill_inside :: proc(w, rule: i32) -> bool {
	if rule == 0 {return (w & 1) != 0}
	if rule == 1 {return w != 0}
	if rule == 2 {return w > 0}
	return w < 0
}

b_eval_op :: proc(in_s, in_c: bool, op: i32) -> bool {
	if op == 1 {return in_s && in_c}
	if op == 2 {return in_s || in_c}
	if op == 3 {return in_s && !in_c}
	if op == 4 {return in_s != in_c}
	return false
}
