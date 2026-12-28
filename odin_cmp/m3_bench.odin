package main

import "core:fmt"
import "core:time"

// M3 Boolean + Vatti benchmark & correctness check mirroring
// `experimental/blood_slice/src/m3_boolean_test.blood`.

@(private = "file")
m3_push_rect :: proc(
	px: ^[dynamic]i64,
	py: ^[dynamic]i64,
	off: ^[dynamic]u64,
	cnt: ^[dynamic]u64,
	x0, y0, x1, y1: i64,
) {
	append(off, u64(len(px^)))
	append(cnt, u64(4))
	append(px, x0); append(py, y0)
	append(px, x1); append(py, y0)
	append(px, x1); append(py, y1)
	append(px, x0); append(py, y1)
}

// Dense n x n overlapping square grid (n^2 subj + n^2 clip = 8*n^2 edges),
// matching the 5x5 grid in `m3_boolean_test.blood`: subject at
// (100*ix, 100*iy)..+80, clip offset by (+30, +30).
@(private = "file")
m3_build_grid :: proc(ctx: ^Bool_Ctx, n: int) {
	for iy in 0 ..< n {
		for ix in 0 ..< n {
			sx := i64(ix) * 100
			sy := i64(iy) * 100
			m3_push_rect(&ctx.subj_px, &ctx.subj_py, &ctx.subj_offset, &ctx.subj_count, sx, sy, sx + 80, sy + 80)
			cx := sx + 30
			cy := sy + 30
			m3_push_rect(&ctx.clip_px, &ctx.clip_py, &ctx.clip_offset, &ctx.clip_count, cx, cy, cx + 80, cy + 80)
		}
	}
}

// Native `i128` signed area*2 over an explicit point buffer (no raw-buffer aliasing).
@(private = "file")
m3_area2 :: proc(px, py: []i64, off: u64, cnt: u64) -> i128 {
	if cnt == 0 {return 0}
	prev_x := px[off + cnt - 1]
	prev_y := py[off + cnt - 1]
	acc := i128(0)
	for k in u64(0) ..< cnt {
		x := px[off + k]
		y := py[off + k]
		acc += i128(prev_x) * i128(y) - i128(prev_y) * i128(x)
		prev_x = x
		prev_y = y
	}
	return acc
}

@(private = "file")
m3_same_output :: proc(a, b: ^Bool_Ctx) -> bool {
	if a.out_n_paths != b.out_n_paths || a.out_n_points != b.out_n_points {return false}
	for i in u64(0) ..< a.out_n_points {
		if a.out_px[i] != b.out_px[i] || a.out_py[i] != b.out_py[i] {return false}
	}
	return true
}

@(private = "file")
m3_hash_out :: proc(px, py: []i64, n_pts: u64) -> u64 {
	h := FNV_OFFSET
	for i in u64(0) ..< n_pts {
		h = fnv_i64_le(h, px[i])
		h = fnv_i64_le(h, py[i])
	}
	return h
}

// Single overlapping squares, all 4 ops, with the Blood area2 assertions and
// point-for-point Vatti-vs-Boolean agreement.
@(private = "file")
m3_check_squares :: proc() -> bool {
	bb: Bool_Ctx
	bv: Bool_Ctx
	vc: Vatti_Ctx
	bool_ctx_init(&bb)
	bool_ctx_init(&bv)
	vatti_ctx_init(&vc)
	defer {
		bool_ctx_destroy(&bb)
		bool_ctx_destroy(&bv)
		vatti_ctx_destroy(&vc)
	}
	m3_push_rect(&bb.subj_px, &bb.subj_py, &bb.subj_offset, &bb.subj_count, 0, 0, 100, 100)
	m3_push_rect(&bb.clip_px, &bb.clip_py, &bb.clip_offset, &bb.clip_count, 50, 0, 150, 100)
	m3_push_rect(&bv.subj_px, &bv.subj_py, &bv.subj_offset, &bv.subj_count, 0, 0, 100, 100)
	m3_push_rect(&bv.clip_px, &bv.clip_py, &bv.clip_offset, &bv.clip_count, 50, 0, 150, 100)
	bb.fill_rule = 1
	bv.fill_rule = 1
	for op in i32(1) ..< i32(5) {
		bb.operation = op
		bv.operation = op
		if m3_boolean_eval(&bb) != 0 {return false}
		if m3_vatti_eval(&bv, &vc) != 0 {return false}
		if !m3_same_output(&bb, &bv) {return false}
		switch op {
		case 1, 3:
			// Intersection / Difference -> one path, area2 = 10,000
			if bb.out_n_paths != 1 {return false}
			if m3_area2(bb.out_px[:], bb.out_py[:], bb.out_offset[0], bb.out_count[0]) != i128(10000) {return false}
		case 2:
			// Union -> one path, area2 = 30,000
			if bb.out_n_paths != 1 {return false}
			if m3_area2(bb.out_px[:], bb.out_py[:], bb.out_offset[0], bb.out_count[0]) != i128(30000) {return false}
		case 4:
			// Xor -> two disjoint squares, each area2 = 10,000
			if bb.out_n_paths != 2 {return false}
			if m3_area2(bb.out_px[:], bb.out_py[:], bb.out_offset[0], bb.out_count[0]) != i128(10000) {return false}
			if m3_area2(bb.out_px[:], bb.out_py[:], bb.out_offset[1], bb.out_count[1]) != i128(10000) {return false}
		}
	}
	return true
}

// Grid correctness: `m3_vatti_eval` must match `m3_boolean_eval` point-for-point
// on every requested operation.
@(private = "file")
m3_check_grid :: proc(n: int, ops: []i32) -> bool {
	bb: Bool_Ctx
	bv: Bool_Ctx
	vc: Vatti_Ctx
	bool_ctx_init(&bb)
	bool_ctx_init(&bv)
	vatti_ctx_init(&vc)
	defer {
		bool_ctx_destroy(&bb)
		bool_ctx_destroy(&bv)
		vatti_ctx_destroy(&vc)
	}
	m3_build_grid(&bb, n)
	m3_build_grid(&bv, n)
	bb.fill_rule = 1
	bv.fill_rule = 1
	for op in ops {
		bb.operation = op
		bv.operation = op
		if m3_boolean_eval(&bb) != 0 {return false}
		if m3_vatti_eval(&bv, &vc) != 0 {return false}
		if !m3_same_output(&bb, &bv) {return false}
	}
	return true
}

// Huge i128 coordinate check: [-d, d]^2 intersected with [0, d] x [-d, d] gives
// area2 = 4 * d * d.
@(private = "file")
m3_check_huge :: proc() -> bool {
	d := i64(400_000_000_000)
	ctx: Bool_Ctx
	bool_ctx_init(&ctx)
	defer bool_ctx_destroy(&ctx)
	m3_push_rect(&ctx.subj_px, &ctx.subj_py, &ctx.subj_offset, &ctx.subj_count, -d, -d, d, d)
	m3_push_rect(&ctx.clip_px, &ctx.clip_py, &ctx.clip_offset, &ctx.clip_count, 0, -d, d, d)
	ctx.fill_rule = 0
	ctx.operation = 1
	if m3_boolean_eval(&ctx) != 0 {return false}
	if ctx.out_n_paths != 1 {return false}
	area := m3_area2(ctx.out_px[:], ctx.out_py[:], ctx.out_offset[0], ctx.out_count[0])
	expected := i128(4) * i128(d) * i128(d)
	return area == expected
}

run_m3_bench :: proc(iters: int) -> i32 {
	five_ops := [4]i32{1, 2, 3, 4}
	ten_op := [1]i32{4}
	if !m3_check_squares() {return 1}
	if !m3_check_grid(5, five_ops[:]) {return 1}
	if !m3_check_grid(10, ten_op[:]) {return 1}
	if !m3_check_huge() {return 1}

	n := iters
	if n < 1 {n = 1}

	bb: Bool_Ctx
	bv: Bool_Ctx
	vc: Vatti_Ctx
	bool_ctx_init(&bb)
	bool_ctx_init(&bv)
	vatti_ctx_init(&vc)
	defer {
		bool_ctx_destroy(&bb)
		bool_ctx_destroy(&bv)
		vatti_ctx_destroy(&vc)
	}
	m3_build_grid(&bb, 10)
	m3_build_grid(&bv, 10)
	bb.operation = 4
	bb.fill_rule = 1
	bv.operation = 4
	bv.fill_rule = 1

	tb0 := time.tick_now()
	for _ in 0 ..< n {
		if m3_boolean_eval(&bb) != 0 {return 1}
	}
	tb1 := time.tick_now()
	for _ in 0 ..< n {
		if m3_vatti_eval(&bv, &vc) != 0 {return 1}
	}
	tb2 := time.tick_now()

	bool_us := f64(time.duration_microseconds(time.tick_diff(tb0, tb1))) / f64(n)
	vatti_us := f64(time.duration_microseconds(time.tick_diff(tb1, tb2))) / f64(n)

	bool_hash := m3_hash_out(bb.out_px[:], bb.out_py[:], bb.out_n_points)
	vatti_hash := m3_hash_out(bv.out_px[:], bv.out_py[:], bv.out_n_points)

	fmt.printf(
		"m3_bench iters=%d bool_paths=%d bool_pts=%d bool_hash=0x%016x vatti_paths=%d vatti_pts=%d vatti_hash=0x%016x bool_us=%.3f vatti_us=%.3f\n",
		n, bb.out_n_paths, bb.out_n_points, bool_hash, bv.out_n_paths, bv.out_n_points, vatti_hash, bool_us, vatti_us,
	)
	return 0
}

// Real-STL M3 Boolean vs Vatti benchmark: slices STL with e32, picks up to 8
// evenly-spaced closed-loop layers (20..=450 vertices so subj+clip stays well
// inside BOOL_MAX_SEGS=2048), shifts clip by (+200, +200) um to force dense
// non-axis-aligned edge intersections, checks point-for-point equality on
// Intersection (1), Union (2), and Xor (4), then benchmarks Xor.
run_m3_real :: proc(fixture: string, m: ^Mesh, step: i64, iters: int, threads: int) -> i32 {
	sched := make_schedule(m^, step)
	defer schedule_destroy(&sched)
	ws: E32_Workspace
	defer e32_workspace_destroy(&ws)
	topo: Topo_Result
	defer topo_result_destroy(&topo)
	erc, _, _, _, _, _, _, _ := e32_slice_to_topo_par(m^, sched, max(1, threads), &ws, &topo)
	if erc != 0 {
		fmt.eprintfln("m3_real: e32 failed rc=%d", erc)
		return 1
	}

	cands := make([dynamic]int)
	defer delete(cands)
	for li in 0 ..< len(topo.layers) {
		lay := topo.layers[li]
		pts := 0
		loops := 0
		for k in u32(0) ..< lay.path_count {
			p := topo.paths[int(lay.path_offset) + int(k)]
			if p.kind == 1 && p.vertex_count >= 3 {
				pts += int(p.vertex_count)
				loops += 1
			}
		}
		if loops > 0 && pts >= 20 && pts <= 450 {
			append(&cands, li)
		}
	}
	if len(cands) == 0 {
		fmt.eprintln("m3_real: no suitable layers (20..450 pts)")
		return 1
	}

	picked := make([dynamic]int)
	defer delete(picked)
	if len(cands) <= 8 {
		for li in cands {append(&picked, li)}
	} else {
		for s in 0 ..< 8 {
			idx := (s * (len(cands) - 1)) / 7
			append(&picked, cands[idx])
		}
	}

	bb: Bool_Ctx
	bv: Bool_Ctx
	vc: Vatti_Ctx
	bool_ctx_init(&bb)
	bool_ctx_init(&bv)
	vatti_ctx_init(&vc)
	defer {
		bool_ctx_destroy(&bb)
		bool_ctx_destroy(&bv)
		vatti_ctx_destroy(&vc)
	}

	load_layer_pair :: proc(ctx: ^Bool_Ctx, topo: ^Topo_Result, li: int, dx, dy: i64) {
		clear(&ctx.subj_px); clear(&ctx.subj_py); clear(&ctx.subj_offset); clear(&ctx.subj_count)
		clear(&ctx.clip_px); clear(&ctx.clip_py); clear(&ctx.clip_offset); clear(&ctx.clip_count)
		lay := topo.layers[li]
		for k in u32(0) ..< lay.path_count {
			p := topo.paths[int(lay.path_offset) + int(k)]
			if p.kind != 1 || p.vertex_count < 3 {continue}
			append(&ctx.subj_offset, u64(len(ctx.subj_px)))
			append(&ctx.subj_count, u64(p.vertex_count))
			append(&ctx.clip_offset, u64(len(ctx.clip_px)))
			append(&ctx.clip_count, u64(p.vertex_count))
			for j in u32(0) ..< p.vertex_count {
				vi := topo.path_verts[int(p.vertex_offset) + int(j)]
				v := topo.vertices[vi]
				append(&ctx.subj_px, v.x); append(&ctx.subj_py, v.y)
				append(&ctx.clip_px, v.x + dx); append(&ctx.clip_py, v.y + dy)
			}
		}
		ctx.fill_rule = 0
	}

	ops := [3]i32{1, 2, 4}
	total_edges := u64(0)
	mismatches := 0
	agg_bool_h := FNV_OFFSET
	agg_vatti_h := FNV_OFFSET
	out_pts_sum := u64(0)
	out_paths_sum := u64(0)
	bool_ns := i64(0)
	vatti_ns := i64(0)
	n_it := max(1, iters)

	for li in picked {
		load_layer_pair(&bb, &topo, li, 200, 200)
		load_layer_pair(&bv, &topo, li, 200, 200)
		total_edges += u64(len(bb.subj_px) + len(bb.clip_px))
		for op in ops {
			bb.operation = op
			bv.operation = op
			rb := m3_boolean_eval(&bb)
			rv := m3_vatti_eval(&bv, &vc)
			if rb != 0 || rv != 0 {
				fmt.eprintfln("m3_real: fail layer=%d op=%d rb=%d rv=%d", li, op, rb, rv)
				return 1
			}
			if !m3_same_output(&bb, &bv) {
				mismatches += 1
				fmt.eprintfln("m3_real: MISMATCH layer=%d op=%d b=(%d,%d) v=(%d,%d)", li, op, bb.out_n_paths, bb.out_n_points, bv.out_n_paths, bv.out_n_points)
			}
			bh := m3_hash_out(bb.out_px[:], bb.out_py[:], bb.out_n_points)
			vh := m3_hash_out(bv.out_px[:], bv.out_py[:], bv.out_n_points)
			agg_bool_h = fnv_u64_le(agg_bool_h, bh)
			agg_vatti_h = fnv_u64_le(agg_vatti_h, vh)
			out_pts_sum += bb.out_n_points
			out_paths_sum += bb.out_n_paths
		}
		bb.operation = 4
		bv.operation = 4
		tb0 := time.tick_now()
		for _ in 0 ..< n_it {
			if m3_boolean_eval(&bb) != 0 {return 1}
		}
		tb1 := time.tick_now()
		for _ in 0 ..< n_it {
			if m3_vatti_eval(&bv, &vc) != 0 {return 1}
		}
		tb2 := time.tick_now()
		bool_ns += i64(time.tick_diff(tb0, tb1))
		vatti_ns += i64(time.tick_diff(tb1, tb2))
	}

	bool_us := f64(bool_ns) / 1000.0 / f64(n_it)
	vatti_us := f64(vatti_ns) / 1000.0 / f64(n_it)
	fmt.printf(
		"m3_real fixture=%s layers=%d edges=%d iters=%d mismatches=%d out_paths=%d out_pts=%d bool_hash=0x%016x vatti_hash=0x%016x bool_us=%.3f vatti_us=%.3f\n",
		fixture, len(picked), total_edges, n_it, mismatches, out_paths_sum, out_pts_sum,
		agg_bool_h, agg_vatti_h, bool_us, vatti_us,
	)
	return mismatches == 0 ? 0 : 1
}
