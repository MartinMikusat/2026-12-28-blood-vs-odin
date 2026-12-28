package main

import "core:math"

// 1:1 port of `experimental/blood_slice/src/m2_simplify.blood` lines 1..511
// (SimpCtx + scratch growth + exact predicates + Ramer-Douglas-Peucker).
// Every `Vec(T)` scratch/output slice of `SimpCtx` lives in `Simp_Ctx` so the
// ports stay verbatim without signature bloat. `rb_orient_2d` /
// `rb_point_on_seg` (`m2_regions_build.odin`) are the shared exact predicates.

Simp_Ctx :: struct {
	algorithm:    i32,
	tol_sq:       f64,
	max_area_um2: f64,
	max_chord_sq: f64,

	layer_path_offset:  [dynamic]u32,
	layer_path_count:   [dynamic]u32,
	vert_x:             [dynamic]i64,
	vert_y:             [dynamic]i64,
	vert_degree:        [dynamic]u32,
	path_kind:          [dynamic]u8,
	path_v_offset:      [dynamic]u32,
	path_v_count:       [dynamic]u32,
	path_s_offset:      [dynamic]u32,
	path_s_count:       [dynamic]u32,
	in_path_area_lo:    [dynamic]u64,
	in_path_area_hi:    [dynamic]i64,
	in_path_winding:    [dynamic]i8,
	in_path_vidx:       [dynamic]u32,
	in_path_sidx:       [dynamic]u32,

	out_path_v_offset:      [dynamic]u32,
	out_path_v_count:       [dynamic]u32,
	out_path_s_offset:      [dynamic]u32,
	out_path_s_count:       [dynamic]u32,
	out_path_area_lo:       [dynamic]u64,
	out_path_area_hi:       [dynamic]i64,
	out_path_winding:       [dynamic]i8,
	out_vidx:               [dynamic]u32,
	out_sidx:               [dynamic]u32,
	out_layer_v_start:      [dynamic]u32,
	out_layer_v_count:      [dynamic]u32,
	out_layer_vidx_start:   [dynamic]u32,
	out_layer_vidx_count:   [dynamic]u32,
	out_layer_sidx_start:   [dynamic]u32,
	out_layer_sidx_count:   [dynamic]u32,
	out_layer_verts:        [dynamic]u32,
	out_layer_rolled_back:  [dynamic]u8,

	pts_x:      [dynamic]f64,
	pts_y:      [dynamic]f64,
	keep:       [dynamic]u8,
	stack_lo:   [dynamic]u64,
	stack_hi:   [dynamic]u64,
	link_prev:  [dynamic]i32,
	link_next:  [dynamic]i32,
	link_pos:   [dynamic]i32,
	heap_area:  [dynamic]f64,
	heap_idx:   [dynamic]i32,
	v_seen:     [dynamic]u32,
	v_remap:    [dynamic]u32,
	orig_min_x: [dynamic]i64,
	orig_min_y: [dynamic]i64,
	orig_max_x: [dynamic]i64,
	orig_max_y: [dynamic]i64,
	prop_min_x: [dynamic]i64,
	prop_min_y: [dynamic]i64,
	prop_max_x: [dynamic]i64,
	prop_max_y: [dynamic]i64,
	sort_idx:   [dynamic]u32,
	edge_min_x: [dynamic]i64,
	edge_max_x: [dynamic]i64,
	edge_min_y: [dynamic]i64,
	edge_max_y: [dynamic]i64,
	edge_ax:    [dynamic]i64,
	edge_ay:    [dynamic]i64,
	edge_bx:    [dynamic]i64,
	edge_by:    [dynamic]i64,
	edge_path:  [dynamic]u32,
	edge_local: [dynamic]u32,
	edge_mod:   [dynamic]u8,
	edge_order: [dynamic]u32,

	out_total_verts:        u64,
	out_total_vidx:         u64,
	out_total_sidx:         u64,
	out_simplified_paths:   u64,
	out_rolled_back_layers: u64,
}

// Releases every `[dynamic]` field of `ctx` (mirrors `SimpCtx` ownership).
simp_ctx_destroy :: proc(ctx: ^Simp_Ctx) {
	delete(ctx.layer_path_offset)
	delete(ctx.layer_path_count)
	delete(ctx.vert_x)
	delete(ctx.vert_y)
	delete(ctx.vert_degree)
	delete(ctx.path_kind)
	delete(ctx.path_v_offset)
	delete(ctx.path_v_count)
	delete(ctx.path_s_offset)
	delete(ctx.path_s_count)
	delete(ctx.in_path_area_lo)
	delete(ctx.in_path_area_hi)
	delete(ctx.in_path_winding)
	delete(ctx.in_path_vidx)
	delete(ctx.in_path_sidx)

	delete(ctx.out_path_v_offset)
	delete(ctx.out_path_v_count)
	delete(ctx.out_path_s_offset)
	delete(ctx.out_path_s_count)
	delete(ctx.out_path_area_lo)
	delete(ctx.out_path_area_hi)
	delete(ctx.out_path_winding)
	delete(ctx.out_vidx)
	delete(ctx.out_sidx)
	delete(ctx.out_layer_v_start)
	delete(ctx.out_layer_v_count)
	delete(ctx.out_layer_vidx_start)
	delete(ctx.out_layer_vidx_count)
	delete(ctx.out_layer_sidx_start)
	delete(ctx.out_layer_sidx_count)
	delete(ctx.out_layer_verts)
	delete(ctx.out_layer_rolled_back)

	delete(ctx.pts_x)
	delete(ctx.pts_y)
	delete(ctx.keep)
	delete(ctx.stack_lo)
	delete(ctx.stack_hi)
	delete(ctx.link_prev)
	delete(ctx.link_next)
	delete(ctx.link_pos)
	delete(ctx.heap_area)
	delete(ctx.heap_idx)
	delete(ctx.v_seen)
	delete(ctx.v_remap)
	delete(ctx.orig_min_x)
	delete(ctx.orig_min_y)
	delete(ctx.orig_max_x)
	delete(ctx.orig_max_y)
	delete(ctx.prop_min_x)
	delete(ctx.prop_min_y)
	delete(ctx.prop_max_x)
	delete(ctx.prop_max_y)
	delete(ctx.sort_idx)
	delete(ctx.edge_min_x)
	delete(ctx.edge_max_x)
	delete(ctx.edge_min_y)
	delete(ctx.edge_max_y)
	delete(ctx.edge_ax)
	delete(ctx.edge_ay)
	delete(ctx.edge_bx)
	delete(ctx.edge_by)
	delete(ctx.edge_path)
	delete(ctx.edge_local)
	delete(ctx.edge_mod)
	delete(ctx.edge_order)

	ctx^ = {}
}

// --- scratch growth (dynamic arrays have no resize; push up to the needed length) ---

s_grow_keep :: proc(ctx: ^Simp_Ctx, n: u64) {
	for u64(len(ctx.keep)) < n {append(&ctx.keep, u8(0))}
}

s_grow_pts :: proc(ctx: ^Simp_Ctx, n: u64) {
	for u64(len(ctx.pts_x)) < n {append(&ctx.pts_x, f64(0.0))}
	for u64(len(ctx.pts_y)) < n {append(&ctx.pts_y, f64(0.0))}
}

s_grow_rdp :: proc(ctx: ^Simp_Ctx, n: u64) {
	s_grow_keep(ctx, n)
	cap_n := n + 2
	for u64(len(ctx.stack_lo)) < cap_n {append(&ctx.stack_lo, u64(0))}
	for u64(len(ctx.stack_hi)) < cap_n {append(&ctx.stack_hi, u64(0))}
}

s_grow_vw :: proc(ctx: ^Simp_Ctx, n: u64) {
	s_grow_keep(ctx, n)
	for u64(len(ctx.link_prev)) < n {append(&ctx.link_prev, i32(0))}
	for u64(len(ctx.link_next)) < n {append(&ctx.link_next, i32(0))}
	for u64(len(ctx.link_pos)) < n {append(&ctx.link_pos, i32(0))}
	for u64(len(ctx.heap_area)) < n {append(&ctx.heap_area, f64(0.0))}
	for u64(len(ctx.heap_idx)) < n {append(&ctx.heap_idx, i32(0))}
}

s_grow_emit :: proc(ctx: ^Simp_Ctx, v_cnt: u64, s_cnt: u64, vidx_end: u64, sidx_end: u64) {
	s_grow_keep(ctx, v_cnt)
	s_grow_pts(ctx, v_cnt)
	for u64(len(ctx.out_vidx)) < vidx_end {append(&ctx.out_vidx, u32(0))}
	for u64(len(ctx.out_sidx)) < sidx_end {append(&ctx.out_sidx, u32(0))}
}

s_is_nan_f64 :: proc(x: f64) -> bool {
	return !(x == x)
}

s_is_inf_f64 :: proc(x: f64) -> bool {
	if !(x == x) {return false}
	return (x * 0.0) != 0.0
}

// --- exact predicates ---

s_signs_opp :: #force_inline proc(a: i8, b: i8) -> bool {
	return (a == -1 && b == 1) || (a == 1 && b == -1)
}

s_seg_intersect :: #force_inline proc(ax: i64, ay: i64, bx: i64, by: i64, cx: i64, cy: i64, dx: i64, dy: i64) -> bool {
	ab_min_x := ax
	ab_max_x := bx
	if bx < ax {
		ab_min_x = bx
		ab_max_x = ax
	}
	ab_min_y := ay
	ab_max_y := by
	if by < ay {
		ab_min_y = by
		ab_max_y = ay
	}
	cd_min_x := cx
	cd_max_x := dx
	if dx < cx {
		cd_min_x = dx
		cd_max_x = cx
	}
	cd_min_y := cy
	cd_max_y := dy
	if dy < cy {
		cd_min_y = dy
		cd_max_y = cy
	}
	if ab_max_x < cd_min_x || cd_max_x < ab_min_x ||
	   ab_max_y < cd_min_y || cd_max_y < ab_min_y {
		return false
	}
	o0 := rb_orient_2d(ax, ay, bx, by, cx, cy)
	o1 := rb_orient_2d(ax, ay, bx, by, dx, dy)
	if o0 == o1 && o0 != 0 {return false}
	o2 := rb_orient_2d(cx, cy, dx, dy, ax, ay)
	o3 := rb_orient_2d(cx, cy, dx, dy, bx, by)
	if o2 == o3 && o2 != 0 {
		if o0 == 0 {
			if rb_point_on_seg(cx, cy, ax, ay, bx, by) {return true}
		}
		if o1 == 0 {
			if rb_point_on_seg(dx, dy, ax, ay, bx, by) {return true}
		}
		return false
	}
	if o0 == 0 {
		if rb_point_on_seg(cx, cy, ax, ay, bx, by) {return true}
	}
	if o1 == 0 {
		if rb_point_on_seg(dx, dy, ax, ay, bx, by) {return true}
	}
	if o2 == 0 {
		if rb_point_on_seg(ax, ay, cx, cy, dx, dy) {return true}
	}
	if o3 == 0 {
		if rb_point_on_seg(bx, by, cx, cy, dx, dy) {return true}
	}
	return s_signs_opp(o0, o1) && s_signs_opp(o2, o3)
}

s_bounds_overlap :: #force_inline proc(ax0: i64, ay0: i64, ax1: i64, ay1: i64, bx0: i64, by0: i64, bx1: i64, by1: i64) -> bool {
	return !(ax1 < bx0 || bx1 < ax0 || ay1 < by0 || by1 < ay0)
}

s_point_in_poly_in :: proc(ctx: ^Simp_Ctx, base: u64, cnt: u64, px: i64, py: i64) -> i32 {
	if cnt == 0 {return 0}
	v_idx := ctx.in_path_vidx[base : base + cnt]
	vert_x := ctx.vert_x[:]
	vert_y := ctx.vert_y[:]
	v0 := u64(v_idx[0])
	first_x := vert_x[v0]
	first_y := vert_y[v0]
	above_first := first_y > py
	ax := first_x
	ay := first_y
	above_a := above_first
	inside := false
	#no_bounds_check for i in u64(1) ..< cnt {
		vib := u64(v_idx[i])
		bx := vert_x[vib]
		by := vert_y[vib]
		above_b := by > py
		if above_a == above_b {
			if (ax == px && ay == py) || (bx == px && by == py) {
				return 2
			}
			if ay == py && by == py {
				if rb_point_on_seg(px, py, ax, ay, bx, by) {return 2}
			}
		} else {
			min_x := ax
			max_x := bx
			if bx < ax {
				min_x = bx
				max_x = ax
			}
			if max_x >= px {
				if min_x > px {
					inside = !inside
				} else {
					o := rb_orient_2d(ax, ay, bx, by, px, py)
					if o == 0 {return 2}
					if (by > ay && o == 1) || (by < ay && o == -1) {
						inside = !inside
					}
				}
			}
		}
		ax = bx
		ay = by
		above_a = above_b
	}
	// closing edge (cnt-1 -> 0), peeled
	{
		bx := first_x
		by := first_y
		above_b := above_first
		if above_a == above_b {
			if (ax == px && ay == py) || (bx == px && by == py) {
				return 2
			}
			if ay == py && by == py {
				if rb_point_on_seg(px, py, ax, ay, bx, by) {return 2}
			}
		} else {
			min_x := ax
			max_x := bx
			if bx < ax {
				min_x = bx
				max_x = ax
			}
			if max_x >= px {
				if min_x > px {
					inside = !inside
				} else {
					o := rb_orient_2d(ax, ay, bx, by, px, py)
					if o == 0 {return 2}
					if (by > ay && o == 1) || (by < ay && o == -1) {
						inside = !inside
					}
				}
			}
		}
	}
	if inside {return 1}
	return 0
}

s_point_in_poly_out :: proc(ctx: ^Simp_Ctx, base: u64, cnt: u64, px: i64, py: i64) -> i32 {
	if cnt == 0 {return 0}
	v_idx := ctx.out_vidx[base : base + cnt]
	vert_x := ctx.vert_x[:]
	vert_y := ctx.vert_y[:]
	v0 := u64(v_idx[0])
	first_x := vert_x[v0]
	first_y := vert_y[v0]
	above_first := first_y > py
	ax := first_x
	ay := first_y
	above_a := above_first
	inside := false
	#no_bounds_check for i in u64(1) ..< cnt {
		vib := u64(v_idx[i])
		bx := vert_x[vib]
		by := vert_y[vib]
		above_b := by > py
		if above_a == above_b {
			if (ax == px && ay == py) || (bx == px && by == py) {
				return 2
			}
			if ay == py && by == py {
				if rb_point_on_seg(px, py, ax, ay, bx, by) {return 2}
			}
		} else {
			min_x := ax
			max_x := bx
			if bx < ax {
				min_x = bx
				max_x = ax
			}
			if max_x >= px {
				if min_x > px {
					inside = !inside
				} else {
					o := rb_orient_2d(ax, ay, bx, by, px, py)
					if o == 0 {return 2}
					if (by > ay && o == 1) || (by < ay && o == -1) {
						inside = !inside
					}
				}
			}
		}
		ax = bx
		ay = by
		above_a = above_b
	}
	// closing edge (cnt-1 -> 0), peeled
	{
		bx := first_x
		by := first_y
		above_b := above_first
		if above_a == above_b {
			if (ax == px && ay == py) || (bx == px && by == py) {
				return 2
			}
			if ay == py && by == py {
				if rb_point_on_seg(px, py, ax, ay, bx, by) {return 2}
			}
		} else {
			min_x := ax
			max_x := bx
			if bx < ax {
				min_x = bx
				max_x = ax
			}
			if max_x >= px {
				if min_x > px {
					inside = !inside
				} else {
					o := rb_orient_2d(ax, ay, bx, by, px, py)
					if o == 0 {return 2}
					if (by > ay && o == 1) || (by < ay && o == -1) {
						inside = !inside
					}
				}
			}
		}
	}
	if inside {return 1}
	return 0
}

// --- Ramer-Douglas-Peucker ---

s_rdp_chain_mark :: proc(ctx: ^Simp_Ctx, first: u64, last: u64, n: u64, tol_sq: f64) -> i32 #no_bounds_check {
	if last <= first + 1 {return 0}
	s_grow_rdp(ctx, n)
	stack_lo := ctx.stack_lo[:]
	stack_hi := ctx.stack_hi[:]
	keep := ctx.keep[:]
	pts_x := ctx.pts_x[:]
	pts_y := ctx.pts_y[:]
	stack_lo[0] = first
	stack_hi[0] = last
	pending: u64 = 1
	for pending > 0 {
		pending = pending - 1
		r_lo := stack_lo[pending]
		r_hi := stack_hi[pending]
		if r_hi <= r_lo + 1 {continue}
		ax := pts_x[r_lo]
		ay := pts_y[r_lo]
		b_idx := r_hi == n ? u64(0) : r_hi
		bx := pts_x[b_idx]
		by := pts_y[b_idx]
		dx := bx - ax
		dy := by - ay
		len_sq := dx * dx + dy * dy
		wide := len_sq > 1.0e-12
		threshold := tol_sq
		if wide {
			threshold = tol_sq * len_sq
		}
		best_pos: u64 = n
		best_scaled: f64 = -1.0
		if wide {
			for k in (r_lo + 1) ..< r_hi {
				px := pts_x[k]
				py := pts_y[k]
				apx := px - ax
				apy := py - ay
				dot := apx * dx + apy * dy
				scaled: f64 = 0.0
				if dot <= 0.0 {
					scaled = (apx * apx + apy * apy) * len_sq
				} else if dot >= len_sq {
					bpx := px - bx
					bpy := py - by
					scaled = (bpx * bpx + bpy * bpy) * len_sq
				} else {
					cross := apx * dy - apy * dx
					scaled = cross * cross
				}
				if scaled > best_scaled {
					best_scaled = scaled
					best_pos = k
				}
			}
		} else {
			for k in (r_lo + 1) ..< r_hi {
				px := pts_x[k]
				py := pts_y[k]
				ex := px - ax
				ey := py - ay
				d := ex * ex + ey * ey
				if d > best_scaled {
					best_scaled = d
					best_pos = k
				}
			}
		}
		if best_pos < n && best_scaled > threshold {
			keep[best_pos] = 1
			if best_pos > r_lo + 1 {
				stack_lo[pending] = r_lo
				stack_hi[pending] = best_pos
				pending = pending + 1
			}
			if r_hi > best_pos + 1 {
				stack_lo[pending] = best_pos
				stack_hi[pending] = r_hi
				pending = pending + 1
			}
		}
	}
	return 0
}


