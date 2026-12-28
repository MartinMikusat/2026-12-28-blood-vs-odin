package main

import "core:sync"

// Exact 1:1 mirror of `src/m2_regions_build.blood`: builds nested outer/hole
// containment trees from `Topo_Result` (or simplified contours).

Rb_Contour :: struct {
	min_x:      i64,
	min_y:      i64,
	max_x:      i64,
	max_y:      i64,
	path_idx:   u32,
	parent:     u32,
	region_idx: u32,
	depth:      u32,
	role:       u8, // 1 = outer, 2 = hole
	reverse:    u8,
	area:       u128,
}

Rb_Layer :: struct {
	contour_offset: u32,
	contour_count:  u32,
	region_offset:  u32,
	region_count:   u32,
}

Rb_Region :: struct {
	area:           u128,
	outer_contour:  u32,
	contour_offset: u32,
	contour_count:  u32,
	layer_idx:      u32,
}

Rb_Result :: struct {
	contours:               [dynamic]Rb_Contour,
	layers:                 [dynamic]Rb_Layer,
	regions:                [dynamic]Rb_Region,
	region_contour_indices: [dynamic]u32,
	hole_count:             u64,
	error:                  i32,
	error_layer:            u32,
}

rb_result_destroy :: proc(rb: ^Rb_Result) {
	delete(rb.contours)
	delete(rb.layers)
	delete(rb.regions)
	delete(rb.region_contour_indices)
	rb^ = {}
}

rb_orient_2d :: #force_inline proc(ax, ay, bx, by, cx, cy: i64) -> i8 {
	LIM  :: i64(1_073_741_823) // (1 << 30) - 1; v+LIM in [0, 0x7fff_ffff] => v in [-LIM, LIM+1], |d| <= 2^31-1, 2*(2^31-1)^2 < 2^63-1
	MASK :: u64(0xffff_ffff_8000_0000)
	chk := u64(ax + LIM) | u64(ay + LIM) | u64(bx + LIM) | u64(by + LIM) | u64(cx + LIM) | u64(cy + LIM)
	if (chk & MASK) == 0 {
		lhs := (bx - ax) * (cy - ay)
		rhs := (by - ay) * (cx - ax)
		if lhs > rhs {return 1}
		if lhs < rhs {return -1}
		return 0
	}
	lhs := i128(bx - ax) * i128(cy - ay)
	rhs := i128(by - ay) * i128(cx - ax)
	if lhs > rhs {return 1}
	if lhs < rhs {return -1}
	return 0
}

rb_point_on_seg :: proc(px, py, ax, ay, bx, by: i64) -> bool {
	if rb_orient_2d(ax, ay, bx, by, px, py) != 0 {return false}
	minx := ax < bx ? ax : bx
	maxx := ax < bx ? bx : ax
	miny := ay < by ? ay : by
	maxy := ay < by ? by : ay
	return px >= minx && px <= maxx && py >= miny && py <= maxy
}

// One edge test of `rb_point_in_path`: `0` = no effect, `1` = toggle `inside`,
// `2` = the point is on the boundary (caller returns `2`). Split out so the
// open-edge loop and the peeled closing edge run byte-identical logic.
rb_edge_test :: #force_inline proc(
	ax, ay, bx, by, px, py, nx, ny: i64,
	above_a, above_b, directed: bool,
) -> i8 {
	if above_a == above_b {
		if !directed {
			if bx == px && by == py {return 2}
			if ay == py && by == py && rb_point_on_seg(px, py, ax, ay, bx, by) {return 2}
		}
		return 0
	}
	min_x := bx < ax ? bx : ax
	max_x := bx < ax ? ax : bx
	if max_x < px {return 0}
	if min_x > px {return 1}
	o := rb_orient_2d(ax, ay, bx, by, px, py)
	if directed {
		if o == 0 {
			o = rb_orient_2d(ax, ay, bx, by, nx, ny)
			if o == 0 && rb_point_on_seg(px, py, ax, ay, bx, by) {return 2}
		}
	} else if o == 0 && rb_point_on_seg(px, py, ax, ay, bx, by) {
		return 2
	}
	if (by > ay && o == 1) || (by < ay && o == -1) {return 1}
	return 0
}

rb_point_in_path :: proc(
	vert_x, vert_y: []i64,
	path_v_offset, path_v_count, path_vidx: []u32,
	p_idx: u64,
	px, py: i64,
	directed: bool,
	nx, ny: i64,
) -> i32 {
	cnt := u64(path_v_count[p_idx])
	if cnt == 0 {return 0}
	base := u64(path_v_offset[p_idx])
	// Hoisted vertex-index window: the open-edge loop is then one index-slice
	// load per vertex with no `i + 1 < cnt` branch; the closing edge
	// `(last) -> (first)` is peeled out below and run exactly once.
	v_idx := path_vidx[base:base + cnt]
	v0 := u64(v_idx[0])
	first_x := vert_x[v0]
	first_y := vert_y[v0]
	ax := first_x
	ay := first_y
	inside := false
	// `first_y > py` is the initial `above_a` and the closing edge's `above_b`.
	above_first := first_y > py
	// Hot path: `directed == false` (99.9% of calls). `above_*` degenerates to a
	// plain `> py` (no `use_ge`), and the undirected edge test is inlined so the
	// per-edge `directed` branch and the `rb_edge_test` call disappear. The
	// logic is bit-identical to `rb_edge_test(..., directed = false)`.
	//
	// `(first_x, first_y)` is the only vertex that is never a previous edge's
	// `(bx, by)`, so its vertex-hit test is hoisted. Every other vertex hit is
	// still caught below as `bx`; a vertex equal to `(px, py)` whose incoming
	// edge straddles `py` returns `2` through the `o == 0 && rb_point_on_seg`
	// path (that edge's `bx` is the point, so `min_x <= px`).
	if !directed {
		above_a := above_first
		if first_x == px && first_y == py {return 2}
		// `v_idx[i]` is bounded by `cnt = len(v_idx)` and `vert_x/vert_y[vb]` by
		// the caller-validated vertex indices, so the checks are pure overhead.
		#no_bounds_check {
			for i in 1 ..< cnt {
				vb := u64(v_idx[i])
				bx := vert_x[vb]
				by := vert_y[vb]
				above_b := by > py
				if above_a == above_b {
					if !above_a && by == py {
						if bx == px || (ay == py && rb_point_on_seg(px, py, ax, ay, bx, by)) {return 2}
					}
				} else {
					min_x := bx < ax ? bx : ax
					max_x := bx < ax ? ax : bx
					if max_x >= px {
						if min_x > px {
							inside = !inside
						} else {
							o := rb_orient_2d(ax, ay, bx, by, px, py)
							// `min_x <= px <= max_x` (this branch) plus
							// `above_a != above_b` (the edge genuinely crosses
							// `y == py`) already imply the point lies on the
							// segment whenever `o == 0`.
							if o == 0 {return 2}
							if o == (above_b ? 1 : -1) {inside = !inside}
						}
					}
				}
				ax = bx
				ay = by
				above_a = above_b
			}
			// Closing edge `(ax, ay) -> (first_x, first_y)`, identical logic.
			above_b := above_first
			if above_a == above_b {
				if !above_a && first_y == py {
					if first_x == px || (ay == py && rb_point_on_seg(px, py, ax, ay, first_x, first_y)) {return 2}
				}
			} else {
				min_x := first_x < ax ? first_x : ax
				max_x := first_x < ax ? ax : first_x
				if max_x >= px {
					if min_x > px {
						inside = !inside
					} else {
						o := rb_orient_2d(ax, ay, first_x, first_y, px, py)
						// Same `min_x/max_x` + straddle implication as the loop body.
						if o == 0 {return 2}
						if o == (above_b ? 1 : -1) {inside = !inside}
					}
				}
			}
		}
		return inside ? 1 : 0
	}
	// Cold path: `directed == true`, bit-identical to the previous implementation.
	use_ge := ny < py
	above_a := ay > py || (use_ge && ay == py)
	for i in 1 ..< cnt {
		vb := u64(v_idx[i])
		bx := vert_x[vb]
		by := vert_y[vb]
		above_b := by > py || (use_ge && by == py)
		t := rb_edge_test(ax, ay, bx, by, px, py, nx, ny, above_a, above_b, true)
		if t == 2 {return 2}
		if t == 1 {inside = !inside}
		ax = bx
		ay = by
		above_a = above_b
	}
	// Closing edge `(ax, ay) -> (first_x, first_y)`, identical logic.
	above_b := first_y > py || (use_ge && first_y == py)
	t := rb_edge_test(ax, ay, first_x, first_y, px, py, nx, ny, above_a, above_b, true)
	if t == 2 {return 2}
	if t == 1 {inside = !inside}
	return inside ? 1 : 0
}

// Strict total order of `rb_sort_by_min_x`: `(min_x asc, original index asc)`.
// Original indices are unique, so no pair ever compares equal.
rb_sort_less :: #force_inline proc(contours: []Rb_Contour, c_start: u64, a, b: u32) -> bool {
	ax := contours[c_start + u64(a)].min_x
	bx := contours[c_start + u64(b)].min_x
	return ax < bx || (ax == bx && a < b)
}

// Insertion sort of `s[lo:hi]` (`hi` exclusive) under the same strict total
// order, so it is interchangeable with the quicksort partition below.
rb_sort_insert :: proc(contours: []Rb_Contour, c_start: u64, s: []u32, lo, hi: u64) {
	for i in lo + 1 ..< hi {
		key := s[i]
		kx := contours[c_start + u64(key)].min_x
		j := i
		for j > lo {
			prev := s[j - 1]
			px := contours[c_start + u64(prev)].min_x
			if px < kx || (px == kx && prev <= key) {break}
			s[j] = prev
			j -= 1
		}
		s[j] = key
	}
}

rb_sort_by_min_x :: proc(sort_idx: ^[dynamic]u32, contours: []Rb_Contour, c_start, n: u64) {
	// `non_zero_resize` keeps the index fill in cache-hot memory (single bounds
	// check, no per-element growth/zeroing); every slot is written below, so no
	// zero-init is required for bit-exact output. Fall back to `clear`+`append`
	// if the allocation path is taken.
	if non_zero_resize(sort_idx, int(n)) != nil {
		clear(sort_idx)
		for i in 0 ..< n {
			append(sort_idx, u32(i))
		}
	} else {
		for i in 0 ..< n {
			sort_idx[i] = u32(i)
		}
	}
	s := sort_idx^[:]
	if n <= 32 {
		rb_sort_insert(contours, c_start, s, 0, n)
		return
	}
	// Iterative median-of-3 quicksort, insertion cutoff 24, explicit `[lo, hi)`
	// stack. The larger half is pushed and the smaller half is iterated, which
	// bounds the stack at O(log2(n)) (64 slots is ample). Same strict total
	// order as the insertion runs, so the sorted order is bit-identical to the
	// previous heapsort (no ties exist, so ordering is fully deterministic).
	CUTOFF :: 24
	stack: [64][2]u64
	stack[0] = [2]u64{0, n}
	sp := 1
	for sp > 0 {
		sp -= 1
		lo := stack[sp][0]
		hi := stack[sp][1]
		for {
			if hi - lo <= CUTOFF {
				rb_sort_insert(contours, c_start, s, lo, hi)
				break
			}
			last := hi - 1
			mid := lo + (hi - lo) / 2
			// Order `lo`, `mid`, `last` so `s[lo]` and `s[last]` become strict
			// sentinels for the two scan loops below.
			if rb_sort_less(contours, c_start, s[mid], s[lo]) {s[mid], s[lo] = s[lo], s[mid]}
			if rb_sort_less(contours, c_start, s[last], s[lo]) {s[last], s[lo] = s[lo], s[last]}
			if rb_sort_less(contours, c_start, s[last], s[mid]) {s[last], s[mid] = s[mid], s[last]}
			// Park the median pivot just below the `last` sentinel.
			s[mid], s[last - 1] = s[last - 1], s[mid]
			pivot := s[last - 1]
			i := lo
			j := last - 1
			for {
				i += 1
				for rb_sort_less(contours, c_start, s[i], pivot) {i += 1}
				j -= 1
				for rb_sort_less(contours, c_start, pivot, s[j]) {j -= 1}
				if i >= j {break}
				s[i], s[j] = s[j], s[i]
			}
			// Pivot to its final slot; both halves are strictly smaller.
			s[i], s[last - 1] = s[last - 1], s[i]
			left_sz := i - lo
			right_sz := hi - (i + 1)
			if left_sz >= right_sz {
				if left_sz > 1 {stack[sp] = [2]u64{lo, i}; sp += 1}
				lo = i + 1
			} else {
				if right_sz > 1 {stack[sp] = [2]u64{i + 1, hi}; sp += 1}
				hi = i
			}
		}
	}
}

m2_regions_build :: proc(
	layer_path_offset, layer_path_count: []u32,
	vert_x, vert_y: []i64,
	path_kind: []u8,
	path_v_offset, path_v_count: []u32,
	path_area: []i128,
	path_winding: []i8,
	path_vidx: []u32,
	out: ^Rb_Result,
) -> i32 {
	invalid := u32(0xffff_ffff)
	n_layers := u64(len(layer_path_offset))
	n_paths := u64(len(path_kind))
	clear(&out.contours)
	clear(&out.layers)
	clear(&out.regions)
	clear(&out.region_contour_indices)
	out.hole_count = 0
	out.error = 0
	out.error_layer = 0
	if u64(len(layer_path_count)) != n_layers || len(vert_y) != len(vert_x) ||
	   u64(len(path_v_offset)) != n_paths || u64(len(path_v_count)) != n_paths ||
	   u64(len(path_area)) != n_paths || u64(len(path_winding)) != n_paths {
		out.error = 1
		return 1
	}
	n_verts := u64(len(vert_x))
	n_vidx := u64(len(path_vidx))
	sort_idx := make([dynamic]u32)
	defer delete(sort_idx)
	hole_total := u64(0)

	for li in 0 ..< n_layers {
		p_start := u64(layer_path_offset[li])
		p_cnt := u64(layer_path_count[li])
		if p_start + p_cnt > n_paths {
			out.error = 1; out.error_layer = u32(li); return 1
		}
		c_start := u64(len(out.contours))
		for pi_off in 0 ..< p_cnt {
			p_idx := p_start + pi_off
			// `p_idx < p_start + p_cnt <= n_paths` (guarded above) and every
			// per-path column has exactly `n_paths` entries (guarded above), so
			// `path_kind`/`path_v_count`/`path_v_offset`/`path_area` need no
			// checks; `path_vidx[v_base + k]` is bounded by the
			// `v_base + v_cnt <= n_vidx` guard above. The vertex guards
			// (`v0`/`vk` `< n_verts`) stay explicit in front of `vert_x/vert_y`.
			#no_bounds_check {
				if path_kind[p_idx] != 1 {continue}
				v_cnt := u64(path_v_count[p_idx])
				v_base := u64(path_v_offset[p_idx])
				if v_cnt < 3 || v_base > n_vidx || v_cnt > n_vidx - v_base {
					out.error = 1; out.error_layer = u32(li); return 1
				}
				v0 := u64(path_vidx[v_base])
				if v0 >= n_verts {out.error = 1; out.error_layer = u32(li); return 1}
				minx := vert_x[v0]; maxx := minx
				miny := vert_y[v0]; maxy := miny
				for k in 1 ..< v_cnt {
					vk := u64(path_vidx[v_base + k])
					if vk >= n_verts {out.error = 1; out.error_layer = u32(li); return 1}
					x := vert_x[vk]; y := vert_y[vk]
					if x < minx {minx = x} else if x > maxx {maxx = x}
					if y < miny {miny = y} else if y > maxy {maxy = y}
				}
				a := path_area[p_idx]
				mag := u128(a < 0 ? -a : a)
				append(&out.contours, Rb_Contour{
					min_x = minx, min_y = miny, max_x = maxx, max_y = maxy,
					path_idx = u32(p_idx), parent = invalid, region_idx = invalid,
					depth = 0, role = 0, reverse = 0, area = mag,
				})
			}
		}
		c_cnt := u64(len(out.contours)) - c_start
		r_start := u64(len(out.regions))
		// Nothing appends to `out.contours` for the rest of this layer, so one
		// hoisted slice header serves every loop below (the header would
		// otherwise be reloaded across each `rb_point_in_path` memory clobber).
		contours := out.contours[:]
		if c_cnt == 0 {
			append(&out.layers, Rb_Layer{contour_offset = u32(c_start), contour_count = 0, region_offset = u32(r_start), region_count = 0})
			continue
		}
		if c_cnt >= 2 {
			rb_sort_by_min_x(&sort_idx, contours, c_start, c_cnt)
			// The sort permutation is a stable index window; hoisting its header
			// keeps the `[i]`/`[j]` loads out of the callee clobbers.
			sidx := sort_idx[:]
			for i in 0 ..< c_cnt {
				child_ci := c_start + u64(sidx[i])
				cc := &contours[child_ci]
				child_p := u64(cc.path_idx)
				child_base := u64(path_v_offset[child_p])
				cp_v0 := u64(path_vidx[child_base])
				cpx := vert_x[cp_v0]
				cpy := vert_y[cp_v0]
				// The child's candidate-test fields are never written inside the
				// `j` loop and the contours do not move, so they are loop-invariant
				// across `j`; hoisting them out of the `rb_point_in_path` calls
				// removes a re-load per candidate.
				cc_min_x := cc.min_x
				cc_max_x := cc.max_x
				cc_min_y := cc.min_y
				cc_max_y := cc.max_y
				cc_area := cc.area
				best_area := max(u128)
				best_par := invalid
				for j in 0 ..< c_cnt {
					cand_ci := c_start + u64(sidx[j])
					kc := &contours[cand_ci]
					if kc.min_x > cc_min_x {break}
					if cand_ci != child_ci &&
					   kc.max_x >= cc_max_x && kc.min_y <= cc_min_y && kc.max_y >= cc_max_y &&
					   kc.area > cc_area && kc.area < best_area {
						cand_p := u64(kc.path_idx)
						loc := rb_point_in_path(vert_x, vert_y, path_v_offset, path_v_count, path_vidx, cand_p, cpx, cpy, false, 0, 0)
						if loc == 2 {
							cp_v1 := u64(path_vidx[child_base + 1])
							loc = rb_point_in_path(vert_x, vert_y, path_v_offset, path_v_count, path_vidx, cand_p, cpx, cpy, true, vert_x[cp_v1], vert_y[cp_v1])
						}
						if loc == 2 {
							out.error = 2; out.error_layer = u32(li); return 2
						}
						if loc == 1 {
							best_par = u32(cand_ci)
							best_area = kc.area
						}
					}
				}
				cc.parent = best_par
			}
		}

		outers := u64(0)
		holes := u64(0)
		for k in 0 ..< c_cnt {
			ci := c_start + k
			cc := &contours[ci]
			depth := u32(0)
			par := cc.parent
			for par != invalid {
				depth += 1
				if u64(depth) >= c_cnt {out.error = 1; out.error_layer = u32(li); return 1}
				par = contours[par].parent
			}
			p_idx := u64(cc.path_idx)
			wind := path_winding[p_idx]
			cc.depth = depth
			if (depth & 1) == 0 {
				cc.role = 1
				outers += 1
				if wind == -1 {cc.reverse = 1}
			} else {
				cc.role = 2
				holes += 1
				if wind == 1 {cc.reverse = 1}
			}
		}
		hole_total += holes
		if outers == 0 {out.error = 1; out.error_layer = u32(li); return 1}
		append(&out.layers, Rb_Layer{contour_offset = u32(c_start), contour_count = u32(c_cnt), region_offset = u32(r_start), region_count = u32(outers)})

		for k in 0 ..< c_cnt {
			ci := c_start + k
			cc := &contours[ci]
			if cc.role != 1 {continue}
			r_idx := u64(len(out.regions))
			cc.region_idx = u32(r_idx)
			append(&out.regions, Rb_Region{
				area = cc.area, outer_contour = u32(ci),
				contour_offset = 0, contour_count = 1, layer_idx = u32(li),
			})
		}
		for k in 0 ..< c_cnt {
			ci := c_start + k
			cc := &contours[ci]
			if cc.role != 2 {continue}
			par := cc.parent
			if par == invalid {out.error = 1; out.error_layer = u32(li); return 1}
			r_idx := u64(contours[par].region_idx)
			cc.region_idx = u32(r_idx)
			h_area := cc.area
			rr := &out.regions[r_idx]
			if h_area >= rr.area {out.error = 3; out.error_layer = u32(li); return 3}
			rr.area -= h_area
			rr.contour_count += 1
		}
		resize(&out.region_contour_indices, int(u64(len(out.region_contour_indices)) + c_cnt))
		off := c_start
		for r in 0 ..< outers {
			r_idx := r_start + r
			rr := &out.regions[r_idx]
			rr.contour_offset = u32(off)
			out.region_contour_indices[off] = rr.outer_contour
			off += u64(rr.contour_count)
			rr.contour_count = 1
		}
		for k in 0 ..< c_cnt {
			ci := c_start + k
			if contours[ci].role != 2 {continue}
			r_idx := u64(contours[ci].region_idx)
			rr := &out.regions[r_idx]
			slot := u64(rr.contour_offset) + u64(rr.contour_count)
			out.region_contour_indices[slot] = u32(ci)
			rr.contour_count += 1
		}
	}
	out.hole_count = hole_total
	return 0
}

// === Parallel layer-chunked M2 regions build (reuses `fp_pool_run`) ===
//
// Builds a chunk-local `Rb_Result` over layers `[lo_layer, hi_layer)` so that
// `n_chunks` workers can run the exact same per-layer logic as
// `m2_regions_build` in parallel, then merges the chunks in chunk order with
// index rebasing. 100.000% bit-exact with the sequential build (`regions`,
// `hole_count`, `reg_hash`, `wall_hash`, `infill_hash`, `gcode_hash`,
// `tp_hash`) because:
//   * every layer is wholly owned by exactly one chunk (no cross-layer state
//     is carried between iterations in `m2_regions_build`);
//   * chunk offsets are chunk-local 0-based (`contour_offset`,
//     `region_offset`, `parent`, `outer_contour`, `region_idx`), so the merge
//     only has to add the prefix bases in chunk order, which reproduces the
//     sequential append order byte for byte;
//   * `layer_idx`, `error` and `error_layer` stay GLOBAL (the loop index `li`
//     is the global layer index), so a failing chunk reports exactly the same
//     `error` / `error_layer` as the sequential build.
//
// The body below is the untouched `m2_regions_build` loop with `li` restricted
// to `[lo_layer, hi_layer)`; keep the two in sync when editing either.
m2_regions_build_range :: proc(
	layer_path_offset, layer_path_count: []u32,
	vert_x, vert_y: []i64,
	path_kind: []u8,
	path_v_offset, path_v_count: []u32,
	path_area: []i128,
	path_winding: []i8,
	path_vidx: []u32,
	lo_layer, hi_layer: u64,
	out: ^Rb_Result,
) -> i32 {
	invalid := u32(0xffff_ffff)
	n_layers := u64(len(layer_path_offset))
	n_paths := u64(len(path_kind))
	clear(&out.contours)
	clear(&out.layers)
	clear(&out.regions)
	clear(&out.region_contour_indices)
	out.hole_count = 0
	out.error = 0
	out.error_layer = 0
	if u64(len(layer_path_count)) != n_layers || len(vert_y) != len(vert_x) ||
	   u64(len(path_v_offset)) != n_paths || u64(len(path_v_count)) != n_paths ||
	   u64(len(path_area)) != n_paths || u64(len(path_winding)) != n_paths {
		out.error = 1
		return 1
	}
	if lo_layer > hi_layer || hi_layer > n_layers {
		out.error = 1
		return 1
	}
	n_verts := u64(len(vert_x))
	n_vidx := u64(len(path_vidx))
	sort_idx := make([dynamic]u32)
	defer delete(sort_idx)
	hole_total := u64(0)

	for li in lo_layer ..< hi_layer {
		p_start := u64(layer_path_offset[li])
		p_cnt := u64(layer_path_count[li])
		if p_start + p_cnt > n_paths {
			out.error = 1; out.error_layer = u32(li); return 1
		}
		c_start := u64(len(out.contours))
		for pi_off in 0 ..< p_cnt {
			p_idx := p_start + pi_off
			// `p_idx < p_start + p_cnt <= n_paths` (guarded above) and every
			// per-path column has exactly `n_paths` entries (guarded above), so
			// `path_kind`/`path_v_count`/`path_v_offset`/`path_area` need no
			// checks; `path_vidx[v_base + k]` is bounded by the
			// `v_base + v_cnt <= n_vidx` guard above. The vertex guards
			// (`v0`/`vk` `< n_verts`) stay explicit in front of `vert_x/vert_y`.
			#no_bounds_check {
				if path_kind[p_idx] != 1 {continue}
				v_cnt := u64(path_v_count[p_idx])
				v_base := u64(path_v_offset[p_idx])
				if v_cnt < 3 || v_base > n_vidx || v_cnt > n_vidx - v_base {
					out.error = 1; out.error_layer = u32(li); return 1
				}
				v0 := u64(path_vidx[v_base])
				if v0 >= n_verts {out.error = 1; out.error_layer = u32(li); return 1}
				minx := vert_x[v0]; maxx := minx
				miny := vert_y[v0]; maxy := miny
				for k in 1 ..< v_cnt {
					vk := u64(path_vidx[v_base + k])
					if vk >= n_verts {out.error = 1; out.error_layer = u32(li); return 1}
					x := vert_x[vk]; y := vert_y[vk]
					if x < minx {minx = x} else if x > maxx {maxx = x}
					if y < miny {miny = y} else if y > maxy {maxy = y}
				}
				a := path_area[p_idx]
				mag := u128(a < 0 ? -a : a)
				append(&out.contours, Rb_Contour{
					min_x = minx, min_y = miny, max_x = maxx, max_y = maxy,
					path_idx = u32(p_idx), parent = invalid, region_idx = invalid,
					depth = 0, role = 0, reverse = 0, area = mag,
				})
			}
		}
		c_cnt := u64(len(out.contours)) - c_start
		r_start := u64(len(out.regions))
		// Nothing appends to `out.contours` for the rest of this layer, so one
		// hoisted slice header serves every loop below (the header would
		// otherwise be reloaded across each `rb_point_in_path` memory clobber).
		contours := out.contours[:]
		if c_cnt == 0 {
			append(&out.layers, Rb_Layer{contour_offset = u32(c_start), contour_count = 0, region_offset = u32(r_start), region_count = 0})
			continue
		}
		if c_cnt >= 2 {
			rb_sort_by_min_x(&sort_idx, contours, c_start, c_cnt)
			// The sort permutation is a stable index window; hoisting its header
			// keeps the `[i]`/`[j]` loads out of the callee clobbers.
			sidx := sort_idx[:]
			for i in 0 ..< c_cnt {
				child_ci := c_start + u64(sidx[i])
				cc := &contours[child_ci]
				child_p := u64(cc.path_idx)
				child_base := u64(path_v_offset[child_p])
				cp_v0 := u64(path_vidx[child_base])
				cpx := vert_x[cp_v0]
				cpy := vert_y[cp_v0]
				// The child's candidate-test fields are never written inside the
				// `j` loop and the contours do not move, so they are loop-invariant
				// across `j`; hoisting them out of the `rb_point_in_path` calls
				// removes a re-load per candidate.
				cc_min_x := cc.min_x
				cc_max_x := cc.max_x
				cc_min_y := cc.min_y
				cc_max_y := cc.max_y
				cc_area := cc.area
				best_area := max(u128)
				best_par := invalid
				for j in 0 ..< c_cnt {
					cand_ci := c_start + u64(sidx[j])
					kc := &contours[cand_ci]
					if kc.min_x > cc_min_x {break}
					if cand_ci != child_ci &&
					   kc.max_x >= cc_max_x && kc.min_y <= cc_min_y && kc.max_y >= cc_max_y &&
					   kc.area > cc_area && kc.area < best_area {
						cand_p := u64(kc.path_idx)
						loc := rb_point_in_path(vert_x, vert_y, path_v_offset, path_v_count, path_vidx, cand_p, cpx, cpy, false, 0, 0)
						if loc == 2 {
							cp_v1 := u64(path_vidx[child_base + 1])
							loc = rb_point_in_path(vert_x, vert_y, path_v_offset, path_v_count, path_vidx, cand_p, cpx, cpy, true, vert_x[cp_v1], vert_y[cp_v1])
						}
						if loc == 2 {
							out.error = 2; out.error_layer = u32(li); return 2
						}
						if loc == 1 {
							best_par = u32(cand_ci)
							best_area = kc.area
						}
					}
				}
				cc.parent = best_par
			}
		}

		outers := u64(0)
		holes := u64(0)
		for k in 0 ..< c_cnt {
			ci := c_start + k
			cc := &contours[ci]
			depth := u32(0)
			par := cc.parent
			for par != invalid {
				depth += 1
				if u64(depth) >= c_cnt {out.error = 1; out.error_layer = u32(li); return 1}
				par = contours[par].parent
			}
			p_idx := u64(cc.path_idx)
			wind := path_winding[p_idx]
			cc.depth = depth
			if (depth & 1) == 0 {
				cc.role = 1
				outers += 1
				if wind == -1 {cc.reverse = 1}
			} else {
				cc.role = 2
				holes += 1
				if wind == 1 {cc.reverse = 1}
			}
		}
		hole_total += holes
		if outers == 0 {out.error = 1; out.error_layer = u32(li); return 1}
		append(&out.layers, Rb_Layer{contour_offset = u32(c_start), contour_count = u32(c_cnt), region_offset = u32(r_start), region_count = u32(outers)})

		for k in 0 ..< c_cnt {
			ci := c_start + k
			cc := &contours[ci]
			if cc.role != 1 {continue}
			r_idx := u64(len(out.regions))
			cc.region_idx = u32(r_idx)
			append(&out.regions, Rb_Region{
				area = cc.area, outer_contour = u32(ci),
				contour_offset = 0, contour_count = 1, layer_idx = u32(li),
			})
		}
		for k in 0 ..< c_cnt {
			ci := c_start + k
			cc := &contours[ci]
			if cc.role != 2 {continue}
			par := cc.parent
			if par == invalid {out.error = 1; out.error_layer = u32(li); return 1}
			r_idx := u64(contours[par].region_idx)
			cc.region_idx = u32(r_idx)
			h_area := cc.area
			rr := &out.regions[r_idx]
			if h_area >= rr.area {out.error = 3; out.error_layer = u32(li); return 3}
			rr.area -= h_area
			rr.contour_count += 1
		}
		resize(&out.region_contour_indices, int(u64(len(out.region_contour_indices)) + c_cnt))
		off := c_start
		for r in 0 ..< outers {
			r_idx := r_start + r
			rr := &out.regions[r_idx]
			rr.contour_offset = u32(off)
			out.region_contour_indices[off] = rr.outer_contour
			off += u64(rr.contour_count)
			rr.contour_count = 1
		}
		for k in 0 ..< c_cnt {
			ci := c_start + k
			if contours[ci].role != 2 {continue}
			r_idx := u64(contours[ci].region_idx)
			rr := &out.regions[r_idx]
			slot := u64(rr.contour_offset) + u64(rr.contour_count)
			out.region_contour_indices[slot] = u32(ci)
			rr.contour_count += 1
		}
	}
	out.hole_count = hole_total
	return 0
}

// One layer-chunk of `m2_regions_build_par`: the chunk-local result plus the
// global layer range it owns.
@(private = "file")
Rb_Par_Chunk :: struct {
	lo_layer: u64,
	hi_layer: u64,
	res:      Rb_Result,
}

@(private = "file")
Rb_Par_Ctx :: struct {
	layer_path_offset:      []u32,
	layer_path_count:       []u32,
	vert_x:                 []i64,
	vert_y:                 []i64,
	path_kind:              []u8,
	path_v_offset:          []u32,
	path_v_count:           []u32,
	path_area:              []i128,
	path_winding:           []i8,
	path_vidx:              []u32,
	chunks:                 []Rb_Par_Chunk,
	// Keep the atomically updated work cursor on its own cache line so the
	// read-only slice headers above are never invalidated by `atomic_add`.
	_pad:                   [64]u8,
	next_chunk:             int,
}

@(private = "file")
rb_par_worker :: proc(raw: rawptr, _tid: int) {
	ctx := (^Rb_Par_Ctx)(raw)
	n_chunks := len(ctx.chunks)
	// Read-only slice headers are hoisted out of the chunk loop so each
	// iteration only touches the atomically updated cursor and its chunk.
	layer_path_offset := ctx.layer_path_offset
	layer_path_count := ctx.layer_path_count
	vert_x := ctx.vert_x
	vert_y := ctx.vert_y
	path_kind := ctx.path_kind
	path_v_offset := ctx.path_v_offset
	path_v_count := ctx.path_v_count
	path_area := ctx.path_area
	path_winding := ctx.path_winding
	path_vidx := ctx.path_vidx
	chunks := ctx.chunks
	for {
		ci := sync.atomic_add(&ctx.next_chunk, 1)
		if ci >= n_chunks {break}
		ch := &chunks[ci]
		rc := m2_regions_build_range(
			layer_path_offset, layer_path_count,
			vert_x, vert_y,
			path_kind,
			path_v_offset, path_v_count,
			path_area,
			path_winding,
			path_vidx,
			ch.lo_layer, ch.hi_layer,
			&ch.res,
		)
		if rc != 0 && ch.res.error == 0 {ch.res.error = rc}
	}
}

// Parallel `m2_regions_build`: identical `Rb_Result` (and therefore identical
// `reg_hash` / `wall_hash` / `infill_hash` / `gcode_hash` / `tp_hash`).
m2_regions_build_par :: proc(
	layer_path_offset, layer_path_count: []u32,
	vert_x, vert_y: []i64,
	path_kind: []u8,
	path_v_offset, path_v_count: []u32,
	path_area: []i128,
	path_winding: []i8,
	path_vidx: []u32,
	threads: int,
	out: ^Rb_Result,
) -> i32 {
	n_layers := u64(len(layer_path_offset))
	if threads <= 1 || len(layer_path_offset) < 16 {
		return m2_regions_build(
			layer_path_offset, layer_path_count, vert_x, vert_y, path_kind,
			path_v_offset, path_v_count, path_area, path_winding, path_vidx, out,
		)
	}
	n_chunks := min(threads * 4, int(n_layers))
	if n_chunks <= 1 {
		return m2_regions_build(
			layer_path_offset, layer_path_count, vert_x, vert_y, path_kind,
			path_v_offset, path_v_count, path_area, path_winding, path_vidx, out,
		)
	}
	chunks := make([]Rb_Par_Chunk, n_chunks)
	defer {
		for i in 0 ..< n_chunks {rb_result_destroy(&chunks[i].res)}
		delete(chunks)
	}
	for ci in 0 ..< n_chunks {
		chunks[ci] = Rb_Par_Chunk{
			lo_layer = (u64(ci) * n_layers) / u64(n_chunks),
			hi_layer = (u64(ci + 1) * n_layers) / u64(n_chunks),
		}
	}

	ctx := Rb_Par_Ctx{
		layer_path_offset = layer_path_offset,
		layer_path_count  = layer_path_count,
		vert_x            = vert_x,
		vert_y            = vert_y,
		path_kind         = path_kind,
		path_v_offset     = path_v_offset,
		path_v_count      = path_v_count,
		path_area         = path_area,
		path_winding      = path_winding,
		path_vidx         = path_vidx,
		chunks            = chunks,
		next_chunk        = 0,
	}
	fp_pool_run(threads, rawptr(&ctx), rb_par_worker)

	// Any chunk failure wins in chunk order (that is the layer order), so the
	// reported `error` / `error_layer` match the sequential build exactly.
	for ci in 0 ..< n_chunks {
		cerr := chunks[ci].res.error
		if cerr != 0 {
			clear(&out.contours)
			clear(&out.layers)
			clear(&out.regions)
			clear(&out.region_contour_indices)
			out.hole_count = 0
			out.error = cerr
			out.error_layer = chunks[ci].res.error_layer
			return cerr
		}
	}

	invalid := u32(0xffff_ffff)
	clear(&out.contours)
	clear(&out.layers)
	clear(&out.regions)
	clear(&out.region_contour_indices)
	out.hole_count = 0
	out.error = 0
	out.error_layer = 0
	hole_total := u64(0)
	for ci in 0 ..< n_chunks {
		ch := &chunks[ci]
		c_base := u32(len(out.contours))
		r_base := u32(len(out.regions))
		rci_base := u32(len(out.region_contour_indices))
		cv := ch.res.contours[:]
		for i in 0 ..< len(cv) {
			par := cv[i].parent
			if par != invalid {cv[i].parent = par + c_base}
			rg := cv[i].region_idx
			if rg != invalid {cv[i].region_idx = rg + r_base}
		}
		regs := ch.res.regions[:]
		for i in 0 ..< len(regs) {
			regs[i].outer_contour += c_base
			regs[i].contour_offset += rci_base
		}
		rci := ch.res.region_contour_indices[:]
		for i in 0 ..< len(rci) {
			rci[i] += c_base
		}
		lys := ch.res.layers[:]
		for i in 0 ..< len(lys) {
			lys[i].contour_offset += c_base
			lys[i].region_offset += r_base
		}
		append(&out.contours, ..cv)
		append(&out.layers, ..lys)
		append(&out.regions, ..regs)
		append(&out.region_contour_indices, ..rci)
		hole_total += ch.res.hole_count
	}
	out.hole_count = hole_total
	return 0
}
