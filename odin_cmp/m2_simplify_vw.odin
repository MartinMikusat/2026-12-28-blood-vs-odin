package main

// Exact 1:1 port of `src/m2_simplify.blood` lines 512..941:
// Ear-clipping helpers (Vincent–Wijk style heap) and min-x path/edge sorts.

s_vw_chord_exceeds :: #force_inline proc(pts_x: []f64, pts_y: []f64, p: u64, q: u64, n: u64, limit_sq: f64) -> bool {
	// `s_vw_simplify_ring_lazy` (the only caller) guarantees `len(pts_*) >= n` (s_grow_pts) and
	// `p < n && q < n` (both come from link_prev/link_next). Keep a cheap guard so the
	// `#no_bounds_check` scans below stay sound for any other caller.
	if u64(len(pts_x)) < n || u64(len(pts_y)) < n || p >= n || q >= n {
		return false
	}
	ax := pts_x[p]
	ay := pts_y[p]
	bx := pts_x[q]
	by := pts_y[q]
	dx := bx - ax
	dy := by - ay
	len_sq := dx * dx + dy * dy
	// Two loop-invariant hoists, both bit-exact:
	//   * `len_sq <= 1.0e-12` picks the per-vertex test once instead of n times.
	//   * `limit_sq * len_sq` (same operands, same order) is computed once.
	// The per-vertex float op order is unchanged.
	if len_sq <= 1.0e-12 {
		// Degenerate chord: plain squared-distance rejection.
		#no_bounds_check {
			if p < q {
				for k in (p + 1) ..< q {
					px := pts_x[k]
					py := pts_y[k]
					apx := px - ax
					apy := py - ay
					if apx * apx + apy * apy > limit_sq {return true}
				}
			} else if p > q {
				for k in (p + 1) ..< n {
					px := pts_x[k]
					py := pts_y[k]
					apx := px - ax
					apy := py - ay
					if apx * apx + apy * apy > limit_sq {return true}
				}
				for k in u64(0) ..< q {
					px := pts_x[k]
					py := pts_y[k]
					apx := px - ax
					apy := py - ay
					if apx * apx + apy * apy > limit_sq {return true}
				}
			} else {
				k: u64 = p + 1
				if k >= n {
					k = 0
				}
				for k != q {
					px := pts_x[k]
					py := pts_y[k]
					apx := px - ax
					apy := py - ay
					if apx * apx + apy * apy > limit_sq {return true}
					k = k + 1
					if k >= n {
						k = 0
					}
				}
			}
		}
		return false
	}
	limit_lsq := limit_sq * len_sq
	#no_bounds_check {
		if p < q {
			for k in (p + 1) ..< q {
				px := pts_x[k]
				py := pts_y[k]
				apx := px - ax
				apy := py - ay
				dot := apx * dx + apy * dy
				if dot <= 0.0 {
					if apx * apx + apy * apy > limit_sq {return true}
				} else if dot >= len_sq {
					bpx := px - bx
					bpy := py - by
					if bpx * bpx + bpy * bpy > limit_sq {return true}
				} else {
					cross := apx * dy - apy * dx
					if cross * cross > limit_lsq {return true}
				}
			}
		} else if p > q {
			for k in (p + 1) ..< n {
				px := pts_x[k]
				py := pts_y[k]
				apx := px - ax
				apy := py - ay
				dot := apx * dx + apy * dy
				if dot <= 0.0 {
					if apx * apx + apy * apy > limit_sq {return true}
				} else if dot >= len_sq {
					bpx := px - bx
					bpy := py - by
					if bpx * bpx + bpy * bpy > limit_sq {return true}
				} else {
					cross := apx * dy - apy * dx
					if cross * cross > limit_lsq {return true}
				}
			}
			for k in u64(0) ..< q {
				px := pts_x[k]
				py := pts_y[k]
				apx := px - ax
				apy := py - ay
				dot := apx * dx + apy * dy
				if dot <= 0.0 {
					if apx * apx + apy * apy > limit_sq {return true}
				} else if dot >= len_sq {
					bpx := px - bx
					bpy := py - by
					if bpx * bpx + bpy * bpy > limit_sq {return true}
				} else {
					cross := apx * dy - apy * dx
					if cross * cross > limit_lsq {return true}
				}
			}
		} else {
			k: u64 = p + 1
			if k >= n {
				k = 0
			}
			for k != q {
				px := pts_x[k]
				py := pts_y[k]
				apx := px - ax
				apy := py - ay
				dot := apx * dx + apy * dy
				if dot <= 0.0 {
					if apx * apx + apy * apy > limit_sq {return true}
				} else if dot >= len_sq {
					bpx := px - bx
					bpy := py - by
					if bpx * bpx + bpy * bpy > limit_sq {return true}
				} else {
					cross := apx * dy - apy * dx
					if cross * cross > limit_lsq {return true}
				}
				k = k + 1
				if k >= n {
					k = 0
				}
			}
		}
	}
	return false
}

s_vw_heap_less :: #force_inline proc(a_area: f64, a_idx: i32, b_area: f64, b_idx: i32) -> bool {
	if a_area != b_area {return a_area < b_area}
	return a_idx < b_idx
}

// Bounds: `s_grow_vw` sizes heap_area/heap_idx/link_pos to `>= n`, heap_len `<= n`, and every
// caller passes `start < heap_len` (sift_up: the freshly appended slot; settle: a live
// `link_pos` slot) while `heap_idx[]` holds vertex indices `< n`. So all heap/link_pos
// accesses below are in range and the whole body can run with bounds checks off.
s_vw_heap_sift_up :: #force_inline proc(heap_area: []f64, heap_idx: []i32, link_pos: []i32, start: u64) -> i32 #no_bounds_check {
	if start == 0 {return 0}
	sa := heap_area[start]
	si := heap_idx[start]
	pos: u64 = start
	for pos != 0 {
		parent := (pos - 1) >> 2
		pa := heap_area[parent]
		pi := heap_idx[parent]
		if !s_vw_heap_less(sa, si, pa, pi) {break}
		heap_area[pos] = pa
		heap_idx[pos] = pi
		link_pos[u64(pi)] = i32(pos)
		pos = parent
	}
	heap_area[pos] = sa
	heap_idx[pos] = si
	link_pos[u64(si)] = i32(pos)
	return 0
}

s_vw_heap_sift_down :: #force_inline proc(heap_area: []f64, heap_idx: []i32, link_pos: []i32, heap_len: u64, start: u64) -> i32 #no_bounds_check {
	sa := heap_area[start]
	si := heap_idx[start]
	pos: u64 = start
	for {
		first := pos * 4 + 1
		if first >= heap_len {break}
		best: u64 = first
		ba := heap_area[first]
		bi := heap_idx[first]
		if first + 3 < heap_len {
			// Fast path (99%+ of sift steps): all four children exist, no loop counter,
			// no per-step `c <= last && c < heap_len` checks. Strict-less keeps the
			// original first-wins tie-break semantics of s_vw_heap_less.
			c1 := first + 1
			a1 := heap_area[c1]
			i1 := heap_idx[c1]
			if s_vw_heap_less(a1, i1, ba, bi) {
				best = c1
				ba = a1
				bi = i1
			}
			c2 := first + 2
			a2 := heap_area[c2]
			i2 := heap_idx[c2]
			if s_vw_heap_less(a2, i2, ba, bi) {
				best = c2
				ba = a2
				bi = i2
			}
			c3 := first + 3
			a3 := heap_area[c3]
			i3 := heap_idx[c3]
			if s_vw_heap_less(a3, i3, ba, bi) {
				best = c3
				ba = a3
				bi = i3
			}
		} else {
			c: u64 = first + 1
			for c < heap_len {
				ca := heap_area[c]
				ci := heap_idx[c]
				if s_vw_heap_less(ca, ci, ba, bi) {
					best = c
					ba = ca
					bi = ci
				}
				c = c + 1
			}
		}
		if !s_vw_heap_less(ba, bi, sa, si) {break}
		heap_area[pos] = ba
		heap_idx[pos] = bi
		link_pos[u64(bi)] = i32(pos)
		pos = best
	}
	heap_area[pos] = sa
	heap_idx[pos] = si
	link_pos[u64(si)] = i32(pos)
	return 0
}

s_vw_heap_settle :: #force_inline proc(heap_area: []f64, heap_idx: []i32, link_pos: []i32, heap_len: u64, start: u64) -> i32 #no_bounds_check {
	moved := false
	if start > 0 {
		parent := (start - 1) >> 2
		sa := heap_area[start]
		si := heap_idx[start]
		pa := heap_area[parent]
		pi := heap_idx[parent]
		if s_vw_heap_less(sa, si, pa, pi) {
			s_vw_heap_sift_up(heap_area, heap_idx, link_pos, start)
			moved = true
		}
	}
	if !moved {
		s_vw_heap_sift_down(heap_area, heap_idx, link_pos, heap_len, start)
	}
	return 0
}

// --- path/edge sorting (median-of-3 Hoare quicksort, insertion sort for small runs) ---

s_key_lt :: #force_inline proc(keys: []i64, a: u32, b: u32) -> bool #no_bounds_check {
	ax := keys[u64(a)]
	bx := keys[u64(b)]
	if ax != bx {return ax < bx}
	return a < b
}

// `sort_idx` is grown to `>= npaths` here; the caller resizes `orig_min_x` to `>= npaths`.
s_sort_paths_by_min_x :: proc(ctx: ^Simp_Ctx, npaths: u64) -> i32 #no_bounds_check {
	for u64(len(ctx.sort_idx)) < npaths {append(&ctx.sort_idx, u32(0))}
	sort_idx := ctx.sort_idx[:]
	orig_min_x := ctx.orig_min_x[:]
	for i: u64 = 0; i < npaths; i += 1 {
		sort_idx[i] = u32(i)
	}
	if npaths < 2 {return 0}
	stack: [64]struct{lo, hi: i64}
	stack[0] = {lo = 0, hi = i64(npaths) - 1}
	sp := 1
	for sp > 0 {
		sp = sp - 1
		lo := stack[sp].lo
		hi := stack[sp].hi
		for lo < hi {
			if hi - lo < 24 {
				#no_bounds_check {
					for i := lo + 1; i <= hi; i += 1 {
						key := sort_idx[u64(i)]
						key_x := orig_min_x[u64(key)]
						j := i
						for j > lo {
							prev := sort_idx[u64(j - 1)]
							prev_x := orig_min_x[u64(prev)]
							if prev_x < key_x || (prev_x == key_x && prev <= key) {break}
							sort_idx[u64(j)] = prev
							j = j - 1
						}
						sort_idx[u64(j)] = key
					}
				}
				break
			}
			mid := lo + ((hi - lo) >> 1)
			pl := sort_idx[u64(lo)]
			pm := sort_idx[u64(mid)]
			ph := sort_idx[u64(hi)]
			pivot := pl
			if s_key_lt(orig_min_x, pl, pm) {
				if s_key_lt(orig_min_x, pm, ph) {
					pivot = pm
				} else if s_key_lt(orig_min_x, pl, ph) {
					pivot = ph
				}
			} else {
				if s_key_lt(orig_min_x, ph, pm) {
					pivot = pm
				} else if s_key_lt(orig_min_x, ph, pl) {
					pivot = ph
				}
			}
			pivot_x := orig_min_x[u64(pivot)]
			i := lo - 1
			j := hi + 1
			part := true
			#no_bounds_check {
				for part {
					i = i + 1
					for {
						x := sort_idx[u64(i)]
						x_x := orig_min_x[u64(x)]
						if !(x_x < pivot_x || (x_x == pivot_x && x < pivot)) {break}
						i = i + 1
					}
					j = j - 1
					for {
						y := sort_idx[u64(j)]
						y_x := orig_min_x[u64(y)]
						if !(pivot_x < y_x || (pivot_x == y_x && pivot < y)) {break}
						j = j - 1
					}
					if i >= j {
						part = false
					} else {
						t := sort_idx[u64(i)]
						sort_idx[u64(i)] = sort_idx[u64(j)]
						sort_idx[u64(j)] = t
					}
				}
			}
			// left run is lo..j, right run is j+1..hi; push the larger, loop on the smaller.
			if j - lo < hi - j {
				if sp < 64 {
					stack[sp] = {lo = j + 1, hi = hi}
					sp = sp + 1
				}
				hi = j
			} else {
				if sp < 64 {
					stack[sp] = {lo = lo, hi = j}
					sp = sp + 1
				}
				lo = j + 1
			}
		}
	}
	return 0
}

// Caller `s_all_loops_sweep` guards `edge_order` and `edge_min_x` lengths `>= n_edges`.
s_sort_edges_by_min_x :: proc(ctx: ^Simp_Ctx, n_edges: u64) -> i32 #no_bounds_check {
	edge_order := ctx.edge_order[:]
	edge_min_x := ctx.edge_min_x[:]
	for i: u64 = 0; i < n_edges; i += 1 {
		edge_order[i] = u32(i)
	}
	if n_edges < 2 {return 0}
	stack: [64]struct{lo, hi: i64}
	stack[0] = {lo = 0, hi = i64(n_edges) - 1}
	sp := 1
	for sp > 0 {
		sp = sp - 1
		lo := stack[sp].lo
		hi := stack[sp].hi
		for lo < hi {
			if hi - lo < 24 {
				#no_bounds_check {
					for i := lo + 1; i <= hi; i += 1 {
						key := edge_order[u64(i)]
						key_x := edge_min_x[u64(key)]
						j := i
						for j > lo {
							prev := edge_order[u64(j - 1)]
							prev_x := edge_min_x[u64(prev)]
							if prev_x < key_x || (prev_x == key_x && prev <= key) {break}
							edge_order[u64(j)] = prev
							j = j - 1
						}
						edge_order[u64(j)] = key
					}
				}
				break
			}
			mid := lo + ((hi - lo) >> 1)
			pl := edge_order[u64(lo)]
			pm := edge_order[u64(mid)]
			ph := edge_order[u64(hi)]
			pivot := pl
			if s_key_lt(edge_min_x, pl, pm) {
				if s_key_lt(edge_min_x, pm, ph) {
					pivot = pm
				} else if s_key_lt(edge_min_x, pl, ph) {
					pivot = ph
				}
			} else {
				if s_key_lt(edge_min_x, ph, pm) {
					pivot = pm
				} else if s_key_lt(edge_min_x, ph, pl) {
					pivot = ph
				}
			}
			pivot_x := edge_min_x[u64(pivot)]
			i := lo - 1
			j := hi + 1
			part := true
			#no_bounds_check {
				for part {
					i = i + 1
					for {
						x := edge_order[u64(i)]
						x_x := edge_min_x[u64(x)]
						if !(x_x < pivot_x || (x_x == pivot_x && x < pivot)) {break}
						i = i + 1
					}
					j = j - 1
					for {
						y := edge_order[u64(j)]
						y_x := edge_min_x[u64(y)]
						if !(pivot_x < y_x || (pivot_x == y_x && pivot < y)) {break}
						j = j - 1
					}
					if i >= j {
						part = false
					} else {
						t := edge_order[u64(i)]
						edge_order[u64(i)] = edge_order[u64(j)]
						edge_order[u64(j)] = t
					}
				}
			}
			// left run is lo..j, right run is j+1..hi; push the larger, loop on the smaller.
			if j - lo < hi - j {
				if sp < 64 {
					stack[sp] = {lo = j + 1, hi = hi}
					sp = sp + 1
				}
				hi = j
			} else {
				if sp < 64 {
					stack[sp] = {lo = lo, hi = j}
					sp = sp + 1
				}
				lo = j + 1
			}
		}
	}
	return 0
}
