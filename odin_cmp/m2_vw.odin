package main

import "core:math"

// Exact 1:1 mirror of `src/m2_vw.blood`: Visvalingam-Whyatt ear-area ring
// simplification driven by a 4-ary min-heap with sentinel link positions
// (-2 = removed by simplification, -1 = rejected by the chord limit), exact
// IEEE f64 comparisons, and no reordering of the arithmetic. The Blood `test`
// block is intentionally not mirrored: `odin_cmp` carries no package tests.
//
// Error codes: -1 = xs/ys length mismatch, -2 = negative or NaN limits.

vw_ear_area :: #force_inline proc(xs, ys: []f64, link_prev, link_next: []i32, i: u64) -> f64 {
	p := u64(link_prev[i])
	q := u64(link_next[i])
	ax := xs[p]
	ay := ys[p]
	bx := xs[i]
	by := ys[i]
	cx := xs[q]
	cy := ys[q]
	return math.abs((ax - bx) * (cy - by) - (ay - by) * (cx - bx))
}

vw_chord_exceeds :: proc(xs, ys: []f64, p, q, n: u64, limit_sq: f64) -> bool {
	ax := xs[p]
	ay := ys[p]
	bx := xs[q]
	by := ys[q]
	dx := bx - ax
	dy := by - ay
	len_sq := dx * dx + dy * dy
	k := p + 1
	if k >= n {k = 0}
	for k != q {
		px := xs[k]
		py := ys[k]
		apx := px - ax
		apy := py - ay
		if len_sq <= 1e-12 {
			if apx * apx + apy * apy > limit_sq {return true}
		} else {
			dot := apx * dx + apy * dy
			if dot <= 0.0 {
				if apx * apx + apy * apy > limit_sq {return true}
			} else if dot >= len_sq {
				bpx := px - bx
				bpy := py - by
				if bpx * bpx + bpy * bpy > limit_sq {return true}
			} else {
				cross := apx * dy - apy * dx
				if cross * cross > limit_sq * len_sq {return true}
			}
		}
		k = k + 1
		if k >= n {k = 0}
	}
	return false
}

vw_heap_less :: #force_inline proc(a_area: f64, a_idx: i32, b_area: f64, b_idx: i32) -> bool {
	if a_area != b_area {return a_area < b_area}
	return a_idx < b_idx
}

vw_heap_swap :: #force_inline proc(
	heap_area: ^[dynamic]f64,
	heap_idx: ^[dynamic]i32,
	link_pos: ^[dynamic]i32,
	a, b: u64,
) {
	a_area := heap_area[a]
	b_area := heap_area[b]
	a_idx := heap_idx[a]
	b_idx := heap_idx[b]
	heap_area[a] = b_area
	heap_idx[a] = b_idx
	heap_area[b] = a_area
	heap_idx[b] = a_idx
	link_pos[u64(a_idx)] = i32(b)
	link_pos[u64(b_idx)] = i32(a)
}

vw_heap_sift_up :: proc(
	heap_area: ^[dynamic]f64,
	heap_idx: ^[dynamic]i32,
	link_pos: ^[dynamic]i32,
	start: u64,
) {
	pos := start
	for pos > 0 {
		parent := (pos - 1) >> 2
		if !vw_heap_less(heap_area[pos], heap_idx[pos], heap_area[parent], heap_idx[parent]) {
			break
		}
		vw_heap_swap(heap_area, heap_idx, link_pos, pos, parent)
		pos = parent
	}
}

vw_heap_sift_down :: proc(
	heap_area: ^[dynamic]f64,
	heap_idx: ^[dynamic]i32,
	link_pos: ^[dynamic]i32,
	heap_len, start: u64,
) {
	pos := start
	for {
		first := pos * 4 + 1
		if first >= heap_len {break}
		best := first
		last := first + 3
		c := first + 1
		for c <= last && c < heap_len {
			if vw_heap_less(heap_area[c], heap_idx[c], heap_area[best], heap_idx[best]) {
				best = c
			}
			c = c + 1
		}
		if !vw_heap_less(heap_area[best], heap_idx[best], heap_area[pos], heap_idx[pos]) {
			break
		}
		vw_heap_swap(heap_area, heap_idx, link_pos, pos, best)
		pos = best
	}
}

vw_heap_settle :: proc(
	heap_area: ^[dynamic]f64,
	heap_idx: ^[dynamic]i32,
	link_pos: ^[dynamic]i32,
	heap_len, start: u64,
) {
	moved := false
	if start > 0 {
		parent := (start - 1) >> 2
		if vw_heap_less(heap_area[start], heap_idx[start], heap_area[parent], heap_idx[parent]) {
			vw_heap_sift_up(heap_area, heap_idx, link_pos, start)
			moved = true
		}
	}
	if !moved {
		vw_heap_sift_down(heap_area, heap_idx, link_pos, heap_len, start)
	}
}

m2_vw_simplify_ring :: proc(
	xs, ys: []f64, max_area_um2, max_chord_sq: f64,
	keep: ^[dynamic]u8,
	link_prev: ^[dynamic]i32,
	link_next: ^[dynamic]i32,
	link_pos: ^[dynamic]i32,
	heap_area: ^[dynamic]f64,
	heap_idx: ^[dynamic]i32,
) -> i64 {
	n := u64(len(xs))
	if u64(len(ys)) != n {return -1}
	if max_area_um2 < 0.0 || max_chord_sq < 0.0 || math.is_nan(max_area_um2) || math.is_nan(max_chord_sq) {
		return -2
	}
	clear(keep)
	clear(link_prev)
	clear(link_next)
	clear(link_pos)
	clear(heap_area)
	clear(heap_idx)
	for i in 0 ..< n {
		append(keep, u8(0))
		pv := i == 0 ? i32(n - 1) : i32(i - 1)
		nx := i + 1 >= n ? i32(0) : i32(i + 1)
		append(link_prev, pv)
		append(link_next, nx)
		append(link_pos, i32(0))
		append(heap_area, 0.0)
		append(heap_idx, i32(0))
	}
	if n < 4 {
		for k in 0 ..< n {keep[k] = 1}
		return i64(n)
	}
	remaining := n
	if n > 16 {
		for i in 0 ..< n {
			if remaining <= 3 {break}
			p := u64(link_prev[i])
			q := u64(link_next[i])
			ax := xs[p]
			ay := ys[p]
			bx := xs[i]
			by := ys[i]
			cx := xs[q]
			cy := ys[q]
			cross := (ax - bx) * (cy - by) - (ay - by) * (cx - bx)
			if cross != 0.0 {continue}
			dot := (bx - ax) * (bx - cx) + (by - ay) * (by - cy)
			if dot > 0.0 {continue}
			link_next[p] = i32(q)
			link_prev[q] = i32(p)
			link_pos[i] = -2
			remaining = remaining - 1
		}
	}
	area_limit := max_area_um2 * 2.0
	has_candidate := false
	heap_len: u64 = 0
	for i in 0 ..< n {
		if link_pos[i] == -2 {continue}
		link_pos[i] = i32(heap_len)
		area := vw_ear_area(xs, ys, link_prev^[:], link_next^[:], i)
		if area <= area_limit {has_candidate = true}
		heap_area[heap_len] = area
		heap_idx[heap_len] = i32(i)
		heap_len = heap_len + 1
	}
	if !has_candidate || remaining <= 3 {
		kept: i64 = 0
		for i in 0 ..< n {
			if link_pos[i] != -2 {
				keep[i] = 1
				kept = kept + 1
			}
		}
		return kept
	}
	if heap_len >= 2 {
		s := (heap_len - 2) >> 2
		for {
			vw_heap_sift_down(heap_area, heap_idx, link_pos, heap_len, s)
			if s == 0 {break}
			s = s - 1
		}
	}
	for heap_len > 0 && remaining > 3 {
		if heap_area[0] > area_limit {break}
		i := u64(heap_idx[0])
		p := u64(link_prev[i])
		q := u64(link_next[i])
		if vw_chord_exceeds(xs, ys, p, q, n, max_chord_sq) {
			link_pos[i] = -1
			heap_len = heap_len - 1
			if heap_len > 0 {
				heap_area[0] = heap_area[heap_len]
				heap_idx[0] = heap_idx[heap_len]
				link_pos[u64(heap_idx[0])] = 0
				vw_heap_sift_down(heap_area, heap_idx, link_pos, heap_len, 0)
			}
			continue
		}
		link_next[p] = i32(q)
		link_prev[q] = i32(p)
		link_pos[i] = -2
		remaining = remaining - 1
		heap_len = heap_len - 1
		if heap_len > 0 {
			heap_area[0] = heap_area[heap_len]
			heap_idx[0] = heap_idx[heap_len]
			link_pos[u64(heap_idx[0])] = 0
			vw_heap_sift_down(heap_area, heap_idx, link_pos, heap_len, 0)
		}
		if link_pos[p] >= 0 {
			pos_p := u64(link_pos[p])
			heap_area[pos_p] = vw_ear_area(xs, ys, link_prev^[:], link_next^[:], p)
			heap_idx[pos_p] = i32(p)
			vw_heap_settle(heap_area, heap_idx, link_pos, heap_len, pos_p)
		}
		if link_pos[q] >= 0 {
			pos_q := u64(link_pos[q])
			heap_area[pos_q] = vw_ear_area(xs, ys, link_prev^[:], link_next^[:], q)
			heap_idx[pos_q] = i32(q)
			vw_heap_settle(heap_area, heap_idx, link_pos, heap_len, pos_q)
		}
	}
	kept2: i64 = 0
	for i in 0 ..< n {
		if link_pos[i] != -2 {
			keep[i] = 1
			kept2 = kept2 + 1
		}
	}
	return kept2
}
