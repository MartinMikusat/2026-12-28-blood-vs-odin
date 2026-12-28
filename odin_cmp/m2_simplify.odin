package main

// Mirror of the W98 `src/m2_simplify.blood`: fused RDP ring entry, lazy-heap VW,
// packed edge-key sort, `s_all_loops_sweep`, `s_path_self_intersects`,
// `s_paths_touch`, `s_same_containment`, `s_layer_preserves_topology`,
// `s_emit_layer_paths`, and `m2_simplify_all`.

S_EDGE_KEY_BIAS :: i64(1) << 30

// Clears `keep` and finds the point farthest from vertex 0 in one pass.
// For |coord| <= 2^22 the squared distance is < 2^53, so f64 matches i64 exactly;
// larger coordinates already used this same f64 distance.
s_rdp_simplify_ring_fused :: proc(ctx: ^Simp_Ctx, n: u64) {
	if n < 2 {return}
	s_grow_keep(ctx, n)
	keep := ctx.keep[:n]
	pts_x := ctx.pts_x[:n]
	pts_y := ctx.pts_y[:n]
	far_idx := u64(1)
	#no_bounds_check {
		p0x := pts_x[0]
		p0y := pts_y[0]
		far_d2 := f64(-1.0)
		for k in u64(1) ..< n {
			keep[k] = 0
			dx := pts_x[k] - p0x
			dy := pts_y[k] - p0y
			d2 := dx * dx + dy * dy
			if d2 > far_d2 {
				far_d2 = d2
				far_idx = k
			}
		}
		keep[0] = 1
		keep[far_idx] = 1
	}
	tol_sq := ctx.tol_sq
	s_rdp_chain_mark(ctx, 0, far_idx, n, tol_sq)
	s_rdp_chain_mark(ctx, far_idx, n, n, tol_sq)
}

// Applies a new ear area to live vertex `v` (link_pos >= 0 or -3); returns the heap length.
// (area, idx) is a total order, so the pop sequence is independent of heap layout.
s_vw_heap_update :: proc(heap_area: []f64, heap_idx: []i32, link_pos: []i32, heap_len, v: u64, area, area_limit: f64) -> u64 #no_bounds_check {
	slot := link_pos[v]
	if slot >= 0 {
		pos := u64(slot)
		heap_area[pos] = area
		s_vw_heap_settle(heap_area, heap_idx, link_pos, heap_len, pos)
		return heap_len
	}
	if area <= area_limit {
		heap_area[heap_len] = area
		heap_idx[heap_len] = i32(v)
		link_pos[v] = i32(heap_len)
		s_vw_heap_sift_up(heap_area, heap_idx, link_pos, heap_len)
		return heap_len + 1
	}
	return heap_len
}

// link_pos: >= 0 heap slot, -1 rejected by the chord test, -2 removed,
// -3 live but over the area limit (kept out of the heap until its ear shrinks).
s_vw_simplify_ring_lazy :: proc(ctx: ^Simp_Ctx, n: u64) #no_bounds_check {
	if n == 0 {return}
	s_grow_vw(ctx, n)
	pts_x := ctx.pts_x[:]
	pts_y := ctx.pts_y[:]
	link_prev := ctx.link_prev[:]
	link_next := ctx.link_next[:]
	link_pos := ctx.link_pos[:]
	heap_area := ctx.heap_area[:]
	heap_idx := ctx.heap_idx[:]
	keep := ctx.keep[:]
	area_limit := ctx.max_area_um2 * 2.0
	max_chord_sq := ctx.max_chord_sq

	for i in 0 ..< n {
		link_prev[i] = i32(i) - 1
		link_next[i] = i32(i) + 1
		link_pos[i] = -3
	}
	link_prev[0] = i32(n - 1)
	link_next[n - 1] = 0

	remaining := n
	if n > 16 {
		p := n - 1
		ax, ay := pts_x[p], pts_y[p]
		bx, by := pts_x[0], pts_y[0]
		for i in 0 ..< n {
			if remaining <= 3 {break}
			q := i + 1
			if q >= n {q = u64(link_next[i])}
			cx, cy := pts_x[q], pts_y[q]
			cross := (ax - bx) * (cy - by) - (ay - by) * (cx - bx)
			if cross == 0.0 && (bx - ax) * (bx - cx) + (by - ay) * (by - cy) <= 0.0 {
				link_next[p] = i32(q)
				link_prev[q] = i32(p)
				link_pos[i] = -2
				remaining -= 1
			} else {
				p = i
				ax, ay = bx, by
			}
			bx, by = cx, cy
		}
	}

	heap_len := u64(0)
	if remaining > 3 {
		cur := u64(0)
		for link_pos[cur] == -2 {cur += 1}
		first_p := u64(link_prev[cur])
		ax, ay := pts_x[first_p], pts_y[first_p]
		bx, by := pts_x[cur], pts_y[cur]
		for _ in 0 ..< remaining {
			q := u64(link_next[cur])
			cx, cy := pts_x[q], pts_y[q]
			area := abs((ax - bx) * (cy - by) - (ay - by) * (cx - bx))
			if area <= area_limit {
				link_pos[cur] = i32(heap_len)
				heap_area[heap_len] = area
				heap_idx[heap_len] = i32(cur)
				heap_len += 1
			}
			ax, ay = bx, by
			bx, by = cx, cy
			cur = q
		}
	}
	if heap_len >= 2 {
		for s := i64((heap_len - 2) >> 2); s >= 0; s -= 1 {
			s_vw_heap_sift_down(heap_area, heap_idx, link_pos, heap_len, u64(s))
		}
	}

	for heap_len > 0 && remaining > 3 && heap_area[0] <= area_limit {
		i := u64(heap_idx[0])
		p := u64(link_prev[i])
		q := u64(link_next[i])
		rejected := s_vw_chord_exceeds(pts_x, pts_y, p, q, n, max_chord_sq)
		link_pos[i] = -1 if rejected else -2
		heap_len -= 1
		if heap_len > 0 {
			heap_area[0] = heap_area[heap_len]
			heap_idx[0] = heap_idx[heap_len]
			s_vw_heap_sift_down(heap_area, heap_idx, link_pos, heap_len, 0)
		}
		if rejected {continue}

		link_next[p] = i32(q)
		link_prev[q] = i32(p)
		remaining -= 1
		px, py := pts_x[p], pts_y[p]
		qx, qy := pts_x[q], pts_y[q]
		if link_pos[p] != -1 {
			pp := u64(link_prev[p])
			area_p := abs((pts_x[pp] - px) * (qy - py) - (pts_y[pp] - py) * (qx - px))
			heap_len = s_vw_heap_update(heap_area, heap_idx, link_pos, heap_len, p, area_p, area_limit)
		}
		if link_pos[q] != -1 {
			qn := u64(link_next[q])
			area_q := abs((px - qx) * (pts_y[qn] - qy) - (py - qy) * (pts_x[qn] - qx))
			heap_len = s_vw_heap_update(heap_area, heap_idx, link_pos, heap_len, q, area_q, area_limit)
		}
	}

	for i in 0 ..< n {
		keep[i] = u8(link_pos[i] != -2)
	}
}

// Median-of-3 Hoare quicksort on self-contained keys (all distinct, so the order is unique).
s_sort_packed_keys :: proc(keys: []i64, n: u64) #no_bounds_check {
	if n < 2 {return}
	st_lo: [64]u64 = ---
	st_hi: [64]u64 = ---
	st_lo[0] = 0
	st_hi[0] = n - 1
	sp := u64(1)
	for sp > 0 {
		sp -= 1
		lo := st_lo[sp]
		hi := st_hi[sp]
		if hi <= lo {continue}
		if hi - lo <= 16 {
			for a := lo + 1; a <= hi; a += 1 {
				key := keys[a]
				j := a
				for j > lo {
					prev := keys[j - 1]
					if prev < key {break}
					keys[j] = prev
					j -= 1
				}
				keys[j] = key
			}
			continue
		}
		mid := lo + ((hi - lo) >> 1)
		x0 := keys[lo]
		x1 := keys[mid]
		x2 := keys[hi]
		if x1 < x0 {x0, x1 = x1, x0}
		if x2 < x1 {
			x1, x2 = x2, x1
			if x1 < x0 {x0, x1 = x1, x0}
		}
		keys[lo] = x0
		keys[mid] = x1
		keys[hi] = x2
		piv := x1
		i := lo
		j := hi
		for {
			vi := keys[i]
			for vi < piv {
				i += 1
				vi = keys[i]
			}
			vj := keys[j]
			for vj > piv {
				j -= 1
				vj = keys[j]
			}
			if i >= j {break}
			keys[i] = vj
			keys[j] = vi
			i += 1
			j -= 1
		}
		// Push the larger run first so the smaller is popped next (bounded stack depth).
		if j - lo > hi - (j + 1) {
			st_lo[sp] = lo; st_hi[sp] = j
			st_lo[sp + 1] = j + 1; st_hi[sp + 1] = hi
		} else {
			st_lo[sp] = j + 1; st_hi[sp] = hi
			st_lo[sp + 1] = lo; st_hi[sp + 1] = j
		}
		sp += 2
	}
}

s_all_loops_sweep :: proc(ctx: ^Simp_Ctx, p_start, npaths, n_edges: u64) -> bool {
	out_path_v_count := ctx.out_path_v_count[:]
	path_kind := ctx.path_kind[:]
	out_path_v_offset := ctx.out_path_v_offset[:]
	path_v_count := ctx.path_v_count[:]
	out_vidx := ctx.out_vidx[:]
	vert_x := ctx.vert_x[:]
	vert_y := ctx.vert_y[:]
	// edge_max_x first holds (min_x + 2^30) << 32 | edge, whose order is (min_x, edge).
	// The packed keys are used only when every biased min_x fits in 31 bits
	// (seeding with n_edges >> 1 also guarantees the edge index fits in 32 bits).
	edge_key := ctx.edge_max_x[:]
	key_bits := n_edges >> 1
	edge_ax := ctx.edge_ax[:]
	edge_ay := ctx.edge_ay[:]
	edge_bx := ctx.edge_bx[:]
	edge_by := ctx.edge_by[:]
	edge_path := ctx.edge_path[:]
	edge_local := ctx.edge_local[:]
	edge_mod := ctx.edge_mod[:]
	w := u64(0)
	#no_bounds_check for i in 0 ..< npaths {
		p_idx := p_start + i
		pcnt := u64(out_path_v_count[p_idx])
		if path_kind[p_idx] != 1 || pcnt < 3 {continue}
		pbase := u64(out_path_v_offset[p_idx])
		mod_flag := u8(1) if pcnt != u64(path_v_count[p_idx]) else u8(0)
		v_first := u64(out_vidx[pbase])
		ax := vert_x[v_first]
		ay := vert_y[v_first]
		first_x := ax
		first_y := ay
		// Open edges: pcnt >= 3 guarantees pcnt - 1 >= 2, so no wrap branch is needed.
		#no_bounds_check for k in 0 ..< (pcnt - 1) {
			vn := u64(out_vidx[pbase + k + 1])
			bx := vert_x[vn]
			by := vert_y[vn]
			minx := bx if bx < ax else ax
			biased := u64(minx + S_EDGE_KEY_BIAS)
			key_bits |= biased
			edge_key[w] = i64((biased << 32) | w)
			edge_ax[w] = ax
			edge_ay[w] = ay
			edge_bx[w] = bx
			edge_by[w] = by
			edge_path[w] = u32(i)
			edge_local[w] = u32(k)
			edge_mod[w] = mod_flag
			w += 1
			ax = bx
			ay = by
		}
		// Peeled closing edge: (last, first). Exactly the k == pcnt - 1 iteration.
		{
			bx := first_x
			by := first_y
			minx := bx if bx < ax else ax
			biased := u64(minx + S_EDGE_KEY_BIAS)
			key_bits |= biased
			edge_key[w] = i64((biased << 32) | w)
			edge_ax[w] = ax
			edge_ay[w] = ay
			edge_bx[w] = bx
			edge_by[w] = by
			edge_path[w] = u32(i)
			edge_local[w] = u32(pcnt - 1)
			edge_mod[w] = mod_flag
			w += 1
		}
	}
	// Gather the scan keys in sorted order: edge_max_x becomes the sorted min_x and
	// edge_min_y/edge_max_y the matching y extents, so the scan has no indirection.
	edge_order := ctx.edge_order[:]
	sorted_min_x := edge_key
	sorted_min_y := ctx.edge_min_y[:]
	sorted_max_y := ctx.edge_max_y[:]
	if key_bits < 1 << 31 {
		s_sort_packed_keys(edge_key, n_edges)
		#no_bounds_check for i in 0 ..< n_edges {
			key := u64(edge_key[i])
			e := key & 0xffff_ffff
			edge_order[i] = u32(e)
			sorted_min_x[i] = i64(key >> 32) - S_EDGE_KEY_BIAS
			ya, yb := edge_ay[e], edge_by[e]
			if yb < ya {
				ya, yb = yb, ya
			}
			sorted_min_y[i] = ya
			sorted_max_y[i] = yb
		}
	} else {
		raw_min_x := ctx.edge_min_x[:]
		#no_bounds_check for e in 0 ..< n_edges {
			raw_min_x[e] = min(edge_ax[e], edge_bx[e])
		}
		s_sort_edges_by_min_x(ctx, n_edges)
		#no_bounds_check for i in 0 ..< n_edges {
			e := u64(edge_order[i])
			sorted_min_x[i] = raw_min_x[e]
			sorted_min_y[i] = min(edge_ay[e], edge_by[e])
			sorted_max_y[i] = max(edge_ay[e], edge_by[e])
		}
	}
	#no_bounds_check for i in 0 ..< n_edges {
		ei := u64(edge_order[i])
		a_min_y := sorted_min_y[i]
		a_max_y := sorted_max_y[i]
		a_ax := edge_ax[ei]
		a_ay := edge_ay[ei]
		a_bx := edge_bx[ei]
		a_by := edge_by[ei]
		a_max_x := a_ax if a_bx < a_ax else a_bx
		pa := edge_path[ei]
		la := edge_local[ei]
		ma := edge_mod[ei]
		#no_bounds_check pa_pcnt := out_path_v_count[p_start + u64(pa)]
		#no_bounds_check for j in (i + 1) ..< n_edges {
			if sorted_min_x[j] > a_max_x {break}
			if sorted_max_y[j] < a_min_y {continue}
			if sorted_min_y[j] > a_max_y {continue}
			ej := u64(edge_order[j])
			mb := edge_mod[ej]
			if ma == 0 && mb == 0 {continue}
			pb := edge_path[ej]
			if pa == pb {
				lb := edge_local[ej]
				if la + 1 == lb || lb + 1 == la || (la == 0 && lb + 1 == pa_pcnt) || (lb == 0 && la + 1 == pa_pcnt) {
					continue
				}
			}
			b_ax := edge_ax[ej]
			b_ay := edge_ay[ej]
			b_bx := edge_bx[ej]
			b_by := edge_by[ej]
			if s_seg_intersect(a_ax, a_ay, a_bx, a_by, b_ax, b_ay, b_bx, b_by) {
				return false
			}
		}
	}
	return true
}

s_path_self_intersects :: proc(ctx: ^Simp_Ctx, base, cnt: u64) -> bool {
	if cnt <= 3 {return false}
	out_vidx := ctx.out_vidx[:]
	vert_x := ctx.vert_x[:]
	vert_y := ctx.vert_y[:]
	#no_bounds_check for li in 0 ..< (cnt - 2) {
		va := u64(out_vidx[base + li])
		vb := u64(out_vidx[base + li + 1])
		ax := vert_x[va]
		ay := vert_y[va]
		bx := vert_x[vb]
		by := vert_y[vb]
		stop := (cnt - 1) if li == 0 else cnt
		for ri in (li + 2) ..< stop {
			r_next := u64(0) if ri + 1 >= cnt else (ri + 1)
			vc := u64(out_vidx[base + ri])
			vd := u64(out_vidx[base + r_next])
			if s_seg_intersect(ax, ay, bx, by, vert_x[vc], vert_y[vc], vert_x[vd], vert_y[vd]) {
				return true
			}
		}
	}
	return false
}

s_paths_touch :: proc(ctx: ^Simp_Ctx, base_a, cnt_a: u64, kind_a: u8, base_b, cnt_b: u64, kind_b: u8) -> bool {
	ba, ca, ka := base_a, cnt_a, kind_a
	bb, cb, kb := base_b, cnt_b, kind_b
	if ka != 2 && kb != 2 {
		if ka != 1 || ca < 3 || kb != 1 || cb < 3 {return true}
	}
	if ca == 0 || cb == 0 {return false}
	if ka == 2 && kb != 2 {
		ba, bb = bb, ba
		ca, cb = cb, ca
		ka, kb = kb, ka
	}
	a_closed := ka != 2
	b_closed := kb != 2
	b_edges := cb
	if !b_closed {
		if cb < 2 {return false}
		b_edges = cb - 1
	}
	a_edges := ca
	if !a_closed {
		if ca < 2 {return false}
		a_edges = ca - 1
	}
	out_vidx := ctx.out_vidx[:]
	vert_x := ctx.vert_x[:]
	vert_y := ctx.vert_y[:]
	#no_bounds_check for i in 0 ..< b_edges {
		i_next := u64(0) if i + 1 >= cb else (i + 1)
		v0 := u64(out_vidx[bb + i])
		v1 := u64(out_vidx[bb + i_next])
		ax := vert_x[v0]
		ay := vert_y[v0]
		bx := vert_x[v1]
		by := vert_y[v1]
		#no_bounds_check for j in 0 ..< a_edges {
			j_next := u64(0) if j + 1 >= ca else (j + 1)
			v2 := u64(out_vidx[ba + j])
			v3 := u64(out_vidx[ba + j_next])
			if s_seg_intersect(ax, ay, bx, by, vert_x[v2], vert_y[v2], vert_x[v3], vert_y[v3]) {
				return true
			}
		}
	}
	return false
}

s_same_containment :: proc(ctx: ^Simp_Ctx, orig_outer, prop_outer, orig_inner, prop_inner: u64) -> bool {
	path_v_count := ctx.path_v_count[:]
	out_path_v_count := ctx.out_path_v_count[:]
	path_v_offset := ctx.path_v_offset[:]
	out_path_v_offset := ctx.out_path_v_offset[:]
	in_path_vidx := ctx.in_path_vidx[:]
	out_vidx := ctx.out_vidx[:]
	vert_x := ctx.vert_x[:]
	vert_y := ctx.vert_y[:]
	#no_bounds_check orig_o_cnt := u64(path_v_count[orig_outer])
	#no_bounds_check prop_o_cnt := u64(out_path_v_count[orig_outer])
	#no_bounds_check orig_o_base := u64(path_v_offset[orig_outer])
	#no_bounds_check prop_o_base := u64(out_path_v_offset[orig_outer])
	#no_bounds_check orig_i_vi := u64(in_path_vidx[path_v_offset[orig_inner]])
	#no_bounds_check prop_i_vi := u64(out_vidx[out_path_v_offset[orig_inner]])
	#no_bounds_check opx := vert_x[orig_i_vi]
	#no_bounds_check opy := vert_y[orig_i_vi]
	#no_bounds_check ppx := vert_x[prop_i_vi]
	#no_bounds_check ppy := vert_y[prop_i_vi]
	// Identical vertex count and identical anchor coordinates: containment cannot have
	// changed, so decide before touching any of the 8 bbox arrays.
	if orig_o_cnt == prop_o_cnt && opx == ppx && opy == ppy {return true}
	orig_min_x := ctx.orig_min_x[:]
	orig_max_x := ctx.orig_max_x[:]
	orig_min_y := ctx.orig_min_y[:]
	orig_max_y := ctx.orig_max_y[:]
	prop_min_x := ctx.prop_min_x[:]
	prop_max_x := ctx.prop_max_x[:]
	prop_min_y := ctx.prop_min_y[:]
	prop_max_y := ctx.prop_max_y[:]
	#no_bounds_check o_in := opx >= orig_min_x[prop_outer] && opx <= orig_max_x[prop_outer] &&
	        opy >= orig_min_y[prop_outer] && opy <= orig_max_y[prop_outer]
	#no_bounds_check p_in := ppx >= prop_min_x[prop_outer] && ppx <= prop_max_x[prop_outer] &&
	        ppy >= prop_min_y[prop_outer] && ppy <= prop_max_y[prop_outer]
	if !o_in && !p_in {return true}
	before := i32(0)
	if o_in {before = s_point_in_poly_in(ctx, orig_o_base, orig_o_cnt, opx, opy)}
	after := i32(0)
	if p_in {after = s_point_in_poly_out(ctx, prop_o_base, prop_o_cnt, ppx, ppy)}
	return before == after
}

s_layer_preserves_topology :: proc(ctx: ^Simp_Ctx, p_start, npaths: u64) -> bool {
	if npaths == 0 {return true}
	if u64(len(ctx.prop_min_x)) < npaths {resize(&ctx.prop_min_x, int(npaths))}
	if u64(len(ctx.prop_min_y)) < npaths {resize(&ctx.prop_min_y, int(npaths))}
	if u64(len(ctx.prop_max_x)) < npaths {resize(&ctx.prop_max_x, int(npaths))}
	if u64(len(ctx.prop_max_y)) < npaths {resize(&ctx.prop_max_y, int(npaths))}
	if u64(len(ctx.orig_min_x)) < npaths {resize(&ctx.orig_min_x, int(npaths))}
	if u64(len(ctx.orig_min_y)) < npaths {resize(&ctx.orig_min_y, int(npaths))}
	if u64(len(ctx.orig_max_x)) < npaths {resize(&ctx.orig_max_x, int(npaths))}
	if u64(len(ctx.orig_max_y)) < npaths {resize(&ctx.orig_max_y, int(npaths))}

	prop_min_x := ctx.prop_min_x[:]
	prop_min_y := ctx.prop_min_y[:]
	prop_max_x := ctx.prop_max_x[:]
	prop_max_y := ctx.prop_max_y[:]
	orig_min_x := ctx.orig_min_x[:]
	orig_min_y := ctx.orig_min_y[:]
	orig_max_x := ctx.orig_max_x[:]
	orig_max_y := ctx.orig_max_y[:]
	out_path_v_count := ctx.out_path_v_count[:]
	out_path_v_offset := ctx.out_path_v_offset[:]
	path_v_count := ctx.path_v_count[:]
	path_v_offset := ctx.path_v_offset[:]
	path_kind := ctx.path_kind[:]
	in_path_vidx := ctx.in_path_vidx[:]
	out_vidx := ctx.out_vidx[:]
	vert_x := ctx.vert_x[:]
	vert_y := ctx.vert_y[:]

	#no_bounds_check for i in 0 ..< npaths {
		p_idx := p_start + i
		pcnt := u64(out_path_v_count[p_idx])
		if pcnt == 0 {
			prop_min_x[i] = 0; prop_min_y[i] = 0
			prop_max_x[i] = 0; prop_max_y[i] = 0
			orig_min_x[i] = 0; orig_min_y[i] = 0
			orig_max_x[i] = 0; orig_max_y[i] = 0
			continue
		}
		pbase := u64(out_path_v_offset[p_idx])
		v0 := u64(out_vidx[pbase])
		minx := vert_x[v0]; maxx := minx
		miny := vert_y[v0]; maxy := miny
		for k in 1 ..< pcnt {
			vk := u64(out_vidx[pbase + k])
			x := vert_x[vk]; y := vert_y[vk]
			if x < minx {minx = x} else if x > maxx {maxx = x}
			if y < miny {miny = y} else if y > maxy {maxy = y}
		}
		prop_min_x[i] = minx; prop_min_y[i] = miny
		prop_max_x[i] = maxx; prop_max_y[i] = maxy
		ocnt := u64(path_v_count[p_idx])
		if ocnt == pcnt {
			orig_min_x[i] = minx; orig_min_y[i] = miny
			orig_max_x[i] = maxx; orig_max_y[i] = maxy
		} else {
			obase := u64(path_v_offset[p_idx])
			ov0 := u64(in_path_vidx[obase])
			ominx := vert_x[ov0]; omaxx := ominx
			ominy := vert_y[ov0]; omaxy := ominy
			for k in 1 ..< ocnt {
				ovk := u64(in_path_vidx[obase + k])
				ox := vert_x[ovk]; oy := vert_y[ovk]
				if ox < ominx {ominx = ox} else if ox > omaxx {omaxx = ox}
				if oy < ominy {ominy = oy} else if oy > omaxy {omaxy = oy}
			}
			orig_min_x[i] = ominx; orig_min_y[i] = ominy
			orig_max_x[i] = omaxx; orig_max_y[i] = omaxy
		}
	}

	total_edges := u64(0)
	#no_bounds_check for i in 0 ..< npaths {
		p_idx := p_start + i
		pcnt := u64(out_path_v_count[p_idx])
		if path_kind[p_idx] == 1 && pcnt >= 3 {
			total_edges += pcnt
		}
	}

	edges_checked := false
	if total_edges >= 32 &&
	   total_edges <= u64(len(ctx.edge_order)) &&
	   total_edges <= u64(len(ctx.edge_min_x)) &&
	   total_edges <= u64(len(ctx.edge_max_x)) &&
	   total_edges <= u64(len(ctx.edge_min_y)) &&
	   total_edges <= u64(len(ctx.edge_max_y)) &&
	   total_edges <= u64(len(ctx.edge_ax)) &&
	   total_edges <= u64(len(ctx.edge_ay)) &&
	   total_edges <= u64(len(ctx.edge_bx)) &&
	   total_edges <= u64(len(ctx.edge_by)) &&
	   total_edges <= u64(len(ctx.edge_path)) &&
	   total_edges <= u64(len(ctx.edge_local)) &&
	   total_edges <= u64(len(ctx.edge_mod)) {
		if !s_all_loops_sweep(ctx, p_start, npaths, total_edges) {return false}
		edges_checked = true
	}

	if !edges_checked {
		#no_bounds_check for i in 0 ..< npaths {
			p_idx := p_start + i
			if out_path_v_count[p_idx] == path_v_count[p_idx] {continue}
			if s_path_self_intersects(ctx, u64(out_path_v_offset[p_idx]), u64(out_path_v_count[p_idx])) {
				return false
			}
		}
	}

	if npaths < 2 {return true}

	s_sort_paths_by_min_x(ctx, npaths)
	sort_idx := ctx.sort_idx[:]
	#no_bounds_check for i in 0 ..< npaths {
		a := u64(sort_idx[i])
		pa := p_start + a
		acnt := u64(out_path_v_count[pa])
		if acnt == 0 {continue}
		a_max_x := orig_max_x[a]
		a_min_y := orig_min_y[a]
		a_max_y := orig_max_y[a]
		for j in (i + 1) ..< npaths {
			b := u64(sort_idx[j])
			if orig_min_x[b] > a_max_x {break}
			if orig_max_y[b] < a_min_y || orig_min_y[b] > a_max_y {continue}
			pb := p_start + b
			bcnt := u64(out_path_v_count[pb])
			if bcnt == 0 {continue}
			if acnt == u64(path_v_count[pa]) && bcnt == u64(path_v_count[pb]) {continue}
			ka := path_kind[pa]
			kb := path_kind[pb]
			both_loops := ka == 1 && acnt >= 3 && kb == 1 && bcnt >= 3
			if !edges_checked || !both_loops {
				if ka != 2 && kb != 2 && !both_loops {return false}
				if s_bounds_overlap(
					prop_min_x[a], prop_min_y[a], prop_max_x[a], prop_max_y[a],
					prop_min_x[b], prop_min_y[b], prop_max_x[b], prop_max_y[b],
				) {
					if s_paths_touch(ctx, u64(out_path_v_offset[pa]), acnt, ka, u64(out_path_v_offset[pb]), bcnt, kb) {
						return false
					}
				}
			}
			if !both_loops {continue}
			if !s_same_containment(ctx, pa, a, pb, b) {return false}
			if !s_same_containment(ctx, pb, b, pa, a) {return false}
		}
	}
	return true
}

s_emit_layer_paths :: proc(ctx: ^Simp_Ctx, layer_idx, vidx_write, sidx_write: u64, simplify: bool) -> u64 {
	layer_path_offset := ctx.layer_path_offset[:]
	layer_path_count := ctx.layer_path_count[:]
	path_v_offset := ctx.path_v_offset[:]
	path_v_count := ctx.path_v_count[:]
	path_s_offset := ctx.path_s_offset[:]
	path_s_count := ctx.path_s_count[:]
	path_kind := ctx.path_kind[:]
	in_path_area_lo := ctx.in_path_area_lo[:]
	in_path_area_hi := ctx.in_path_area_hi[:]
	in_path_winding := ctx.in_path_winding[:]
	in_path_vidx_all := ctx.in_path_vidx[:]
	vert_x_all := ctx.vert_x[:]
	vert_y_all := ctx.vert_y[:]
	vert_degree_all := ctx.vert_degree[:]
	p_start := u64(layer_path_offset[layer_idx])
	p_count := u64(layer_path_count[layer_idx])
	cur_vidx := vidx_write
	cur_sidx := sidx_write
	changed_count := u64(0)
	for i in 0 ..< p_count {
		p_idx := p_start + i
		v_start := u64(path_v_offset[p_idx])
		v_cnt := u64(path_v_count[p_idx])
		s_start := u64(path_s_offset[p_idx])
		s_cnt := u64(path_s_count[p_idx])
		kind := path_kind[p_idx]
		orig_lo := in_path_area_lo[p_idx]
		orig_hi := in_path_area_hi[p_idx]
		out_lo := orig_lo
		out_hi := orig_hi
		out_wind := in_path_winding[p_idx]
		used_simp := false
		kept_total := u64(0)
		s_grow_emit(ctx, v_cnt, s_cnt, cur_vidx + v_cnt, cur_sidx + s_cnt)

		if simplify && kind == 1 && v_cnt > 4 {
			pts_x := ctx.pts_x[:]
			pts_y := ctx.pts_y[:]
			ring_vidx := in_path_vidx_all[v_start:v_start + v_cnt]
			// OR of magnitudes: an upper bound on the max |coord|. It only selects between
			// the i64 and i128 area accumulators, which are both exact.
			max_coord := i64(0)
			#no_bounds_check for k in 0 ..< v_cnt {
				vi := u64(ring_vidx[k])
				x := vert_x_all[vi]
				y := vert_y_all[vi]
				pts_x[k] = f64(x)
				pts_y[k] = f64(y)
				ax := -x if x < 0 else x
				ay := -y if y < 0 else y
				max_coord |= ax | ay
			}
			if ctx.algorithm == 0 {
				s_rdp_simplify_ring_fused(ctx, v_cnt)
			} else {
				s_vw_simplify_ring_lazy(ctx, v_cnt)
			}
			keep_s := ctx.keep[:]
			vx_s := vert_x_all
			vy_s := vert_y_all
			vdeg_s := vert_degree_all
			// Kept vertices are written speculatively; a rejected ring overwrites them below.
			emit_vidx := ctx.out_vidx[cur_vidx:cur_vidx + v_cnt]
			kept_count := u64(0)
			junction_removed := false
			area_lo := u64(0)
			area_hi := i64(0)
			if max_coord <= 2_097_152 && v_cnt <= 524_288 {
				area64 := i64(0)
				fx, fy, px, py := i64(0), i64(0), i64(0), i64(0)
				#no_bounds_check for k in 0 ..< v_cnt {
					v := ring_vidx[k]
					vi := u64(v)
					if keep_s[k] == 0 {
						if vdeg_s[vi] > 2 {junction_removed = true}
						continue
					}
					x := vx_s[vi]
					y := vy_s[vi]
					if kept_count == 0 {
						fx, fy = x, y
					}
					emit_vidx[kept_count] = v
					area64 += px * y - x * py
					px, py = x, y
					kept_count += 1
				}
				area64 += px * fy - fx * py
				area_lo = u64(area64)
				if area64 < 0 {area_hi = -1}
			} else {
				acc := i128(0)
				fx, fy, px, py := i64(0), i64(0), i64(0), i64(0)
				#no_bounds_check for k in 0 ..< v_cnt {
					v := ring_vidx[k]
					vi := u64(v)
					if keep_s[k] == 0 {
						if vdeg_s[vi] > 2 {junction_removed = true}
						continue
					}
					x := vx_s[vi]
					y := vy_s[vi]
					if kept_count == 0 {
						fx, fy = x, y
					}
					emit_vidx[kept_count] = v
					acc += i128(px) * i128(y) - i128(x) * i128(py)
					px, py = x, y
					kept_count += 1
				}
				acc += i128(px) * i128(fy) - i128(fx) * i128(py)
				area_lo = u64(acc)
				area_hi = i64(acc >> 64)
			}
			orig_pos := orig_hi > 0 || (orig_hi == 0 && orig_lo > 0)
			orig_neg := orig_hi < 0
			kept_pos := area_hi > 0 || (area_hi == 0 && area_lo > 0)
			kept_neg := area_hi < 0
			same_sign := (orig_pos && kept_pos) || (orig_neg && kept_neg)
			if kept_count >= 3 && kept_count < v_cnt && s_cnt <= v_cnt && same_sign && !junction_removed {
				out_lo = area_lo
				out_hi = area_hi
				out_wind = 1 if kept_pos else -1
				used_simp = true
				kept_total = kept_count
				changed_count += 1
			}
		}

		new_v_off := cur_vidx
		new_s_off := cur_sidx
		out_path_v_offset_w := ctx.out_path_v_offset[:]
		out_path_v_count_w := ctx.out_path_v_count[:]
		out_path_s_offset_w := ctx.out_path_s_offset[:]
		out_path_s_count_w := ctx.out_path_s_count[:]
		out_path_area_lo_w := ctx.out_path_area_lo[:]
		out_path_area_hi_w := ctx.out_path_area_hi[:]
		out_path_winding_w := ctx.out_path_winding[:]
		out_vidx := ctx.out_vidx[:]
		in_pv := ctx.in_path_vidx[:]
		out_sidx := ctx.out_sidx[:]
		in_ps := ctx.in_path_sidx[:]
		keep := ctx.keep[:]
		if used_simp {
			// Kept vertices were already compacted into out_vidx by the area pass.
			cur_vidx += kept_total
			#no_bounds_check for k in 0 ..< s_cnt {
				if keep[k] == 0 {continue}
				out_sidx[cur_sidx] = in_ps[s_start + k]
				cur_sidx += 1
			}
		} else {
			copy(out_vidx[cur_vidx:], in_pv[v_start:v_start + v_cnt])
			cur_vidx += v_cnt
			copy(out_sidx[cur_sidx:], in_ps[s_start:s_start + s_cnt])
			cur_sidx += s_cnt
		}

		out_path_v_offset_w[p_idx] = u32(new_v_off)
		out_path_v_count_w[p_idx] = u32(cur_vidx - new_v_off)
		out_path_s_offset_w[p_idx] = u32(new_s_off)
		out_path_s_count_w[p_idx] = u32(cur_sidx - new_s_off)
		out_path_area_lo_w[p_idx] = out_lo
		out_path_area_hi_w[p_idx] = out_hi
		out_path_winding_w[p_idx] = out_wind
	}
	ctx.out_layer_vidx_count[layer_idx] = u32(cur_vidx - vidx_write)
	ctx.out_layer_sidx_count[layer_idx] = u32(cur_sidx - sidx_write)
	return changed_count
}

m2_simplify_all :: proc(ctx: ^Simp_Ctx) -> i32 {
	if ctx.algorithm != 0 && ctx.algorithm != 1 {return -1}
	if ctx.tol_sq < 0.0 || s_is_nan_f64(ctx.tol_sq) || s_is_inf_f64(ctx.tol_sq) {return -2}
	if ctx.max_area_um2 < 0.0 || s_is_nan_f64(ctx.max_area_um2) || s_is_inf_f64(ctx.max_area_um2) {return -2}
	if ctx.max_chord_sq < 0.0 || s_is_nan_f64(ctx.max_chord_sq) || s_is_inf_f64(ctx.max_chord_sq) {return -2}

	n_layers := u64(len(ctx.layer_path_offset))
	n_verts := u64(len(ctx.vert_x))
	n_paths := u64(len(ctx.path_kind))
	if u64(len(ctx.layer_path_count)) != n_layers || u64(len(ctx.vert_y)) != n_verts || u64(len(ctx.vert_degree)) != n_verts {
		return -3
	}
	if u64(len(ctx.v_seen)) < n_verts || u64(len(ctx.v_remap)) < n_verts {return -4}
	if u64(len(ctx.out_path_v_offset)) < n_paths ||
	   u64(len(ctx.out_path_v_count)) < n_paths ||
	   u64(len(ctx.out_path_s_offset)) < n_paths ||
	   u64(len(ctx.out_path_s_count)) < n_paths ||
	   u64(len(ctx.out_path_area_lo)) < n_paths ||
	   u64(len(ctx.out_path_area_hi)) < n_paths ||
	   u64(len(ctx.out_path_winding)) < n_paths ||
	   u64(len(ctx.out_layer_v_start)) < n_layers ||
	   u64(len(ctx.out_layer_v_count)) < n_layers ||
	   u64(len(ctx.out_layer_vidx_start)) < n_layers ||
	   u64(len(ctx.out_layer_vidx_count)) < n_layers ||
	   u64(len(ctx.out_layer_sidx_start)) < n_layers ||
	   u64(len(ctx.out_layer_sidx_count)) < n_layers ||
	   u64(len(ctx.out_layer_rolled_back)) < n_layers {
		return -5
	}

	ctx.out_total_verts = 0
	ctx.out_total_vidx = 0
	ctx.out_total_sidx = 0
	ctx.out_simplified_paths = 0
	ctx.out_rolled_back_layers = 0
	v_seen_zero := ctx.v_seen[:]
	#no_bounds_check for i in 0 ..< n_verts {v_seen_zero[i] = 0}

	v_write := u64(0)
	vidx_write := u64(0)
	sidx_write := u64(0)
	total_simp := u64(0)
	total_rb := u64(0)

	layer_path_offset_m := ctx.layer_path_offset[:]
	layer_path_count_m := ctx.layer_path_count[:]
	out_layer_rolled_back_s := ctx.out_layer_rolled_back[:]
	for layer_idx in 0 ..< n_layers {
		out_layer_rolled_back_s[layer_idx] = 0
		p_start := u64(layer_path_offset_m[layer_idx])
		p_count := u64(layer_path_count_m[layer_idx])
		changed := s_emit_layer_paths(ctx, layer_idx, vidx_write, sidx_write, true)
		if changed > 0 {
			if s_layer_preserves_topology(ctx, p_start, p_count) {
				total_simp += changed
			} else {
				total_rb += 1
				out_layer_rolled_back_s[layer_idx] = 1
				_ = s_emit_layer_paths(ctx, layer_idx, vidx_write, sidx_write, false)
			}
		}

		l_vidx_cnt := u64(ctx.out_layer_vidx_count[layer_idx])
		l_sidx_cnt := u64(ctx.out_layer_sidx_count[layer_idx])
		stamp := u32(layer_idx + 1)
		l_vcnt := u64(0)
		if u64(len(ctx.out_layer_verts)) < v_write + l_vidx_cnt {resize(&ctx.out_layer_verts, int(v_write + l_vidx_cnt))}
		out_vidx_all := ctx.out_vidx[:]
		v_seen := ctx.v_seen[:]
		v_remap := ctx.v_remap[:]
		out_layer_verts := ctx.out_layer_verts[:]
		// v_remap holds the already-rebased index; it is only read under this layer's stamp.
		#no_bounds_check for pos in vidx_write ..< (vidx_write + l_vidx_cnt) {
			old_v := out_vidx_all[pos]
			old_vi := u64(old_v)
			if v_seen[old_vi] != stamp {
				v_seen[old_vi] = stamp
				w := v_write + l_vcnt
				new_v := u32(w)
				v_remap[old_vi] = new_v
				out_layer_verts[w] = old_v
				l_vcnt += 1
				out_vidx_all[pos] = new_v
			} else {
				out_vidx_all[pos] = v_remap[old_vi]
			}
		}

		out_layer_v_start_s := ctx.out_layer_v_start[:]
		out_layer_v_count_s := ctx.out_layer_v_count[:]
		out_layer_vidx_start_s := ctx.out_layer_vidx_start[:]
		out_layer_sidx_start_s := ctx.out_layer_sidx_start[:]
		out_layer_v_start_s[layer_idx] = u32(v_write)
		out_layer_v_count_s[layer_idx] = u32(l_vcnt)
		out_layer_vidx_start_s[layer_idx] = u32(vidx_write)
		out_layer_sidx_start_s[layer_idx] = u32(sidx_write)
		v_write += l_vcnt
		vidx_write += l_vidx_cnt
		sidx_write += l_sidx_cnt
	}

	ctx.out_total_verts = v_write
	ctx.out_total_vidx = vidx_write
	ctx.out_total_sidx = sidx_write
	ctx.out_simplified_paths = total_simp
	ctx.out_rolled_back_layers = total_rb
	return 0
}

// Populates a `Simp_Ctx` from flattened `Topo_Result` SoA arrays (matches `prepare_simp_ctx` in `main.blood`).
simp_prepare_ctx :: proc(
	ctx: ^Simp_Ctx,
	lpo, lpc: []u32,
	vx, vy: []i64,
	vdeg: []u32,
	pk: []u8,
	pvo, pvc, pso, psc: []u32,
	palo: []u64,
	pahi: []i64,
	pw: []i8,
	pvidx, psidx: []u32,
	algo: i32,
	tol_um: f64,
) {
	ctx.algorithm = algo
	ctx.tol_sq = tol_um * tol_um
	ctx.max_area_um2 = tol_um * tol_um * 4.0
	ctx.max_chord_sq = tol_um * tol_um

	n_layers := len(lpo)
	n_verts := len(vx)
	n_paths := len(pk)
	n_vidx := len(pvidx)
	n_sidx := len(psidx)

	max_loop_v := u64(16)
	max_layer_p := u64(1)
	max_layer_e := u64(1)

	clear(&ctx.layer_path_offset); clear(&ctx.layer_path_count)
	for li in 0 ..< n_layers {
		append(&ctx.layer_path_offset, lpo[li])
		append(&ctx.layer_path_count, lpc[li])
		pc := u64(lpc[li])
		if pc > max_layer_p {max_layer_p = pc}
		le := u64(0)
		ps := u64(lpo[li])
		for k in 0 ..< pc {
			pp := ps + k
			vc := u64(pvc[pp])
			if vc > max_loop_v {max_loop_v = vc}
			if pk[pp] == 1 {le += vc}
		}
		if le > max_layer_e {max_layer_e = le}
	}

	clear(&ctx.vert_x); clear(&ctx.vert_y); clear(&ctx.vert_degree)
	append(&ctx.vert_x, ..vx)
	append(&ctx.vert_y, ..vy)
	append(&ctx.vert_degree, ..vdeg)

	clear(&ctx.path_kind); clear(&ctx.path_v_offset); clear(&ctx.path_v_count)
	clear(&ctx.path_s_offset); clear(&ctx.path_s_count)
	clear(&ctx.in_path_area_lo); clear(&ctx.in_path_area_hi); clear(&ctx.in_path_winding)
	append(&ctx.path_kind, ..pk)
	append(&ctx.path_v_offset, ..pvo)
	append(&ctx.path_v_count, ..pvc)
	append(&ctx.path_s_offset, ..pso)
	append(&ctx.path_s_count, ..psc)
	append(&ctx.in_path_area_lo, ..palo)
	append(&ctx.in_path_area_hi, ..pahi)
	append(&ctx.in_path_winding, ..pw)

	clear(&ctx.in_path_vidx); append(&ctx.in_path_vidx, ..pvidx)
	clear(&ctx.in_path_sidx); append(&ctx.in_path_sidx, ..psidx)

	vidx_cap := max(1, n_vidx)
	sidx_cap := max(1, n_sidx)
	resize(&ctx.out_path_v_offset, n_paths)
	resize(&ctx.out_path_v_count, n_paths)
	resize(&ctx.out_path_s_offset, n_paths)
	resize(&ctx.out_path_s_count, n_paths)
	resize(&ctx.out_path_area_lo, n_paths)
	resize(&ctx.out_path_area_hi, n_paths)
	resize(&ctx.out_path_winding, n_paths)
	resize(&ctx.out_vidx, vidx_cap)
	resize(&ctx.out_sidx, sidx_cap)
	resize(&ctx.out_layer_v_start, n_layers)
	resize(&ctx.out_layer_v_count, n_layers)
	resize(&ctx.out_layer_vidx_start, n_layers)
	resize(&ctx.out_layer_vidx_count, n_layers)
	resize(&ctx.out_layer_sidx_start, n_layers)
	resize(&ctx.out_layer_sidx_count, n_layers)
	resize(&ctx.out_layer_verts, vidx_cap)
	resize(&ctx.out_layer_rolled_back, n_layers)

	mv := int(max_loop_v)
	mp := int(max_layer_p)
	me := int(max_layer_e)
	resize(&ctx.pts_x, mv); resize(&ctx.pts_y, mv); resize(&ctx.keep, mv)
	resize(&ctx.stack_lo, mv); resize(&ctx.stack_hi, mv)
	resize(&ctx.link_prev, mv); resize(&ctx.link_next, mv); resize(&ctx.link_pos, mv)
	resize(&ctx.heap_area, mv); resize(&ctx.heap_idx, mv)
	resize(&ctx.v_seen, n_verts); resize(&ctx.v_remap, n_verts)
	resize(&ctx.orig_min_x, mp); resize(&ctx.orig_min_y, mp)
	resize(&ctx.orig_max_x, mp); resize(&ctx.orig_max_y, mp)
	resize(&ctx.prop_min_x, mp); resize(&ctx.prop_min_y, mp)
	resize(&ctx.prop_max_x, mp); resize(&ctx.prop_max_y, mp)
	resize(&ctx.sort_idx, mp)
	resize(&ctx.edge_min_x, me); resize(&ctx.edge_max_x, me)
	resize(&ctx.edge_min_y, me); resize(&ctx.edge_max_y, me)
	resize(&ctx.edge_ax, me); resize(&ctx.edge_ay, me)
	resize(&ctx.edge_bx, me); resize(&ctx.edge_by, me)
	resize(&ctx.edge_path, me); resize(&ctx.edge_local, me)
	resize(&ctx.edge_mod, me); resize(&ctx.edge_order, me)
}
