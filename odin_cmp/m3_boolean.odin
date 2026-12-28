package main

// Exact 1:1 mirror of `src/m3_boolean.blood` lines 730..1387 using native Odin `i128`.

m3_boolean_eval_prefix :: proc(ctx: ^Bool_Ctx, n_sp, n_spts: u64) -> i32 {
	ctx.out_n_points = 0
	ctx.out_n_paths = 0
	ctx.out_error = 0
	if ctx.operation < 1 || ctx.operation > 4 || ctx.fill_rule < 0 || ctx.fill_rule > 3 {
		ctx.out_error = 1
		return 1
	}
	cap_sp := u64(len(ctx.subj_offset))
	n_cp := u64(len(ctx.clip_offset))
	cap_spts := u64(len(ctx.subj_px))
	n_cpts := u64(len(ctx.clip_px))
	if u64(len(ctx.subj_count)) != cap_sp || u64(len(ctx.subj_py)) != cap_spts ||
	   u64(len(ctx.clip_count)) != n_cp || u64(len(ctx.clip_py)) != n_cpts ||
	   n_sp > cap_sp || n_spts > cap_spts {
		ctx.out_error = 1
		return 1
	}
	if n_sp == 0 && n_cp == 0 {return 0}
	if ctx.operation == 1 && (n_sp == 0 || n_cp == 0) {return 0}
	if ctx.operation == 3 && n_sp == 0 {return 0}

	max_segs := u64(len(ctx.seg_ax))
	if u64(len(ctx.seg_ay)) < max_segs || u64(len(ctx.seg_bx)) < max_segs ||
	   u64(len(ctx.seg_by)) < max_segs || u64(len(ctx.seg_min_x)) < max_segs ||
	   u64(len(ctx.seg_max_x)) < max_segs || u64(len(ctx.seg_min_y)) < max_segs ||
	   u64(len(ctx.seg_max_y)) < max_segs || u64(len(ctx.seg_order)) < max_segs ||
	   u64(len(ctx.split_head)) < max_segs + 1 || u64(len(ctx.split_cnt)) < max_segs {
		ctx.out_error = 3
		return 3
	}
	max_splits_chk := u64(len(ctx.split_seg))
	if u64(len(ctx.split_t)) < max_splits_chk || u64(len(ctx.split_px)) < max_splits_chk ||
	   u64(len(ctx.split_py)) < max_splits_chk || u64(len(ctx.split_order)) < max_splits_chk {
		ctx.out_error = 3
		return 3
	}
	max_w_chk := u64(len(ctx.w_ax))
	max_b_chk := u64(len(ctx.b_ax))
	if u64(len(ctx.w_ay)) < max_w_chk || u64(len(ctx.w_bx)) < max_w_chk || u64(len(ctx.w_by)) < max_w_chk ||
	   u64(len(ctx.b_ay)) < max_b_chk || u64(len(ctx.b_bx)) < max_b_chk || u64(len(ctx.b_by)) < max_b_chk ||
	   u64(len(ctx.b_used)) < max_b_chk || u64(len(ctx.b_order)) < max_b_chk ||
	   u64(len(ctx.loop_px)) < max_b_chk || u64(len(ctx.loop_py)) < max_b_chk ||
	   u64(len(ctx.clean_px)) < max_b_chk || u64(len(ctx.clean_py)) < max_b_chk ||
	   u64(len(ctx.active_px)) < max_b_chk || u64(len(ctx.active_py)) < max_b_chk {
		ctx.out_error = 3
		return 3
	}
	max_rp_chk := u64(len(ctx.raw_px))
	max_rpath_chk := u64(len(ctx.raw_off))
	if u64(len(ctx.raw_py)) < max_rp_chk || u64(len(ctx.out_px)) < max_rp_chk || u64(len(ctx.out_py)) < max_rp_chk ||
	   u64(len(ctx.raw_cnt)) < max_rpath_chk || u64(len(ctx.raw_area_lo)) < max_rpath_chk ||
	   u64(len(ctx.raw_area_hi)) < max_rpath_chk || u64(len(ctx.raw_rot)) < max_rpath_chk ||
	   u64(len(ctx.sort_idx)) < max_rpath_chk || u64(len(ctx.out_offset)) < max_rpath_chk ||
	   u64(len(ctx.out_count)) < max_rpath_chk {
		ctx.out_error = 3
		return 3
	}

	lim := i64(1_000_000_000_000)
	n_segs := u64(0)
	s_off := ctx.subj_offset[:]
	s_cnt := ctx.subj_count[:]
	s_px := ctx.subj_px[:]
	s_py := ctx.subj_py[:]
	sg_ax := ctx.seg_ax[:]
	sg_ay := ctx.seg_ay[:]
	sg_bx := ctx.seg_bx[:]
	sg_by := ctx.seg_by[:]
	sg_mnx := ctx.seg_min_x[:]
	sg_mxx := ctx.seg_max_x[:]
	sg_mny := ctx.seg_min_y[:]
	sg_mxy := ctx.seg_max_y[:]
	#no_bounds_check {
	for pi in 0 ..< n_sp {
		off := s_off[pi]
		cnt := s_cnt[pi]
		if off > n_spts || cnt > n_spts - off {
			ctx.out_error = 1
			return 1
		}
		if cnt < 3 {continue}
		fx := s_px[off]
		fy := s_py[off]; cx := fx; cy := fy
		for k in 0 ..< cnt {
			nx := fx
			ny := fy
			if k + 1 < cnt {
				nx = s_px[off + k + 1]
				ny = s_py[off + k + 1]
			}
			if cx < -lim || cx > lim || cy < -lim || cy > lim || nx < -lim || nx > lim || ny < -lim || ny > lim {
				ctx.out_error = 4
				return 4
			}
			if cx != nx || cy != ny {
				if n_segs >= max_segs {ctx.out_error = 3; return 3}
				mnx, mxx := cx, nx
				if nx < cx {mnx, mxx = nx, cx}
				mny, mxy := cy, ny
				if ny < cy {mny, mxy = ny, cy}
				sg_ax[n_segs] = cx
				sg_ay[n_segs] = cy
				sg_bx[n_segs] = nx
				sg_by[n_segs] = ny
				sg_mnx[n_segs] = mnx
				sg_mxx[n_segs] = mxx
				sg_mny[n_segs] = mny
				sg_mxy[n_segs] = mxy
				n_segs += 1
			}
			cx, cy = nx, ny
		}
	}
	}
	subj_segs := n_segs
	c_off := ctx.clip_offset[:]
	c_cnt := ctx.clip_count[:]
	c_px := ctx.clip_px[:]
	c_py := ctx.clip_py[:]
	#no_bounds_check {
	for pi in 0 ..< n_cp {
		off := c_off[pi]
		cnt := c_cnt[pi]
		if off > n_cpts || cnt > n_cpts - off {
			ctx.out_error = 1
			return 1
		}
		if cnt < 3 {continue}
		fx := c_px[off]
		fy := c_py[off]; cx := fx; cy := fy
		for k in 0 ..< cnt {
			nx := fx
			ny := fy
			if k + 1 < cnt {
				nx = c_px[off + k + 1]
				ny = c_py[off + k + 1]
			}
			if cx < -lim || cx > lim || cy < -lim || cy > lim || nx < -lim || nx > lim || ny < -lim || ny > lim {
				ctx.out_error = 4
				return 4
			}
			if cx != nx || cy != ny {
				if n_segs >= max_segs {ctx.out_error = 3; return 3}
				mnx, mxx := cx, nx
				if nx < cx {mnx, mxx = nx, cx}
				mny, mxy := cy, ny
				if ny < cy {mny, mxy = ny, cy}
				sg_ax[n_segs] = cx
				sg_ay[n_segs] = cy
				sg_bx[n_segs] = nx
				sg_by[n_segs] = ny
				sg_mnx[n_segs] = mnx
				sg_mxx[n_segs] = mxx
				sg_mny[n_segs] = mny
				sg_mxy[n_segs] = mxy
				n_segs += 1
			}
			cx, cy = nx, ny
		}
	}
	}
	if n_segs == 0 {return 0}

	_ = b_sort_segs(ctx, n_segs)
	max_splits := u64(len(ctx.split_seg))
	n_splits := u64(0)
	seg_order := ctx.seg_order[:]
	seg_ax := ctx.seg_ax[:]
	seg_ay := ctx.seg_ay[:]
	seg_bx := ctx.seg_bx[:]
	seg_by := ctx.seg_by[:]
	seg_min_x := ctx.seg_min_x[:]
	seg_max_x := ctx.seg_max_x[:]
	seg_min_y := ctx.seg_min_y[:]
	seg_max_y := ctx.seg_max_y[:]
	split_seg := ctx.split_seg[:]
	split_t := ctx.split_t[:]
	split_px := ctx.split_px[:]
	split_py := ctx.split_py[:]

	// `seg_order` is a permutation of `0..<n_segs` (written by `b_sort_segs`) and
	// every seg_*/split_* array was length-checked `>= max_segs` above, so all of
	// these indices are provably in bounds.
	#no_bounds_check {
	for oi in 0 ..< n_segs {
		i := u64(seg_order[oi])
		a_ax := seg_ax[i]
		a_ay := seg_ay[i]
		a_bx := seg_bx[i]
		a_by := seg_by[i]
		a_max_x := seg_max_x[i]
		a_min_x := seg_min_x[i]
		a_min_y := seg_min_y[i]
		a_max_y := seg_max_y[i]
		dax := a_bx - a_ax
		day := a_by - a_ay
		FAST_LIM :: i64(2_000_000_000)
		a_fast := dax >= -FAST_LIM && dax <= FAST_LIM && day >= -FAST_LIM && day <= FAST_LIM
		for oj in (oi + 1) ..< n_segs {
			j := u64(seg_order[oj])
			if seg_min_x[j] > a_max_x {break}
			if seg_max_y[j] < a_min_y || seg_min_y[j] > a_max_y {continue}
			b_ax := seg_ax[j]
			b_ay := seg_ay[j]
			b_bx := seg_bx[j]
			b_by := seg_by[j]
			dbx := b_bx - b_ax
			dby := b_by - b_ay
			rx := b_ax - a_ax
			ry := b_ay - a_ay
			if a_fast &&
			   dbx >= -FAST_LIM && dbx <= FAST_LIM && dby >= -FAST_LIM && dby <= FAST_LIM &&
			   rx >= -FAST_LIM && rx <= FAST_LIM && ry >= -FAST_LIM && ry <= FAST_LIM {
				den64 := dax * dby - day * dbx
				if den64 != 0 {
					neg := den64 < 0
					na64 := rx * dby - ry * dbx
					if neg {
						den64 = -den64
						na64 = -na64
					}
					if na64 < 0 || na64 > den64 {continue}
					nb64 := rx * day - ry * dax
					if neg {nb64 = -nb64}
					if nb64 < 0 || nb64 > den64 {continue}
					sa_f := na64 != 0 && na64 != den64
					sb_f := nb64 != 0 && nb64 != den64
					if !sa_f && !sb_f {continue}
					px_f, py_f: i64
					if na64 <= FAST_LIM && den64 <= 4_000_000_000_000_000_000 {
						ox_n := dax * na64
						qx := ox_n / den64
						rx_r := ox_n - qx * den64
						px_f = a_ax + qx
						if rx_r < 0 {
							if -(rx_r * 2) > den64 {px_f -= 1}
						} else {
							if rx_r * 2 >= den64 {px_f += 1}
						}
						oy_n := day * na64
						qy := oy_n / den64
						ry_r := oy_n - qy * den64
						py_f = a_ay + qy
						if ry_r < 0 {
							if -(ry_r * 2) > den64 {py_f -= 1}
						} else {
							if ry_r * 2 >= den64 {py_f += 1}
						}
					} else {
						px_f = b_round_coord(a_ax, dax, i128(na64), i128(den64))
						py_f = b_round_coord(a_ay, day, i128(na64), i128(den64))
					}
					den_f64 := f64(den64)
					if sa_f {
						if n_splits >= max_splits {ctx.out_error = 3; return 3}
						split_seg[n_splits] = u32(i)
						split_t[n_splits] = f64(na64) / den_f64
						split_px[n_splits] = px_f
						split_py[n_splits] = py_f
						n_splits += 1
					}
					if sb_f {
						if n_splits >= max_splits {ctx.out_error = 3; return 3}
						split_seg[n_splits] = u32(j)
						split_t[n_splits] = f64(nb64) / den_f64
						split_px[n_splits] = px_f
						split_py[n_splits] = py_f
						n_splits += 1
					}
					continue
				}
			}
			denom := i128(dax) * i128(dby) - i128(day) * i128(dbx)
			if denom == 0 {
				coll := i128(dax) * i128(ry) - i128(day) * i128(rx)
				if coll == 0 {
					len2a := f64(dax) * f64(dax) + f64(day) * f64(day)
					if !(b_ax == a_ax && b_ay == a_ay) && !(b_ax == a_bx && b_ay == a_by) &&
					   b_ax >= a_min_x && b_ax <= a_max_x && b_ay >= a_min_y && b_ay <= a_max_y {
						if n_splits >= max_splits {ctx.out_error = 3; return 3}
						split_seg[n_splits] = u32(i)
						split_t[n_splits] = (f64(b_ax - a_ax) * f64(dax) + f64(b_ay - a_ay) * f64(day)) / len2a
						split_px[n_splits] = b_ax
						split_py[n_splits] = b_ay
						n_splits += 1
					}
					if !(b_bx == a_ax && b_by == a_ay) && !(b_bx == a_bx && b_by == a_by) &&
					   b_bx >= a_min_x && b_bx <= a_max_x && b_by >= a_min_y && b_by <= a_max_y {
						if n_splits >= max_splits {ctx.out_error = 3; return 3}
						split_seg[n_splits] = u32(i)
						split_t[n_splits] = (f64(b_bx - a_ax) * f64(dax) + f64(b_by - a_ay) * f64(day)) / len2a
						split_px[n_splits] = b_bx
						split_py[n_splits] = b_by
						n_splits += 1
					}
					len2b := f64(dbx) * f64(dbx) + f64(dby) * f64(dby)
					if !(a_ax == b_ax && a_ay == b_ay) && !(a_ax == b_bx && a_ay == b_by) &&
					   a_ax >= seg_min_x[j] && a_ax <= seg_max_x[j] && a_ay >= seg_min_y[j] && a_ay <= seg_max_y[j] {
						if n_splits >= max_splits {ctx.out_error = 3; return 3}
						split_seg[n_splits] = u32(j)
						split_t[n_splits] = (f64(a_ax - b_ax) * f64(dbx) + f64(a_ay - b_ay) * f64(dby)) / len2b
						split_px[n_splits] = a_ax
						split_py[n_splits] = a_ay
						n_splits += 1
					}
					if !(a_bx == b_ax && a_by == b_ay) && !(a_bx == b_bx && a_by == b_by) &&
					   a_bx >= seg_min_x[j] && a_bx <= seg_max_x[j] && a_by >= seg_min_y[j] && a_by <= seg_max_y[j] {
						if n_splits >= max_splits {ctx.out_error = 3; return 3}
						split_seg[n_splits] = u32(j)
						split_t[n_splits] = (f64(a_bx - b_ax) * f64(dbx) + f64(a_by - b_ay) * f64(dby)) / len2b
						split_px[n_splits] = a_bx
						split_py[n_splits] = a_by
						n_splits += 1
					}
				}
				continue
			}
			num_a := i128(rx) * i128(dby) - i128(ry) * i128(dbx)
			num_b := i128(rx) * i128(day) - i128(ry) * i128(dax)
			if denom < 0 {
				denom = -denom
				num_a = -num_a
				num_b = -num_b
			}
			if num_a < 0 || num_a > denom || num_b < 0 || num_b > denom {continue}
			sa := num_a != 0 && num_a != denom
			sb := num_b != 0 && num_b != denom
			if !sa && !sb {continue}
			px := b_round_coord(a_ax, dax, num_a, denom)
			py := b_round_coord(a_ay, day, num_a, denom)
			den_f := b_i128_to_f64(denom)
			if sa {
				if n_splits >= max_splits {ctx.out_error = 3; return 3}
				split_seg[n_splits] = u32(i)
				split_t[n_splits] = b_i128_to_f64(num_a) / den_f
				split_px[n_splits] = px
				split_py[n_splits] = py
				n_splits += 1
			}
			if sb {
				if n_splits >= max_splits {ctx.out_error = 3; return 3}
				split_seg[n_splits] = u32(j)
				split_t[n_splits] = b_i128_to_f64(num_b) / den_f
				split_px[n_splits] = px
				split_py[n_splits] = py
				n_splits += 1
			}
		}
	}
	}

	split_head := ctx.split_head[:]
	split_cnt := ctx.split_cnt[:]
	split_order := ctx.split_order[:]
	#no_bounds_check {
	split_head[n_segs] = 0
	for i in 0 ..< n_segs {
		split_head[i] = 0
		split_cnt[i] = 0
	}
	for k in 0 ..< n_splits {
		si := u64(split_seg[k])
		split_head[si + 1] += 1
	}
	for i in 0 ..< n_segs {
		split_head[i + 1] += split_head[i]
	}
	for k in 0 ..< n_splits {
		si := u64(split_seg[k])
		pos := u64(split_head[si] + split_cnt[si])
		split_order[pos] = u32(k)
		split_cnt[si] += 1
	}
	}

	max_w := u64(len(ctx.w_ax))
	max_b := u64(len(ctx.b_ax))
	n_w := u64(0)
	n_b := u64(0)
	subj_w_end := u64(0)
	w_all_fast := true
	W_FAST_LIM :: i64(500_000_000)

	w_axs := ctx.w_ax[:]
	w_ays := ctx.w_ay[:]
	w_bxs := ctx.w_bx[:]
	w_bys := ctx.w_by[:]
	b_axs := ctx.b_ax[:]
	b_ays := ctx.b_ay[:]
	b_bxs := ctx.b_bx[:]
	b_bys := ctx.b_by[:]
	b_order := ctx.b_order[:]

	#no_bounds_check {
	for i in 0 ..< n_segs {
		h0 := u64(split_head[i])
		scnt := u64(split_cnt[i])
		if scnt > 1 {
			for a in 1 ..< scnt {
				key := split_order[h0 + a]
				kt := split_t[key]
				j := a
				for j > 0 {
					prev := split_order[h0 + j - 1]
					if split_t[prev] <= kt {break}
					split_order[h0 + j] = prev
					j -= 1
				}
				split_order[h0 + j] = key
			}
		}
		px := seg_ax[i]
		py := seg_ay[i]
		ex := seg_bx[i]
		ey := seg_by[i]
		for step in 0 ..< (scnt + 1) {
			qx := ex
			qy := ey
			if step < scnt {
				sp := u64(split_order[h0 + step])
				qx = split_px[sp]
				qy = split_py[sp]
			}
			if px != qx || py != qy {
				if n_b >= max_b {ctx.out_error = 3; return 3}
				if py != qy {
					if n_w >= max_w {ctx.out_error = 3; return 3}
					w_axs[n_w] = px; w_ays[n_w] = py
					w_bxs[n_w] = qx; w_bys[n_w] = qy
					if px < -W_FAST_LIM || px > W_FAST_LIM || py < -W_FAST_LIM || py > W_FAST_LIM ||
					   qx < -W_FAST_LIM || qx > W_FAST_LIM || qy < -W_FAST_LIM || qy > W_FAST_LIM {
						w_all_fast = false
					}
					n_w += 1
				}
				if px < qx || (px == qx && py < qy) {
					b_axs[n_b] = px; b_ays[n_b] = py
					b_bxs[n_b] = qx; b_bys[n_b] = qy
				} else {
					b_axs[n_b] = qx; b_ays[n_b] = qy
					b_bxs[n_b] = px; b_bys[n_b] = py
				}
				n_b += 1
			}
			px, py = qx, qy
		}
		if i + 1 == subj_segs {subj_w_end = n_w}
	}
	}
	if n_b == 0 {return 0}

	b_sort_w_by_miny(ctx, 0, subj_w_end)
	b_sort_w_by_miny(ctx, subj_w_end, n_w)

	_ = b_sort_b_edges(ctx, n_b)
	n_kept := u64(0)
	op := ctx.operation
	rule := ctx.fill_rule
	loop_px := ctx.loop_px[:]
	loop_py := ctx.loop_py[:]
	clean_px := ctx.clean_px[:]
	clean_py := ctx.clean_py[:]
	#no_bounds_check {
	for oi in 0 ..< n_b {
		ei := u64(b_order[oi])
		ax := b_axs[ei]; ay := b_ays[ei]
		bx := b_bxs[ei]; by := b_bys[ei]
		if oi > 0 {
			pe := u64(b_order[oi - 1])
			if ax == b_axs[pe] && ay == b_ays[pe] && bx == b_bxs[pe] && by == b_bys[pe] {
				continue
			}
		}
		mx2 := ax + bx; my2 := ay + by
		nx := ay - by; ny := bx - ax
		ws_l, ws_r := b_winding_both(mx2, my2, nx, ny, ctx, 0, subj_w_end, w_all_fast)
		in_s_l := b_fill_inside(ws_l, rule)
		in_s_r := b_fill_inside(ws_r, rule)
		if op == 1 || op == 3 {
			if !in_s_l && !in_s_r {continue}
		} else if op == 2 {
			if in_s_l && in_s_r {continue}
		}
		wc_l, wc_r := b_winding_both(mx2, my2, nx, ny, ctx, subj_w_end, n_w, w_all_fast)
		in_l := b_eval_op(in_s_l, b_fill_inside(wc_l, rule), op)
		in_r := b_eval_op(in_s_r, b_fill_inside(wc_r, rule), op)
		if in_l == in_r {continue}
		if in_l {
			loop_px[n_kept] = ax; loop_py[n_kept] = ay
			clean_px[n_kept] = bx; clean_py[n_kept] = by
		} else {
			loop_px[n_kept] = bx; loop_py[n_kept] = by
			clean_px[n_kept] = ax; clean_py[n_kept] = ay
		}
		n_kept += 1
	}
	}
	if n_kept == 0 {return 0}

	#no_bounds_check {
	for i in 0 ..< n_kept {
		b_axs[i] = loop_px[i]; b_ays[i] = loop_py[i]
		b_bxs[i] = clean_px[i]; b_bys[i] = clean_py[i]
		ctx.b_used[i] = 0
	}
	}
	_ = b_sort_b_edges(ctx, n_kept)

	max_raw_pts := u64(len(ctx.raw_px))
	max_raw_paths := u64(len(ctx.raw_off))
	n_raw_pts := u64(0)
	n_raw_paths := u64(0)

	b_emit_clean_ring :: proc(
		ctx: ^Bool_Ctx,
		src_px, src_py: []i64,
		sub_len: u64,
		max_raw_pts, max_raw_paths: u64,
		n_raw_pts, n_raw_paths: ^u64,
	) -> i32 {
		if sub_len < 3 {return 0}
		cpx := ctx.clean_px[:]
		cpy := ctx.clean_py[:]
		rpx := ctx.raw_px[:]
		rpy := ctx.raw_py[:]
		c_len := u64(0)
		#no_bounds_check {
		for r in 0 ..< sub_len {
			qx := src_px[r]; qy := src_py[r]
			if c_len == 0 || qx != cpx[c_len - 1] || qy != cpy[c_len - 1] {
				cpx[c_len] = qx; cpy[c_len] = qy
				c_len += 1
			}
		}
		}
		#no_bounds_check {
		for c_len > 1 && cpx[c_len - 1] == cpx[0] && cpy[c_len - 1] == cpy[0] {
			c_len -= 1
		}
		}
		if c_len < 3 {return 0}
		r_off := n_raw_pts^
		r_len := u64(0)
		CROSS_LIM :: i64(1 << 30)
		p_prev_x := cpx[c_len - 1]
		p_prev_y := cpy[c_len - 1]
		#no_bounds_check {
		for ci2 in 0 ..< c_len {
			cx := cpx[ci2]; cy := cpy[ci2]
			ni := ci2 + 1
			if ni >= c_len {ni = 0}
			nx2 := cpx[ni]; ny2 := cpy[ni]
			dx1 := cx - p_prev_x; dy1 := cy - p_prev_y
			dx2 := nx2 - cx; dy2 := ny2 - cy
			collinear := false
			if dx1 >= -CROSS_LIM && dx1 <= CROSS_LIM && dy1 >= -CROSS_LIM && dy1 <= CROSS_LIM &&
			   dx2 >= -CROSS_LIM && dx2 <= CROSS_LIM && dy2 >= -CROSS_LIM && dy2 <= CROSS_LIM {
				// |product| <= 2^60, |difference| <= 2^61: exact in i64.
				collinear = (dx1 * dy2 - dy1 * dx2) == 0
			} else {
				collinear = (i128(dx1) * i128(dy2) - i128(dy1) * i128(dx2)) == 0
			}
			if !collinear {
				if n_raw_pts^ + r_len >= max_raw_pts {ctx.out_error = 3; return 3}
				rpx[r_off + r_len] = cx
				rpy[r_off + r_len] = cy
				r_len += 1
			}
			p_prev_x, p_prev_y = cx, cy
		}
		}
		if r_len >= 3 {
			area := b_path_area_2(ctx, r_off, r_len)
			if area != 0 {
				if n_raw_paths^ >= max_raw_paths {ctx.out_error = 3; return 3}
				ctx.raw_off[n_raw_paths^] = r_off
				ctx.raw_cnt[n_raw_paths^] = r_len
				ctx.raw_area_lo[n_raw_paths^] = u64(area)
				ctx.raw_area_hi[n_raw_paths^] = i64(area >> 64)
				ctx.raw_rot[n_raw_paths^] = b_min_rot(ctx, r_off, r_len)
				n_raw_paths^ += 1
				n_raw_pts^ += r_len
			}
		}
		return 0
	}

	b_used := ctx.b_used[:]
	active_px := ctx.active_px[:]
	active_py := ctx.active_py[:]
	#no_bounds_check {
	for start_oi in 0 ..< n_kept {
		start_idx := u64(b_order[start_oi])
		if b_used[start_idx] != 0 {continue}
		cur_idx := start_idx
		sx := b_axs[start_idx]; sy := b_ays[start_idx]
		l_len := u64(0)
		closed := false
		step := u64(0)
		for step <= n_kept {
			if b_used[cur_idx] != 0 {break}
			b_used[cur_idx] = 1
			cax := b_axs[cur_idx]; cay := b_ays[cur_idx]
			loop_px[l_len] = cax
			loop_py[l_len] = cay
			l_len += 1
			nx := b_bxs[cur_idx]; ny := b_bys[cur_idx]
			if nx == sx && ny == sy {closed = true; break}
			first_cand := b_find_edge_start(ctx, n_kept, nx, ny)
			rx := cax - nx
			ry := cay - ny
			best_idx := n_kept
			best_dx, best_dy := i64(0), i64(0)
			for ci := first_cand; ci < n_kept; ci += 1 {
				cand := u64(b_order[ci])
				if b_axs[cand] != nx || b_ays[cand] != ny {break}
				if b_used[cand] == 0 {
					cdx := b_bxs[cand] - b_axs[cand]
					cdy := b_bys[cand] - b_ays[cand]
					if best_idx == n_kept || b_cw_turn_less(rx, ry, cdx, cdy, best_dx, best_dy) {
						best_idx = cand
						best_dx, best_dy = cdx, cdy
					}
				}
			}
			if best_idx == n_kept {break}
			cur_idx = best_idx
			step += 1
		}

		if closed && l_len >= 3 {
			act_len := u64(0)
			for k in 0 ..< l_len {
				px := loop_px[k]; py := loop_py[k]
				found := act_len
				for a in 0 ..< act_len {
					if active_px[a] == px && active_py[a] == py {found = a; break}
				}
				if found < act_len {
					if rc := b_emit_clean_ring(ctx, active_px[found:], active_py[found:], act_len - found, max_raw_pts, max_raw_paths, &n_raw_pts, &n_raw_paths); rc != 0 {
						return rc
					}
					act_len = found + 1
				} else {
					active_px[act_len] = px
					active_py[act_len] = py
					act_len += 1
				}
			}
			if rc := b_emit_clean_ring(ctx, active_px, active_py, act_len, max_raw_pts, max_raw_paths, &n_raw_pts, &n_raw_paths); rc != 0 {
				return rc
			}
		}
	}
	}

	if n_raw_paths == 0 {return 0}
	total_area := i128(0)
	raw_area_lo := ctx.raw_area_lo[:]
	raw_area_hi := ctx.raw_area_hi[:]
	#no_bounds_check {
	for pi in 0 ..< n_raw_paths {
		total_area += i128(raw_area_lo[pi]) | (i128(raw_area_hi[pi]) << 64)
	}
	}
	if total_area <= 0 {return 0}

	_ = b_sort_raw(ctx, n_raw_paths)
	ow := u64(0)
	sort_idx := ctx.sort_idx[:]
	raw_off := ctx.raw_off[:]
	raw_cnt := ctx.raw_cnt[:]
	raw_rot := ctx.raw_rot[:]
	raw_px := ctx.raw_px[:]
	raw_py := ctx.raw_py[:]
	out_px := ctx.out_px[:]
	out_py := ctx.out_py[:]
	out_offset := ctx.out_offset[:]
	out_count := ctx.out_count[:]
	#no_bounds_check {
	for oi in 0 ..< n_raw_paths {
		pi := u64(sort_idx[oi])
		off := raw_off[pi]
		cnt := raw_cnt[pi]
		rot := raw_rot[pi]
		out_offset[oi] = ow
		out_count[oi] = cnt
		for k in 0 ..< cnt {
			rk := rot + k
			if rk >= cnt {rk -= cnt}
			out_px[ow + k] = raw_px[off + rk]
			out_py[ow + k] = raw_py[off + rk]
		}
		ow += cnt
	}
	}
	ctx.out_n_paths = n_raw_paths
	ctx.out_n_points = ow
	return 0
}

m3_boolean_eval :: proc(ctx: ^Bool_Ctx) -> i32 {
	return m3_boolean_eval_prefix(ctx, u64(len(ctx.subj_offset)), u64(len(ctx.subj_px)))
}
