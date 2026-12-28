package main

// Exact 1:1 mirror of `src/m3_vatti.blood` lines 757..1782 using native Odin `i128`.

m3_vatti_eval_prefix :: proc(bctx: ^Bool_Ctx, vctx: ^Vatti_Ctx, n_sp, n_spts: u64) -> i32 {
	bctx.out_n_points = 0
	bctx.out_n_paths = 0
	bctx.out_error = 0

	if bctx.operation < 1 || bctx.operation > 4 || bctx.fill_rule < 0 || bctx.fill_rule > 3 {
		bctx.out_error = 1
		return 1
	}
	cap_sp := u64(len(bctx.subj_offset))
	n_cp := u64(len(bctx.clip_offset))
	cap_spts := u64(len(bctx.subj_px))
	n_cpts := u64(len(bctx.clip_px))
	if u64(len(bctx.subj_count)) != cap_sp || u64(len(bctx.subj_py)) != cap_spts ||
	   u64(len(bctx.clip_count)) != n_cp || u64(len(bctx.clip_py)) != n_cpts ||
	   n_sp > cap_sp || n_spts > cap_spts {
		bctx.out_error = 1
		return 1
	}
	if n_sp == 0 && n_cp == 0 {return 0}
	if bctx.operation == 1 && (n_sp == 0 || n_cp == 0) {return 0}
	if bctx.operation == 3 && n_sp == 0 {return 0}

	// Hoisted loop invariants: the slab/AEL sweeps must not reload ctx fields per active edge.
	fill_rule := bctx.fill_rule
	op := bctx.operation

	max_segs := u64(len(bctx.seg_ax))
	max_splits := u64(len(bctx.split_seg))
	max_ae := u64(len(vctx.ae_x0))
	max_kept_chk := u64(len(bctx.loop_px))
	if u64(len(bctx.seg_ay)) < max_segs || u64(len(bctx.seg_bx)) < max_segs || u64(len(bctx.seg_by)) < max_segs ||
	   u64(len(bctx.seg_min_x)) < max_segs || u64(len(bctx.seg_max_x)) < max_segs ||
	   u64(len(bctx.seg_min_y)) < max_segs || u64(len(bctx.seg_max_y)) < max_segs ||
	   u64(len(bctx.seg_order)) < max_segs ||
	   u64(len(bctx.split_head)) < max_segs + 1 || u64(len(bctx.split_cnt)) < max_segs ||
	   u64(len(bctx.split_t)) < max_splits || u64(len(bctx.split_px)) < max_splits ||
	   u64(len(bctx.split_py)) < max_splits || u64(len(bctx.split_order)) < max_splits ||
	   u64(len(vctx.ae_y0)) < max_ae || u64(len(vctx.ae_x1)) < max_ae || u64(len(vctx.ae_y1)) < max_ae ||
	   u64(len(vctx.ae_slope)) < max_ae || u64(len(vctx.ae_dws)) < max_ae || u64(len(vctx.ae_dwc)) < max_ae ||
	   u64(len(vctx.ae_order)) < max_ae || u64(len(vctx.ael_idx)) < max_ae || u64(len(vctx.ael_xmid)) < max_ae ||
	   u64(len(vctx.ael_run_s)) < max_ae || u64(len(vctx.ael_verdict)) < max_ae ||
	   u64(len(bctx.w_ax)) < max_ae || u64(len(bctx.w_ay)) < max_ae ||
	   u64(len(bctx.w_bx)) < max_ae || u64(len(bctx.w_by)) < max_ae ||
	   u64(len(bctx.b_ax)) < max_kept_chk || u64(len(bctx.b_ay)) < max_kept_chk ||
	   u64(len(bctx.b_bx)) < max_kept_chk || u64(len(bctx.b_by)) < max_kept_chk ||
	   u64(len(bctx.b_used)) < max_kept_chk || u64(len(bctx.b_order)) < max_kept_chk ||
	   u64(len(bctx.loop_py)) < max_kept_chk ||
	   u64(len(bctx.clean_px)) < max_kept_chk || u64(len(bctx.clean_py)) < max_kept_chk ||
	   u64(len(bctx.active_px)) < max_kept_chk || u64(len(bctx.active_py)) < max_kept_chk {
		bctx.out_error = 3
		return 3
	}

	seg_ax := bctx.seg_ax[:]
	seg_ay := bctx.seg_ay[:]
	seg_bx := bctx.seg_bx[:]
	seg_by := bctx.seg_by[:]
	seg_min_x := bctx.seg_min_x[:]
	seg_max_x := bctx.seg_max_x[:]
	seg_min_y := bctx.seg_min_y[:]
	seg_max_y := bctx.seg_max_y[:]
	seg_order := bctx.seg_order[:]
	ae_x0 := vctx.ae_x0[:]
	ae_x1 := vctx.ae_x1[:]
	ae_y0 := vctx.ae_y0[:]
	ae_y1 := vctx.ae_y1[:]
	ae_slope := vctx.ae_slope[:]
	ae_dws := vctx.ae_dws[:]
	ae_dwc := vctx.ae_dwc[:]
	ae_order := vctx.ae_order[:]
	ael_idx := vctx.ael_idx[:]
	ael_xmid := vctx.ael_xmid[:]
	ael_run_s := vctx.ael_run_s[:]
	ael_verdict := vctx.ael_verdict[:]

	lim := i64(1_000_000_000_000)
	n_segs := u64(0)
	#no_bounds_check for pi in 0 ..< n_sp {
		off := bctx.subj_offset[pi]
		cnt := bctx.subj_count[pi]
		if off > n_spts || cnt > n_spts - off {bctx.out_error = 1; return 1}
		if cnt < 3 {continue}
		#no_bounds_check for i in 0 ..< cnt {
			ni := i + 1
			if ni == cnt {ni = 0}
			cx := bctx.subj_px[off + i]; cy := bctx.subj_py[off + i]
			nx := bctx.subj_px[off + ni]; ny := bctx.subj_py[off + ni]
			if cx < -lim || cx > lim || cy < -lim || cy > lim || nx < -lim || nx > lim || ny < -lim || ny > lim {
				bctx.out_error = 4
				return 4
			}
			if cx != nx || cy != ny {
				if n_segs >= max_segs {bctx.out_error = 3; return 3}
				seg_ax[n_segs] = cx; seg_ay[n_segs] = cy
				seg_bx[n_segs] = nx; seg_by[n_segs] = ny
				seg_min_x[n_segs] = nx if nx < cx else cx
				seg_max_x[n_segs] = cx if nx < cx else nx
				seg_min_y[n_segs] = ny if ny < cy else cy
				seg_max_y[n_segs] = cy if ny < cy else ny
				n_segs += 1
			}
		}
	}
	subj_segs := n_segs
	#no_bounds_check for pi in 0 ..< n_cp {
		off := bctx.clip_offset[pi]
		cnt := bctx.clip_count[pi]
		if off > n_cpts || cnt > n_cpts - off {bctx.out_error = 1; return 1}
		if cnt < 3 {continue}
		#no_bounds_check for i in 0 ..< cnt {
			ni := i + 1
			if ni == cnt {ni = 0}
			cx := bctx.clip_px[off + i]; cy := bctx.clip_py[off + i]
			nx := bctx.clip_px[off + ni]; ny := bctx.clip_py[off + ni]
			if cx < -lim || cx > lim || cy < -lim || cy > lim || nx < -lim || nx > lim || ny < -lim || ny > lim {
				bctx.out_error = 4
				return 4
			}
			if cx != nx || cy != ny {
				if n_segs >= max_segs {bctx.out_error = 3; return 3}
				seg_ax[n_segs] = cx; seg_ay[n_segs] = cy
				seg_bx[n_segs] = nx; seg_by[n_segs] = ny
				seg_min_x[n_segs] = nx if nx < cx else cx
				seg_max_x[n_segs] = cx if nx < cx else nx
				seg_min_y[n_segs] = ny if ny < cy else cy
				seg_max_y[n_segs] = cy if ny < cy else ny
				n_segs += 1
			}
		}
	}
	if n_segs == 0 {return 0}

	_ = v_sort_segs(bctx, n_segs)
	split_seg := bctx.split_seg[:]
	split_t := bctx.split_t[:]
	split_px := bctx.split_px[:]
	split_py := bctx.split_py[:]
	split_head := bctx.split_head[:]
	split_cnt := bctx.split_cnt[:]
	split_order := bctx.split_order[:]
	n_splits := u64(0)
	fast_lim := i64(1_000_000_000)
	#no_bounds_check for oi in 0 ..< n_segs {
		i := u64(seg_order[oi])
		a_mxx := seg_max_x[i]
		a_mny := seg_min_y[i]
		a_mxy := seg_max_y[i]
		a_ax := seg_ax[i]; a_ay := seg_ay[i]
		a_bx := seg_bx[i]; a_by := seg_by[i]
		dax := a_bx - a_ax; day := a_by - a_ay
		a_fast := dax >= -fast_lim && dax <= fast_lim && day >= -fast_lim && day <= fast_lim
		#no_bounds_check for oj in (oi + 1) ..< n_segs {
			j := u64(seg_order[oj])
			if seg_min_x[j] > a_mxx {break}
			if seg_max_y[j] < a_mny || seg_min_y[j] > a_mxy {continue}
			b_ax := seg_ax[j]; b_ay := seg_ay[j]
			b_bx := seg_bx[j]; b_by := seg_by[j]
			dbx := b_bx - b_ax; dby := b_by - b_ay
			ox_ab := b_ax - a_ax; oy_ab := b_ay - a_ay
			if a_fast && dbx >= -fast_lim && dbx <= fast_lim && dby >= -fast_lim && dby <= fast_lim &&
			   ox_ab >= -fast_lim && ox_ab <= fast_lim && oy_ab >= -fast_lim && oy_ab <= fast_lim {
				den_i := dax * dby - day * dbx
				if den_i != 0 {
					d64 := den_i
					na64 := ox_ab * dby - oy_ab * dbx
					neg := d64 < 0
					if neg {
						if na64 > 0 || na64 < d64 {continue}
						d64 = -d64
						na64 = -na64
					} else {
						if na64 < 0 || na64 > d64 {continue}
					}
					nb64 := ox_ab * day - oy_ab * dax
					if neg {nb64 = -nb64}
					if nb64 < 0 || nb64 > d64 {continue}
					sa_f := na64 > 0 && na64 < d64
					sb_f := nb64 > 0 && nb64 < d64
					if !sa_f && !sb_f {continue}
					px_f, py_f: i64
					if na64 <= 4_000_000_000 {
						ox_n := dax * na64
						qx := ox_n / d64
						rx := ox_n - qx * d64
						px_f = a_ax + qx
						if rx < 0 {
							if -(rx * 2) > d64 {px_f -= 1}
						} else {
							if rx * 2 >= d64 {px_f += 1}
						}
						oy_n := day * na64
						qy := oy_n / d64
						ry := oy_n - qy * d64
						py_f = a_ay + qy
						if ry < 0 {
							if -(ry * 2) > d64 {py_f -= 1}
						} else {
							if ry * 2 >= d64 {py_f += 1}
						}
					} else {
						px_f = v_round_coord(a_ax, dax, i128(na64), i128(d64))
						py_f = v_round_coord(a_ay, day, i128(na64), i128(d64))
					}
					den_f64 := f64(d64)
					if sa_f {
						if n_splits >= max_splits {bctx.out_error = 3; return 3}
						split_seg[n_splits] = u32(i)
						split_t[n_splits] = f64(na64) / den_f64
						split_px[n_splits] = px_f
						split_py[n_splits] = py_f
						n_splits += 1
					}
					if sb_f {
						if n_splits >= max_splits {bctx.out_error = 3; return 3}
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
				col := i128(ox_ab) * i128(day) - i128(oy_ab) * i128(dax)
				if col == 0 {
					len2a := f64(dax) * f64(dax) + f64(day) * f64(day)
					len2b := f64(dbx) * f64(dbx) + f64(dby) * f64(dby)
					a_mnx2 := seg_min_x[i]
					if b_ax >= a_mnx2 && b_ax <= a_mxx && b_ay >= a_mny && b_ay <= a_mxy && (b_ax != a_ax || b_ay != a_ay) && (b_ax != a_bx || b_ay != a_by) {
						if n_splits >= max_splits {bctx.out_error = 3; return 3}
						split_seg[n_splits] = u32(i)
						split_t[n_splits] = (f64(b_ax - a_ax) * f64(dax) + f64(b_ay - a_ay) * f64(day)) / len2a
						split_px[n_splits] = b_ax; split_py[n_splits] = b_ay
						n_splits += 1
					}
					if b_bx >= a_mnx2 && b_bx <= a_mxx && b_by >= a_mny && b_by <= a_mxy && (b_bx != a_ax || b_by != a_ay) && (b_bx != a_bx || b_by != a_by) {
						if n_splits >= max_splits {bctx.out_error = 3; return 3}
						split_seg[n_splits] = u32(i)
						split_t[n_splits] = (f64(b_bx - a_ax) * f64(dax) + f64(b_by - a_ay) * f64(day)) / len2a
						split_px[n_splits] = b_bx; split_py[n_splits] = b_by
						n_splits += 1
					}
					b_mnx2 := seg_min_x[j]; b_mxx2 := seg_max_x[j]
					b_mny2 := seg_min_y[j]; b_mxy2 := seg_max_y[j]
					if a_ax >= b_mnx2 && a_ax <= b_mxx2 && a_ay >= b_mny2 && a_ay <= b_mxy2 && (a_ax != b_ax || a_ay != b_ay) && (a_ax != b_bx || a_ay != b_by) {
						if n_splits >= max_splits {bctx.out_error = 3; return 3}
						split_seg[n_splits] = u32(j)
						split_t[n_splits] = (f64(a_ax - b_ax) * f64(dbx) + f64(a_ay - b_ay) * f64(dby)) / len2b
						split_px[n_splits] = a_ax; split_py[n_splits] = a_ay
						n_splits += 1
					}
					if a_bx >= b_mnx2 && a_bx <= b_mxx2 && a_by >= b_mny2 && a_by <= b_mxy2 && (a_bx != b_ax || a_by != b_ay) && (a_bx != b_bx || a_by != b_by) {
						if n_splits >= max_splits {bctx.out_error = 3; return 3}
						split_seg[n_splits] = u32(j)
						split_t[n_splits] = (f64(a_bx - b_ax) * f64(dbx) + f64(a_by - b_ay) * f64(dby)) / len2b
						split_px[n_splits] = a_bx; split_py[n_splits] = a_by
						n_splits += 1
					}
				}
				continue
			}
			den := denom
			num_a := i128(ox_ab) * i128(dby) - i128(oy_ab) * i128(dbx)
			neg_den := den < 0
			if neg_den {
				if num_a > 0 || num_a < den {continue}
				den = -den
				num_a = -num_a
			} else {
				if num_a < 0 || num_a > den {continue}
			}
			num_b := i128(ox_ab) * i128(day) - i128(oy_ab) * i128(dax)
			if neg_den {num_b = -num_b}
			if num_b < 0 || num_b > den {continue}
			sa := num_a != 0 && num_a != den
			sb := num_b != 0 && num_b != den
			if !sa && !sb {continue}
			px := v_round_coord(a_ax, dax, num_a, den)
			py := v_round_coord(a_ay, day, num_a, den)
			den_f := v_i128_to_f64(den)
			if sa {
				if n_splits >= max_splits {bctx.out_error = 3; return 3}
				split_seg[n_splits] = u32(i)
				split_t[n_splits] = v_i128_to_f64(num_a) / den_f
				split_px[n_splits] = px; split_py[n_splits] = py
				n_splits += 1
			}
			if sb {
				if n_splits >= max_splits {bctx.out_error = 3; return 3}
				split_seg[n_splits] = u32(j)
				split_t[n_splits] = v_i128_to_f64(num_b) / den_f
				split_px[n_splits] = px; split_py[n_splits] = py
				n_splits += 1
			}
		}
	}

	split_head[0] = 0
	#no_bounds_check for i in 0 ..< n_segs {
		split_head[i + 1] = 0
		split_cnt[i] = 0
	}
	#no_bounds_check for k in 0 ..< n_splits {
		si := u64(split_seg[k])
		split_head[si + 1] += 1
	}
	#no_bounds_check for i in 0 ..< n_segs {
		split_head[i + 1] += split_head[i]
	}
	#no_bounds_check for k in 0 ..< n_splits {
		si := u64(split_seg[k])
		pos := u64(split_head[si] + split_cnt[si])
		split_order[pos] = u32(k)
		split_cnt[si] += 1
	}

	max_h := u64(len(bctx.b_ax))
	max_ys := u64(len(vctx.ys))
	n_ae := u64(0)
	n_h := u64(0)
	n_ys := u64(0)

	// Hoisted dynamic-array headers: the slab loop must not reload slice headers via bctx/vctx.
	cb_ax := bctx.b_ax[:]
	cb_ay := bctx.b_ay[:]
	cb_bx := bctx.b_bx[:]
	cb_order := bctx.b_order[:]
	cw_ax := bctx.w_ax[:]
	cw_ay := bctx.w_ay[:]
	cw_bx := bctx.w_bx[:]
	cw_by := bctx.w_by[:]
	ys := vctx.ys[:]
	cb_by := bctx.b_by[:]
	cb_used := bctx.b_used[:]
	loop_px := bctx.loop_px[:]
	loop_py := bctx.loop_py[:]
	clean_px := bctx.clean_px[:]
	clean_py := bctx.clean_py[:]

	for i in 0 ..< n_segs {
		is_clip := i >= subj_segs
		h0 := u64(split_head[i])
		cnt := u64(split_cnt[i])
		if cnt > 1 {
			#no_bounds_check for a in 1 ..< cnt {
				key := split_order[h0 + a]
				kt := split_t[key]
				j := a
				#no_bounds_check for j > 0 {
					prev := split_order[h0 + j - 1]
					if split_t[prev] <= kt {break}
					split_order[h0 + j] = prev
					j -= 1
				}
				split_order[h0 + j] = key
			}
		}
		pxq := seg_ax[i]; pyq := seg_ay[i]
		for step in 0 ..< (cnt + 1) {
			qx := split_px[split_order[h0 + step]] if step < cnt else seg_bx[i]
			qy := split_py[split_order[h0 + step]] if step < cnt else seg_by[i]
			if pxq != qx || pyq != qy {
				if pyq == qy {
					if n_h >= max_h {bctx.out_error = 3; return 3}
					cb_ax[n_h] = qx if qx < pxq else pxq
					cb_ay[n_h] = pyq
					cb_bx[n_h] = pxq if qx < pxq else qx
					cb_by[n_h] = pyq
					n_h += 1
					if n_ys >= max_ys {bctx.out_error = 3; return 3}
					ys[n_ys] = pyq
					n_ys += 1
				} else {
					if n_ae >= max_ae || n_ys + 2 > max_ys {bctx.out_error = 3; return 3}
					x0 := qx if qy < pyq else pxq
					y0 := qy if qy < pyq else pyq
					x1 := pxq if qy < pyq else qx
					y1 := pyq if qy < pyq else qy
					dw := i32(1) if qy < pyq else i32(-1)
					ae_x0[n_ae] = x0; ae_y0[n_ae] = y0
					ae_x1[n_ae] = x1; ae_y1[n_ae] = y1
					ae_slope[n_ae] = f64(x1 - x0) / f64(y1 - y0)
					if is_clip {
						ae_dws[n_ae] = 0; ae_dwc[n_ae] = dw
					} else {
						ae_dws[n_ae] = dw; ae_dwc[n_ae] = 0
					}
					n_ae += 1
					ys[n_ys] = y0
					ys[n_ys + 1] = y1
					n_ys += 2
				}
			}
			pxq, pyq = qx, qy
		}
	}
	has_h := n_h > 0
	if n_ae == 0 {return 0}

	_ = v_sort_ys(vctx, n_ys)
	num_y := v_dedup_ys(vctx, n_ys)
	if num_y < 2 {return 0}

	_ = v_sort_ae(vctx, n_ae)
	n_merged := u64(0)
	#no_bounds_check for oi in 0 ..< n_ae {
		idx := u64(ae_order[oi])
		x0 := ae_x0[idx]; y0 := ae_y0[idx]
		x1 := ae_x1[idx]; y1 := ae_y1[idx]
		if n_merged > 0 {
			prev := u64(ae_order[n_merged - 1])
			if x0 == ae_x0[prev] && y0 == ae_y0[prev] && x1 == ae_x1[prev] && y1 == ae_y1[prev] {
				ae_dws[prev] += ae_dws[idx]
				ae_dwc[prev] += ae_dwc[idx]
				continue
			}
		}
		ae_order[n_merged] = u32(idx)
		n_merged += 1
	}
	n_ae = n_merged

	if has_h {_ = v_sort_h(bctx, n_h)}

	x_err := (16.0 / 4503599627370496.0) * 1_000_000_000_000.0
	aet_len := u64(0)
	next_ae := u64(0)
	n_kept := u64(0)
	num_slabs := num_y - 1
	h_cur := u64(0)
	prev_slab_len := u64(0)
	prev_slab_y := i64(-2_000_000_000_000)
	prev_in_left0 := false

	for s in 0 ..< num_slabs {
		y_cur := ys[s]
		y_nxt := ys[s + 1]
		y_mid := 0.5 * (f64(y_cur) + f64(y_nxt))

		w_e := u64(0)
		#no_bounds_check for ai in 0 ..< aet_len {
			ei := u64(ael_idx[ai])
			if ae_y1[ei] <= y_cur {
				vd := ael_verdict[ai]
				if vd != 0 {
					nr := v_emit_run(bctx, vctx, ei, u64(ael_run_s[ai]), s, vd, n_kept)
					if nr < 0 {bctx.out_error = 3; return 3}
					n_kept = u64(nr)
				}
			} else {
				xm := f64(ae_x0[ei]) + ae_slope[ei] * (y_mid - f64(ae_y0[ei]))
				ael_idx[w_e] = ael_idx[ai]
				ael_xmid[w_e] = xm
				ael_run_s[w_e] = ael_run_s[ai]
				ael_verdict[w_e] = ael_verdict[ai]
				w_e += 1
			}
		}
		aet_len = w_e

		#no_bounds_check for next_ae < n_ae {
			ei := u64(ae_order[next_ae])
			if ae_y0[ei] > y_cur {break}
			xm := f64(ae_x0[ei]) + ae_slope[ei] * (y_mid - f64(ae_y0[ei]))
			ael_idx[aet_len] = u32(ei)
			ael_xmid[aet_len] = xm
			ael_run_s[aet_len] = u32(s)
			ael_verdict[aet_len] = 0
			aet_len += 1
			next_ae += 1
		}

		if aet_len > 1 {
			#no_bounds_check for a in 1 ..< aet_len {
				ki := ael_idx[a]
				kxm := ael_xmid[a]
				krs := ael_run_s[a]
				kvd := ael_verdict[a]
				j := a
				#no_bounds_check for j > 0 {
					prev_idx := ael_idx[j - 1]
					pi := u64(prev_idx)
					pxm := ael_xmid[j - 1]
					if !v_mid_less(vctx, u64(ki), kxm, pi, pxm, y_mid, x_err) {break}
					prs := ael_run_s[j - 1]
					pvd := ael_verdict[j - 1]
					ael_idx[j] = prev_idx
					ael_xmid[j] = pxm
					ael_run_s[j] = prs
					ael_verdict[j] = pvd
					j -= 1
				}
				ael_idx[j] = ki
				ael_xmid[j] = kxm
				ael_run_s[j] = krs
				ael_verdict[j] = kvd
			}
		}

		has_h_cur, has_h_nxt := false, false
		if has_h {
			for h_cur < n_h && cb_ay[cb_order[h_cur]] < y_cur {h_cur += 1}
			has_h_cur = h_cur < n_h && cb_ay[cb_order[h_cur]] == y_cur
			has_h_nxt = !has_h_cur && h_cur < n_h && cb_ay[cb_order[h_cur]] == y_nxt
		}

		w_subj, w_clip := i32(0), i32(0)
		in_prev := false
		#no_bounds_check for ai in 0 ..< aet_len {
			ei := u64(ael_idx[ai])
			w_subj += ae_dws[ei]
			w_clip += ae_dwc[ei]
			in_next := v_eval_op(v_fill_inside(w_subj, fill_rule), v_fill_inside(w_clip, fill_rule), op)
			verdict := i8(0)
			if in_prev && !in_next {verdict = 1}
			if !in_prev && in_next {verdict = -1}
			prev_vd := ael_verdict[ai]
			if verdict != prev_vd {
				if prev_vd != 0 {
					nr := v_emit_run(bctx, vctx, ei, u64(ael_run_s[ai]), s, prev_vd, n_kept)
					if nr < 0 {bctx.out_error = 3; return 3}
					n_kept = u64(nr)
				}
				ael_verdict[ai] = verdict
				ael_run_s[ai] = u32(s)
			}
			if has_h_cur {
				x_at_y := f64(ae_x0[ei]) + ae_slope[ei] * f64(y_cur - ae_y0[ei])
				cw_bx[ai] = transmute(i64)x_at_y
				cw_by[ai] = 1 if in_next else 0
			} else if has_h_nxt {
				x_top := f64(ae_x0[ei]) + ae_slope[ei] * f64(y_nxt - ae_y0[ei])
				cw_ax[ai] = transmute(i64)x_top
				cw_ay[ai] = 1 if in_next else 0
			}
			in_prev = in_next
		}

		if has_h {
			if has_h_cur {
				ab_ai, bl_ai := u64(0), u64(0)
				in_above_cur := false
				in_below_cur := prev_in_left0
				has_prev := prev_slab_y == y_cur
				h_idx := h_cur
				for h_idx < n_h {
					hoi := u64(cb_order[h_idx])
					if cb_ay[hoi] != y_cur {break}
					hx0 := cb_ax[hoi]; hx1 := cb_bx[hoi]
					if h_idx > h_cur {
						phoi := u64(cb_order[h_idx - 1])
						if cb_ax[phoi] == hx0 && cb_bx[phoi] == hx1 {
							h_idx += 1
							continue
						}
					}
					hm := 0.5 * (f64(hx0) + f64(hx1))
					#no_bounds_check for ab_ai < aet_len {
						ax := transmute(f64)cw_bx[ab_ai]
						if ax < hm {
							in_above_cur = cw_by[ab_ai] != 0
							ab_ai += 1
						} else {
							break
						}
					}
					in_below := false
					if has_prev {
						#no_bounds_check for bl_ai < prev_slab_len {
							bx := transmute(f64)cw_ax[bl_ai]
							if bx < hm {
								in_below_cur = cw_ay[bl_ai] != 0
								bl_ai += 1
							} else {
								break
							}
						}
						in_below = in_below_cur
					}
					if in_above_cur != in_below {
						if n_kept >= max_kept_chk {bctx.out_error = 3; return 3}
						if in_above_cur {
							loop_px[n_kept] = hx0; loop_py[n_kept] = y_cur
							clean_px[n_kept] = hx1; clean_py[n_kept] = y_cur
						} else {
							loop_px[n_kept] = hx1; loop_py[n_kept] = y_cur
							clean_px[n_kept] = hx0; clean_py[n_kept] = y_cur
						}
						n_kept += 1
					}
					h_idx += 1
				}
				h_cur = h_idx
			}
			if h_cur < n_h && cb_ay[cb_order[h_cur]] == y_nxt {
				prev_slab_len = aet_len
				prev_slab_y = y_nxt
				prev_in_left0 = false
				if !has_h_nxt {
					ws_t, wc_t := i32(0), i32(0)
					#no_bounds_check for ai in 0 ..< aet_len {
						ei := u64(ael_idx[ai])
						ws_t += ae_dws[ei]
						wc_t += ae_dwc[ei]
						in_t := v_eval_op(v_fill_inside(ws_t, fill_rule), v_fill_inside(wc_t, fill_rule), op)
						x_top := f64(ae_x0[ei]) + ae_slope[ei] * f64(y_nxt - ae_y0[ei])
						cw_ax[ai] = transmute(i64)x_top
						cw_ay[ai] = 1 if in_t else 0
					}
				}
			}
		}
	}

	top_s := num_y - 1
	y_top_val := ys[top_s]
	#no_bounds_check for ai in 0 ..< aet_len {
		ei := u64(ael_idx[ai])
		vd := ael_verdict[ai]
		if vd != 0 {
			nr := v_emit_run(bctx, vctx, ei, u64(ael_run_s[ai]), top_s, vd, n_kept)
			if nr < 0 {bctx.out_error = 3; return 3}
			n_kept = u64(nr)
		}
	}
	if has_h && h_cur < n_h {
		bl_top := u64(0)
		in_below_top := false
		has_prev_top := prev_slab_y == y_top_val
		for h_cur < n_h {
			hoi := u64(cb_order[h_cur])
			if cb_ay[hoi] != y_top_val {h_cur += 1; continue}
			hx0 := cb_ax[hoi]; hx1 := cb_bx[hoi]
			if h_cur > 0 {
				phoi := u64(cb_order[h_cur - 1])
				if cb_ay[phoi] == y_top_val && cb_ax[phoi] == hx0 && cb_bx[phoi] == hx1 {
					h_cur += 1
					continue
				}
			}
			hm := 0.5 * (f64(hx0) + f64(hx1))
			if has_prev_top {
				#no_bounds_check for bl_top < prev_slab_len {
					bx := transmute(f64)cw_ax[bl_top]
					if bx < hm {
						in_below_top = cw_ay[bl_top] != 0
						bl_top += 1
					} else {
						break
					}
				}
			}
			if in_below_top {
				if n_kept >= max_kept_chk {bctx.out_error = 3; return 3}
				loop_px[n_kept] = hx1; loop_py[n_kept] = y_top_val
				clean_px[n_kept] = hx0; clean_py[n_kept] = y_top_val
				n_kept += 1
			}
			h_cur += 1
		}
	}
	if n_kept == 0 {return 0}

	// n_kept <= max_kept_chk <= max_h == len(b_ax/b_bx/b_used/b_order), so every store is in range.
	#no_bounds_check for i in 0 ..< n_kept {
		cb_ax[i] = loop_px[i]; cb_ay[i] = loop_py[i]
		cb_bx[i] = clean_px[i]; cb_by[i] = clean_py[i]
		cb_used[i] = 0
	}
	_ = v_sort_b_edges(bctx, n_kept)

	max_raw_pts := u64(len(bctx.raw_px))
	max_raw_paths := u64(len(bctx.raw_off))
	n_raw_pts := u64(0)
	n_raw_paths := u64(0)

	v_emit_clean_ring :: proc(
		ctx: ^Bool_Ctx,
		src_px, src_py: []i64,
		sub_len: u64,
		max_raw_pts, max_raw_paths: u64,
		n_raw_pts, n_raw_paths: ^u64,
	) -> i32 {
		if sub_len < 3 {return 0}
		clean_px := ctx.clean_px[:]
		clean_py := ctx.clean_py[:]
		raw_px := ctx.raw_px[:]
		raw_py := ctx.raw_py[:]
		c_len := u64(0)
		#no_bounds_check for r in 0 ..< sub_len {
			qx := src_px[r]; qy := src_py[r]
			if c_len == 0 || qx != clean_px[c_len - 1] || qy != clean_py[c_len - 1] {
				clean_px[c_len] = qx; clean_py[c_len] = qy
				c_len += 1
			}
		}
		for c_len > 1 && clean_px[c_len - 1] == clean_px[0] && clean_py[c_len - 1] == clean_py[0] {
			c_len -= 1
		}
		if c_len < 3 {return 0}
		r_off := n_raw_pts^
		r_len := u64(0)
		p_prev_x := clean_px[c_len - 1]
		p_prev_y := clean_py[c_len - 1]
		#no_bounds_check for ci in 0 ..< c_len {
			cx := clean_px[ci]; cy := clean_py[ci]
			ni := ci + 1
			if ni >= c_len {ni = 0}
			nx2 := clean_px[ni]; ny2 := clean_py[ni]
			cr := i128(cx - p_prev_x) * i128(ny2 - cy) - i128(cy - p_prev_y) * i128(nx2 - cx)
			if cr != 0 {
				if n_raw_pts^ + r_len >= max_raw_pts {ctx.out_error = 3; return 3}
				raw_px[r_off + r_len] = cx
				raw_py[r_off + r_len] = cy
				r_len += 1
			}
			p_prev_x, p_prev_y = cx, cy
		}
		if r_len >= 3 {
			area := v_path_area_2(ctx, r_off, r_len)
			if area != 0 {
				if n_raw_paths^ >= max_raw_paths {ctx.out_error = 3; return 3}
				ctx.raw_off[n_raw_paths^] = r_off
				ctx.raw_cnt[n_raw_paths^] = r_len
				ctx.raw_area_lo[n_raw_paths^] = u64(area)
				ctx.raw_area_hi[n_raw_paths^] = i64(area >> 64)
				ctx.raw_rot[n_raw_paths^] = v_min_rot(ctx, r_off, r_len)
				n_raw_paths^ += 1
				n_raw_pts^ += r_len
			}
		}
		return 0
	}

	for start_oi in 0 ..< n_kept {
		start_idx := u64(cb_order[start_oi])
		if cb_used[start_idx] != 0 {continue}
		cur_idx := start_idx
		sx := cb_ax[start_idx]; sy := cb_ay[start_idx]
		l_len := u64(0)
		closed := false
		step := u64(0)
		for step <= n_kept {
			if cb_used[cur_idx] != 0 {break}
			cb_used[cur_idx] = 1
			loop_px[l_len] = cb_ax[cur_idx]
			loop_py[l_len] = cb_ay[cur_idx]
			l_len += 1
			nx := cb_bx[cur_idx]; ny := cb_by[cur_idx]
			if nx == sx && ny == sy {closed = true; break}
			first_cand := v_find_edge_start(bctx, n_kept, nx, ny)
			rx := cb_ax[cur_idx] - nx
			ry := cb_ay[cur_idx] - ny
			best_idx := n_kept
			best_dx, best_dy := i64(0), i64(0)
			for ci := first_cand; ci < n_kept; ci += 1 {
				cand := u64(cb_order[ci])
				if cb_ax[cand] != nx || cb_ay[cand] != ny {break}
				if cb_used[cand] == 0 {
					cdx := cb_bx[cand] - cb_ax[cand]
					cdy := cb_by[cand] - cb_ay[cand]
					if best_idx == n_kept || v_cw_turn_less(rx, ry, cdx, cdy, best_dx, best_dy) {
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
					if bctx.active_px[a] == px && bctx.active_py[a] == py {found = a; break}
				}
				if found < act_len {
					if rc := v_emit_clean_ring(bctx, bctx.active_px[found:], bctx.active_py[found:], act_len - found, max_raw_pts, max_raw_paths, &n_raw_pts, &n_raw_paths); rc != 0 {
						return rc
					}
					act_len = found + 1
				} else {
					bctx.active_px[act_len] = px; bctx.active_py[act_len] = py
					act_len += 1
				}
			}
			if rc := v_emit_clean_ring(bctx, bctx.active_px[:], bctx.active_py[:], act_len, max_raw_pts, max_raw_paths, &n_raw_pts, &n_raw_paths); rc != 0 {
				return rc
			}
		}
	}

	if n_raw_paths == 0 {return 0}
	total_area := i128(0)
	for pi in 0 ..< n_raw_paths {
		total_area += i128(bctx.raw_area_lo[pi]) | (i128(bctx.raw_area_hi[pi]) << 64)
	}
	if total_area <= 0 {return 0}

	_ = v_sort_raw(bctx, n_raw_paths)
	ow_check := u64(0)
	for oi in 0 ..< n_raw_paths {
		ow_check += bctx.raw_cnt[bctx.sort_idx[oi]]
	}
	if n_raw_paths > u64(len(bctx.out_offset)) || n_raw_paths > u64(len(bctx.out_count)) ||
	   ow_check > u64(len(bctx.out_px)) || ow_check > u64(len(bctx.out_py)) {
		bctx.out_error = 3
		return 3
	}
	ow := u64(0)
	for oi in 0 ..< n_raw_paths {
		pi := u64(bctx.sort_idx[oi])
		off := bctx.raw_off[pi]
		cnt := bctx.raw_cnt[pi]
		rot := bctx.raw_rot[pi]
		bctx.out_offset[oi] = ow
		bctx.out_count[oi] = cnt
		#no_bounds_check for k in 0 ..< cnt {
			rk := rot + k
			if rk >= cnt {rk -= cnt}
			bctx.out_px[ow + k] = bctx.raw_px[off + rk]
			bctx.out_py[ow + k] = bctx.raw_py[off + rk]
		}
		ow += cnt
	}
	bctx.out_n_paths = n_raw_paths
	bctx.out_n_points = ow
	return 0
}

m3_vatti_eval :: proc(bctx: ^Bool_Ctx, vctx: ^Vatti_Ctx) -> i32 {
	return m3_vatti_eval_prefix(bctx, vctx, u64(len(bctx.subj_offset)), u64(len(bctx.subj_px)))
}
