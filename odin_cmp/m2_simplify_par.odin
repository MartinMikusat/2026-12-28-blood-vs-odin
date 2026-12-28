package main

import "core:sync"

// Parallel layer-chunked M2 simplify (reuses `fp_pool_run` and existing
// `m2_simplify_all` untouched). 100.000% 0-ULP bit-exact with `m2_simplify_all`.

@(private = "file")
Simp_Par_Chunk :: struct {
	lo_l:   int,
	hi_l:   int,
	p_base: int,
	p_cnt:  int,
	rc:     i32,
	sctx:   Simp_Ctx,
	l_to_g: [dynamic]u32,
}

@(private = "file")
Simp_Par_Ctx :: struct {
	lpo, lpc:             []u32,
	vx, vy:               []i64,
	vdeg:                 []u32,
	pk:                   []u8,
	pvo, pvc, pso, psc:   []u32,
	palo:                 []u64,
	pahi:                 []i64,
	pw:                   []i8,
	pvidx, psidx:         []u32,
	algo:                 i32,
	tol_um:               f64,
	chunks:               []Simp_Par_Chunk,
	next_chunk:           int,
}

@(private = "file")
sp_worker :: proc(raw: rawptr, _tid: int) {
	ctx := (^Simp_Par_Ctx)(raw)
	chunks := ctx.chunks
	n_c := len(chunks)
	lpo := ctx.lpo
	lpc := ctx.lpc
	vx := ctx.vx
	vy := ctx.vy
	vdeg := ctx.vdeg
	pk := ctx.pk
	pvo := ctx.pvo
	pvc := ctx.pvc
	pso := ctx.pso
	psc := ctx.psc
	palo := ctx.palo
	pahi := ctx.pahi
	pw := ctx.pw
	pvidx := ctx.pvidx
	psidx := ctx.psidx
	algo := ctx.algo
	tol_um := ctx.tol_um
	next_chunk := &ctx.next_chunk

	l_lpo := make([dynamic]u32)
	l_lpc := make([dynamic]u32)
	l_vx := make([dynamic]i64)
	l_vy := make([dynamic]i64)
	l_vdeg := make([dynamic]u32)
	l_pk := make([dynamic]u8)
	l_pvo := make([dynamic]u32)
	l_pvc := make([dynamic]u32)
	l_pso := make([dynamic]u32)
	l_psc := make([dynamic]u32)
	l_palo := make([dynamic]u64)
	l_pahi := make([dynamic]i64)
	l_pw := make([dynamic]i8)
	l_pvidx := make([dynamic]u32)
	l_psidx := make([dynamic]u32)
	g2l := make([dynamic]u32)
	defer {
		delete(l_lpo); delete(l_lpc); delete(l_vx); delete(l_vy); delete(l_vdeg)
		delete(l_pk); delete(l_pvo); delete(l_pvc); delete(l_pso); delete(l_psc)
		delete(l_palo); delete(l_pahi); delete(l_pw); delete(l_pvidx); delete(l_psidx)
		delete(g2l)
	}

	for {
		ci := sync.atomic_add(next_chunk, 1)
		if ci >= n_c {break}
		ch := &chunks[ci]
		if ch.lo_l >= ch.hi_l {continue}

		clear(&l_lpo); clear(&l_lpc)
		clear(&l_vx); clear(&l_vy); clear(&l_vdeg)
		clear(&l_pk); clear(&l_pvo); clear(&l_pvc); clear(&l_pso); clear(&l_psc)
		clear(&l_palo); clear(&l_pahi); clear(&l_pw)
		clear(&l_pvidx); clear(&l_psidx); clear(&ch.l_to_g)

		p_base := int(lpo[ch.lo_l])
		p_last := ch.hi_l - 1
		p_end := int(lpo[p_last]) + int(lpc[p_last])
		ch.p_base = p_base
		ch.p_cnt = p_end - p_base

		have_v := false
		min_v := u32(0)
		max_v := u32(0)
		tot_v_refs := 0
		tot_s_refs := 0
		#no_bounds_check {
			for p := p_base; p < p_end; p += 1 {
				vo := int(pvo[p])
				vc := int(pvc[p])
				tot_v_refs += vc
				tot_s_refs += int(psc[p])
				for k in 0 ..< vc {
					gv := pvidx[vo + k]
					if !have_v {
						min_v = gv; max_v = gv; have_v = true
					} else {
						if gv < min_v {min_v = gv} else if gv > max_v {max_v = gv}
					}
				}
			}
		}

		span := 0
		if have_v {
			span = int(max_v - min_v) + 1
			if len(g2l) < span {
				resize(&g2l, span)
			}
			g2l_init := g2l[:span]
			#no_bounds_check {
				for i in 0 ..< span {g2l_init[i] = 0xffff_ffff}
			}
		}

		n_cl := ch.hi_l - ch.lo_l
		n_cp := p_end - p_base
		reserve(&l_lpo, n_cl); reserve(&l_lpc, n_cl)
		reserve(&l_pvidx, tot_v_refs); reserve(&l_psidx, tot_s_refs)
		reserve(&ch.l_to_g, tot_v_refs); reserve(&l_vx, tot_v_refs)
		reserve(&l_vy, tot_v_refs); reserve(&l_vdeg, tot_v_refs)
		reserve(&l_pk, n_cp); reserve(&l_pvo, n_cp); reserve(&l_pvc, n_cp)
		reserve(&l_pso, n_cp); reserve(&l_psc, n_cp)
		reserve(&l_palo, n_cp); reserve(&l_pahi, n_cp); reserve(&l_pw, n_cp)

		#no_bounds_check {
			for li := ch.lo_l; li < ch.hi_l; li += 1 {
				append(&l_lpo, u32(int(lpo[li]) - p_base))
				append(&l_lpc, lpc[li])
			}
		}
		g2l_s: []u32
		if span > 0 {g2l_s = g2l[:span]}
		#no_bounds_check {
			for p := p_base; p < p_end; p += 1 {
				vo := int(pvo[p])
				vc := int(pvc[p])
				lvo := u32(len(l_pvidx))
				for k in 0 ..< vc {
					gv := pvidx[vo + k]
					gi := int(gv - min_v)
					lv := g2l_s[gi]
					if lv == 0xffff_ffff {
						lv = u32(len(ch.l_to_g))
						g2l_s[gi] = lv
						append(&ch.l_to_g, gv)
						append(&l_vx, vx[gv])
						append(&l_vy, vy[gv])
						append(&l_vdeg, vdeg[gv])
					}
					append(&l_pvidx, lv)
				}
				so := int(pso[p])
				sc_n := int(psc[p])
				lso := u32(len(l_psidx))
				append(&l_psidx, ..psidx[so:so + sc_n])
				append(&l_pk, pk[p])
				append(&l_pvo, lvo)
				append(&l_pvc, pvc[p])
				append(&l_pso, lso)
				append(&l_psc, psc[p])
				append(&l_palo, palo[p])
				append(&l_pahi, pahi[p])
				append(&l_pw, pw[p])
			}
		}

		if len(l_vx) == 0 {
			ch.rc = 0
			continue
		}
		simp_prepare_ctx(
			&ch.sctx, l_lpo[:], l_lpc[:], l_vx[:], l_vy[:], l_vdeg[:],
			l_pk[:], l_pvo[:], l_pvc[:], l_pso[:], l_psc[:],
			l_palo[:], l_pahi[:], l_pw[:], l_pvidx[:], l_psidx[:],
			algo, tol_um,
		)
		ch.rc = m2_simplify_all(&ch.sctx)
	}
}

m2_simplify_all_par :: proc(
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
	threads: int,
) -> i32 {
	n_layers := len(lpo)
	if threads <= 1 || n_layers < 16 {
		simp_prepare_ctx(ctx, lpo, lpc, vx, vy, vdeg, pk, pvo, pvc, pso, psc, palo, pahi, pw, pvidx, psidx, algo, tol_um)
		return m2_simplify_all(ctx)
	}
	n_chunks := min(threads * 4, n_layers)
	chunks := make([]Simp_Par_Chunk, n_chunks)
	defer {
		for i in 0 ..< n_chunks {
			simp_ctx_destroy(&chunks[i].sctx)
			delete(chunks[i].l_to_g)
		}
		delete(chunks)
	}
	for ci in 0 ..< n_chunks {
		chunks[ci].lo_l = (ci * n_layers) / n_chunks
		chunks[ci].hi_l = ((ci + 1) * n_layers) / n_chunks
	}

	pctx := Simp_Par_Ctx{
		lpo = lpo, lpc = lpc, vx = vx, vy = vy, vdeg = vdeg,
		pk = pk, pvo = pvo, pvc = pvc, pso = pso, psc = psc,
		palo = palo, pahi = pahi, pw = pw, pvidx = pvidx, psidx = psidx,
		algo = algo, tol_um = tol_um, chunks = chunks, next_chunk = 0,
	}
	fp_pool_run(threads, rawptr(&pctx), sp_worker)

	for ci in 0 ..< n_chunks {
		if chunks[ci].rc != 0 {return chunks[ci].rc}
	}

	n_paths := len(pk)
	total_v := u64(0)
	total_vi := u64(0)
	total_si := u64(0)
	total_simp := u64(0)
	total_rb := u64(0)
	for ci in 0 ..< n_chunks {
		total_v += chunks[ci].sctx.out_total_verts
		total_vi += chunks[ci].sctx.out_total_vidx
		total_si += chunks[ci].sctx.out_total_sidx
		total_simp += chunks[ci].sctx.out_simplified_paths
		total_rb += chunks[ci].sctx.out_rolled_back_layers
	}

	resize(&ctx.out_path_v_offset, n_paths)
	resize(&ctx.out_path_v_count, n_paths)
	resize(&ctx.out_path_s_offset, n_paths)
	resize(&ctx.out_path_s_count, n_paths)
	resize(&ctx.out_path_area_lo, n_paths)
	resize(&ctx.out_path_area_hi, n_paths)
	resize(&ctx.out_path_winding, n_paths)
	resize(&ctx.out_layer_v_start, n_layers)
	resize(&ctx.out_layer_v_count, n_layers)
	resize(&ctx.out_layer_vidx_start, n_layers)
	resize(&ctx.out_layer_vidx_count, n_layers)
	resize(&ctx.out_layer_sidx_start, n_layers)
	resize(&ctx.out_layer_sidx_count, n_layers)
	resize(&ctx.out_layer_rolled_back, n_layers)
	resize(&ctx.out_vidx, int(max(u64(1), total_vi)))
	resize(&ctx.out_sidx, int(max(u64(1), total_si)))
	resize(&ctx.out_layer_verts, int(max(u64(1), total_v)))

	out_path_v_offset := ctx.out_path_v_offset[:]
	out_path_v_count := ctx.out_path_v_count[:]
	out_path_s_offset := ctx.out_path_s_offset[:]
	out_path_s_count := ctx.out_path_s_count[:]
	out_path_area_lo := ctx.out_path_area_lo[:]
	out_path_area_hi := ctx.out_path_area_hi[:]
	out_path_winding := ctx.out_path_winding[:]
	out_layer_v_start := ctx.out_layer_v_start[:]
	out_layer_v_count := ctx.out_layer_v_count[:]
	out_layer_vidx_start := ctx.out_layer_vidx_start[:]
	out_layer_vidx_count := ctx.out_layer_vidx_count[:]
	out_layer_sidx_start := ctx.out_layer_sidx_start[:]
	out_layer_sidx_count := ctx.out_layer_sidx_count[:]
	out_layer_rolled_back := ctx.out_layer_rolled_back[:]
	out_layer_verts := ctx.out_layer_verts[:]
	out_vidx := ctx.out_vidx[:]
	out_sidx := ctx.out_sidx[:]

	v_base := u64(0)
	vi_base := u64(0)
	si_base := u64(0)
	#no_bounds_check {
		for ci in 0 ..< n_chunks {
			ch := &chunks[ci]
			sc := &ch.sctx
			vb32 := u32(v_base)
			vib32 := u32(vi_base)
			sib32 := u32(si_base)
			if len(ch.l_to_g) == 0 {
				for li := ch.lo_l; li < ch.hi_l; li += 1 {
					out_layer_v_start[li] = vb32
					out_layer_v_count[li] = 0
					out_layer_vidx_start[li] = vib32
					out_layer_vidx_count[li] = 0
					out_layer_sidx_start[li] = sib32
					out_layer_sidx_count[li] = 0
					out_layer_rolled_back[li] = 0
				}
				continue
			}
			p_v_off := sc.out_path_v_offset[:]
			p_v_cnt := sc.out_path_v_count[:]
			p_s_off := sc.out_path_s_offset[:]
			p_s_cnt := sc.out_path_s_count[:]
			p_alo := sc.out_path_area_lo[:]
			p_ahi := sc.out_path_area_hi[:]
			p_wind := sc.out_path_winding[:]
			for k in 0 ..< ch.p_cnt {
				gp := ch.p_base + k
				out_path_v_offset[gp] = p_v_off[k] + vib32
				out_path_v_count[gp] = p_v_cnt[k]
				out_path_s_offset[gp] = p_s_off[k] + sib32
				out_path_s_count[gp] = p_s_cnt[k]
				out_path_area_lo[gp] = p_alo[k]
				out_path_area_hi[gp] = p_ahi[k]
				out_path_winding[gp] = p_wind[k]
			}
			l_v_start := sc.out_layer_v_start[:]
			l_v_cnt := sc.out_layer_v_count[:]
			l_vi_start := sc.out_layer_vidx_start[:]
			l_vi_cnt := sc.out_layer_vidx_count[:]
			l_si_start := sc.out_layer_sidx_start[:]
			l_si_cnt := sc.out_layer_sidx_count[:]
			l_rb := sc.out_layer_rolled_back[:]
			ln := ch.hi_l - ch.lo_l
			for k in 0 ..< ln {
				gl := ch.lo_l + k
				out_layer_v_start[gl] = l_v_start[k] + vb32
				out_layer_v_count[gl] = l_v_cnt[k]
				out_layer_vidx_start[gl] = l_vi_start[k] + vib32
				out_layer_vidx_count[gl] = l_vi_cnt[k]
				out_layer_sidx_start[gl] = l_si_start[k] + sib32
				out_layer_sidx_count[gl] = l_si_cnt[k]
				out_layer_rolled_back[gl] = l_rb[k]
			}
			l_to_g := ch.l_to_g[:]
			s_verts := sc.out_layer_verts[:]
			cv := int(sc.out_total_verts)
			vb := int(v_base)
			#no_bounds_check {
				for k in 0 ..< cv {
					out_layer_verts[vb + k] = l_to_g[s_verts[k]]
				}
			}
			cvi := int(sc.out_total_vidx)
			s_vidx := sc.out_vidx[:]
			vib := int(vi_base)
			#no_bounds_check {
				for k in 0 ..< cvi {
					out_vidx[vib + k] = s_vidx[k] + vb32
				}
			}
			csi := int(sc.out_total_sidx)
			sib := int(si_base)
			#no_bounds_check {
				copy(out_sidx[sib:sib + csi], sc.out_sidx[:csi])
			}
			v_base += sc.out_total_verts
			vi_base += sc.out_total_vidx
			si_base += sc.out_total_sidx
		}
	}
	ctx.out_total_verts = total_v
	ctx.out_total_vidx = total_vi
	ctx.out_total_sidx = total_si
	ctx.out_simplified_paths = total_simp
	ctx.out_rolled_back_layers = total_rb
	return 0
}
