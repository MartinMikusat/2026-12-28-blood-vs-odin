package main

import "base:runtime"
import "core:math"
import "core:sync"
import "core:time"

// Grow `arr` to `need` elements without zeroing. When capacity already
// suffices (the common steady-state case) the length is bumped directly; every
// caller below fully writes slots [old_len, need) before reading them, so
// skipping the zeroing that `resize`/`non_zero_resize` would do is
// unobservable. Otherwise reserve geometrically and only then fall back to
// `non_zero_resize`. Returns false only if the allocation failed.
@(private = "file")
wi_grow_len :: #force_inline proc(arr: ^[dynamic]$T, need: int) -> bool {
	raw := cast(^runtime.Raw_Dynamic_Array)arr
	if need <= raw.cap {
		raw.len = need
		return true
	}
	new_cap := max(need, max(raw.cap * 2, 64))
	reserve(arr, new_cap)
	if need <= raw.cap {
		raw.len = need
		return true
	}
	return non_zero_resize(arr, need) == nil
}

// Parallel layer-chunked walls + skins + rectilinear infill (100% bit-exact
// with wi_generate_motion_plan; reuses fp_pool_run from fused_par.odin).
//
// Geometry *and* motion emission are both chunk-parallel: each worker emits its
// regions' moves into chunk-local `mp_*` arrays with a chunk-local cursor, so the
// only sequential work left is (a) the FNV-1a fold over the chunk-local integer
// geometry (FNV is order-dependent, so it cannot be chunked) and (b) a bulk
// `copy` of each chunk's moves into `mp`, plus 0..3 seam moves inserted at each
// chunk boundary to reproduce exactly what the sequential pass would have
// emitted for the (prev end) -> (chunk start) travel.

Wi_Reg_Rec :: struct {
	li:       u32,
	lz_mm:    f64,
	inf_kind: u8,
	inf_feed: f64,
	w_cnt:    int,
	i_cnt:    int,
}

Wi_Move_Run :: struct {
	lo:    u32,
	hi:    u32,
	z:     f64,
	f:     f64,
	kind:  u8,
	layer: u32,
}

Wi_Chunk :: struct {
	lo_l:      int,
	hi_l:      int,
	wall_rx:   [dynamic]i64,
	wall_ry:   [dynamic]i64,
	wall_off:  [dynamic]int,
	wall_cnt:  [dynamic]int,
	wall_knd:  [dynamic]u8,
	inf_x0:    [dynamic]i64,
	inf_y0:    [dynamic]i64,
	inf_x1:    [dynamic]i64,
	inf_y1:    [dynamic]i64,
	regs:      [dynamic]Wi_Reg_Rec,
	// chunk-local motion (identical layout/order to Motion_Plan)
	mp_x:       [dynamic]f64,
	mp_y:       [dynamic]f64,
	mp_z:       [dynamic]f64,
	mp_e:       [dynamic]f64,
	mp_f:       [dynamic]f64,
	mp_kind:    [dynamic]u8,
	mp_layer:   [dynamic]u32,
	// populated only when `ctx.emit_runs == true` (`--tp-par --no-hash`), replacing mp_z/f/kind/layer
	runs:       [dynamic]Wi_Move_Run,
	// seam metadata
	seam_layer: u32, // layer of the chunk-leading travel == layer of its MP_UNRETRACT
	wall_h:     u64, // running (global) FNV fold after this chunk, for parity bisects
	inf_h:      u64, // running (global) FNV fold after this chunk, for parity bisects
	w_segs:     u64,
	i_segs:     u64,
	have_box:   bool,
	min_xm:     f64,
	min_ym:     f64,
	max_xm:     f64,
	max_ym:     f64,
	first_x:    f64,
	first_y:    f64,
	first_z:    f64,
	last_x:     f64,
	last_y:     f64,
	last_z:     f64,
	have_moves: bool,
	walls_ns:   i64,
	infill_ns:  i64,
	motion_ns:  i64,
}

Wi_Par_Ctx :: struct {
	layer_z_um:    []i64,
	vert_x:        []i64,
	vert_y:        []i64,
	path_v_offset: []u32,
	path_v_count:  []u32,
	path_vidx:     []u32,
	rb:            ^Rb_Result,
	cfg:           Slice_Config,
	solid_step_u:  i64,
	sparse_step_u: i64,
	chunks:        []Wi_Chunk,
	next_chunk:    int,
	no_hash:       bool,
	emit_runs:     bool,
}

wi_chunk_destroy :: proc(ch: ^Wi_Chunk) {
	delete(ch.wall_rx); delete(ch.wall_ry)
	delete(ch.wall_off); delete(ch.wall_cnt); delete(ch.wall_knd)
	delete(ch.inf_x0); delete(ch.inf_y0); delete(ch.inf_x1); delete(ch.inf_y1)
	delete(ch.regs)
	delete(ch.mp_x); delete(ch.mp_y); delete(ch.mp_z); delete(ch.mp_e); delete(ch.mp_f)
	delete(ch.mp_kind); delete(ch.mp_layer)
	delete(ch.runs)
	ch^ = {}
}

wi_chunk_append_run :: #force_inline proc(ch: ^Wi_Chunk, lo, hi: int, z, f: f64, kind: u8, layer: u32 = 0) {
	if hi <= lo {return}
	n := len(ch.runs)
	if n > 0 {
		last := &ch.runs[n - 1]
		if last.hi == u32(lo) && last.kind == kind && last.z == z && last.f == f && last.layer == layer {
			last.hi = u32(hi)
			return
		}
	}
	append(&ch.runs, Wi_Move_Run{lo = u32(lo), hi = u32(hi), z = z, f = f, kind = kind, layer = layer})
}

wi_chunk_push_move_run :: #force_inline proc(ch: ^Wi_Chunk, x, y, z, e, f: f64, kind: u8, layer: u32 = 0) {
	if !ch.have_moves {
		ch.have_moves = true
		ch.first_x, ch.first_y, ch.first_z = x, y, z
	}
	lo := len(ch.mp_x)
	// Hot path: every caller pre-reserves mp_x/mp_y/mp_e, so when capacity is
	// already there write the slot in place and bump the three lengths instead
	// of paying three `append` capacity checks + three length/data reloads.
	if cap(ch.mp_x) > lo && cap(ch.mp_y) > lo && cap(ch.mp_e) > lo {
		#no_bounds_check {
			(cast(^runtime.Raw_Dynamic_Array)&ch.mp_x).len = lo + 1
			(cast(^runtime.Raw_Dynamic_Array)&ch.mp_y).len = lo + 1
			(cast(^runtime.Raw_Dynamic_Array)&ch.mp_e).len = lo + 1
			ch.mp_x[lo] = x
			ch.mp_y[lo] = y
			ch.mp_e[lo] = e
		}
	} else {
		append(&ch.mp_x, x)
		append(&ch.mp_y, y)
		append(&ch.mp_e, e)
	}
	wi_chunk_append_run(ch, lo, lo + 1, z, f, kind, layer)
}

wi_chunk_push_move :: proc(ch: ^Wi_Chunk, x, y, z, e, f: f64, kind: u8, li: u32) {
	if !ch.have_moves {
		// The first move a chunk emits is always its leading MP_TRAVEL.
		ch.have_moves = true
		ch.first_x, ch.first_y, ch.first_z = x, y, z
	}
	append(&ch.mp_x, x)
	append(&ch.mp_y, y)
	append(&ch.mp_z, z)
	append(&ch.mp_e, e)
	append(&ch.mp_f, f)
	append(&ch.mp_kind, kind)
	append(&ch.mp_layer, li)
}

// Chunk-local twin of wi_emit_travel_and_retract. The chunk cursor starts at
// `have_pos == false`, so the chunk's first move is always a bare MP_TRAVEL to
// its first destination (no retract/unretract yet): the retract/travel/unretract
// triple across a chunk boundary is reconstructed by the sequential stitch.
wi_chunk_travel_and_retract :: proc(
	ch: ^Wi_Chunk,
	cur_x, cur_y, cur_z, tx, ty, tz: f64,
	cfg: ^Slice_Config,
	have_pos: bool,
	li: u32,
	emit_runs: bool = false,
) -> bool {
	dx := tx - cur_x
	dy := ty - cur_y
	dist := math.sqrt(dx * dx + dy * dy)
	need_retract := have_pos && dist > cfg.retract_min_travel_mm
	if need_retract {
		if emit_runs {
			wi_chunk_push_move_run(ch, cur_x, cur_y, cur_z, -cfg.retract_mm, cfg.retract_f, MP_RETRACT)
		} else {
			wi_chunk_push_move(ch, cur_x, cur_y, cur_z, -cfg.retract_mm, cfg.retract_f, MP_RETRACT, 0)
		}
	}
	if !have_pos || dist > 1e-4 || math.abs(tz - cur_z) > 1e-4 {
		if emit_runs {
			wi_chunk_push_move_run(ch, tx, ty, tz, 0.0, cfg.travel_f, MP_TRAVEL)
		} else {
			wi_chunk_push_move(ch, tx, ty, tz, 0.0, cfg.travel_f, MP_TRAVEL, 0)
		}
	}
	if !have_pos {
		// Only the chunk-leading travel lands here; `li` is the layer the
		// sequential pass would stamp on the seam MP_UNRETRACT.
		ch.seam_layer = li
	}
	return need_retract
}

// Bulk-append chunk moves [from:]. Keeps the sequential move order exactly.
wi_chunk_append_moves :: proc(mp: ^Motion_Plan, ch: ^Wi_Chunk, from: int) {
	n := len(ch.mp_x) - from
	if n <= 0 {
		return
	}
	base := len(mp.x)
	resize(&mp.x, base + n); copy(mp.x[base:], ch.mp_x[from:])
	resize(&mp.y, base + n); copy(mp.y[base:], ch.mp_y[from:])
	resize(&mp.z, base + n); copy(mp.z[base:], ch.mp_z[from:])
	resize(&mp.e, base + n); copy(mp.e[base:], ch.mp_e[from:])
	resize(&mp.f, base + n); copy(mp.f[base:], ch.mp_f[from:])
	resize(&mp.kind, base + n); copy(mp.kind[base:], ch.mp_kind[from:])
	resize(&mp.layer, base + n); copy(mp.layer[base:], ch.mp_layer[from:])
}

wi_par_worker :: proc(raw: rawptr, _tid: int) {
	ctx := (^Wi_Par_Ctx)(raw)
	n_chunks := len(ctx.chunks)
	n_layers := len(ctx.rb.layers)
	cfg := ctx.cfg
	min_span_v := f64(cfg.line_width_um) * 0.5

	pi := 3.14159265358979323846
	r_fil := 0.5 * cfg.filament_diam_mm
	fil_area := pi * r_fil * r_fil
	e_per_mm := (f64(cfg.line_width_um) * 0.001 * f64(cfg.layer_height_um) * 0.001) / fil_area

	src_x := make([dynamic]i64)
	src_y := make([dynamic]i64)
	enx := make([dynamic]f64)
	eny := make([dynamic]f64)
	dst_x := make([dynamic]i64)
	dst_y := make([dynamic]i64)
	seg_u0 := make([dynamic]i64)
	seg_v0 := make([dynamic]i64)
	seg_u1 := make([dynamic]i64)
	seg_v1 := make([dynamic]i64)
	hits_v := make([dynamic]f64)
	// Active-edge scanline sweep scratch (worker-reused across regions).
	bucket_head := make([dynamic]i32)
	seg_next := make([dynamic]i32)
	act_hi := make([dynamic]i64)
	act_u0 := make([dynamic]i64)
	act_du := make([dynamic]f64)
	act_sv0 := make([dynamic]f64)
	act_dsv := make([dynamic]f64)
	defer {
		delete(src_x); delete(src_y); delete(enx); delete(eny); delete(dst_x); delete(dst_y)
		delete(seg_u0); delete(seg_v0); delete(seg_u1); delete(seg_v1); delete(hits_v)
		delete(bucket_head); delete(seg_next); delete(act_hi)
		delete(act_u0); delete(act_du); delete(act_sv0); delete(act_dsv)
	}

	for {
		ci := sync.atomic_add(&ctx.next_chunk, 1)
		if ci >= n_chunks {
			break
		}
		ch := &ctx.chunks[ci]
		walls_ns := i64(0)
		infill_ns := i64(0)
		motion_ns := i64(0)
		cur_x, cur_y, cur_z := 0.0, 0.0, 0.0
		have_pos := false
		for li in ch.lo_l ..< ch.hi_l {
			lay := ctx.rb.layers[li]
			reg_off := int(lay.region_offset)
			reg_cnt := int(lay.region_count)
			if reg_cnt == 0 {
				continue
			}
			lz_um := li < len(ctx.layer_z_um) ? ctx.layer_z_um[li] : i64(li + 1) * cfg.layer_height_um
			lz_mm := f64(lz_um) / 1000.0
			li_u32 := u32(li)
			is_solid := u32(li) < cfg.bottom_layers || u32(li) + cfg.top_layers >= u32(n_layers)
			step_u := is_solid ? ctx.solid_step_u : ctx.sparse_step_u
			flip_dir := (li & 1) != 0
			inf_kind := is_solid ? MP_SKIN : MP_INFILL
			inf_feed := is_solid ? cfg.skin_f : cfg.infill_f

			for ri in 0 ..< reg_cnt {
				reg := ctx.rb.regions[reg_off + ri]
				rc_off := int(reg.contour_offset)
				rc_cnt := int(reg.contour_count)
				if rc_cnt == 0 {
					continue
				}
				if ctx.no_hash {
					// Drop the large per-point geometry buffers between regions so
					// wall_rx/ry stay hot in L1/L2 instead of accumulating ~96 MiB.
					// wall_off/cnt/knd stay intact: wall_off offsets index the
					// just-cleared wall_rx/ry, and wall_cnt feeds the no_hash count pass.
					clear(&ch.wall_rx); clear(&ch.wall_ry)
					clear(&ch.inf_x0); clear(&ch.inf_y0); clear(&ch.inf_x1); clear(&ch.inf_y1)
				}
				tw0 := time.tick_now()
				rw_start := len(ch.wall_off)
				ri_start := len(ch.inf_x0)
				clear(&seg_u0); clear(&seg_v0); clear(&seg_u1); clear(&seg_v1)
				have_uv := false
				u_min, u_max := i64(0), i64(0)

				for c_k in 0 ..< rc_cnt {
					c_idx := int(ctx.rb.region_contour_indices[rc_off + c_k])
					c := ctx.rb.contours[c_idx]
					is_hole := c.role == 2
					if !wi_load_ring(ctx.vert_x, ctx.vert_y, ctx.path_v_offset, ctx.path_v_count, ctx.path_vidx, u64(c.path_idx), is_hole, &src_x, &src_y) {
						continue
					}
					sn := len(src_x)
					wi_compute_edge_normals(src_x[:], src_y[:], sn, &enx, &eny)
					wi_idx := cfg.wall_count
					for wi_idx > 0 {
						wi_idx -= 1
						inset := (f64(wi_idx) + 0.5) * f64(cfg.line_width_um)
						if wi_offset_ring(src_x[:], src_y[:], sn, enx[:], eny[:], inset, is_hole, &dst_x, &dst_y) {
							off := len(ch.wall_rx)
							dn := len(dst_x)
							knd := wi_idx == 0 ? MP_WALL_OUTER : MP_WALL_INNER
							if wi_grow_len(&ch.wall_rx, off + dn) && wi_grow_len(&ch.wall_ry, off + dn) {
								copy(ch.wall_rx[off:], dst_x[:dn])
								copy(ch.wall_ry[off:], dst_y[:dn])
							}
							append(&ch.wall_off, off)
							append(&ch.wall_cnt, dn)
							append(&ch.wall_knd, knd)
						}
					}
					inf_inset := f64(cfg.wall_count) * f64(cfg.line_width_um)
					if wi_offset_ring(src_x[:], src_y[:], sn, enx[:], eny[:], inf_inset, is_hole, &dst_x, &dst_y) {
						dn := len(dst_x)
						s_base := len(seg_u0)
						need := s_base + dn
						if wi_grow_len(&seg_u0, need) &&
						   wi_grow_len(&seg_v0, need) &&
						   wi_grow_len(&seg_u1, need) &&
						   wi_grow_len(&seg_v1, need) {
							su0_w := seg_u0[s_base:need]
							sv0_w := seg_v0[s_base:need]
							su1_w := seg_u1[s_base:need]
							sv1_w := seg_v1[s_base:need]
							ns := 0
							#no_bounds_check {
								fx0, fy0 := dst_x[0], dst_y[0]
								if !flip_dir {
									u_first := fx0 + fy0
									v_first := fy0 - fx0
									if !have_uv { u_min = u_first; u_max = u_first; have_uv = true }
									else if u_first < u_min { u_min = u_first } else if u_first > u_max { u_max = u_first }
									u0, v0 := u_first, v_first
									for k in 1 ..< dn {
										xk, yk := dst_x[k], dst_y[k]
										u1 := xk + yk
										v1 := yk - xk
										if u1 < u_min { u_min = u1 } else if u1 > u_max { u_max = u1 }
										if u0 != u1 {
											su0_w[ns] = u0; sv0_w[ns] = v0
											su1_w[ns] = u1; sv1_w[ns] = v1
											ns += 1
										}
										u0, v0 = u1, v1
									}
									if u0 != u_first {
										su0_w[ns] = u0; sv0_w[ns] = v0
										su1_w[ns] = u_first; sv1_w[ns] = v_first
										ns += 1
									}
								} else {
									u_first := fy0 - fx0
									v_first := fx0 + fy0
									if !have_uv { u_min = u_first; u_max = u_first; have_uv = true }
									else if u_first < u_min { u_min = u_first } else if u_first > u_max { u_max = u_first }
									u0, v0 := u_first, v_first
									for k in 1 ..< dn {
										xk, yk := dst_x[k], dst_y[k]
										u1 := yk - xk
										v1 := xk + yk
										if u1 < u_min { u_min = u1 } else if u1 > u_max { u_max = u1 }
										if u0 != u1 {
											su0_w[ns] = u0; sv0_w[ns] = v0
											su1_w[ns] = u1; sv1_w[ns] = v1
											ns += 1
										}
										u0, v0 = u1, v1
									}
									if u0 != u_first {
										su0_w[ns] = u0; sv0_w[ns] = v0
										su1_w[ns] = u_first; sv1_w[ns] = v_first
										ns += 1
									}
								}
							}
							if ns < dn {
								new_len := s_base + ns
								(cast(^runtime.Raw_Dynamic_Array)&seg_u0).len = new_len
								(cast(^runtime.Raw_Dynamic_Array)&seg_v0).len = new_len
								(cast(^runtime.Raw_Dynamic_Array)&seg_u1).len = new_len
								(cast(^runtime.Raw_Dynamic_Array)&seg_v1).len = new_len
							}
						} else {
							(cast(^runtime.Raw_Dynamic_Array)&seg_u0).len = s_base
							(cast(^runtime.Raw_Dynamic_Array)&seg_v0).len = s_base
							(cast(^runtime.Raw_Dynamic_Array)&seg_u1).len = s_base
							(cast(^runtime.Raw_Dynamic_Array)&seg_v1).len = s_base
							for k in 0 ..< dn {
								kn := k + 1 == dn ? 0 : k + 1
								x0, y0 := dst_x[k], dst_y[k]
								x1, y1 := dst_x[kn], dst_y[kn]
								u0 := !flip_dir ? x0 + y0 : y0 - x0
								v0 := !flip_dir ? y0 - x0 : x0 + y0
								u1 := !flip_dir ? x1 + y1 : y1 - x1
								v1 := !flip_dir ? y1 - x1 : x1 + y1
								if !have_uv {
									u_min = u0; u_max = u0; have_uv = true
								}
								if u0 < u_min {u_min = u0} else if u0 > u_max {u_max = u0}
								if u1 < u_min {u_min = u1} else if u1 > u_max {u_max = u1}
								if u0 != u1 {
									append(&seg_u0, u0); append(&seg_v0, v0)
									append(&seg_u1, u1); append(&seg_v1, v1)
								}
							}
						}
					}
				}
				tw1 := time.tick_now()
				walls_ns += i64(time.tick_diff(tw0, tw1))

				n_segs := len(seg_u0)
				if have_uv && n_segs >= 2 {
					su0 := seg_u0[:]
					sv0 := seg_v0[:]
					su1 := seg_u1[:]
					sv1 := seg_v1[:]
					if !wi_grow_len(&hits_v, n_segs) {
						resize(&hits_v, n_segs)
					}
					hv := hits_v[:]
					first_u := ((u_min + step_u) / step_u) * step_u
					// Active-edge scanline sweep: each segment is bucketed once by
					// the first scan index it covers, then rides the resident
					// `act` list until `hi <= u`. Exactly the same candidate set as
					// the O(n_segs) predicate per scan, but amortized O(1) per scan.
					n_scan := 0
					if first_u < u_max {
						n_scan = int((u_max - 1 - first_u) / step_u) + 1
					}
					if n_scan > 0 {
						// All scratch arrays are fully written before use
						// (active slots only read below `al`), so skip zero-fill on growth.
						if !wi_grow_len(&bucket_head, n_scan) {resize(&bucket_head, n_scan)}
						if !wi_grow_len(&seg_next, n_segs) {resize(&seg_next, n_segs)}
						if !wi_grow_len(&act_hi, n_segs) {resize(&act_hi, n_segs)}
						if !wi_grow_len(&act_u0, n_segs) {resize(&act_u0, n_segs)}
						if !wi_grow_len(&act_du, n_segs) {resize(&act_du, n_segs)}
						if !wi_grow_len(&act_sv0, n_segs) {resize(&act_sv0, n_segs)}
						if !wi_grow_len(&act_dsv, n_segs) {resize(&act_dsv, n_segs)}
						bh_fill := bucket_head[:]
						snext := seg_next[:]
						#no_bounds_check {
							for k in 0 ..< n_scan {
								bh_fill[k] = -1
							}
							for si in 0 ..< n_segs {
								u0, u1 := su0[si], su1[si]
								lo, hi: i64
								if u0 < u1 {
									lo, hi = u0, u1
								} else {
									lo, hi = u1, u0
								}
								k0 := lo <= first_u ? 0 : int((lo - first_u + step_u - 1) / step_u)
								if k0 < n_scan && first_u + i64(k0) * step_u < hi {
									snext[si] = bh_fill[k0]
									bh_fill[k0] = i32(si)
								}
							}
						}
					}
					bh := bucket_head[:]
					snext := seg_next[:]
					ahi := act_hi[:]
					au0 := act_u0[:]
					adu := act_du[:]
					asv0 := act_sv0[:]
					adsv := act_dsv[:]
					u := first_u
					rev := false
					al := 0
					for k in 0 ..< n_scan {
						#no_bounds_check {
							// Drop segments whose half-open span ended (swap-remove).
							ei := 0
							for ei < al {
								if ahi[ei] <= u {
									al -= 1
									ahi[ei] = ahi[al]
									au0[ei] = au0[al]
									adu[ei] = adu[al]
									asv0[ei] = asv0[al]
									adsv[ei] = adsv[al]
								} else {
									ei += 1
								}
							}
							// Activate the segments whose span starts at this scan.
							s := bh[k]
							for s >= 0 {
								si := int(s)
								u0, u1 := su0[si], su1[si]
								ahi[al] = u0 < u1 ? u1 : u0
								au0[al] = u0
								adu[al] = f64(u1 - u0)
								asv0[al] = f64(sv0[si])
								adsv[al] = f64(sv1[si] - sv0[si])
								al += 1
								s = snext[si]
							}
						}
						// `hv` is filled exactly `al` slots (one per active edge),
						// so the write index IS the loop index: no second counter.
						nh := al
						#no_bounds_check {
							for ai in 0 ..< al {
								t := f64(u - au0[ai]) / adu[ai]
								v := asv0[ai] + t * adsv[ai]
								hv[ai] = v
							}
						}
						if nh >= 2 {
							wi_insertion_sort_f64(hv[:nh])
							pairs := nh / 2
							uf := f64(u)
							base_i0 := len(ch.inf_x0)
							need_i0 := base_i0 + pairs
							if wi_grow_len(&ch.inf_x0, need_i0) &&
							   wi_grow_len(&ch.inf_y0, need_i0) &&
							   wi_grow_len(&ch.inf_x1, need_i0) &&
							   wi_grow_len(&ch.inf_y1, need_i0) {
								ix0, iy0, ix1, iy1: []i64
								#no_bounds_check {
									ix0 = ch.inf_x0[base_i0:need_i0]
									iy0 = ch.inf_y0[base_i0:need_i0]
									ix1 = ch.inf_x1[base_i0:need_i0]
									iy1 = ch.inf_y1[base_i0:need_i0]
								}
								out_i := 0
								#no_bounds_check {
									for pk in 0 ..< pairs {
										pi_i := rev ? pairs - 1 - pk : pk
										va := hv[pi_i * 2]
										vb := hv[pi_i * 2 + 1]
										if vb - va >= min_span_v {
											v_start := rev ? vb : va
											v_end := rev ? va : vb
											if !flip_dir {
												ix0[out_i] = i64(hw_round_f64((uf - v_start) * 0.5))
												iy0[out_i] = i64(hw_round_f64((uf + v_start) * 0.5))
												ix1[out_i] = i64(hw_round_f64((uf - v_end) * 0.5))
												iy1[out_i] = i64(hw_round_f64((uf + v_end) * 0.5))
											} else {
												ix0[out_i] = i64(hw_round_f64((v_start - uf) * 0.5))
												iy0[out_i] = i64(hw_round_f64((v_start + uf) * 0.5))
												ix1[out_i] = i64(hw_round_f64((v_end - uf) * 0.5))
												iy1[out_i] = i64(hw_round_f64((v_end + uf) * 0.5))
											}
											out_i += 1
										}
									}
								}
								if out_i < pairs {
									new_len := base_i0 + out_i
									(cast(^runtime.Raw_Dynamic_Array)&ch.inf_x0).len = new_len
									(cast(^runtime.Raw_Dynamic_Array)&ch.inf_y0).len = new_len
									(cast(^runtime.Raw_Dynamic_Array)&ch.inf_x1).len = new_len
									(cast(^runtime.Raw_Dynamic_Array)&ch.inf_y1).len = new_len
								}
							} else {
								// Allocation-failure fallback: restore any partial grows, then append.
								(cast(^runtime.Raw_Dynamic_Array)&ch.inf_x0).len = base_i0
								(cast(^runtime.Raw_Dynamic_Array)&ch.inf_y0).len = base_i0
								(cast(^runtime.Raw_Dynamic_Array)&ch.inf_x1).len = base_i0
								(cast(^runtime.Raw_Dynamic_Array)&ch.inf_y1).len = base_i0
								for pk in 0 ..< pairs {
									pi_i := rev ? pairs - 1 - pk : pk
									va := hv[pi_i * 2]
									vb := hv[pi_i * 2 + 1]
									if vb - va >= min_span_v {
										v_start := rev ? vb : va
										v_end := rev ? va : vb
										if !flip_dir {
											append(&ch.inf_x0, i64(hw_round_f64((uf - v_start) * 0.5)))
											append(&ch.inf_y0, i64(hw_round_f64((uf + v_start) * 0.5)))
											append(&ch.inf_x1, i64(hw_round_f64((uf - v_end) * 0.5)))
											append(&ch.inf_y1, i64(hw_round_f64((uf + v_end) * 0.5)))
										} else {
											append(&ch.inf_x0, i64(hw_round_f64((v_start - uf) * 0.5)))
											append(&ch.inf_y0, i64(hw_round_f64((v_start + uf) * 0.5)))
											append(&ch.inf_x1, i64(hw_round_f64((v_end - uf) * 0.5)))
											append(&ch.inf_y1, i64(hw_round_f64((v_end + uf) * 0.5)))
										}
									}
								}
							}
						}
						rev = !rev
						u += step_u
					}
				}
				tw2 := time.tick_now()
				infill_ns += i64(time.tick_diff(tw1, tw2))
				append(&ch.regs, Wi_Reg_Rec{
					li = li_u32, lz_mm = lz_mm, inf_kind = inf_kind, inf_feed = inf_feed,
					w_cnt = len(ch.wall_off) - rw_start,
					i_cnt = len(ch.inf_x0) - ri_start,
				})

				// Motion emission for this region, into the chunk-local arrays.
				// Arithmetic/order is a literal mirror of wi_generate_motion_plan;
				// the chunk cursor starts fresh at (0,0,0)/have_pos=false.
				tm0 := time.tick_now()
				emit_runs := ctx.emit_runs
				wall_off := ch.wall_off[rw_start:]
				wall_cnt := ch.wall_cnt[rw_start:]
				wall_knd := ch.wall_knd[rw_start:]
				wall_rx := ch.wall_rx[:]
				wall_ry := ch.wall_ry[:]
				outer_wall_f := cfg.outer_wall_f
				inner_wall_f := cfg.inner_wall_f
				for w_i in 0 ..< len(wall_off) {
					off: int
					cnt: int
					knd: u8
					#no_bounds_check {
						off = wall_off[w_i]
						cnt = wall_cnt[w_i]
						knd = wall_knd[w_i]
					}
					if cnt < 3 {continue}
					wf := knd == MP_WALL_OUTER ? outer_wall_f : inner_wall_f
					wrx, wry: []i64
					sx, sy: f64
					#no_bounds_check {
						wrx = wall_rx[off:off + cnt]
						wry = wall_ry[off:off + cnt]
						sx = f64(wrx[0]) / 1000.0
						sy = f64(wry[0]) / 1000.0
					}
					did_r := wi_chunk_travel_and_retract(ch, cur_x, cur_y, cur_z, sx, sy, lz_mm, &cfg, have_pos, li_u32, emit_runs)
					if did_r {
						if emit_runs {
							wi_chunk_push_move_run(ch, sx, sy, lz_mm, cfg.retract_mm, cfg.retract_f, MP_UNRETRACT, li_u32)
						} else {
							wi_chunk_push_move(ch, sx, sy, lz_mm, cfg.retract_mm, cfg.retract_f, MP_UNRETRACT, li_u32)
						}
					}
					cur_x, cur_y, cur_z = sx, sy, lz_mm
					have_pos = true
					if !ch.have_box {
						ch.min_xm, ch.max_xm = sx, sx
						ch.min_ym, ch.max_ym = sy, sy
						ch.have_box = true
					}
					mp_base := len(ch.mp_x)
					mp_need := mp_base + cnt
					min_xm, max_xm := ch.min_xm, ch.max_xm
					min_ym, max_ym := ch.min_ym, ch.max_ym
					if emit_runs {
						if wi_grow_len(&ch.mp_x, mp_need) &&
							wi_grow_len(&ch.mp_y, mp_need) &&
							wi_grow_len(&ch.mp_e, mp_need) {
							mp_x_s, mp_y_s, mp_e_s: []f64
							#no_bounds_check {
								mp_x_s = ch.mp_x[mp_base:mp_need]
								mp_y_s = ch.mp_y[mp_base:mp_need]
								mp_e_s = ch.mp_e[mp_base:mp_need]
							}
							out_m := 0
							#no_bounds_check {
								for k in 1 ..< cnt {
									nx := f64(wrx[k]) / 1000.0
									ny := f64(wry[k]) / 1000.0
									dwx := nx - cur_x
									dwy := ny - cur_y
									dlen := math.sqrt(dwx * dwx + dwy * dwy)
									if dlen > 1e-6 {
										mp_x_s[out_m] = nx
										mp_y_s[out_m] = ny
										mp_e_s[out_m] = dlen // raw dlen; tp_par multiplies by e_per_mm & skips fsqrt!
										out_m += 1
										cur_x, cur_y = nx, ny
										if nx < min_xm {min_xm = nx} else if nx > max_xm {max_xm = nx}
										if ny < min_ym {min_ym = ny} else if ny > max_ym {max_ym = ny}
									}
								}
								nx := f64(wrx[0]) / 1000.0
								ny := f64(wry[0]) / 1000.0
								dwx := nx - cur_x
								dwy := ny - cur_y
								dlen := math.sqrt(dwx * dwx + dwy * dwy)
								if dlen > 1e-6 {
									mp_x_s[out_m] = nx
									mp_y_s[out_m] = ny
									mp_e_s[out_m] = dlen
									out_m += 1
									cur_x, cur_y = nx, ny
									if nx < min_xm {min_xm = nx} else if nx > max_xm {max_xm = nx}
									if ny < min_ym {min_ym = ny} else if ny > max_ym {max_ym = ny}
								}
							}
							if out_m < cnt {
								new_len := mp_base + out_m
								(cast(^runtime.Raw_Dynamic_Array)&ch.mp_x).len = new_len
								(cast(^runtime.Raw_Dynamic_Array)&ch.mp_y).len = new_len
								(cast(^runtime.Raw_Dynamic_Array)&ch.mp_e).len = new_len
							}
							wi_chunk_append_run(ch, mp_base, mp_base + out_m, lz_mm, wf, knd, li_u32)
							ch.min_xm, ch.max_xm = min_xm, max_xm
							ch.min_ym, ch.max_ym = min_ym, max_ym
						}
						continue
					}
					// Grow all 7 in lockstep. Every emitted slot
					// [mp_base, mp_base+out_m) is fully written below before the
					// length is shrunk back, so skipping the zeroing is unobservable.
					mp_ok := wi_grow_len(&ch.mp_x, mp_need) &&
						wi_grow_len(&ch.mp_y, mp_need) &&
						wi_grow_len(&ch.mp_z, mp_need) &&
						wi_grow_len(&ch.mp_e, mp_need) &&
						wi_grow_len(&ch.mp_f, mp_need) &&
						wi_grow_len(&ch.mp_kind, mp_need) &&
						wi_grow_len(&ch.mp_layer, mp_need)
					if mp_ok {
						mp_x_s, mp_y_s, mp_z_s, mp_e_s, mp_f_s: []f64
						mp_k_s: []u8
						mp_l_s: []u32
						#no_bounds_check {
							mp_x_s = ch.mp_x[mp_base:mp_need]
							mp_y_s = ch.mp_y[mp_base:mp_need]
							mp_z_s = ch.mp_z[mp_base:mp_need]
							mp_e_s = ch.mp_e[mp_base:mp_need]
							mp_f_s = ch.mp_f[mp_base:mp_need]
							mp_k_s = ch.mp_kind[mp_base:mp_need]
							mp_l_s = ch.mp_layer[mp_base:mp_need]
						}
						out_m := 0
						#no_bounds_check {
							for k in 1 ..< cnt {
								nx := f64(wrx[k]) / 1000.0
								ny := f64(wry[k]) / 1000.0
								dwx := nx - cur_x
								dwy := ny - cur_y
								dlen := math.sqrt(dwx * dwx + dwy * dwy)
								if dlen > 1e-6 {
									mp_x_s[out_m] = nx
									mp_y_s[out_m] = ny
									mp_z_s[out_m] = lz_mm
									mp_e_s[out_m] = dlen * e_per_mm
									mp_f_s[out_m] = wf
									mp_k_s[out_m] = knd
									mp_l_s[out_m] = li_u32
									out_m += 1
									cur_x, cur_y = nx, ny
									if nx < min_xm {min_xm = nx} else if nx > max_xm {max_xm = nx}
									if ny < min_ym {min_ym = ny} else if ny > max_ym {max_ym = ny}
								}
							}
							// Peeled closing edge (kk = 0) so the hot loop has no wrap branch.
							nx := f64(wrx[0]) / 1000.0
							ny := f64(wry[0]) / 1000.0
							dwx := nx - cur_x
							dwy := ny - cur_y
							dlen := math.sqrt(dwx * dwx + dwy * dwy)
							if dlen > 1e-6 {
								mp_x_s[out_m] = nx
								mp_y_s[out_m] = ny
								mp_z_s[out_m] = lz_mm
								mp_e_s[out_m] = dlen * e_per_mm
								mp_f_s[out_m] = wf
								mp_k_s[out_m] = knd
								mp_l_s[out_m] = li_u32
								out_m += 1
								cur_x, cur_y = nx, ny
								if nx < min_xm {min_xm = nx} else if nx > max_xm {max_xm = nx}
								if ny < min_ym {min_ym = ny} else if ny > max_ym {max_ym = ny}
							}
						}
						if out_m < cnt {
							new_len := mp_base + out_m
							(cast(^runtime.Raw_Dynamic_Array)&ch.mp_x).len = new_len
							(cast(^runtime.Raw_Dynamic_Array)&ch.mp_y).len = new_len
							(cast(^runtime.Raw_Dynamic_Array)&ch.mp_z).len = new_len
							(cast(^runtime.Raw_Dynamic_Array)&ch.mp_e).len = new_len
							(cast(^runtime.Raw_Dynamic_Array)&ch.mp_f).len = new_len
							(cast(^runtime.Raw_Dynamic_Array)&ch.mp_kind).len = new_len
							(cast(^runtime.Raw_Dynamic_Array)&ch.mp_layer).len = new_len
						}
						ch.min_xm, ch.max_xm = min_xm, max_xm
						ch.min_ym, ch.max_ym = min_ym, max_ym
					} else {
						for k in 1 ..= cnt {
							kk := k == cnt ? 0 : k
							nx := f64(wrx[kk]) / 1000.0
							ny := f64(wry[kk]) / 1000.0
							dwx := nx - cur_x
							dwy := ny - cur_y
							dlen := math.sqrt(dwx * dwx + dwy * dwy)
							if dlen > 1e-6 {
								wi_chunk_push_move(ch, nx, ny, lz_mm, dlen * e_per_mm, wf, knd, li_u32)
								cur_x, cur_y = nx, ny
								if nx < min_xm {min_xm = nx} else if nx > max_xm {max_xm = nx}
								if ny < min_ym {min_ym = ny} else if ny > max_ym {max_ym = ny}
							}
						}
						ch.min_xm, ch.max_xm = min_xm, max_xm
						ch.min_ym, ch.max_ym = min_ym, max_ym
					}
				}
				inf_x0 := ch.inf_x0[ri_start:]
				inf_y0 := ch.inf_y0[ri_start:]
				inf_x1 := ch.inf_x1[ri_start:]
				inf_y1 := ch.inf_y1[ri_start:]
				min_xm, max_xm := ch.min_xm, ch.max_xm
				min_ym, max_ym := ch.min_ym, ch.max_ym
				n_inf := len(inf_x0)
				if n_inf > 0 {
					mp_need := len(ch.mp_x) + n_inf * 3
					if cap(ch.mp_x) < mp_need {reserve(&ch.mp_x, mp_need)}
					if cap(ch.mp_y) < mp_need {reserve(&ch.mp_y, mp_need)}
					if cap(ch.mp_e) < mp_need {reserve(&ch.mp_e, mp_need)}
					if !emit_runs {
						if cap(ch.mp_z) < mp_need {reserve(&ch.mp_z, mp_need)}
						if cap(ch.mp_f) < mp_need {reserve(&ch.mp_f, mp_need)}
						if cap(ch.mp_kind) < mp_need {reserve(&ch.mp_kind, mp_need)}
						if cap(ch.mp_layer) < mp_need {reserve(&ch.mp_layer, mp_need)}
					}
				}
				for e_i in 0 ..< len(inf_x0) {
					ax, ay, bx, by: f64
					#no_bounds_check {
						ax = f64(inf_x0[e_i]) / 1000.0
						ay = f64(inf_y0[e_i]) / 1000.0
						bx = f64(inf_x1[e_i]) / 1000.0
						by = f64(inf_y1[e_i]) / 1000.0
					}
					did_r := wi_chunk_travel_and_retract(ch, cur_x, cur_y, cur_z, ax, ay, lz_mm, &cfg, have_pos, li_u32, emit_runs)
					if did_r {
						if emit_runs {
							wi_chunk_push_move_run(ch, ax, ay, lz_mm, cfg.retract_mm, cfg.retract_f, MP_UNRETRACT, li_u32)
						} else {
							wi_chunk_push_move(ch, ax, ay, lz_mm, cfg.retract_mm, cfg.retract_f, MP_UNRETRACT, li_u32)
						}
					}
					cur_x, cur_y, cur_z = ax, ay, lz_mm
					have_pos = true
					dix := bx - ax
					diy := by - ay
					dlen := math.sqrt(dix * dix + diy * diy)
					if dlen > 1e-6 {
						if emit_runs {
							wi_chunk_push_move_run(ch, bx, by, lz_mm, dlen, inf_feed, inf_kind, li_u32)
						} else {
							wi_chunk_push_move(ch, bx, by, lz_mm, dlen * e_per_mm, inf_feed, inf_kind, li_u32)
						}
						cur_x, cur_y = bx, by
						if ax < min_xm {min_xm = ax} else if ax > max_xm {max_xm = ax}
						if ay < min_ym {min_ym = ay} else if ay > max_ym {max_ym = ay}
						if bx < min_xm {min_xm = bx} else if bx > max_xm {max_xm = bx}
						if by < min_ym {min_ym = by} else if by > max_ym {max_ym = by}
					}
				}
				ch.min_xm, ch.max_xm = min_xm, max_xm
				ch.min_ym, ch.max_ym = min_ym, max_ym
				ch.last_x, ch.last_y, ch.last_z = cur_x, cur_y, cur_z
				tm1 := time.tick_now()
				motion_ns += i64(time.tick_diff(tm0, tm1))
			}
		}
		ch.walls_ns = walls_ns
		ch.infill_ns = infill_ns
		ch.motion_ns = motion_ns
	}
}

wi_generate_motion_plan_par :: proc(
	layer_z_um: []i64,
	vert_x, vert_y: []i64,
	path_v_offset, path_v_count, path_vidx: []u32,
	rb: ^Rb_Result,
	cfg: Slice_Config,
	threads: int,
	mp: ^Motion_Plan,
) -> i32 {
	if threads <= 1 || len(rb.layers) < 16 {
		return wi_generate_motion_plan(layer_z_um, vert_x, vert_y, path_v_offset, path_v_count, path_vidx, rb, cfg, mp)
	}
	n_layers := len(rb.layers)
	sqrt2 := 1.41421356237309504880
	solid_step_u := i64(hw_round_f64(f64(cfg.line_width_um) * sqrt2))
	sparse_step_u := i64(hw_round_f64(f64(cfg.infill_step_um) * sqrt2))
	if solid_step_u < 100 {solid_step_u = 100}
	if sparse_step_u < solid_step_u {sparse_step_u = solid_step_u}

	n_chunks := min(threads * 4, n_layers)
	chunks := make([]Wi_Chunk, n_chunks)
	defer {
		for i in 0 ..< n_chunks {wi_chunk_destroy(&chunks[i])}
		delete(chunks)
	}
	for ci in 0 ..< n_chunks {
		chunks[ci].lo_l = (ci * n_layers) / n_chunks
		chunks[ci].hi_l = ((ci + 1) * n_layers) / n_chunks
	}

	ctx := Wi_Par_Ctx{
		layer_z_um = layer_z_um, vert_x = vert_x, vert_y = vert_y,
		path_v_offset = path_v_offset, path_v_count = path_v_count, path_vidx = path_vidx,
		rb = rb, cfg = cfg, solid_step_u = solid_step_u, sparse_step_u = sparse_step_u,
		chunks = chunks, next_chunk = 0,
	}
	fp_pool_run(threads, rawptr(&ctx), wi_par_worker)

	tm0 := time.tick_now()
	clear(&mp.x); clear(&mp.y); clear(&mp.z); clear(&mp.e); clear(&mp.f)
	clear(&mp.kind); clear(&mp.layer)
	wall_h := FNV_OFFSET
	inf_h := FNV_OFFSET
	w_segs := u64(0)
	i_segs := u64(0)
	max_walls_ns := i64(0)
	max_infill_ns := i64(0)

	est_moves := 0
	for ci in 0 ..< n_chunks {
		est_moves += len(chunks[ci].mp_x) + 3
	}
	if cap(mp.x) < est_moves {
		reserve(&mp.x, est_moves); reserve(&mp.y, est_moves); reserve(&mp.z, est_moves)
		reserve(&mp.e, est_moves); reserve(&mp.f, est_moves); reserve(&mp.kind, est_moves); reserve(&mp.layer, est_moves)
	}

	have_pos := false
	have_box := false
	min_xm, min_ym, max_xm, max_ym := 0.0, 0.0, 0.0, 0.0
	cur_x, cur_y, cur_z := 0.0, 0.0, 0.0

	for ci in 0 ..< n_chunks {
		ch := &chunks[ci]
		if ch.walls_ns > max_walls_ns {max_walls_ns = ch.walls_ns}
		if ch.infill_ns > max_infill_ns {max_infill_ns = ch.infill_ns}

		// Exact sequential FNV-1a fold over the chunk's integer geometry
		// (FNV is not associative, so this stays ordered: region -> walls -> infill).
		w_pos := 0
		i_pos := 0
		for rr in ch.regs {
			for w_k in 0 ..< rr.w_cnt {
				wi := w_pos + w_k
				off := ch.wall_off[wi]
				cnt := ch.wall_cnt[wi]
				knd := ch.wall_knd[wi]
				for k in 0 ..< cnt {
					wall_h = wi_hash_pt(wall_h, ch.wall_rx[off + k], ch.wall_ry[off + k], knd)
				}
				w_segs += u64(cnt)
			}
			w_pos += rr.w_cnt

			for e_k in 0 ..< rr.i_cnt {
				ei := i_pos + e_k
				ax_i, ay_i := ch.inf_x0[ei], ch.inf_y0[ei]
				bx_i, by_i := ch.inf_x1[ei], ch.inf_y1[ei]
				inf_h = wi_hash_pt(inf_h, ax_i, ay_i, rr.inf_kind)
				inf_h = wi_hash_pt(inf_h, bx_i, by_i, rr.inf_kind)
				i_segs += 1
			}
			i_pos += rr.i_cnt
		}
		ch.wall_h = wall_h
		ch.inf_h = inf_h
		ch.w_segs = w_segs
		ch.i_segs = i_segs

		if !ch.have_moves {
			continue
		}

		from := 0
		if ci > 0 && have_pos {
			// Seam: rebuild exactly the retract / travel / unretract sequence the
			// sequential pass would emit from the previous chunk's end position to
			// this chunk's first destination, replacing the chunk's leading travel.
			sx := ch.mp_x[0]
			sy := ch.mp_y[0]
			sz := ch.mp_z[0]
			dx := sx - cur_x
			dy := sy - cur_y
			dist := math.sqrt(dx * dx + dy * dy)
			retracted := dist > cfg.retract_min_travel_mm
			if retracted {
				wi_push_move(mp, cur_x, cur_y, cur_z, -cfg.retract_mm, cfg.retract_f, MP_RETRACT, 0)
			}
			if dist > 1e-4 || math.abs(sz - cur_z) > 1e-4 {
				wi_push_move(mp, sx, sy, sz, 0.0, cfg.travel_f, MP_TRAVEL, 0)
			}
			if retracted {
				wi_push_move(mp, sx, sy, sz, cfg.retract_mm, cfg.retract_f, MP_UNRETRACT, ch.seam_layer)
			}
			from = 1
		}
		wi_chunk_append_moves(mp, ch, from)

		cur_x, cur_y, cur_z = ch.last_x, ch.last_y, ch.last_z
		have_pos = true
		if ch.have_box {
			if !have_box {
				min_xm, max_xm = ch.min_xm, ch.max_xm
				min_ym, max_ym = ch.min_ym, ch.max_ym
				have_box = true
			} else {
				if ch.min_xm < min_xm {min_xm = ch.min_xm}
				if ch.max_xm > max_xm {max_xm = ch.max_xm}
				if ch.min_ym < min_ym {min_ym = ch.min_ym}
				if ch.max_ym > max_ym {max_ym = ch.max_ym}
			}
		}
	}
	tm1 := time.tick_now()

	mp.wall_hash = wall_h
	mp.infill_hash = inf_h
	mp.wall_segs = w_segs
	mp.infill_segs = i_segs
	mp.walls_us = f64(max_walls_ns) / 1000.0
	mp.infill_us = f64(max_infill_ns) / 1000.0
	mp.motion_us = f64(time.tick_diff(tm0, tm1)) / 1000.0
	mp.min_x_mm, mp.min_y_mm, mp.max_x_mm, mp.max_y_mm = min_xm, min_ym, max_xm, max_ym
	return 0
}
