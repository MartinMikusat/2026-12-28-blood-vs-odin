package main

import "base:runtime"
import "core:fmt"
import "core:math"
import "core:sync"
import "core:time"

// Zero-copy parallel streaming pipeline (threads > 1):
//   E32 -> M2 Regions -> Wi_Chunks (parallel walls+infill+motion)
//       -> Gc_Chunks (parallel G-code emit straight from Wi_Chunk)
//       -> streaming tp_feed(gc_chunk.bytes) + L3-warm FNV-1a gcode_hash
//
// Eliminates BOTH the ~181 MiB flat Motion_Plan copy and the ~104 MiB flat
// G-code buffer copy while preserving 100.000% 0-ULP bit-exact parity across
// all 6 hashes (geom, reg, wall, infill, gcode, tp) and print_time_us.

Gc_Stream_Chunk :: struct {
	wi_idx:      int,
	is_first:    bool,
	is_last:     bool,
	// Seam prefix to emit instead of wi_chunk.mp_*[0] (0..3 moves).
	has_seam:    bool,
	seam_n:      int,
	seam_x:      [3]f64,
	seam_y:      [3]f64,
	seam_z:      [3]f64,
	seam_e:      [3]f64,
	seam_f:      [3]f64,
	seam_kind:   [3]u8,
	seam_layer:  [3]u32,
	// Entry formatting state (exact match to sequential gc_emit_klipper).
	last_layer:  u32,
	last_kind:   u8,
	last_f_i:    i64,
	last_z_um:   i64,
	fan_on:      bool,
	layer_count: u32,
	min_x_mm:    f64,
	min_y_mm:    f64,
	max_x_mm:    f64,
	max_y_mm:    f64,
	bytes:       [dynamic]u8,
	cmds:        u64,
}

Gc_Stream_Ctx :: struct {
	wi_chunks:  []Wi_Chunk,
	gc_chunks:  []Gc_Stream_Chunk,
	next_chunk: int,
	emit_runs:  bool,
	e_per_mm:   f64,
}

Tp_Par_Chunk :: struct {
	wi_idx: int,
	dts:    [dynamic]f64,
}

Tp_Par_Ctx :: struct {
	wi_chunks:  []Wi_Chunk,
	gc_chunks:  []Gc_Stream_Chunk,
	tasks:      []Tp_Par_Chunk,
	next_chunk: int,
	emit_runs:  bool,
	e_per_mm:   f64,
}

@(private = "file")
tp_par_find_run :: #force_inline proc(runs: []Wi_Move_Run, j: int) -> Wi_Move_Run {
	lo := 0
	hi := len(runs) - 1
	ju := u32(j)
	for lo < hi {
		mid := (lo + hi) >> 1
		if runs[mid].hi <= ju {
			lo = mid + 1
		} else {
			hi = mid
		}
	}
	return runs[lo]
}

// Walks chunk `ci` move sequence logically: seam moves (if has_seam) replace wc.mp_*[0].
@(private = "file")
tp_par_move_at :: #force_inline proc(wc: ^Wi_Chunk, gc: ^Gc_Stream_Chunk, idx: int, emit_runs: bool, e_per_mm: f64) -> (knd: u8, x, y, z, e, f: f64) {
	j := idx
	if gc.has_seam {
		if idx < gc.seam_n {
			return gc.seam_kind[idx], gc.seam_x[idx], gc.seam_y[idx], gc.seam_z[idx], gc.seam_e[idx], gc.seam_f[idx]
		}
		j = idx - gc.seam_n + 1
	}
	if emit_runs {
		r := tp_par_find_run(wc.runs[:], j)
		ev := wc.mp_e[j]
		if r.kind >= MP_WALL_OUTER && r.kind <= MP_INFILL {
			ev *= e_per_mm
		}
		return r.kind, wc.mp_x[j], wc.mp_y[j], r.z, ev, r.f
	}
	return wc.mp_kind[j], wc.mp_x[j], wc.mp_y[j], wc.mp_z[j], wc.mp_e[j], wc.mp_f[j]
}

@(private = "file")
tp_par_chunk_count :: #force_inline proc(wc: ^Wi_Chunk, gc: ^Gc_Stream_Chunk) -> int {
	if !wc.have_moves {return 0}
	if gc.has_seam {return gc.seam_n + len(wc.mp_x) - 1}
	return len(wc.mp_x)
}

@(private = "file")
tp_par_worker :: proc(raw: rawptr, _tid: int) {
	ctx := (^Tp_Par_Ctx)(raw)
	n_c := len(ctx.tasks)
	emit_runs := ctx.emit_runs
	e_per_mm := ctx.e_per_mm
	hdr := "G21\nG90\nM83\nSET_VELOCITY_LIMIT VELOCITY=300 ACCEL=5000 SQUARE_CORNER_VELOCITY=5 MINIMUM_CRUISE_RATIO=0.5\n"
	tp: Tp_Path
	tp_init(&tp, 64, tp_default_limits(), context.allocator, false, false)
	defer tp_destroy(&tp)

	for {
		ti := sync.atomic_add(&ctx.next_chunk, 1)
		if ti >= n_c {break}
		task := &ctx.tasks[ti]
		clear(&task.dts)
		ci := task.wi_idx
		gc := &ctx.gc_chunks[ci]
		wc := &ctx.wi_chunks[gc.wi_idx]
		own_n := tp_par_chunk_count(wc, gc)
		if own_n == 0 {continue}
		if cap(task.dts) < own_n {reserve(&task.dts, own_n)}

		tp_reset(&tp, tp_default_limits())
		tp_feed(&tp, transmute([]u8)hdr)
		tp.dt_log = &task.dts
		d_last_f := i64(-1)
		d_last_f_raw := -1.0

		// Warm-up: walk backward from previous nonempty chunk(s) until >= 0.30 s and >= 64 moves
		// (capped at 2048 moves), so lookahead queue & velocity state match serial identically.
		// Uses a descending run cursor (1 amortized O(1) lookup per move instead of 2 binary searches).
		wu_moves := 0
		wu_t := 0.0
		wu_start_ci := ci
		wu_start_idx := 0
		#no_bounds_check {
			wu_back: for pci := ci - 1; pci >= 0 && wu_moves < 2048; pci -= 1 {
				pgc := &ctx.gc_chunks[pci]
				pwc := &ctx.wi_chunks[pgc.wi_idx]
				pn := tp_par_chunk_count(pwc, pgc)
				if pn == 0 {continue}
				wu_start_ci = pci
				has_seam := pgc.has_seam
				seam_n := pgc.seam_n
				idx := pn - 1
				knd: u8
				x, y, z, e, f: f64
				if emit_runs {
					px := pwc.mp_x[:]
					py := pwc.mp_y[:]
					pe := pwc.mp_e[:]
					pruns := pwc.runs[:]
					ri := len(pruns) - 1
					if has_seam && idx < seam_n {
						knd, x, y, z, e, f = pgc.seam_kind[idx], pgc.seam_x[idx], pgc.seam_y[idx], pgc.seam_z[idx], pgc.seam_e[idx], pgc.seam_f[idx]
					} else {
						j := idx - seam_n + 1 if has_seam else idx
						ju := u32(j)
						for ri > 0 && pruns[ri].lo > ju {ri -= 1}
						r := pruns[ri]
						ev := pe[j]
						if r.kind >= MP_WALL_OUTER && r.kind <= MP_INFILL {ev *= e_per_mm}
						knd, x, y, z, e, f = r.kind, px[j], py[j], r.z, ev, r.f
					}
					for idx >= 0 {
						if idx > 0 {
							pi := idx - 1
							pknd: u8
							pxv, pyv, pzv, pev, pfv: f64
							if has_seam && pi < seam_n {
								pknd, pxv, pyv, pzv, pev, pfv = pgc.seam_kind[pi], pgc.seam_x[pi], pgc.seam_y[pi], pgc.seam_z[pi], pgc.seam_e[pi], pgc.seam_f[pi]
							} else {
								pj := pi - seam_n + 1 if has_seam else pi
								pju := u32(pj)
								for ri > 0 && pruns[ri].lo > pju {ri -= 1}
								r := pruns[ri]
								ev := pe[pj]
								if r.kind >= MP_WALL_OUTER && r.kind <= MP_INFILL {ev *= e_per_mm}
								pknd, pxv, pyv, pzv, pev, pfv = r.kind, px[pj], py[pj], r.z, ev, r.f
							}
							dx := x - pxv; dy := y - pyv; dz := z - pzv
							dist := math.sqrt(dx * dx + dy * dy + dz * dz)
							if knd == MP_RETRACT || knd == MP_UNRETRACT {dist = abs(e)}
							spd := f > 0 ? f / 60.0 : 25.0
							wu_t += dist / spd
							knd, x, y, z, e, f = pknd, pxv, pyv, pzv, pev, pfv
						}
						wu_moves += 1
						wu_start_idx = idx
						if (wu_moves >= 64 && wu_t >= 0.30) || wu_moves >= 2048 {break wu_back}
						idx -= 1
					}
				} else {
					px := pwc.mp_x[:]
					py := pwc.mp_y[:]
					pz := pwc.mp_z[:]
					pe := pwc.mp_e[:]
					pk := pwc.mp_kind[:]
					pf := pwc.mp_f[:]
					if has_seam && idx < seam_n {
						knd, x, y, z, e, f = pgc.seam_kind[idx], pgc.seam_x[idx], pgc.seam_y[idx], pgc.seam_z[idx], pgc.seam_e[idx], pgc.seam_f[idx]
					} else {
						j := idx - seam_n + 1 if has_seam else idx
						knd, x, y, z, e, f = pk[j], px[j], py[j], pz[j], pe[j], pf[j]
					}
					for idx >= 0 {
						if idx > 0 {
							pi := idx - 1
							pknd: u8
							pxv, pyv, pzv, pev, pfv: f64
							if has_seam && pi < seam_n {
								pknd, pxv, pyv, pzv, pev, pfv = pgc.seam_kind[pi], pgc.seam_x[pi], pgc.seam_y[pi], pgc.seam_z[pi], pgc.seam_e[pi], pgc.seam_f[pi]
							} else {
								pj := pi - seam_n + 1 if has_seam else pi
								pknd, pxv, pyv, pzv, pev, pfv = pk[pj], px[pj], py[pj], pz[pj], pe[pj], pf[pj]
							}
							dx := x - pxv; dy := y - pyv; dz := z - pzv
							dist := math.sqrt(dx * dx + dy * dy + dz * dz)
							if knd == MP_RETRACT || knd == MP_UNRETRACT {dist = abs(e)}
							spd := f > 0 ? f / 60.0 : 25.0
							wu_t += dist / spd
							knd, x, y, z, e, f = pknd, pxv, pyv, pzv, pev, pfv
						}
						wu_moves += 1
						wu_start_idx = idx
						if (wu_moves >= 64 && wu_t >= 0.30) || wu_moves >= 2048 {break wu_back}
						idx -= 1
					}
				}
			}
		}

		// Feed warm-up moves (offset=0 -> not recorded in task.dts).
		tp.line_offset = 0
		if wu_start_ci < ci {
			// Anchor commanded/last to move just before warm-up start if available.
			sw_gc := &ctx.gc_chunks[wu_start_ci]
			sw_wc := &ctx.wi_chunks[sw_gc.wi_idx]
			if wu_start_idx > 0 {
				_, px, py, pz, _, pf := tp_par_move_at(sw_wc, sw_gc, wu_start_idx - 1, emit_runs, e_per_mm)
				tp.last = {px, py, pz, 0}
				tp.commanded = {px, py, pz, 0}
				pfi := i64(hw_round_f64(pf))
				if pfi > 0 {tp_set_feed(&tp, f64(pfi)); d_last_f = pfi}
			} else if wu_start_ci > 0 {
				for bci := wu_start_ci - 1; bci >= 0; bci -= 1 {
					bgc := &ctx.gc_chunks[bci]
					bwc := &ctx.wi_chunks[bgc.wi_idx]
					if bwc.have_moves {
						bn := tp_par_chunk_count(bwc, bgc)
						_, px, py, pz, _, pf := tp_par_move_at(bwc, bgc, bn - 1, emit_runs, e_per_mm)
						tp.last = {px, py, pz, 0}
						tp.commanded = {px, py, pz, 0}
						pfi := i64(hw_round_f64(pf))
						if pfi > 0 {tp_set_feed(&tp, f64(pfi)); d_last_f = pfi}
						break
					}
				}
			}
			#no_bounds_check {
				for pci := wu_start_ci; pci < ci; pci += 1 {
					pgc := &ctx.gc_chunks[pci]
					pwc := &ctx.wi_chunks[pgc.wi_idx]
					pn := tp_par_chunk_count(pwc, pgc)
					if pn == 0 {continue}
					lo := wu_start_idx if pci == wu_start_ci else 0
					j_lo := lo
					if pgc.has_seam {
						for s := lo; s < pgc.seam_n; s += 1 {
							tp_direct_submit(&tp, pgc.seam_kind[s], pgc.seam_x[s], pgc.seam_y[s], pgc.seam_z[s], pgc.seam_e[s], pgc.seam_f[s], &d_last_f, &d_last_f_raw)
						}
						j_lo = max(lo - pgc.seam_n + 1, 1)
					}
					if emit_runs {
						px := pwc.mp_x[:]
						py := pwc.mp_y[:]
						pe := pwc.mp_e[:]
						pruns := pwc.runs[:]
						n_m := len(px)
						if j_lo < n_m {
							ri := 0
							hi_r := len(pruns) - 1
							jlu := u32(j_lo)
							for ri < hi_r {
								mid := (ri + hi_r) >> 1
								if pruns[mid].hi <= jlu {
									ri = mid + 1
								} else {
									hi_r = mid
								}
							}
							for ri < len(pruns) {
								r := pruns[ri]
								rlo := max(int(r.lo), j_lo)
								rhi := int(r.hi)
								rk := r.kind
								rz := r.z
								rf := r.f
								if rk >= MP_WALL_OUTER && rk <= MP_INFILL {
									for j := rlo; j < rhi; j += 1 {
										tp_direct_submit(&tp, rk, px[j], py[j], rz, pe[j] * e_per_mm, rf, &d_last_f, &d_last_f_raw)
									}
								} else {
									for j := rlo; j < rhi; j += 1 {
										tp_direct_submit(&tp, rk, px[j], py[j], rz, pe[j], rf, &d_last_f, &d_last_f_raw)
									}
								}
								ri += 1
							}
						}
					} else {
						px := pwc.mp_x[:]
						py := pwc.mp_y[:]
						pz := pwc.mp_z[:]
						pe := pwc.mp_e[:]
						pk := pwc.mp_kind[:]
						pf := pwc.mp_f[:]
						n_m := len(px)
						for j := j_lo; j < n_m; j += 1 {
							tp_direct_submit(&tp, pk[j], px[j], py[j], pz[j], pe[j], pf[j], &d_last_f, &d_last_f_raw)
						}
					}
				}
			}
		}

		// Feed own moves (offset=1 -> recorded in task.dts).
		tp.line_offset = 1
		from := 0
		if gc.has_seam {
			for s := 0; s < gc.seam_n; s += 1 {
				tp_direct_submit(&tp, gc.seam_kind[s], gc.seam_x[s], gc.seam_y[s], gc.seam_z[s], gc.seam_e[s], gc.seam_f[s], &d_last_f, &d_last_f_raw)
			}
			from = 1
		}
		mp_x := wc.mp_x[:]
		mp_y := wc.mp_y[:]
		mp_e := wc.mp_e[:]
		// Hoist the feed caches into plain locals for the hot own-move loop (`tp_direct_submit`
		// is `#force_inline`, so `&lf`/`&lfr` stay registers); copy back for the tail loop.
		lf := d_last_f
		lfr := d_last_f_raw
		if emit_runs {
			runs := wc.runs[:]
			#no_bounds_check {
				for r in runs {
					lo := int(r.lo)
					if lo < from {lo = from}
					hi := int(r.hi)
					if hi <= lo {continue}
					if r.f != lfr {
						lfr = r.f
						f_i := i64(hw_round_f64(r.f))
						if f_i != lf {
							tp_set_feed(&tp, f64(f_i))
							lf = f_i
						}
					}
					rk := r.kind
					rz := r.z
					if rk >= MP_WALL_OUTER && rk <= MP_INFILL {
						if tp.commanded[2] == rz && tp.extrude_factor == 1.0 && tp.last == tp.commanded {
							f32_max := f64(max(f32))
							max_v := tp.limits.max_velocity
							max_a := tp.limits.max_accel
							vel := min(tp.speed, max_v)
							if vel >= 1e-100 && vel <= 1e100 &&
								max_v > 0 && max_v <= f32_max &&
								max_a > 0 && max_a <= f32_max &&
								abs(rz) <= f32_max &&
								f32(vel) > 0 && vel <= f32_max * max_a &&
								e_per_mm >= 0.0 {
								for i := lo; i < hi; i += 1 {
									dlen := mp_e[i]
									e_inc := hw_round_f64((dlen * e_per_mm) * 100000.0) / 100000.0
									tp_submit_move_planar_fast(&tp, mp_x[i], mp_y[i], rz, e_inc, dlen, vel, 1)
								}
							} else {
								spd := tp.speed
								for i := lo; i < hi; i += 1 {
									dlen := mp_e[i]
									e_inc := hw_round_f64((dlen * e_per_mm) * 100000.0) / 100000.0
									tp_submit_move_planar_d(&tp, mp_x[i], mp_y[i], rz, e_inc, dlen, spd, 1)
								}
							}
						} else {
							for i := lo; i < hi; i += 1 {
								tp_direct_submit(&tp, rk, mp_x[i], mp_y[i], rz, mp_e[i] * e_per_mm, r.f, &lf, &lfr)
							}
						}
					} else {
						for i := lo; i < hi; i += 1 {
							tp_direct_submit(&tp, rk, mp_x[i], mp_y[i], rz, mp_e[i], r.f, &lf, &lfr)
						}
					}
				}
			}
		} else {
			mp_k := wc.mp_kind[:]
			mp_z := wc.mp_z[:]
			mp_f := wc.mp_f[:]
			n_m := len(mp_x)
			#no_bounds_check {
				for i := from; i < n_m; i += 1 {
					tp_direct_submit(&tp, mp_k[i], mp_x[i], mp_y[i], mp_z[i], mp_e[i], mp_f[i], &lf, &lfr)
				}
			}
		}
		d_last_f = lf
		d_last_f_raw = lfr

		// Tail overlap: feed head moves of subsequent chunk(s) (offset=0 -> not recorded)
		// until >= 0.30 s and >= 64 moves (capped at 2048 moves), so backward deceleration
		// across chunk boundary matches serial identically.
		tp.line_offset = 0
		tl_moves := 0
		tl_t := 0.0
		lx, ly, lz := wc.last_x, wc.last_y, wc.last_z
		#no_bounds_check {
			tail_loop: for nci := ci + 1; nci < n_c && tl_moves < 2048; nci += 1 {
				ngc := &ctx.gc_chunks[nci]
				nwc := &ctx.wi_chunks[ngc.wi_idx]
				nn := tp_par_chunk_count(nwc, ngc)
				if nn == 0 {continue}
				j_lo := 0
				if ngc.has_seam {
					for s := 0; s < ngc.seam_n; s += 1 {
						knd := ngc.seam_kind[s]
						x, y, z, e, f := ngc.seam_x[s], ngc.seam_y[s], ngc.seam_z[s], ngc.seam_e[s], ngc.seam_f[s]
						tp_direct_submit(&tp, knd, x, y, z, e, f, &d_last_f, &d_last_f_raw)
						dx := x - lx; dy := y - ly; dz := z - lz
						dist := math.sqrt(dx * dx + dy * dy + dz * dz)
						if knd == MP_RETRACT || knd == MP_UNRETRACT {dist = abs(e)} else {lx = x; ly = y; lz = z}
						spd := f > 0 ? f / 60.0 : 25.0
						tl_t += dist / spd
						tl_moves += 1
						if (tl_moves >= 64 && tl_t >= 0.30) || tl_moves >= 2048 {break tail_loop}
					}
					j_lo = 1
				}
				if emit_runs {
					nx := nwc.mp_x[:]
					ny := nwc.mp_y[:]
					ne := nwc.mp_e[:]
					nruns := nwc.runs[:]
					for r in nruns {
						rlo := max(int(r.lo), j_lo)
						rhi := int(r.hi)
						if rhi <= rlo {continue}
						rk := r.kind
						rz := r.z
						rf := r.f
						spd := rf > 0 ? rf / 60.0 : 25.0
						if rk >= MP_WALL_OUTER && rk <= MP_INFILL {
							for j := rlo; j < rhi; j += 1 {
								x, y := nx[j], ny[j]
								tp_direct_submit(&tp, rk, x, y, rz, ne[j] * e_per_mm, rf, &d_last_f, &d_last_f_raw)
								dx := x - lx; dy := y - ly; dz := rz - lz
								lx = x; ly = y; lz = rz
								tl_t += math.sqrt(dx * dx + dy * dy + dz * dz) / spd
								tl_moves += 1
								if (tl_moves >= 64 && tl_t >= 0.30) || tl_moves >= 2048 {break tail_loop}
							}
						} else {
							for j := rlo; j < rhi; j += 1 {
								x, y, ev := nx[j], ny[j], ne[j]
								tp_direct_submit(&tp, rk, x, y, rz, ev, rf, &d_last_f, &d_last_f_raw)
								dx := x - lx; dy := y - ly; dz := rz - lz
								dist := math.sqrt(dx * dx + dy * dy + dz * dz)
								if rk == MP_RETRACT || rk == MP_UNRETRACT {dist = abs(ev)} else {lx = x; ly = y; lz = rz}
								tl_t += dist / spd
								tl_moves += 1
								if (tl_moves >= 64 && tl_t >= 0.30) || tl_moves >= 2048 {break tail_loop}
							}
						}
					}
				} else {
					nx := nwc.mp_x[:]
					ny := nwc.mp_y[:]
					nz := nwc.mp_z[:]
					ne := nwc.mp_e[:]
					nk := nwc.mp_kind[:]
					nf := nwc.mp_f[:]
					n_m := len(nx)
					for j := j_lo; j < n_m; j += 1 {
						knd := nk[j]
						x, y, z, e, f := nx[j], ny[j], nz[j], ne[j], nf[j]
						tp_direct_submit(&tp, knd, x, y, z, e, f, &d_last_f, &d_last_f_raw)
						dx := x - lx; dy := y - ly; dz := z - lz
						dist := math.sqrt(dx * dx + dy * dy + dz * dz)
						if knd == MP_RETRACT || knd == MP_UNRETRACT {dist = abs(e)} else {lx = x; ly = y; lz = z}
						spd := f > 0 ? f / 60.0 : 25.0
						tl_t += dist / spd
						tl_moves += 1
						if (tl_moves >= 64 && tl_t >= 0.30) || tl_moves >= 2048 {break tail_loop}
					}
				}
			}
		}
		tp_finish(&tp)
	}
}

@(private = "file")
gc_stream_append_bytes :: #force_inline proc(dst: ^[dynamic]u8, src: []u8) {
	raw := cast(^runtime.Raw_Dynamic_Array)dst
	n := int(raw.len)
	m := len(src)
	if n + m <= int(raw.cap) {
		raw.len = n + m
		#no_bounds_check {copy(dst[n:], src)}
	} else {
		append(dst, ..src)
	}
}

gc_stream_emit_move :: #force_inline proc(
	line: ^[1024]u8,
	ln_p: ^int,
	out: ^[dynamic]u8,
	li: u32,
	knd: u8,
	x, y, z, e, f: f64,
	last_layer: ^u32,
	last_kind: ^u8,
	last_f_i: ^i64,
	last_z_um: ^i64,
	last_f_raw: ^f64,
	cur_f_i: ^i64,
	last_z_raw: ^f64,
	cur_z_um: ^i64,
	fan_on: ^bool,
	cmds: ^u64,
) {
	ln := ln_p^
	if knd != MP_RETRACT && knd != MP_TRAVEL && li != last_layer^ {
		last_layer^ = li
		ln += gc_buf_str(line[ln:], ";LAYER:")
		ln += gc_buf_u64(line[ln:], u64(li))
		ln += gc_buf_str(line[ln:], "\nSET_PRINT_STATS_INFO CURRENT_LAYER=")
		ln += gc_buf_u64(line[ln:], u64(li) + 1)
		line[ln] = '\n'; ln += 1
		cmds^ += 1
		if !fan_on^ && li >= 1 {
			fan_on^ = true
			ln += gc_buf_str(line[ln:], "M106 S255\n")
			cmds^ += 1
		}
	}
	if knd != last_kind^ {
		last_kind^ = knd
		switch knd {
		case MP_WALL_OUTER: ln += gc_buf_str(line[ln:], ";TYPE:Outer wall\n")
		case MP_WALL_INNER: ln += gc_buf_str(line[ln:], ";TYPE:Inner wall\n")
		case MP_SKIN:       ln += gc_buf_str(line[ln:], ";TYPE:Top surface\n")
		case MP_INFILL:     ln += gc_buf_str(line[ln:], ";TYPE:Internal infill\n")
		}
	}
	if f != last_f_raw^ {
		last_f_raw^ = f
		cur_f_i^ = i64(hw_round_f64(f))
	}
	f_i := cur_f_i^
	if z != last_z_raw^ {
		last_z_raw^ = z
		cur_z_um^ = i64(hw_round_f64(z * 1000.0))
	}
	z_um := cur_z_um^

	if knd == MP_RETRACT || knd == MP_UNRETRACT {
		(^u32)(&line[ln])^ = 0x45203147 // "G1 E" LE
		ln += 4
		ln += gc_buf_fixed5(line[ln:], e)
		if f_i != last_f_i^ {
			(^u16)(&line[ln])^ = 0x4620 // " F" LE
			ln += 2
			ln += gc_buf_u64(line[ln:], u64(f_i))
			last_f_i^ = f_i
		}
		line[ln] = '\n'; ln += 1
		if ln >= 864 {
			gc_stream_append_bytes(out, line[:ln])
			ln = 0
		}
		ln_p^ = ln
		cmds^ += 1
		return
	}
	if knd == MP_TRAVEL {
		(^u32)(&line[ln])^ = 0x58203047 // "G0 X" LE
		ln += 4
	} else {
		(^u32)(&line[ln])^ = 0x58203147 // "G1 X" LE
		ln += 4
	}
	ln += gc_buf_fixed3(line[ln:], x)
	(^u16)(&line[ln])^ = 0x5920 // " Y" LE
	ln += 2
	ln += gc_buf_fixed3(line[ln:], y)
	if z_um != last_z_um^ {
		(^u16)(&line[ln])^ = 0x5a20 // " Z" LE
		ln += 2
		ln += gc_buf_fixed3(line[ln:], z)
		last_z_um^ = z_um
	}
	if knd != MP_TRAVEL {
		(^u16)(&line[ln])^ = 0x4520 // " E" LE
		ln += 2
		ln += gc_buf_fixed5(line[ln:], e)
	}
	if f_i != last_f_i^ {
		(^u16)(&line[ln])^ = 0x4620 // " F" LE
		ln += 2
		ln += gc_buf_u64(line[ln:], u64(f_i))
		last_f_i^ = f_i
	}
	line[ln] = '\n'; ln += 1
	if ln >= 864 {
		gc_stream_append_bytes(out, line[:ln])
		ln = 0
	}
	ln_p^ = ln
	cmds^ += 1
}

gc_stream_worker :: proc(raw: rawptr, _tid: int) {
	ctx := (^Gc_Stream_Ctx)(raw)
	n_c := len(ctx.gc_chunks)
	line: [1024]u8

	for {
		ci := sync.atomic_add(&ctx.next_chunk, 1)
		if ci >= n_c {break}
		gc := &ctx.gc_chunks[ci]
		wc := &ctx.wi_chunks[gc.wi_idx]
		est := len(wc.mp_x) * 32 + 512
		if cap(gc.bytes) < est {
			reserve(&gc.bytes, est)
		}
		cmds := u64(0)

		if gc.is_first {
			ln := 0
			ln += gc_buf_str(line[ln:], "; hw_slicer klipper\n")
			ln += gc_buf_str(line[ln:], "SET_PRINT_STATS_INFO TOTAL_LAYER=")
			ln += gc_buf_u64(line[ln:], u64(gc.layer_count))
			ln += gc_buf_str(line[ln:], "\n")
			append(&gc.bytes, ..line[:ln]); ln = 0
			ln += gc_buf_str(line[ln:], "START_PRINT EXTRUDER_TEMP=215 BED_TEMP=60 X0=")
			ln += gc_buf_fixed3(line[ln:], gc.min_x_mm)
			ln += gc_buf_str(line[ln:], " Y0=")
			ln += gc_buf_fixed3(line[ln:], gc.min_y_mm)
			ln += gc_buf_str(line[ln:], " X1=")
			ln += gc_buf_fixed3(line[ln:], gc.max_x_mm)
			ln += gc_buf_str(line[ln:], " Y1=")
			ln += gc_buf_fixed3(line[ln:], gc.max_y_mm)
			ln += gc_buf_str(line[ln:], "\nG21\nG90\nM83\nSET_VELOCITY_LIMIT VELOCITY=300 ACCEL=5000 SQUARE_CORNER_VELOCITY=5 MINIMUM_CRUISE_RATIO=0.5\n")
			append(&gc.bytes, ..line[:ln])
			cmds += 7
		}

		last_layer := gc.last_layer
		last_kind := gc.last_kind
		last_f_i := gc.last_f_i
		last_z_um := gc.last_z_um
		last_f_raw := f64(-1.0e300)
		cur_f_i := i64(-1)
		last_z_raw := f64(-1.0e300)
		cur_z_um := i64(-1_000_000)
		fan_on := gc.fan_on

		from := 0
		ln := 0
		if gc.has_seam {
			for s := 0; s < gc.seam_n; s += 1 {
				gc_stream_emit_move(
					&line, &ln, &gc.bytes,
					gc.seam_layer[s], gc.seam_kind[s],
					gc.seam_x[s], gc.seam_y[s], gc.seam_z[s], gc.seam_e[s], gc.seam_f[s],
					&last_layer, &last_kind, &last_f_i, &last_z_um,
					&last_f_raw, &cur_f_i, &last_z_raw, &cur_z_um,
					&fan_on, &cmds,
				)
			}
			from = 1
		}
		if ctx.emit_runs {
			mp_x := wc.mp_x[:]
			mp_y := wc.mp_y[:]
			mp_e := wc.mp_e[:]
			e_per_mm := ctx.e_per_mm
			#no_bounds_check {
				for r in wc.runs {
					lo := int(r.lo)
					if lo < from {lo = from}
					hi := int(r.hi)
					if hi <= lo {continue}
					rk := r.kind
					li := r.layer
					rz := r.z
					f_i := i64(hw_round_f64(r.f))
					z_um := i64(hw_round_f64(rz * 1000.0))
					if rk >= MP_WALL_OUTER && rk <= MP_INFILL {
						if li != last_layer {
							last_layer = li
							ln += gc_buf_str(line[ln:], ";LAYER:")
							ln += gc_buf_u64(line[ln:], u64(li))
							ln += gc_buf_str(line[ln:], "\nSET_PRINT_STATS_INFO CURRENT_LAYER=")
							ln += gc_buf_u64(line[ln:], u64(li) + 1)
							line[ln] = '\n'; ln += 1
							cmds += 1
							if !fan_on && li >= 1 {
								fan_on = true
								ln += gc_buf_str(line[ln:], "M106 S255\n")
								cmds += 1
							}
						}
						if rk != last_kind {
							last_kind = rk
							switch rk {
							case MP_WALL_OUTER: ln += gc_buf_str(line[ln:], ";TYPE:Outer wall\n")
							case MP_WALL_INNER: ln += gc_buf_str(line[ln:], ";TYPE:Inner wall\n")
							case MP_SKIN:       ln += gc_buf_str(line[ln:], ";TYPE:Top surface\n")
							case MP_INFILL:     ln += gc_buf_str(line[ln:], ";TYPE:Internal infill\n")
							}
						}
						last_f_raw = r.f
						cur_f_i = f_i
						last_z_raw = rz
						cur_z_um = z_um
						(^u32)(&line[ln])^ = 0x58203147 // "G1 X" LE
						ln += 4
						ln += gc_buf_fixed3(line[ln:], mp_x[lo])
						(^u16)(&line[ln])^ = 0x5920 // " Y" LE
						ln += 2
						ln += gc_buf_fixed3(line[ln:], mp_y[lo])
						if z_um != last_z_um {
							(^u16)(&line[ln])^ = 0x5a20 // " Z" LE
							ln += 2
							ln += gc_buf_fixed3(line[ln:], rz)
							last_z_um = z_um
						}
						(^u16)(&line[ln])^ = 0x4520 // " E" LE
						ln += 2
						ln += gc_buf_fixed5(line[ln:], mp_e[lo] * e_per_mm)
						if f_i != last_f_i {
							(^u16)(&line[ln])^ = 0x4620 // " F" LE
							ln += 2
							ln += gc_buf_u64(line[ln:], u64(f_i))
							last_f_i = f_i
						}
						line[ln] = '\n'; ln += 1
						if ln >= 864 {
							gc_stream_append_bytes(&gc.bytes, line[:ln])
							ln = 0
						}
						cmds += 1
						if ln > 0 {
							gc_stream_append_bytes(&gc.bytes, line[:ln])
							ln = 0
						}
						raw_b := cast(^runtime.Raw_Dynamic_Array)&gc.bytes
						dn := int(raw_b.len)
						dcap := int(raw_b.cap)
						dst := ([^]u8)(raw_b.data)
						for i := lo + 1; i < hi; i += 1 {
							if dn + 96 > dcap {
								raw_b.len = dn
								new_cap := dcap * 2
								if new_cap < dn + 1024 { new_cap = dn + 1024 }
								reserve(&gc.bytes, new_cap)
								dcap = int(raw_b.cap)
								dst = ([^]u8)(raw_b.data)
							}
							(^u32)(&dst[dn])^ = 0x58203147 // "G1 X" LE
							dn += 4
							dn += gc_buf_fixed3(dst[dn:dcap], mp_x[i])
							(^u16)(&dst[dn])^ = 0x5920 // " Y" LE
							dn += 2
							dn += gc_buf_fixed3(dst[dn:dcap], mp_y[i])
							(^u16)(&dst[dn])^ = 0x4520 // " E" LE
							dn += 2
							dn += gc_buf_fixed5(dst[dn:dcap], mp_e[i] * e_per_mm)
							dst[dn] = '\n'
							dn += 1
						}
						raw_b.len = dn
						if lo + 1 < hi {
							cmds += u64(hi - (lo + 1))
						}
					} else {
						for i := lo; i < hi; i += 1 {
							gc_stream_emit_move(
								&line, &ln, &gc.bytes,
								li, rk,
								mp_x[i], mp_y[i], rz, mp_e[i], r.f,
								&last_layer, &last_kind, &last_f_i, &last_z_um,
								&last_f_raw, &cur_f_i, &last_z_raw, &cur_z_um,
								&fan_on, &cmds,
							)
						}
					}
				}
			}
		} else {
			mp_layer := wc.mp_layer[:]
			mp_kind := wc.mp_kind[:]
			mp_x := wc.mp_x[:]
			mp_y := wc.mp_y[:]
			mp_z := wc.mp_z[:]
			mp_e := wc.mp_e[:]
			mp_f := wc.mp_f[:]
			n_m := len(mp_x)
			#no_bounds_check {
				for i := from; i < n_m; i += 1 {
					gc_stream_emit_move(
						&line, &ln, &gc.bytes,
						mp_layer[i], mp_kind[i],
						mp_x[i], mp_y[i], mp_z[i], mp_e[i], mp_f[i],
						&last_layer, &last_kind, &last_f_i, &last_z_um,
						&last_f_raw, &cur_f_i, &last_z_raw, &cur_z_um,
						&fan_on, &cmds,
					)
				}
			}
		}
		if gc.is_last {
			ln += gc_buf_str(line[ln:], "END_PRINT\n")
			cmds += 1
		}
		if ln > 0 {
			gc_stream_append_bytes(&gc.bytes, line[:ln])
		}
		gc.cmds = cmds
	}
}

// Direct structured move feed into Klipper lookahead (skips 104 MiB ASCII G-code format+parse).
// `x, y, z` are already exact single-rounding `rx_um / 1000.0` from `walls_infill_par`, so only
// `e` needs 5-decimal rounding — keeping tp_moves, print_time_us, and tp_hash 0-ULP bit-exact!
tp_direct_submit :: #force_inline proc(
	tp: ^Tp_Path,
	knd: u8,
	x, y, z, e, f: f64,
	last_f_i: ^i64,
	last_f_raw: ^f64,
) {
	// Match the ASCII G-code path (`gc_stream_emit_move` / `gcode_par.odin`): the emitted
	// `F%.0f`-style feed is the *nearest* integer, never a truncation of the f64.
	if f != last_f_raw^ {
		last_f_raw^ = f
		f_i := i64(hw_round_f64(f))
		if f_i != last_f_i^ {
			tp_set_feed(tp, f64(f_i))
			last_f_i^ = f_i
		}
	}
	previous := tp.last
	// Dominant case first (walls/skin/infill = 1..4): one branch, no `previous` copy, no
	// second `knd` test. The literal `round(e * 100000.0) / 100000.0` keeps the exact
	// single-rounding of the ASCII G-code path so `tp_moves` / `print_time_us` / `tp_hash`
	// stay 0-ULP identical (never rewrite it as `* 1e-5`).
	target: [4]f64
	if knd >= MP_WALL_OUTER && knd <= MP_INFILL {
		target = {x, y, z, previous[3] + (hw_round_f64(e * 100000.0) / 100000.0) * tp.extrude_factor}
	} else if knd == MP_TRAVEL {
		target = {x, y, z, previous[3]}
	} else {
		// Retract / unretract: XY(Z) hold, E moves only.
		target = {previous[0], previous[1], previous[2], previous[3] + (hw_round_f64(e * 100000.0) / 100000.0) * tp.extrude_factor}
	}
	tp.last = target
	if !tp_submit_move(tp, target, tp.speed, tp.line_offset) {
		tp.last = previous
	}
}

run_gcode_pipeline_stream :: proc(
	fixture: string,
	m: ^Mesh,
	step: i64,
	iters: u64,
	threads: int,
	direct: bool = false,
	simplify: bool = false,
	simp_tol_um: f64 = 25.0,
	simp_algo: i32 = 0,
	no_hash: bool = false,
	tp_par: bool = false,
) -> i32 {
	sched := make_schedule(m^, step)
	defer schedule_destroy(&sched)
	layer_n := len(sched.layer_z)
	cfg := slice_config_default(step)

	ws: E32_Workspace
	defer e32_workspace_destroy(&ws)
	topo: Topo_Result
	defer topo_result_destroy(&topo)
	rb: Rb_Result
	defer rb_result_destroy(&rb)
	sctx: Simp_Ctx
	defer simp_ctx_destroy(&sctx)

	lpo := make([dynamic]u32)
	lpc := make([dynamic]u32)
	vx := make([dynamic]i64)
	vy := make([dynamic]i64)
	vdeg := make([dynamic]u32)
	pk := make([dynamic]u8)
	pvo := make([dynamic]u32)
	pvc := make([dynamic]u32)
	pso := make([dynamic]u32)
	psc := make([dynamic]u32)
	palo := make([dynamic]u64)
	pahi := make([dynamic]i64)
	parea := make([dynamic]i128)
	pw := make([dynamic]i8)
	svx := make([dynamic]i64)
	svy := make([dynamic]i64)
	sparea := make([dynamic]i128)
	defer {
		delete(lpo); delete(lpc); delete(vx); delete(vy); delete(vdeg)
		delete(pk); delete(pvo); delete(pvc); delete(pso); delete(psc)
		delete(palo); delete(pahi); delete(parea); delete(pw)
		delete(svx); delete(svy); delete(sparea)
	}

	m1_t_samples := make([dynamic]f64)
	simp_samples := make([dynamic]f64)
	reg_samples := make([dynamic]f64)
	wall_samples := make([dynamic]f64)
	inf_samples := make([dynamic]f64)
	mot_samples := make([dynamic]f64)
	gc_samples := make([dynamic]f64)
	tp_samples := make([dynamic]f64)
	tot_samples := make([dynamic]f64)
	defer {
		delete(m1_t_samples); delete(simp_samples); delete(reg_samples); delete(wall_samples); delete(inf_samples)
		delete(mot_samples); delete(gc_samples); delete(tp_samples); delete(tot_samples)
	}

	pi := 3.14159265358979323846
	r_fil := 0.5 * cfg.filament_diam_mm
	fil_area := pi * r_fil * r_fil
	e_per_mm := (f64(cfg.line_width_um) * 0.001 * f64(cfg.layer_height_um) * 0.001) / fil_area
	sqrt2 := 1.41421356237309504880
	solid_step_u := i64(hw_round_f64(f64(cfg.line_width_um) * sqrt2))
	sparse_step_u := i64(hw_round_f64(f64(cfg.infill_step_um) * sqrt2))
	if solid_step_u < 100 {solid_step_u = 100}
	if sparse_step_u < solid_step_u {sparse_step_u = solid_step_u}

	geom_h, reg_h, wall_h, inf_h, gc_h, tp_h: u64
	w_segs, i_segs, gc_bytes, gc_cmds, tp_moves, print_time_us: u64
	simp_paths, simp_rb: u64
	rb_rc: i32
	total_runs := iters == 0 ? u64(1) : iters

	// Reuse chunk slabs across warm iterations to avoid ~500 MiB/iter page faults.
	wi_chunks_pool := make([dynamic]Wi_Chunk)
	gc_chunks_pool := make([dynamic]Gc_Stream_Chunk)
	tp_tasks_pool := make([dynamic]Tp_Par_Chunk)
	defer {
		for i in 0 ..< len(wi_chunks_pool) {
			wi_chunk_destroy(&wi_chunks_pool[i])
		}
		delete(wi_chunks_pool)
		for i in 0 ..< len(gc_chunks_pool) {
			delete(gc_chunks_pool[i].bytes)
		}
		delete(gc_chunks_pool)
		for i in 0 ..< len(tp_tasks_pool) {
			delete(tp_tasks_pool[i].dts)
		}
		delete(tp_tasks_pool)
	}

	for ri in 0 ..< total_runs {
		t0 := time.tick_now()
		erc, _, _, _, _, _, _, _ := e32_slice_to_topo_par(m^, sched, threads, &ws, &topo)
		if erc != 0 {
			fmt.eprintfln("gcode: e32 failed rc=%d", erc)
			return 1
		}
		t1 := time.tick_now()

		clear(&lpo); clear(&lpc)
		for l in topo.layers {
			append(&lpo, u32(l.path_offset))
			append(&lpc, l.path_count)
		}
		nv := len(topo.vertices)
		clear(&vx); clear(&vy)
		if cap(vx) < nv {reserve(&vx, nv)}
		if cap(vy) < nv {reserve(&vy, nv)}
		if simplify {
			clear(&vdeg)
			if cap(vdeg) < nv {reserve(&vdeg, nv)}
			for v in topo.vertices {
				append(&vx, v.x); append(&vy, v.y); append(&vdeg, v.degree)
			}
		} else {
			for v in topo.vertices {
				append(&vx, v.x); append(&vy, v.y)
			}
		}
		np := len(topo.paths)
		clear(&pk); clear(&pvo); clear(&pvc); clear(&parea); clear(&pw)
		if cap(pk) < np {reserve(&pk, np); reserve(&pvo, np); reserve(&pvc, np); reserve(&parea, np); reserve(&pw, np)}
		if simplify {
			clear(&pso); clear(&psc); clear(&palo); clear(&pahi)
			if cap(pso) < np {reserve(&pso, np); reserve(&psc, np); reserve(&palo, np); reserve(&pahi, np)}
			for p in topo.paths {
				append(&pk, p.kind); append(&pvo, u32(p.vertex_offset))
				append(&pvc, p.vertex_count); append(&pso, u32(p.segment_offset))
				append(&psc, p.segment_count)
				append(&palo, u64(p.area)); append(&pahi, i64(p.area >> 64))
				append(&parea, p.area); append(&pw, p.winding)
			}
		} else {
			for p in topo.paths {
				append(&pk, p.kind); append(&pvo, u32(p.vertex_offset))
				append(&pvc, p.vertex_count)
				append(&parea, p.area); append(&pw, p.winding)
			}
		}
		t_s0 := time.tick_now()
		use_vx := vx[:]
		use_vy := vy[:]
		use_pvo := pvo[:]
		use_pvc := pvc[:]
		use_parea := parea[:]
		use_pw := pw[:]
		use_pvidx := topo.path_verts[:]
		if simplify {
			src := m2_simplify_all_par(&sctx, lpo[:], lpc[:], vx[:], vy[:], vdeg[:], pk[:], pvo[:], pvc[:], pso[:], psc[:], palo[:], pahi[:], pw[:], topo.path_verts[:], topo.path_segs[:], simp_algo, simp_tol_um, threads)
			if src != 0 {
				fmt.eprintfln("gcode: m2_simplify_all_par failed rc=%d", src)
				return 1
			}
			simp_paths = sctx.out_simplified_paths
			simp_rb = sctx.out_rolled_back_layers
			tv := int(sctx.out_total_verts)
			resize(&svx, tv); resize(&svy, tv)
			for k in 0 ..< tv {
				ov := int(sctx.out_layer_verts[k])
				svx[k] = vx[ov]
				svy[k] = vy[ov]
			}
			np := len(pk)
			resize(&sparea, np)
			for k in 0 ..< np {
				sparea[k] = i128(sctx.out_path_area_lo[k]) | (i128(sctx.out_path_area_hi[k]) << 64)
			}
			use_vx = svx[:]
			use_vy = svy[:]
			use_pvo = sctx.out_path_v_offset[:np]
			use_pvc = sctx.out_path_v_count[:np]
			use_parea = sparea[:]
			use_pw = sctx.out_path_winding[:np]
			use_pvidx = sctx.out_vidx[:int(sctx.out_total_vidx)]
		}
		t_s1 := time.tick_now()
		rb_rc = m2_regions_build_par(lpo[:], lpc[:], use_vx, use_vy, pk[:], use_pvo, use_pvc, use_parea, use_pw, use_pvidx, threads, &rb)
		if rb_rc != 0 {
			clear(&rb.contours); clear(&rb.layers); clear(&rb.regions); clear(&rb.region_contour_indices)
			rb.hole_count = 0
			for li in 0 ..< len(lpo) {
				ps := int(lpo[li]); pc := int(lpc[li])
				c_start := len(rb.contours); r_start := len(rb.regions)
				for k in 0 ..< pc {
					p_idx := ps + k
					if pk[p_idx] != 1 || pvc[p_idx] < 3 {continue}
					ci := u32(len(rb.contours)); r_idx := u32(len(rb.regions))
					append(&rb.contours, Rb_Contour{path_idx = u32(p_idx), parent = 0xffff_ffff, region_idx = r_idx, role = 1})
					append(&rb.regions, Rb_Region{outer_contour = ci, contour_offset = u32(len(rb.region_contour_indices)), contour_count = 1, layer_idx = u32(li)})
					append(&rb.region_contour_indices, ci)
				}
				append(&rb.layers, Rb_Layer{contour_offset = u32(c_start), contour_count = u32(len(rb.contours) - c_start), region_offset = u32(r_start), region_count = u32(len(rb.regions) - r_start)})
			}
		}
		t2 := time.tick_now()

		n_layers := len(rb.layers)
		n_chunks := min(threads * 4, max(1, n_layers))
		emit_runs := ((direct && tp_par) || !direct) && n_chunks > 1 && threads > 1
		if len(wi_chunks_pool) < n_chunks {
			resize(&wi_chunks_pool, n_chunks)
		}
		wi_chunks := wi_chunks_pool[:n_chunks]
		for ci in 0 ..< n_chunks {
			ch := &wi_chunks[ci]
			clear(&ch.wall_rx); clear(&ch.wall_ry)
			clear(&ch.wall_off); clear(&ch.wall_cnt); clear(&ch.wall_knd)
			clear(&ch.inf_x0); clear(&ch.inf_y0); clear(&ch.inf_x1); clear(&ch.inf_y1)
			clear(&ch.regs)
			clear(&ch.mp_x); clear(&ch.mp_y); clear(&ch.mp_z); clear(&ch.mp_e); clear(&ch.mp_f)
			clear(&ch.mp_kind); clear(&ch.mp_layer)
			clear(&ch.runs)
			ch.lo_l = (ci * n_layers) / n_chunks
			ch.hi_l = ((ci + 1) * n_layers) / n_chunks
			ch.seam_layer = 0; ch.wall_h = 0; ch.inf_h = 0
			ch.w_segs = 0; ch.i_segs = 0
			ch.have_box = false; ch.have_moves = false
			ch.walls_ns = 0; ch.infill_ns = 0; ch.motion_ns = 0
		}
		wctx := Wi_Par_Ctx{
			layer_z_um = sched.layer_z[:], vert_x = use_vx, vert_y = use_vy,
			path_v_offset = use_pvo, path_v_count = use_pvc, path_vidx = use_pvidx,
			rb = &rb, cfg = cfg, solid_step_u = solid_step_u, sparse_step_u = sparse_step_u,
			chunks = wi_chunks, no_hash = no_hash, emit_runs = emit_runs, next_chunk = 0,
		}
		fp_pool_run(threads, rawptr(&wctx), wi_par_worker)
		t3 := time.tick_now()

		// Tiny metadata-only pass: exact wall_hash/infill_hash, bbox, seam moves, G-code entry state.
		wh := FNV_OFFSET
		ih := FNV_OFFSET
		ws_c := u64(0)
		is_c := u64(0)
		max_w_ns := i64(0)
		max_i_ns := i64(0)
		have_pos := false
		have_box := false
		min_xm, min_ym, max_xm, max_ym := 0.0, 0.0, 0.0, 0.0
		cur_x, cur_y, cur_z := 0.0, 0.0, 0.0

		if len(gc_chunks_pool) < n_chunks {
			resize(&gc_chunks_pool, n_chunks)
		}
		gc_chunks := gc_chunks_pool[:n_chunks]
		for ci in 0 ..< n_chunks {
			g := &gc_chunks[ci]
			keep_b := g.bytes
			clear(&keep_b)
			g^ = Gc_Stream_Chunk{bytes = keep_b}
		}
		last_layer := u32(0xffff_ffff)
		last_kind := u8(255)
		last_f_i := i64(-1)
		last_z_um := i64(-1_000_000)
		fan_on := false
		first_nonempty := -1
		last_nonempty := -1

		for ci in 0 ..< n_chunks {
			ch := &wi_chunks[ci]
			if ch.walls_ns > max_w_ns {max_w_ns = ch.walls_ns}
			if ch.infill_ns > max_i_ns {max_i_ns = ch.infill_ns}
			w_pos := 0
			i_pos := 0
			// `no_hash` is loop-invariant: keep two specialized passes so the counting-only
			// path performs ZERO per-region/per-segment branch checks (bit-exact counts).
			if no_hash {
				for rr in ch.regs {
					for w_k in 0 ..< rr.w_cnt {
						wi := w_pos + w_k
						ws_c += u64(ch.wall_cnt[wi])
					}
					w_pos += rr.w_cnt
					is_c += u64(rr.i_cnt)
					i_pos += rr.i_cnt
				}
			} else {
				for rr in ch.regs {
					for w_k in 0 ..< rr.w_cnt {
						wi := w_pos + w_k
						off := ch.wall_off[wi]; cnt := ch.wall_cnt[wi]; knd := ch.wall_knd[wi]
						for k in 0 ..< cnt {
							wh = wi_hash_pt(wh, ch.wall_rx[off + k], ch.wall_ry[off + k], knd)
						}
						ws_c += u64(cnt)
					}
					w_pos += rr.w_cnt
					for e_k in 0 ..< rr.i_cnt {
						ei := i_pos + e_k
						ih = wi_hash_pt(ih, ch.inf_x0[ei], ch.inf_y0[ei], rr.inf_kind)
						ih = wi_hash_pt(ih, ch.inf_x1[ei], ch.inf_y1[ei], rr.inf_kind)
						is_c += 1
					}
					i_pos += rr.i_cnt
				}
			}

			gc := &gc_chunks[ci]
			gc.wi_idx = ci
			gc.last_layer = last_layer
			gc.last_kind = last_kind
			gc.last_f_i = last_f_i
			gc.last_z_um = last_z_um
			gc.fan_on = fan_on
			gc.layer_count = u32(layer_n)
			if !ch.have_moves {continue}
			if first_nonempty < 0 {first_nonempty = ci}
			last_nonempty = ci

			if have_pos {
				gc.has_seam = true
				sx, sy, sz := ch.first_x, ch.first_y, ch.first_z
				dx := sx - cur_x; dy := sy - cur_y
				dist := math.sqrt(dx * dx + dy * dy)
				sn := 0
				retracted := dist > cfg.retract_min_travel_mm
				if retracted {
					gc.seam_x[sn] = cur_x; gc.seam_y[sn] = cur_y; gc.seam_z[sn] = cur_z
					gc.seam_e[sn] = -cfg.retract_mm; gc.seam_f[sn] = cfg.retract_f
					gc.seam_kind[sn] = MP_RETRACT; gc.seam_layer[sn] = 0; sn += 1
				}
				if dist > 1e-4 || math.abs(sz - cur_z) > 1e-4 {
					gc.seam_x[sn] = sx; gc.seam_y[sn] = sy; gc.seam_z[sn] = sz
					gc.seam_e[sn] = 0.0; gc.seam_f[sn] = cfg.travel_f
					gc.seam_kind[sn] = MP_TRAVEL; gc.seam_layer[sn] = 0; sn += 1
				}
				if retracted {
					gc.seam_x[sn] = sx; gc.seam_y[sn] = sy; gc.seam_z[sn] = sz
					gc.seam_e[sn] = cfg.retract_mm; gc.seam_f[sn] = cfg.retract_f
					gc.seam_kind[sn] = MP_UNRETRACT; gc.seam_layer[sn] = ch.seam_layer; sn += 1
				}
				gc.seam_n = sn
			}
			// Advance entry formatting state for the next chunk (O(1) tail scan); skipped when direct/emit_runs.
			if !direct && emit_runs {
				runs := ch.runs[:]
				if len(runs) > 0 {
					last_kind = runs[len(runs) - 1].kind
					last_f_i = i64(hw_round_f64(runs[len(runs) - 1].f))
					found_l := false
					found_z := false
					for j := len(runs) - 1; j >= 0; j -= 1 {
						rj := runs[j]
						if !found_l && rj.kind != MP_RETRACT && rj.kind != MP_TRAVEL {
							last_layer = rj.layer
							if last_layer >= 1 {fan_on = true}
							found_l = true
						}
						if !found_z && rj.kind != MP_RETRACT && rj.kind != MP_UNRETRACT {
							last_z_um = i64(hw_round_f64(rj.z * 1000.0))
							found_z = true
						}
						if found_l && found_z {break}
					}
				}
			} else if !direct {
				m_len := len(ch.mp_x)
				last_kind = ch.mp_kind[m_len - 1]
				last_f_i = i64(hw_round_f64(ch.mp_f[m_len - 1]))
				found_l := false
				found_z := false
				for j := m_len - 1; j >= 0; j -= 1 {
					kj := ch.mp_kind[j]
					if !found_l && kj != MP_RETRACT && kj != MP_TRAVEL {
						last_layer = ch.mp_layer[j]
						if last_layer >= 1 {fan_on = true}
						found_l = true
					}
					if !found_z && kj != MP_RETRACT && kj != MP_UNRETRACT {
						last_z_um = i64(hw_round_f64(ch.mp_z[j] * 1000.0))
						found_z = true
					}
					if found_l && found_z {break}
				}
			}

			cur_x, cur_y, cur_z = ch.last_x, ch.last_y, ch.last_z
			have_pos = true
			if ch.have_box {
				if !have_box {
					min_xm, max_xm, min_ym, max_ym = ch.min_xm, ch.max_xm, ch.min_ym, ch.max_ym
					have_box = true
				} else {
					if ch.min_xm < min_xm {min_xm = ch.min_xm}
					if ch.max_xm > max_xm {max_xm = ch.max_xm}
					if ch.min_ym < min_ym {min_ym = ch.min_ym}
					if ch.max_ym > max_ym {max_ym = ch.max_ym}
				}
			}
		}
		if first_nonempty >= 0 {
			gc_chunks[first_nonempty].is_first = true
			gc_chunks[first_nonempty].min_x_mm = min_xm
			gc_chunks[first_nonempty].min_y_mm = min_ym
			gc_chunks[first_nonempty].max_x_mm = max_xm
			gc_chunks[first_nonempty].max_y_mm = max_ym
			gc_chunks[last_nonempty].is_last = true
		}
		t4 := time.tick_now()

		t5: time.Tick
		t6: time.Tick
		// Set only by the fused hash+feed pass (reporting split); negative elsewhere.
		gc_split_us := f64(-1)
		tp_split_us := f64(-1)
		gh := FNV_OFFSET
		tb := u64(0)
		tc := u64(0)
		tp: Tp_Path
		tp_init(&tp, 64, tp_default_limits(), context.allocator, false, false)

		if direct && tp_par && n_chunks > 1 && threads > 1 {
			t5 = t4
			if len(tp_tasks_pool) < n_chunks {
				resize(&tp_tasks_pool, n_chunks)
			}
			tasks := tp_tasks_pool[:n_chunks]
			for ci in 0 ..< n_chunks {
				tasks[ci].wi_idx = ci
			}
			tctx := Tp_Par_Ctx{wi_chunks = wi_chunks, gc_chunks = gc_chunks, tasks = tasks, next_chunk = 0, emit_runs = emit_runs, e_per_mm = e_per_mm}
			fp_pool_run(threads, rawptr(&tctx), tp_par_worker)
			// Deterministic sequential f64 prefix sum -> 0-ULP bit-exact cursor_time & tp_hash!
			cursor_t := f64(0)
			tot_mv := u64(0)
			#no_bounds_check {
				for ci in 0 ..< n_chunks {
					dts := tasks[ci].dts[:]
					tot_mv += u64(len(dts))
					for dt in dts {
						cursor_t += dt
					}
				}
			}
			tp.count = tot_mv
			tp.cursor_time = cursor_t
			t6 = time.tick_now()
		} else if direct {
			t5 = t4
			hdr := "G21\nG90\nM83\nSET_VELOCITY_LIMIT VELOCITY=300 ACCEL=5000 SQUARE_CORNER_VELOCITY=5 MINIMUM_CRUISE_RATIO=0.5\n"
			tp_feed(&tp, transmute([]u8)hdr)
			d_last_f := i64(-1)
			d_last_f_raw := -1.0
			#no_bounds_check {
				for ci in 0 ..< n_chunks {
					gc := &gc_chunks[ci]
					wc := &wi_chunks[gc.wi_idx]
					if !wc.have_moves {continue}
					from := 0
					if gc.has_seam {
						for s := 0; s < gc.seam_n; s += 1 {
							tp_direct_submit(&tp, gc.seam_kind[s], gc.seam_x[s], gc.seam_y[s], gc.seam_z[s], gc.seam_e[s], gc.seam_f[s], &d_last_f, &d_last_f_raw)
						}
						from = 1
					}
					mp_k := wc.mp_kind[:]
					mp_x := wc.mp_x[:]
					mp_y := wc.mp_y[:]
					mp_z := wc.mp_z[:]
					mp_e := wc.mp_e[:]
					mp_f := wc.mp_f[:]
					n_m := len(mp_x)
					for i := from; i < n_m; i += 1 {
						tp_direct_submit(&tp, mp_k[i], mp_x[i], mp_y[i], mp_z[i], mp_e[i], mp_f[i], &d_last_f, &d_last_f_raw)
					}
				}
			}
			tp_finish(&tp)
			t6 = time.tick_now()
		} else {
			gctx := Gc_Stream_Ctx{wi_chunks = wi_chunks, gc_chunks = gc_chunks, next_chunk = 0, emit_runs = emit_runs, e_per_mm = e_per_mm}
			fp_pool_run(threads, rawptr(&gctx), gc_stream_worker)

			// Single fused pass: fold exact FNV-1a gcode_hash over each L3-warm chunk (NO
			// 104 MiB copy!) and immediately stream the *same* bytes into Klipper look-ahead
			// while they are still L2-hot — no second traversal of the stream.
			gp := FNV_PRIME
			gc_us := f64(0)
			tp_us := f64(0)
			#no_bounds_check {
				for ci in 0 ..< n_chunks {
					ct0 := time.tick_now()
					cb := gc_chunks[ci].bytes[:]
					tb += u64(len(cb))
					tc += gc_chunks[ci].cmds
					if !no_hash {
						// FNV-1a 8x unrolled with single unaligned u64 word load per 8 bytes (ARM64
						// little-endian): replaces 8 ldbs with 1 ldr + shifts/masks while preserving
						// exact sequential `(h ~ b) * FNV_PRIME` order -> 0-ULP `gcode_hash`.
						nb := len(cb)
						bi := 0
						base := ([^]u8)(raw_data(cb))
						#no_bounds_check {
							for ; bi + 8 <= nb; bi += 8 {
								w := (^u64)(&base[bi])^
								gh = (gh ~ (w & 0xff)) * gp
								gh = (gh ~ ((w >> 8) & 0xff)) * gp
								gh = (gh ~ ((w >> 16) & 0xff)) * gp
								gh = (gh ~ ((w >> 24) & 0xff)) * gp
								gh = (gh ~ ((w >> 32) & 0xff)) * gp
								gh = (gh ~ ((w >> 40) & 0xff)) * gp
								gh = (gh ~ ((w >> 48) & 0xff)) * gp
								gh = (gh ~ (w >> 56)) * gp
							}
							for ; bi < nb; bi += 1 {
								gh = (gh ~ u64(cb[bi])) * gp
							}
						}
					}
					ct1 := time.tick_now()
					if len(cb) > 0 {
						tp_feed(&tp, cb)
					}
					ct2 := time.tick_now()
					gc_us += f64(time.duration_microseconds(time.tick_diff(ct0, ct1)))
					tp_us += f64(time.duration_microseconds(time.tick_diff(ct1, ct2)))
				}
			}
			tp_finish(&tp)
			t6 = time.tick_now()
			// Reporting-only split (hash+bytes vs feed), identical totals to the fused pass.
			t5 = t4
			gc_split_us = gc_us
			tp_split_us = tp_us
		}

		if ri == 0 {
			geom_h = no_hash ? 0 : hash_topo_geom(topo)
			reg_h = no_hash ? 0 : e2e_hash_regions(&rb)
			wall_h = wh
			inf_h = ih
			w_segs = ws_c
			i_segs = is_c
			gc_h = gh
			gc_bytes = tb
			gc_cmds = tc
			tp_h = tp_hash(&tp)
			tp_moves = tp.count
			pt_f := tp.cursor_time * 1_000_000.0
			print_time_us = pt_f > 0 ? u64(i64(pt_f)) : 0
		}
		tp_destroy(&tp)

		append(&m1_t_samples, f64(time.duration_microseconds(time.tick_diff(t0, t1))))
		append(&simp_samples, f64(time.duration_microseconds(time.tick_diff(t_s0, t_s1))))
		append(&reg_samples, f64(time.duration_microseconds(time.tick_diff(t_s1, t2))))
		append(&wall_samples, f64(max_w_ns) / 1000.0)
		append(&inf_samples, f64(max_i_ns) / 1000.0)
		append(&mot_samples, f64(time.duration_microseconds(time.tick_diff(t3, t4))))
		append(&gc_samples, (gc_split_us >= 0 ? gc_split_us : f64(time.duration_microseconds(time.tick_diff(t4, t5)))))
		append(&tp_samples, (tp_split_us >= 0 ? tp_split_us : f64(time.duration_microseconds(time.tick_diff(t5, t6)))))
		append(&tot_samples, f64(time.duration_microseconds(time.tick_diff(t0, t6))))
	}

	if simplify {
		fmt.printf(
			"gcode fixture=%s layers=%d rb_rc=%d simp_paths=%d simp_rb=%d regions=%d holes=%d wall_segs=%d infill_segs=%d gcode_bytes=%d gcode_cmds=%d tp_moves=%d print_time_us=%d geom_hash=0x%016x reg_hash=0x%016x wall_hash=0x%016x infill_hash=0x%016x gcode_hash=0x%016x tp_hash=0x%016x m1_topo_us=%.3f simp_us=%.3f regions_us=%.3f walls_us=%.3f infill_us=%.3f motion_us=%.3f gcode_us=%.3f toolpath_us=%.3f total_us=%.3f\n",
			fixture, layer_n, rb_rc, simp_paths, simp_rb, len(rb.regions), rb.hole_count, w_segs, i_segs,
			gc_bytes, gc_cmds, tp_moves, print_time_us,
			geom_h, reg_h, wall_h, inf_h, gc_h, tp_h,
			median_f64(m1_t_samples[:]), median_f64(simp_samples[:]), median_f64(reg_samples[:]),
			median_f64(wall_samples[:]), median_f64(inf_samples[:]),
			median_f64(mot_samples[:]), median_f64(gc_samples[:]),
			median_f64(tp_samples[:]), median_f64(tot_samples[:]),
		)
	} else {
		fmt.printf(
			"gcode fixture=%s layers=%d rb_rc=%d regions=%d holes=%d wall_segs=%d infill_segs=%d gcode_bytes=%d gcode_cmds=%d tp_moves=%d print_time_us=%d geom_hash=0x%016x reg_hash=0x%016x wall_hash=0x%016x infill_hash=0x%016x gcode_hash=0x%016x tp_hash=0x%016x m1_topo_us=%.3f regions_us=%.3f walls_us=%.3f infill_us=%.3f motion_us=%.3f gcode_us=%.3f toolpath_us=%.3f total_us=%.3f\n",
			fixture, layer_n, rb_rc, len(rb.regions), rb.hole_count, w_segs, i_segs,
			gc_bytes, gc_cmds, tp_moves, print_time_us,
			geom_h, reg_h, wall_h, inf_h, gc_h, tp_h,
			median_f64(m1_t_samples[:]), median_f64(reg_samples[:]),
			median_f64(wall_samples[:]), median_f64(inf_samples[:]),
			median_f64(mot_samples[:]), median_f64(gc_samples[:]),
			median_f64(tp_samples[:]), median_f64(tot_samples[:]),
		)
	}
	return 0
}
