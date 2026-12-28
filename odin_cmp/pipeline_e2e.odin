package main

import "core:fmt"
import "core:os"
import "core:time"

// Exact 1:1 mirror of `src/pipeline_e2e.blood`:
// STL -> M1+Topo (e32) -> M2 Regions -> Walls/Skins/Infill -> Klipper G-code -> Toolpath.

e2e_hash_regions :: proc(rb: ^Rb_Result) -> u64 {
	h := FNV_OFFSET
	h = fnv_u64_le(h, u64(len(rb.layers)))
	h = fnv_u64_le(h, u64(len(rb.regions)))
	h = fnv_u64_le(h, rb.hole_count)
	for c in rb.contours {
		h = fnv_i64_le(h, c.min_x)
		h = fnv_i64_le(h, c.min_y)
		h = fnv_u32_le(h, c.parent)
		h = fnv_u8(h, c.role)
	}
	return h
}

run_gcode_pipeline :: proc(
	fixture: string,
	m: ^Mesh,
	step: i64,
	iters: u64,
	threads: int,
	gcode_out_path: string,
	direct: bool = false,
	simplify: bool = false,
	simp_tol_um: f64 = 25.0,
	simp_algo: i32 = 0,
	no_hash: bool = false,
	tp_par: bool = false,
) -> i32 {
	if (threads > 1 && len(gcode_out_path) == 0) || direct || simplify || no_hash || tp_par {
		return run_gcode_pipeline_stream(fixture, m, step, iters, max(1, threads), direct, simplify, simp_tol_um, simp_algo, no_hash, tp_par)
	}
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
	mp: Motion_Plan
	defer motion_plan_destroy(&mp)
	gc: Gcode_Result
	defer gcode_result_destroy(&gc)

	lpo := make([dynamic]u32)
	lpc := make([dynamic]u32)
	vx := make([dynamic]i64)
	vy := make([dynamic]i64)
	pk := make([dynamic]u8)
	pvo := make([dynamic]u32)
	pvc := make([dynamic]u32)
	parea := make([dynamic]i128)
	pw := make([dynamic]i8)
	defer {
		delete(lpo); delete(lpc); delete(vx); delete(vy)
		delete(pk); delete(pvo); delete(pvc); delete(parea); delete(pw)
	}

	m1_t_samples := make([dynamic]f64)
	reg_samples := make([dynamic]f64)
	wall_samples := make([dynamic]f64)
	inf_samples := make([dynamic]f64)
	mot_samples := make([dynamic]f64)
	gc_samples := make([dynamic]f64)
	tp_samples := make([dynamic]f64)
	tot_samples := make([dynamic]f64)
	defer {
		delete(m1_t_samples); delete(reg_samples); delete(wall_samples); delete(inf_samples)
		delete(mot_samples); delete(gc_samples); delete(tp_samples); delete(tot_samples)
	}

	geom_h, reg_h, tp_h, tp_moves, print_time_us: u64
	rb_rc: i32
	total_runs := iters == 0 ? u64(1) : iters

	for ri in 0 ..< total_runs {
		t0 := time.tick_now()
		erc: i32
		if threads > 1 {
			erc, _, _, _, _, _, _, _ = e32_slice_to_topo_par(m^, sched, threads, &ws, &topo)
		} else {
			erc, _, _, _, _, _, _, _ = e32_slice_to_topo(m^, sched, &ws, &topo)
		}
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
		clear(&vx); clear(&vy)
		for v in topo.vertices {
			append(&vx, v.x)
			append(&vy, v.y)
		}
		clear(&pk); clear(&pvo); clear(&pvc); clear(&parea); clear(&pw)
		for p in topo.paths {
			append(&pk, p.kind)
			append(&pvo, u32(p.vertex_offset))
			append(&pvc, p.vertex_count)
			append(&parea, p.area)
			append(&pw, p.winding)
		}
		rb_rc = m2_regions_build_par(lpo[:], lpc[:], vx[:], vy[:], pk[:], pvo[:], pvc[:], parea[:], pw[:], topo.path_verts[:], threads, &rb)
		if rb_rc != 0 {
			clear(&rb.contours); clear(&rb.layers); clear(&rb.regions); clear(&rb.region_contour_indices)
			rb.hole_count = 0
			for li in 0 ..< len(lpo) {
				ps := int(lpo[li])
				pc := int(lpc[li])
				c_start := len(rb.contours)
				r_start := len(rb.regions)
				for k in 0 ..< pc {
					p_idx := ps + k
					if pk[p_idx] != 1 || pvc[p_idx] < 3 {continue}
					ci := u32(len(rb.contours))
					r_idx := u32(len(rb.regions))
					append(&rb.contours, Rb_Contour{
						path_idx = u32(p_idx), parent = 0xffff_ffff, region_idx = r_idx, role = 1,
					})
					append(&rb.regions, Rb_Region{
						outer_contour = ci, contour_offset = u32(len(rb.region_contour_indices)),
						contour_count = 1, layer_idx = u32(li),
					})
					append(&rb.region_contour_indices, ci)
				}
				append(&rb.layers, Rb_Layer{
					contour_offset = u32(c_start), contour_count = u32(len(rb.contours) - c_start),
					region_offset = u32(r_start), region_count = u32(len(rb.regions) - r_start),
				})
			}
		}
		t2 := time.tick_now()

		wrc := wi_generate_motion_plan_par(sched.layer_z[:], vx[:], vy[:], pvo[:], pvc[:], topo.path_verts[:], &rb, cfg, threads, &mp)
		if wrc != 0 {
			fmt.eprintfln("gcode: wi_generate_motion_plan failed rc=%d", wrc)
			return 1
		}
		t3 := time.tick_now()

		grc := gc_emit_klipper_par(&mp, u32(layer_n), threads, &gc)
		if grc != 0 {
			fmt.eprintfln("gcode: gc_emit_klipper failed rc=%d", grc)
			return 1
		}
		t4 := time.tick_now()

		tp: Tp_Path
		tp_init(&tp, 64, tp_default_limits(), context.allocator, false, false)
		tp_feed(&tp, gc.bytes[:])
		tp_finish(&tp)
		t5 := time.tick_now()

		if ri == 0 {
			geom_h = hash_topo_geom(topo)
			reg_h = e2e_hash_regions(&rb)
			tp_h = tp_hash(&tp)
			tp_moves = tp.count
			pt_f := tp.cursor_time * 1_000_000.0
			print_time_us = pt_f > 0 ? u64(i64(pt_f)) : 0
		}
		tp_destroy(&tp)

		append(&m1_t_samples, f64(time.duration_microseconds(time.tick_diff(t0, t1))))
		append(&reg_samples, f64(time.duration_microseconds(time.tick_diff(t1, t2))))
		append(&wall_samples, mp.walls_us)
		append(&inf_samples, mp.infill_us)
		append(&mot_samples, mp.motion_us)
		append(&gc_samples, f64(time.duration_microseconds(time.tick_diff(t3, t4))))
		append(&tp_samples, f64(time.duration_microseconds(time.tick_diff(t4, t5))))
		append(&tot_samples, f64(time.duration_microseconds(time.tick_diff(t0, t5))))
	}

	if len(gcode_out_path) > 0 {
		_ = os.write_entire_file(gcode_out_path, gc.bytes[:])
	}

	fmt.printf(
		"gcode fixture=%s layers=%d rb_rc=%d regions=%d holes=%d wall_segs=%d infill_segs=%d gcode_bytes=%d gcode_cmds=%d tp_moves=%d print_time_us=%d geom_hash=0x%016x reg_hash=0x%016x wall_hash=0x%016x infill_hash=0x%016x gcode_hash=0x%016x tp_hash=0x%016x m1_topo_us=%.3f regions_us=%.3f walls_us=%.3f infill_us=%.3f motion_us=%.3f gcode_us=%.3f toolpath_us=%.3f total_us=%.3f\n",
		fixture, layer_n, rb_rc, len(rb.regions), rb.hole_count, mp.wall_segs, mp.infill_segs,
		len(gc.bytes), gc.cmd_count, tp_moves, print_time_us,
		geom_h, reg_h, mp.wall_hash, mp.infill_hash, gc.gcode_hash, tp_h,
		median_f64(m1_t_samples[:]), median_f64(reg_samples[:]),
		median_f64(wall_samples[:]), median_f64(inf_samples[:]),
		median_f64(mot_samples[:]), median_f64(gc_samples[:]),
		median_f64(tp_samples[:]), median_f64(tot_samples[:]),
	)
	return 0
}
