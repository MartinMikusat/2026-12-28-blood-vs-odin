package main

import "core:fmt"
import "core:math"
import "core:os"
import "core:strconv"
import "core:time"

word_le :: #force_inline proc(b: []u8, i: int) -> u32 {
	return u32(b[i]) | (u32(b[i + 1]) << 8) | (u32(b[i + 2]) << 16) | (u32(b[i + 3]) << 24)
}

new_mesh :: proc(n: int) -> Mesh {
	m := Mesh{
		vertex_x = make([]f64, 3 * n),
		vertex_y = make([]f64, 3 * n),
		vertex_z = make([]f64, 3 * n),
		tri_a    = make([]u32, n),
		tri_b    = make([]u32, n),
		tri_c    = make([]u32, n),
		tri_ids  = make([]u64, n),
	}
	for i in 0..<n {
		m.tri_a[i] = u32(3 * i)
		m.tri_b[i] = u32(3 * i + 1)
		m.tri_c[i] = u32(3 * i + 2)
		m.tri_ids[i] = u64(i + 1)
	}
	return m
}

put_vertex :: proc(m: ^Mesh, k: int, x, y, z: f64) {
	m.vertex_x[k] = x
	m.vertex_y[k] = y
	m.vertex_z[k] = z
	if k == 0 {
		m.min_x = x; m.max_x = x
		m.min_y = y; m.max_y = y
		m.min_z = z; m.max_z = z
		return
	}
	if x < m.min_x { m.min_x = x } else if x > m.max_x { m.max_x = x }
	if y < m.min_y { m.min_y = y } else if y > m.max_y { m.max_y = y }
	if z < m.min_z { m.min_z = z } else if z > m.max_z { m.max_z = z }
}

load_stl :: proc(path: string) -> (Mesh, bool) {
	data, err := os.read_entire_file(path, context.allocator)
	if err != nil {
		fmt.eprintln("Cannot read", path, err)
		return {}, false
	}
	defer delete(data)
	if len(data) < 84 {
		fmt.eprintln("Truncated binary STL header")
		return {}, false
	}
	n := int(word_le(data, 80))
	if n == 0 || n > int(max(u32)) / 3 || n > (len(data) - 84) / 50 {
		fmt.eprintln("Invalid binary STL facet count", n)
		return {}, false
	}
	lim := f64(MAX_PLANAR_UM) / 1000.0
	m := new_mesh(n)
	for i in 0..<n {
		base := 84 + 50 * i + 12
		for j in 0..<3 {
			start := base + 12 * j
			x := f64(transmute(f32)word_le(data, start))
			y := f64(transmute(f32)word_le(data, start + 4))
			z := f64(transmute(f32)word_le(data, start + 8))
			if !(math.abs(x) <= lim && math.abs(y) <= lim && math.abs(z) <= lim) {
				mesh_destroy(&m)
				fmt.eprintln("Invalid STL coordinate in facet", i)
				return {}, false
			}
			put_vertex(&m, 3 * i + j, x, y, z)
		}
	}
	return m, true
}

synthetic_mesh :: proc(step: i64) -> Mesh {
	bottom := (f64(1000 - step / 2 - (900 / step) * step) + 0.25) / 1000.0
	side := max(2.0, 2.0 - bottom)
	top := bottom + side
	P :: [3]f64
	corners := [8]P{
		{0, 0, bottom}, {side, 0, bottom}, {side, side, bottom}, {0, side, bottom},
		{0, 0, top}, {side, 0, top}, {side, side, top}, {0, side, top},
	}
	faces := [12][3]int{
		{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7},
		{0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5},
		{2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7},
	}
	neg_zero := transmute(f64)(u64(1) << 63)
	extra := [6][3]P{
		{{3, 0, 1}, {4, 0, 1}, {3, 1, 1}},
		{{5, 0, 1}, {6, 0, 1}, {5, 1, 1.5}},
		{{7, 0, 1}, {8, 0, 1.5}, {7, 1, 1.5}},
		{{9, 0, 0.75}, {9, 0, 1.25}, {9, 0, 1.25}},
		{{11, 0, 0.9998}, {12, 0, 1.0002}, {11, 1, 1.0001}},
		{{13, neg_zero, 0.75}, {14, 0, 1.25}, {13, 1, 1.25}},
	}
	m := new_mesh(len(faces) + len(extra))
	for face, i in faces {
		for idx, j in face {
			p := corners[idx]
			put_vertex(&m, 3 * i + j, p[0], p[1], p[2])
		}
	}
	for tri, i in extra {
		for p, j in tri {
			put_vertex(&m, 3 * (len(faces) + i) + j, p[0], p[1], p[2])
		}
	}
	return m
}

make_schedule :: proc(m: Mesh, step: i64) -> Schedule {
	lo := i64(math.floor(m.min_z * 1000.0))
	hi := i64(math.ceil(m.max_z * 1000.0))
	first := lo + step / 2
	if first > hi {
		return {}
	}
	n := int((hi - first) / step + 1)
	s := Schedule{
		minimum_z          = lo,
		maximum_z          = hi,
		first_plane_z      = first,
		first_layer_height = step,
		layer_step         = step,
		layer_z            = make([]i64, n),
		print_z            = make([]i64, n),
		layer_ids          = make([]u64, n),
	}
	for i in 0..<n {
		s.layer_z[i] = first + i64(i) * step
		s.print_z[i] = lo + i64(i + 1) * step
		s.layer_ids[i] = u64(i + 1)
	}
	return s
}

hash_fused_snap :: proc(f: Fused_Result) -> u64 {
	h := FNV_OFFSET
	n := len(f.layer_off)
	for i in 0..<n {
		h = fnv_u64_le(h, f.layer_off[i])
		h = fnv_u32_le(h, f.layer_cnt[i])
	}
	sc := len(f.seg_ids)
	for i in 0..<sc {
		h = fnv_u32_le(h, f.seg_layer_idx[i])
		h = fnv_u32_le(h, f.seg_tri_idx[i])
		h = fnv_u64_le(h, f.seg_ids[i])
		h = fnv_u64_le(h, f.seg_tri_ids[i])
		h = fnv_u8(h, f.seg_edge_a[i])
		h = fnv_u8(h, f.seg_edge_b[i])
		h = fnv_i64_le(h, f.seg_x0[i])
		h = fnv_i64_le(h, f.seg_y0[i])
		h = fnv_i64_le(h, f.seg_x1[i])
		h = fnv_i64_le(h, f.seg_y1[i])
		h = fnv_u64_le(h, transmute(u64)f.seg_err_x0[i])
		h = fnv_u64_le(h, transmute(u64)f.seg_err_y0[i])
		h = fnv_u64_le(h, transmute(u64)f.seg_err_x1[i])
		h = fnv_u64_le(h, transmute(u64)f.seg_err_y1[i])
	}
	return h
}

run_e32 :: proc(fixture: string, m: Mesh, step: i64, iters: int, threads: int) -> bool {
	sched := make_schedule(m, step)
	defer schedule_destroy(&sched)
	if len(sched.layer_z) == 0 {
		fmt.eprintln("No valid section planes.")
		return false
	}
	ws: E32_Workspace
	defer e32_workspace_destroy(&ws)
	topo: Topo_Result
	defer topo_result_destroy(&topo)

	// Warm-up discarded
	rc0: i32
	if threads > 1 {
		rc0, _, _, _, _, _, _, _ = e32_slice_to_topo_par(m, sched, threads, &ws, &topo)
	} else {
		rc0, _, _, _, _, _, _, _ = e32_slice_to_topo(m, sched, &ws, &topo)
	}
	if rc0 != 0 {
		fmt.eprintln("e32_slice_to_topo failed rc=", rc0)
		return false
	}

	p1_s := make([]f64, iters); defer delete(p1_s)
	p2_s := make([]f64, iters); defer delete(p2_s)
	tp_s := make([]f64, iters); defer delete(tp_s)
	cb_s := make([]f64, iters); defer delete(cb_s)
	pairs, raw, kept, collapsed: u64

	for i in 0..<iters {
		t0 := time.tick_now()
		rc: i32; p1, p2, tp: f64; pr, rw, kp, cl: u64
		if threads > 1 {
			rc, p1, p2, tp, pr, rw, kp, cl = e32_slice_to_topo_par(m, sched, threads, &ws, &topo)
		} else {
			rc, p1, p2, tp, pr, rw, kp, cl = e32_slice_to_topo(m, sched, &ws, &topo)
		}
		t1 := time.tick_now()
		if rc != 0 {
			fmt.eprintln("e32_slice_to_topo failed rc=", rc)
			return false
		}
		p1_s[i] = p1
		p2_s[i] = p2
		tp_s[i] = tp
		cb_s[i] = time.duration_microseconds(time.tick_diff(t0, t1))
		pairs = pr; raw = rw; kept = kp; collapsed = cl
	}
	fmt.printf(
		"e32 fixture=%s tris=%d layers=%d pairs=%d segs=%d kept=%d collapsed=%d topo_verts=%d topo_paths=%d open_chains=%d degen_loops=%d non_manifold=%d geom_hash=0x%016x p1_us=%.3f p2_us=%.3f topo_us=%.3f comb_us=%.3f\n",
		fixture, len(m.tri_ids), len(sched.layer_z), pairs, raw, kept, collapsed,
		len(topo.vertices), len(topo.paths), topo.open_chain_count, topo.degen_loop_count, topo.non_manifold_count,
		hash_topo_geom(topo), median_f64(p1_s), median_f64(p2_s), median_f64(tp_s), median_f64(cb_s),
	)
	return true
}

run_fused :: proc(fixture: string, m: Mesh, step: i64, iters: int, threads: int) -> bool {
	sched := make_schedule(m, step)
	defer schedule_destroy(&sched)
	if len(sched.layer_z) == 0 {
		fmt.eprintln("No valid section planes.")
		return false
	}
	ws: Fused_M1_Workspace
	defer fused_m1_workspace_destroy(&ws)
	tws: Fused_Topo_Workspace
	defer fused_topo_workspace_destroy(&tws)
	pws: Fused_Par_Workspace
	defer {
		delete(pws.layer_off)
		delete(pws.layer_cnt)
		fused_par_destroy()
	}
	fr: Fused_Result
	defer fused_result_destroy(&fr)
	topo: Topo_Result
	defer topo_result_destroy(&topo)

	m1_s := make([]f64, iters); defer delete(m1_s)
	p1_s := make([]f64, iters); defer delete(p1_s)
	p2_s := make([]f64, iters); defer delete(p2_s)
	p3_s := make([]f64, iters); defer delete(p3_s)
	tp_s := make([]f64, iters); defer delete(tp_s)
	cb_s := make([]f64, iters); defer delete(cb_s)

	if threads > 1 {
		if rc := fused_build_and_topo_par(m, sched, threads, &pws, &ws, &tws, &fr, &topo); rc != 0 {
			fmt.eprintln("fused_build_and_topo_par failed rc=", rc)
			return false
		}
		for i in 0..<iters {
			t0 := time.tick_now()
			if rc := fused_build_and_topo_par(m, sched, threads, &pws, &ws, &tws, &fr, &topo); rc != 0 { return false }
			t1 := time.tick_now()
			p1_s[i] = pws.last_p1_us
			p2_s[i] = pws.last_p2_us
			p3_s[i] = pws.last_p3_us
			m1_s[i] = pws.last_m1_us
			tp_s[i] = pws.last_merge_us
			cb_s[i] = time.duration_microseconds(time.tick_diff(t0, t1))
		}
	} else {
		if rc := fused_m1_build(m, sched, &ws, &fr); rc != 0 {
			fmt.eprintln("fused_m1_build failed rc=", rc)
			return false
		}
		if rc := fused_topology_reconstruct(sched, fr, &tws, &topo); rc != 0 {
			fmt.eprintln("fused_topology_reconstruct failed rc=", rc)
			return false
		}
		for i in 0..<iters {
			t0 := time.tick_now()
			if rc := fused_m1_build(m, sched, &ws, &fr); rc != 0 { return false }
			t1 := time.tick_now()
			if rc := fused_topology_reconstruct(sched, fr, &tws, &topo); rc != 0 { return false }
			t2 := time.tick_now()
			p1_s[i] = fr.p1_us
			p2_s[i] = fr.p2_us
			p3_s[i] = fr.p3_us
			m1_s[i] = time.duration_microseconds(time.tick_diff(t0, t1))
			tp_s[i] = time.duration_microseconds(time.tick_diff(t1, t2))
			cb_s[i] = time.duration_microseconds(time.tick_diff(t0, t2))
		}
	}
	fmt.printf(
		"fused fixture=%s tris=%d layers=%d pairs=%d segs=%d kept=%d collapsed=%d max_err_bits=0x%016x snap_hash=0x%016x topo_verts=%d topo_paths=%d topo_hash=0x%016x p1_us=%.3f p2_us=%.3f p3_us=%.3f m1_us=%.3f topo_us=%.3f comb_us=%.3f\n",
		fixture, len(m.tri_ids), len(sched.layer_z), fr.pair_count, fr.seg_count, fr.kept_count, fr.collapsed_count,
		transmute(u64)fr.max_err, hash_fused_snap(fr), len(topo.vertices), len(topo.paths), hash_topology(topo),
		median_f64(p1_s), median_f64(p2_s), median_f64(p3_s), median_f64(m1_s), median_f64(tp_s), median_f64(cb_s),
	)
	return true
}

main :: proc() {
	path := ""
	synthetic := false
	fused := false
	e32 := false
	gcode := false
	direct := false
	simplify := false
	m3_bench := false
	m3_real := false
	no_hash := false
	tp_par := false
	simp_tol_um := 25.0
	simp_algo := i32(0)
	gcode_out := ""
	step := i64(200)
	iters := 5
	threads := 1
	for i := 1; i < len(os.args); i += 1 {
		flag := os.args[i]
		switch flag {
		case "--synthetic": synthetic = true
		case "--fused":     fused = true
		case "--e32":       e32 = true
		case "--gcode":     gcode = true
		case "--direct":    direct = true
		case "--simplify":  simplify = true
		case "--m3-bench":  m3_bench = true
		case "--m3-real":   m3_real = true
		case "--no-hash":   no_hash = true
		case "--tp-par":    tp_par = true; direct = true
		case "--simp-algo":
			i += 1; if i >= len(os.args) { os.exit(1) }
			v, ok := strconv.parse_i64(os.args[i], 10); if !ok || (v != 0 && v != 1) { os.exit(1) }
			simp_algo = i32(v)
		case "--simp-tol-um":
			i += 1; if i >= len(os.args) { os.exit(1) }
			v, ok := strconv.parse_f64(os.args[i]); if !ok || v < 0 { os.exit(1) }
			simp_tol_um = v
		case "--gcode-out":
			i += 1; if i >= len(os.args) { os.exit(1) }
			gcode_out = os.args[i]
		case "--stl":
			i += 1; if i >= len(os.args) { fmt.eprintln("Missing --stl path"); os.exit(1) }
			path = os.args[i]
		case "--layer-um":
			i += 1; if i >= len(os.args) { os.exit(1) }
			v, ok := strconv.parse_i64(os.args[i], 10); if !ok || v <= 0 { os.exit(1) }
			step = v
		case "--iters":
			i += 1; if i >= len(os.args) { os.exit(1) }
			v, ok := strconv.parse_int(os.args[i], 10); if !ok || v <= 0 { os.exit(1) }
			iters = v
		case "--threads":
			i += 1; if i >= len(os.args) { os.exit(1) }
			v, ok := strconv.parse_int(os.args[i], 10); if !ok || v <= 0 { os.exit(1) }
			threads = v
		case:
			fmt.eprintln("Unknown flag:", flag); os.exit(1)
		}
	}
	if m3_bench {
		if run_m3_bench(iters) != 0 { os.exit(1) }
		return
	}
	if synthetic == (path != "") {
		fmt.eprintln("Usage: odin_cmp (--stl PATH | --synthetic) (--e32 | --fused) [--layer-um 200] [--iters 5]")
		os.exit(1)
	}
	m: Mesh
	ok: bool
	if synthetic {
		path = "synthetic"
		m = synthetic_mesh(step)
		ok = true
	} else {
		m, ok = load_stl(path)
	}
	if !ok { os.exit(1) }
	defer mesh_destroy(&m)
	if m3_real {
		if run_m3_real(path, &m, step, iters, threads) != 0 { os.exit(1) }
	} else if gcode || direct || simplify {
		if run_gcode_pipeline(path, &m, step, u64(iters), threads, gcode_out, direct, simplify, simp_tol_um, simp_algo, no_hash, tp_par) != 0 { os.exit(1) }
	} else if e32 {
		if !run_e32(path, m, step, iters, threads) { os.exit(1) }
	} else if fused {
		if !run_fused(path, m, step, iters, threads) { os.exit(1) }
	} else {
		fmt.eprintln("Specify --e32 or --fused")
		os.exit(1)
	}
}
