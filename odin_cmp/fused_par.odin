package main

// === Parallel Bit-Exact Tier 2 Fused M1 + M2 Topology (Wave 18) ===
//
// 1:1 Odin port of `experimental/blood_slice/src/fused_par.blood`
// (Blood `std.tasks.par_for_chunks_mut` -> `core:thread` + `core:sync.Barrier`).
//
// Preserves 100% bit-exact `snap_hash`, `max_err_bits`, ALL 14 SoA segment
// arrays AND `topo_hash` vs the unmodified `1T` `fused_m1_build` +
// `fused_topology_reconstruct`.
//
// Architecture:
// 1. Phase 1+2 (`threads` triangle chunks): each chunk computes `ts_c`,
//    `diff_c`, `hot_c`, `err_c` in parallel (zero locks). The chunk-local
//    `seq_mesh` / `xy_safe` probes live inside the chunk worker, so there is
//    ZERO serial prologue. Any `large_seg` (> 2^31 um delta) makes the whole
//    call fall back seamlessly to `1T`.
// 2. Prefix sum (~0.01 ms, zero-copy stitch): exact per-layer segment
//    offsets/counts.
// 3. Phase 3 + Topology FUSED (`4 * threads` segment-balanced layer chunks):
//    each chunk gathers ONE layer into L2-resident `hot_l` / `err_l` via
//    `copy()`, sorts + emits its 14 SoA chunk arrays, and IMMEDIATELY clusters +
//    walks topology on those hot L2 cache lines.
// 4. Parallel deterministic merge into pre-sized `fr.*` (14 arrays via `copy()`)
//    and `out_t.*` (`vertices`/`path_segs` via `copy()`, offset-adjusted
//    `layers`/`paths`/`path_verts`).
//
// Threading: a persistent `core:sync.Barrier` pool (`fp_pool_run`) is created
// once per worker count and reused by every phase and every call, with the
// calling thread acting as worker 0 (only `n - 1` OS threads). Work stealing is
// a single `intrinsics.atomic_add_explicit(..., .Relaxed)` index per phase; the
// `done_bar` rendezvous is the release/acquire edge that publishes every
// worker's writes to the main thread.
//
// This file is 100% standalone: every helper it needs from `fused_m1.odin`
// (which keeps them `@(private="file")`) is duplicated here as an
// `fp_`-prefixed `@(private="file")` copy. `fused_m1.odin` / `fused_topo.odin`
// are NOT modified.

import "base:intrinsics"
import "core:math"
import "core:math/bits"
import "core:sync"
import "core:thread"
import "core:time"

// ---------------------------------------------------------------------------
// Parallel chunk state.
// ---------------------------------------------------------------------------

@(private = "file")
Fp_Pass_Chunk :: struct {
	tri_lo:     u64,
	tri_hi:     u64,
	rc:         i32,
	raw_segs:   u64,
	planar:     u64,
	tan:        u64,
	deg:        u64,
	exact:      u64,
	collapsed:  u64,
	has_large:  bool,
	max_err:    f64,
	pair_total: u64,
	ts_c:       [dynamic]u32,
	diff_c:     [dynamic]u64,
	lo_c:       [dynamic]u64,
	cur_c:      [dynamic]u64,
	cnt_c:      [dynamic]u32,
	hot_c:      [dynamic]Hot_Seg,
	err_c:      [dynamic]Seg_Err,
}

// Chunk-owned state for the fused Phase 3 + Topology pass (L2 scratch, the 14
// SoA chunk outputs, the chunk `Topo_Result` and its own topology scratch).
@(private = "file")
Fp_Layer_Chunk :: struct {
	lo_layer:   u64,
	hi_layer:   u64,
	max_cnt:    u64,
	total_segs: u64,
	rc:         i32,
	open_cnt:   u64,
	degen_cnt:  u64,
	nm_cnt:     u64,
	hot_l:      [dynamic]Hot_Seg,
	err_l:      [dynamic]Seg_Err,
	ord_l:      [dynamic]u32,
	tmp_l:      [dynamic]u32,
	pk_l:       [dynamic]u64,
	pt_l:       [dynamic]u64,
	o_l:        [dynamic]u32,
	o_t:        [dynamic]u32,
	o_sid:      [dynamic]u64,
	o_tid:      [dynamic]u64,
	o_ea:       [dynamic]u8,
	o_eb:       [dynamic]u8,
	o_x0:       [dynamic]i64,
	o_y0:       [dynamic]i64,
	o_x1:       [dynamic]i64,
	o_y1:       [dynamic]i64,
	o_ex0:      [dynamic]f64,
	o_ey0:      [dynamic]f64,
	o_ex1:      [dynamic]f64,
	o_ey1:      [dynamic]f64,
	topo:       Topo_Result,
	ht:         [dynamic]Ht_Slot,
	stamp:      u32,
	ux:         [dynamic]i64,
	uy:         [dynamic]i64,
	uord:       [dynamic]u32,
	uinv:       [dynamic]u32,
	adj0:       [dynamic]u32,
	adj1:       [dynamic]u32,
	// Packed endpoints: one `seg_ab[k] = (u64(va) << 32) | u64(vb)` replaces the
	// `seg_va` + `seg_vb` pair (ONE 64-bit store per segment instead of two 32-bit).
	seg_ab:     [dynamic]u64,
	vis:        [dynamic]u8,
	vis_gen:    u8,
	tpk:        [dynamic]u64,
	tpt:        [dynamic]u64,
	csr_off:    [dynamic]u32,
	csr_cur:    [dynamic]u32,
	csr_seg:    [dynamic]u32,
	csr_nb:     [dynamic]u32,
	csr_ws:     [dynamic]u32,
}

// Public workspace: cached per-layer prefix sums + last-phase timings. Every
// other buffer is a package-private `g_fp_*` global that `fused_par_destroy()`
// releases.
Fused_Par_Workspace :: struct {
	layer_off:     [dynamic]u64,
	layer_cnt:     [dynamic]u32,
	last_p1_us:    f64,
	last_p2_us:    f64,
	last_p3_us:    f64,
	last_m1_us:    f64,
	last_topo_us:  f64,
	last_merge_us: f64,
}

// ---------------------------------------------------------------------------
// Phase contexts.
// ---------------------------------------------------------------------------

@(private = "file")
Fp_Pass_Ctx :: struct {
	vx_v, vy_v, vz_v: []f64,
	ta_v, tb_v, tc_v: []u32,
	tids_v:           []u64,
	lz_v:             []i64,
	v_n:              u64,
	tri_n:            u64,
	layer_n:          u64,
	step:             i64,
	inv_step:         f64,
	z0_f:             f64,
	z1_l:             i64,
	z1_f:             f64,
	z_last_f:         f64,
	step_f:           f64,
	chunks:           []Fp_Pass_Chunk,
	next_chunk:       i32,
}

@(private = "file")
Fp_Layer_Ctx :: struct {
	pchunks:    []Fp_Pass_Chunk,
	actual_p:   int,
	lo_ro:      []u64,
	lc_ro:      []u32,
	lids_v:     []u64,
	tids_v:     []u64,
	seq_mesh:   bool,
	chunks:     []Fp_Layer_Chunk,
	next_chunk: i32,
}

@(private = "file")
Fp_Merge_Base :: struct {
	v:  u64,
	p:  u64,
	pv: u64,
	ps: u64,
	l:  u64,
}

@(private = "file")
Fp_Merge_Ctx :: struct {
	chunks:     []Fp_Layer_Chunk,
	bases:      []Fp_Merge_Base,
	lo_ro:      []u64,
	fr:         ^Fused_Result,
	out:        ^Topo_Result,
	next_chunk: i32,
}

// ---------------------------------------------------------------------------
// Persistent worker pool (created once, reused by every phase and every call).
// ---------------------------------------------------------------------------

@(private = "file")
Fp_Par_Routine :: proc(data: rawptr, worker_id: int)

@(private = "file")
Fp_Pool :: struct {
	threads:   []^thread.Thread,
	n:         int,
	start_bar: sync.Barrier,
	done_bar:  sync.Barrier,
	routine:   Fp_Par_Routine,
	data:      rawptr,
	shutdown:  bool,
	ready:     bool,
}

@(private = "file")
g_fp_pool: Fp_Pool

// Reusable per-chunk buffers: warm calls do zero malloc/free.
@(private = "file")
g_fp_pchunks: [dynamic]Fp_Pass_Chunk

@(private = "file")
g_fp_lchunks: [dynamic]Fp_Layer_Chunk

@(private = "file")
g_fp_mbases: [dynamic]Fp_Merge_Base

@(private = "file", cold)
fp_pool_worker :: proc(p: ^Fp_Pool, worker_id: int) {
	for {
		sync.barrier_wait(&p.start_bar)
		if p.shutdown {
			return
		}
		r := p.routine
		if r != nil {
			r(p.data, worker_id)
		}
		sync.barrier_wait(&p.done_bar)
	}
}

@(private = "file", cold)
fp_pool_shutdown :: proc() {
	if !g_fp_pool.ready {
		return
	}
	if len(g_fp_pool.threads) > 0 {
		g_fp_pool.shutdown = true
		sync.barrier_wait(&g_fp_pool.start_bar)
		for i in 0 ..< len(g_fp_pool.threads) {
			if g_fp_pool.threads[i] != nil {
				thread.join(g_fp_pool.threads[i])
				thread.destroy(g_fp_pool.threads[i])
			}
		}
		delete(g_fp_pool.threads)
		g_fp_pool.threads = nil
	}
	g_fp_pool.shutdown = false
	g_fp_pool.ready = false
	g_fp_pool.n = 0
	g_fp_pool.routine = nil
	g_fp_pool.data = nil
}

@(private = "file", cold)
fp_pool_ensure :: proc(n: int) {
	nn := n
	if nn < 1 {
		nn = 1
	}
	if g_fp_pool.ready && g_fp_pool.n == nn {
		return
	}
	fp_pool_shutdown()
	if nn <= 1 {
		g_fp_pool.n = 1
		g_fp_pool.ready = true
		return
	}
	sync.barrier_init(&g_fp_pool.start_bar, nn)
	sync.barrier_init(&g_fp_pool.done_bar, nn)
	g_fp_pool.threads = make([]^thread.Thread, nn - 1)
	for i in 0 ..< nn - 1 {
		g_fp_pool.threads[i] = thread.create_and_start_with_poly_data2(&g_fp_pool, i + 1, fp_pool_worker)
	}
	g_fp_pool.n = nn
	g_fp_pool.shutdown = false
	g_fp_pool.ready = true
}

fp_pool_run :: proc(n: int, data: rawptr, routine: Fp_Par_Routine) {
	if n <= 1 {
		routine(data, 0)
		return
	}
	if !g_fp_pool.ready || g_fp_pool.n != n {
		fp_pool_ensure(n)
		if !g_fp_pool.ready || g_fp_pool.n != n || g_fp_pool.n <= 1 {
			routine(data, 0)
			return
		}
	}
	g_fp_pool.routine = routine
	g_fp_pool.data = data
	sync.barrier_wait(&g_fp_pool.start_bar)
	routine(data, 0)
	sync.barrier_wait(&g_fp_pool.done_bar)
	g_fp_pool.data = nil
}

// ---------------------------------------------------------------------------
// Grow-only / exact-length helpers.
// ---------------------------------------------------------------------------

@(private = "file", cold)
fp_ensure :: proc(v: ^[dynamic]$T, n: u64) {
	cur := len(v^)
	if u64(cur) >= n {
		return
	}
	resize(v, int(n))
	for i in cur ..< int(n) {
		v[i] = T{}
	}
}

@(private = "file", cold)
fp_resize :: proc(v: ^[dynamic]$T, n: u64) {
	resize(v, int(n))
	for i in len(v^) ..< int(n) {
		v[i] = T{}
	}
}

@(private = "file", cold)
fp_free_pass_chunk :: proc(c: ^Fp_Pass_Chunk) {
	delete(c.ts_c)
	delete(c.diff_c)
	delete(c.lo_c)
	delete(c.cur_c)
	delete(c.cnt_c)
	delete(c.hot_c)
	delete(c.err_c)
	c^ = {}
}

@(private = "file", cold)
fp_free_layer_chunk :: proc(c: ^Fp_Layer_Chunk) {
	delete(c.hot_l)
	delete(c.err_l)
	delete(c.ord_l)
	delete(c.tmp_l)
	delete(c.pk_l)
	delete(c.pt_l)
	delete(c.o_l)
	delete(c.o_t)
	delete(c.o_sid)
	delete(c.o_tid)
	delete(c.o_ea)
	delete(c.o_eb)
	delete(c.o_x0)
	delete(c.o_y0)
	delete(c.o_x1)
	delete(c.o_y1)
	delete(c.o_ex0)
	delete(c.o_ey0)
	delete(c.o_ex1)
	delete(c.o_ey1)
	delete(c.topo.layers)
	delete(c.topo.vertices)
	delete(c.topo.paths)
	delete(c.topo.path_verts)
	delete(c.topo.path_segs)
	delete(c.ht)
	delete(c.ux)
	delete(c.uy)
	delete(c.uord)
	delete(c.uinv)
	delete(c.adj0)
	delete(c.adj1)
	delete(c.seg_ab)
	delete(c.vis)
	delete(c.tpk)
	delete(c.tpt)
	delete(c.csr_off)
	delete(c.csr_cur)
	delete(c.csr_seg)
	delete(c.csr_nb)
	delete(c.csr_ws)
	c^ = {}
}

// Optional teardown for the coordinator: no-op when the pool was never used.
fused_par_destroy :: proc() {
	fp_pool_shutdown()
	for i in 0 ..< len(g_fp_pchunks) {
		fp_free_pass_chunk(&g_fp_pchunks[i])
	}
	delete(g_fp_pchunks)
	g_fp_pchunks = nil
	for i in 0 ..< len(g_fp_lchunks) {
		fp_free_layer_chunk(&g_fp_lchunks[i])
	}
	delete(g_fp_lchunks)
	g_fp_lchunks = nil
	delete(g_fp_mbases)
	g_fp_mbases = nil
}

// ---------------------------------------------------------------------------
// Small helpers duplicated from `fused_m1.odin` (`@(private="file")` there).
// ---------------------------------------------------------------------------

@(private = "file")
fp_cross_term :: #force_inline proc(ax: i64, ay: i64, bx: i64, by: i64) -> i128 {
	lim: i64 = 1_000_000_000
	if ax >= -lim && ax <= lim && ay >= -lim && ay <= lim &&
	   bx >= -lim && bx <= lim && by >= -lim && by <= lim {
		return i128(ax * by - ay * bx)
	}
	return i128(ax) * i128(by) - i128(ay) * i128(bx)
}

@(private = "file")
fp_i128_sign :: #force_inline proc(a: i128) -> i8 {
	if a < 0 {
		return -1
	}
	if a > 0 {
		return 1
	}
	return 0
}

@(private = "file")
fp_lower_bound_i64 :: proc(layers: []i64, key: i64) -> u64 {
	lo: u64 = 0
	hi: u64 = u64(len(layers))
	for lo < hi {
		mid := lo + ((hi - lo) >> 1)
		if layers[mid] < key {
			lo = mid + 1
		} else {
			hi = mid
		}
	}
	return lo
}

// `fm1_plane_side_mag_order` with a native `i128` (exact, same ordering):
// compares `|z| * 1000` (exact `sig * 2^exp` decomposition) against `plane` um.
@(private = "file")
fp_plane_side_mag_order :: proc(z_mag: f64, plane_mag_um: u64) -> i8 {
	b := transmute(u64)z_mag
	exp_bits := (b >> 52) & 0x7ff
	frac := b & 0x000f_ffff_ffff_ffff
	sig := frac
	if exp_bits != 0 {
		sig = frac | (u64(1) << 52)
	}
	exp: i32
	if exp_bits == 0 {
		exp = -1074
	} else {
		exp = i32(exp_bits) - 1023 - 52
	}
	left: i128 = i128(sig * 1000)
	right: i128 = i128(plane_mag_um)
	if exp >= 0 {
		left = left << uint(exp)
	} else {
		shift := -exp
		if shift > 63 {
			return -1
		}
		right = right << uint(shift)
	}
	if left < right {
		return -1
	}
	if left > right {
		return 1
	}
	return 0
}

@(private = "file")
fp_plane_side_exact :: proc(z: f64, plane_um: i64) -> i8 {
	if z == 0.0 {
		if plane_um < 0 {
			return 1
		}
		if plane_um > 0 {
			return -1
		}
		return 0
	}
	if plane_um == 0 {
		if z < 0.0 {
			return -1
		}
		return 1
	}
	if z < 0.0 && plane_um > 0 {
		return -1
	}
	if z > 0.0 && plane_um < 0 {
		return 1
	}
	z_mag := z
	if z < 0.0 {
		z_mag = -z
	}
	p_mag_u := u64(plane_um)
	if plane_um < 0 {
		p_mag_u = 0 - p_mag_u
	}
	ord := fp_plane_side_mag_order(z_mag, p_mag_u)
	if z < 0.0 {
		return -ord
	}
	return ord
}

// `fm1_slow_span_count` (private in `fused_m1.odin`).
@(private = "file")
fp_slow_span_count :: proc(
	lz: []i64,
	layer_n: u64,
	az: f64,
	bz: f64,
	cz: f64,
	min_s: f64,
	max_s: f64,
	diff: []u64,
) {
	if (max_s - min_s) <= 1.0 {
		pkey := i64(round_half_away(min_s))
		pkey_hi := i64(round_half_away(max_s))
		if pkey == pkey_hi {
			li2 := fp_lower_bound_i64(lz, pkey)
			if li2 < layer_n && lz[li2] == pkey {
				diff[li2] = diff[li2] + 1
				diff[li2 + 1] = diff[li2 + 1] - 1
			}
			return
		}
	}
	min_k := i64(math.floor(min_s))
	max_k := i64(math.ceil(max_s))
	fl := fp_lower_bound_i64(lz, min_k)
	el := fp_lower_bound_i64(lz, max_k)
	if el < layer_n && lz[el] == max_k && max_s == f64(max_k) {
		max_z2 := math.max(az, math.max(bz, cz))
		if fp_plane_side_exact(max_z2, max_k) == 1 {
			el = el + 1
		}
	}
	if el > fl {
		diff[fl] = diff[fl] + 1
		diff[el] = diff[el] - 1
	}
}

// `fm1_edge_tag` (private in `fused_m1.odin`).
@(private = "file")
fp_edge_tag :: #force_inline proc(a: u8, b: u8) -> u8 {
	lo := a
	hi := b
	if b < a {
		lo = b
		hi = a
	}
	if lo == 0 && hi == 1 {
		return 1
	}
	if lo == 1 && hi == 2 {
		return 2
	}
	return 3
}

// `fm1_fnv_seg_id` (private in `fused_m1.odin`).
@(private = "file")
fp_fnv_seg_id :: proc(prefix: u64, tid: u64, lid: u64) -> u64 {
	p := FNV_PRIME
	x := prefix
	if tid < 16_777_216 {
		x = (x ~ (tid & 0xff)) * p
		x = (x ~ ((tid >> 8) & 0xff)) * p
		x = (x ~ ((tid >> 16) & 0xff)) * p
		x = x * FM1_FNV_P5
	} else {
		x = (x ~ (tid & 0xff)) * p
		x = (x ~ ((tid >> 8) & 0xff)) * p
		x = (x ~ ((tid >> 16) & 0xff)) * p
		x = (x ~ ((tid >> 24) & 0xff)) * p
		x = (x ~ ((tid >> 32) & 0xff)) * p
		x = (x ~ ((tid >> 40) & 0xff)) * p
		x = (x ~ ((tid >> 48) & 0xff)) * p
		x = (x ~ ((tid >> 56) & 0xff)) * p
	}
	x = (x ~ 6) * p
	x = (x ~ (lid & 0xff)) * p
	x = (x ~ ((lid >> 8) & 0xff)) * p
	x = (x ~ ((lid >> 16) & 0xff)) * p
	x = (x ~ ((lid >> 24) & 0xff)) * p
	x = (x ~ ((lid >> 32) & 0xff)) * p
	x = (x ~ ((lid >> 40) & 0xff)) * p
	x = (x ~ ((lid >> 48) & 0xff)) * p
	x = (x ~ ((lid >> 56) & 0xff)) * p
	if x == 0 {
		return 1
	}
	return x
}

// 4-way independent FNV-1a with P5 zero-byte folding for tid < 2^24 (bit-exact).
// `fm1_fnv_seg_id4` (private in `fused_m1.odin`).
@(private = "file")
fp_fnv_seg_id4 :: proc(prefix: u64, t0: u64, t1: u64, t2: u64, t3: u64, lid: u64) -> (u64, u64, u64, u64) {
	p := FNV_PRIME
	x0 := prefix
	x1 := prefix
	x2 := prefix
	x3 := prefix
	x0 = (x0 ~ (t0 & 0xff)) * p
	x1 = (x1 ~ (t1 & 0xff)) * p
	x2 = (x2 ~ (t2 & 0xff)) * p
	x3 = (x3 ~ (t3 & 0xff)) * p
	x0 = (x0 ~ ((t0 >> 8) & 0xff)) * p
	x1 = (x1 ~ ((t1 >> 8) & 0xff)) * p
	x2 = (x2 ~ ((t2 >> 8) & 0xff)) * p
	x3 = (x3 ~ ((t3 >> 8) & 0xff)) * p
	x0 = (x0 ~ ((t0 >> 16) & 0xff)) * p
	x1 = (x1 ~ ((t1 >> 16) & 0xff)) * p
	x2 = (x2 ~ ((t2 >> 16) & 0xff)) * p
	x3 = (x3 ~ ((t3 >> 16) & 0xff)) * p
	if (t0 | t1 | t2 | t3) < 16_777_216 {
		x0 = x0 * FM1_FNV_P5
		x1 = x1 * FM1_FNV_P5
		x2 = x2 * FM1_FNV_P5
		x3 = x3 * FM1_FNV_P5
	} else {
		x0 = (x0 ~ ((t0 >> 24) & 0xff)) * p
		x1 = (x1 ~ ((t1 >> 24) & 0xff)) * p
		x2 = (x2 ~ ((t2 >> 24) & 0xff)) * p
		x3 = (x3 ~ ((t3 >> 24) & 0xff)) * p
		x0 = (x0 ~ ((t0 >> 32) & 0xff)) * p
		x1 = (x1 ~ ((t1 >> 32) & 0xff)) * p
		x2 = (x2 ~ ((t2 >> 32) & 0xff)) * p
		x3 = (x3 ~ ((t3 >> 32) & 0xff)) * p
		x0 = (x0 ~ ((t0 >> 40) & 0xff)) * p
		x1 = (x1 ~ ((t1 >> 40) & 0xff)) * p
		x2 = (x2 ~ ((t2 >> 40) & 0xff)) * p
		x3 = (x3 ~ ((t3 >> 40) & 0xff)) * p
		x0 = (x0 ~ ((t0 >> 48) & 0xff)) * p
		x1 = (x1 ~ ((t1 >> 48) & 0xff)) * p
		x2 = (x2 ~ ((t2 >> 48) & 0xff)) * p
		x3 = (x3 ~ ((t3 >> 48) & 0xff)) * p
		x0 = (x0 ~ ((t0 >> 56) & 0xff)) * p
		x1 = (x1 ~ ((t1 >> 56) & 0xff)) * p
		x2 = (x2 ~ ((t2 >> 56) & 0xff)) * p
		x3 = (x3 ~ ((t3 >> 56) & 0xff)) * p
	}
	x0 = (x0 ~ 6) * p
	x1 = (x1 ~ 6) * p
	x2 = (x2 ~ 6) * p
	x3 = (x3 ~ 6) * p
	l0 := lid & 0xff
	l1 := (lid >> 8) & 0xff
	l2 := (lid >> 16) & 0xff
	l3 := (lid >> 24) & 0xff
	l4 := (lid >> 32) & 0xff
	l5 := (lid >> 40) & 0xff
	l6 := (lid >> 48) & 0xff
	l7 := (lid >> 56) & 0xff
	x0 = (x0 ~ l0) * p
	x1 = (x1 ~ l0) * p
	x2 = (x2 ~ l0) * p
	x3 = (x3 ~ l0) * p
	x0 = (x0 ~ l1) * p
	x1 = (x1 ~ l1) * p
	x2 = (x2 ~ l1) * p
	x3 = (x3 ~ l1) * p
	x0 = (x0 ~ l2) * p
	x1 = (x1 ~ l2) * p
	x2 = (x2 ~ l2) * p
	x3 = (x3 ~ l2) * p
	x0 = (x0 ~ l3) * p
	x1 = (x1 ~ l3) * p
	x2 = (x2 ~ l3) * p
	x3 = (x3 ~ l3) * p
	x0 = (x0 ~ l4) * p
	x1 = (x1 ~ l4) * p
	x2 = (x2 ~ l4) * p
	x3 = (x3 ~ l4) * p
	x0 = (x0 ~ l5) * p
	x1 = (x1 ~ l5) * p
	x2 = (x2 ~ l5) * p
	x3 = (x3 ~ l5) * p
	x0 = (x0 ~ l6) * p
	x1 = (x1 ~ l6) * p
	x2 = (x2 ~ l6) * p
	x3 = (x3 ~ l6) * p
	x0 = (x0 ~ l7) * p
	x1 = (x1 ~ l7) * p
	x2 = (x2 ~ l7) * p
	x3 = (x3 ~ l7) * p
	r0 := x0
	if r0 == 0 { r0 = 1 }
	r1 := x1
	if r1 == 0 { r1 = 1 }
	r2 := x2
	if r2 == 0 { r2 = 1 }
	r3 := x3
	if r3 == 0 { r3 = 1 }
	return r0, r1, r2, r3
}

// `fm1_emit_fast_seg` (private in `fused_m1.odin`); the `Large_Seg` push is
// replaced by a `has_large` bail-out, because any large segment reverts to `1T`.
@(private = "file")
fp_emit_fast_seg :: #force_inline proc(
	a0x: f64, a0y: f64, a0z: f64, a1x: f64, a1y: f64, a1z: f64, ea_in: u8,
	b0x: f64, b0y: f64, b0z: f64, b1x: f64, b1y: f64, b1z: f64, eb_in: u8,
	lz_f: f64, li: u64, ti_u32: u32,
	cur: []u64, hot: []Hot_Seg, err: []Seg_Err,
	collapsed_total: u64, deg_total: u64, raw_segs: u64, max_err: f64,
) -> (u64, u64, u64, f64, bool) {
	a0d := intrinsics.fused_mul_add(a0z, 1000.0, -lz_f)
	b0d := intrinsics.fused_mul_add(b0z, 1000.0, -lz_f)
	a1d := intrinsics.fused_mul_add(a1z, 1000.0, -lz_f)
	b1d := intrinsics.fused_mul_add(b1z, 1000.0, -lz_f)

	bel_a := math.abs(a0d)
	abv_a := math.abs(a1d)
	bel_b := math.abs(b0d)
	abv_b := math.abs(b1d)
	ta := math.min(bel_a, abv_a) / (bel_a + abv_a)
	tb := math.min(bel_b, abv_b) / (bel_b + abv_b)

	flip_a := abv_a < bel_a || (abv_a == bel_a && a0d > 0.0)
	flip_b := abv_b < bel_b || (abv_b == bel_b && b0d > 0.0)

	nax := a0x
	nay := a0y
	fax := a1x
	fay := a1y
	if flip_a {
		nax = a1x
		nay = a1y
		fax = a0x
		fay = a0y
	}
	nbx := b0x
	nby := b0y
	fbx := b1x
	fby := b1y
	if flip_b {
		nbx = b1x
		nby = b1y
		fbx = b0x
		fby = b0y
	}

	fx0 := (nax + ta * (fax - nax)) + 0.0
	fy0 := (nay + ta * (fay - nay)) + 0.0
	fx1 := (nbx + tb * (fbx - nbx)) + 0.0
	fy1 := (nby + tb * (fby - nby)) + 0.0

	ea_f := ea_in
	eb_f := eb_in
	if fx1 < fx0 || (fx1 == fx0 && fy1 < fy0) {
		tfx := fx0
		tfy := fy0
		tfe := ea_f
		fx0 = fx1
		fy0 = fy1
		ea_f = eb_f
		fx1 = tfx
		fy1 = tfy
		eb_f = tfe
	}
	if fx0 == fx1 && fy0 == fy1 {
		return collapsed_total, deg_total + 1, raw_segs, max_err, false
	}

	x0_um := fx0 * 1000.0
	y0_um := fy0 * 1000.0
	x1_um := fx1 * 1000.0
	y1_um := fy1 * 1000.0
	round_magic: f64 = 6755399441055744.0
	half_lim: f64 = 0.499999
	neg_lim: f64 = -0.499999
	rx0 := (x0_um + round_magic) - round_magic
	ry0 := (y0_um + round_magic) - round_magic
	rx1 := (x1_um + round_magic) - round_magic
	ry1 := (y1_um + round_magic) - round_magic
	ex0 := rx0 - x0_um
	ey0 := ry0 - y0_um
	ex1 := rx1 - x1_um
	ey1 := ry1 - y1_um
	if !(ex0 >= neg_lim && ex0 <= half_lim && ey0 >= neg_lim && ey0 <= half_lim &&
	     ex1 >= neg_lim && ex1 <= half_lim && ey1 >= neg_lim && ey1 <= half_lim) {
		rx0 = round_half_away(x0_um)
		ry0 = round_half_away(y0_um)
		rx1 = round_half_away(x1_um)
		ry1 = round_half_away(y1_um)
		ex0 = rx0 - x0_um
		ey0 = ry0 - y0_um
		ex1 = rx1 - x1_um
		ey1 = ry1 - y1_um
	}
	sx0 := i64(rx0)
	sy0 := i64(ry0)
	sx1 := i64(rx1)
	sy1 := i64(ry1)
	if sx1 < sx0 || (sx1 == sx0 && sy1 < sy0) {
		tx := sx0
		ty := sy0
		sx0 = sx1
		sy0 = sy1
		sx1 = tx
		sy1 = ty
		te := ea_f
		ea_f = eb_f
		eb_f = te
		tex := ex0
		ex0 = ex1
		ex1 = tex
		tey := ey0
		ey0 = ey1
		ey1 = tey
	}
	em := math.max(math.max(math.abs(ex0), math.abs(ey0)), math.max(math.abs(ex1), math.abs(ey1)))
	new_max_err := max_err
	if em > max_err {
		new_max_err = em
	}
	if sx0 == sx1 && sy0 == sy1 {
		return collapsed_total + 1, deg_total, raw_segs + 1, new_max_err, false
	}
	dx_i := sx1 - sx0
	dy_i := sy1 - sy0
	dst := cur[li]
	if !(dx_i >= FM1_I32_MIN_I64 && dx_i <= FM1_I32_MAX_I64 && dy_i >= FM1_I32_MIN_I64 && dy_i <= FM1_I32_MAX_I64) {
		return collapsed_total, deg_total, raw_segs, max_err, true
	}
	hot[dst] = Hot_Seg {
		x0      = sx0,
		y0      = sy0,
		dx      = i32(dx_i),
		dy      = i32(dy_i),
		tri_idx = ti_u32,
		edge_a  = ea_f,
		edge_b  = eb_f,
		flags   = 0,
	}
	err[dst] = Seg_Err{ex0 = ex0, ey0 = ey0, ex1 = ex1, ey1 = ey1}
	cur[li] = dst + 1
	return collapsed_total, deg_total, raw_segs + 1, new_max_err, false
}

// ---------------------------------------------------------------------------
// Phase 1: per-chunk span counting (`fp_p1_range`).
// ---------------------------------------------------------------------------

@(private = "file")
fp_p1_range :: proc(
	vz_v: []f64,
	ta_v, tb_v, tc_v: []u32,
	lz_v: []i64,
	v_n: u64,
	tri_lo: u64,
	tri_hi: u64,
	layer_n: u64,
	step: i64,
	inv_step: f64,
	z0_f: f64,
	z1_l: i64,
	z1_f: f64,
	z_last_f: f64,
	step_f: f64,
	seq_mesh: bool,
	ts_mut: []u32,
	diff_mut: []u64,
) -> i32 {
	n := tri_hi - tri_lo
	if u64(len(diff_mut)) < layer_n + 1 || u64(len(ts_mut)) < n {
		return -1
	}
	for lk in 0 ..< layer_n + 1 {
		diff_mut[lk] = 0
	}
	for off in 0 ..< n {
		az := f64(0.0)
		bz := f64(0.0)
		cz := f64(0.0)
		if seq_mesh {
			ia := (tri_lo + off) * 3
			az = vz_v[ia]
			bz = vz_v[ia + 1]
			cz = vz_v[ia + 2]
		} else {
			ti := tri_lo + off
			ia := u64(ta_v[ti])
			ib := u64(tb_v[ti])
			ic := u64(tc_v[ti])
			if ia >= v_n || ib >= v_n || ic >= v_n {
				return -2
			}
			az = vz_v[ia]
			bz = vz_v[ib]
			cz = vz_v[ic]
		}
		sz0 := az * 1000.0
		sz1 := bz * 1000.0
		sz2 := cz * 1000.0
		if !(sz0 >= -1_000_000_000_000.0 && sz0 <= 1_000_000_000_000.0 &&
		     sz1 >= -1_000_000_000_000.0 && sz1 <= 1_000_000_000_000.0 &&
		     sz2 >= -1_000_000_000_000.0 && sz2 <= 1_000_000_000_000.0) {
			return -6
		}
		min_s := sz0
		if sz1 < min_s {
			min_s = sz1
		}
		if sz2 < min_s {
			min_s = sz2
		}
		max_s := sz0
		if sz1 > max_s {
			max_s = sz1
		}
		if sz2 > max_s {
			max_s = sz2
		}
		if max_s < z0_f - 1.0 || min_s > z_last_f + 1.0 {
			ts_mut[off] = 0
			continue
		}
		done := false
		if step > 0 && min_s >= z1_f + 1.0 && max_s <= z_last_f - 1.0 {
			q_min := i64((min_s - z1_f) * inv_step)
			lo_min := f64(z1_l + q_min * step)
			if min_s >= lo_min + 1.0 && min_s <= lo_min + step_f - 1.0 {
				q_max := i64((max_s - z1_f) * inv_step)
				lo_max := f64(z1_l + q_max * step)
				if max_s >= lo_max + 1.0 && max_s <= lo_max + step_f - 1.0 {
					if q_min == q_max {
						ts_mut[off] = 0
						done = true
					} else if q_min >= -2 && q_max >= -2 {
						fl_r := u64(2 + q_min)
						el_r := u64(2 + q_max)
						if fl_r < layer_n && el_r <= layer_n && el_r > fl_r {
							cnt := el_r - fl_r
							if fl_r < 0x10_0000 && cnt < 0x0fff {
								ts_mut[off] = u32((fl_r << 12) | cnt)
							} else {
								ts_mut[off] = 0xffff_ffff
							}
							diff_mut[fl_r] = diff_mut[fl_r] + 1
							diff_mut[el_r] = diff_mut[el_r] - 1
							done = true
						}
					}
				}
			}
		}
		if done {
			continue
		}
		ts_mut[off] = 0xffff_fffe
		fp_slow_span_count(lz_v, layer_n, az, bz, cz, min_s, max_s, diff_mut)
	}
	return 0
}

// ---------------------------------------------------------------------------
// Phase 2: per-chunk slicing (`fp_p2_range`).
// ---------------------------------------------------------------------------

@(private = "file")
fp_p2_range :: proc(
	vx_v, vy_v, vz_v: []f64,
	ta_v, tb_v, tc_v: []u32,
	lz_v: []i64,
	ts_v: []u32,
	tri_lo: u64,
	tri_hi: u64,
	layer_n: u64,
	step: i64,
	inv_step: f64,
	z1_l: i64,
	z1_f: f64,
	z_last_f: f64,
	step_f: f64,
	seq_mesh: bool,
	xy_safe: bool,
	cur_mut: []u64,
	hot_mut: []Hot_Seg,
	err_mut: []Seg_Err,
) -> (i32, u64, u64, u64, u64, u64, u64, bool, f64) {
	n := tri_hi - tri_lo
	fc_u := transmute(f64)FUSED_U_BITS
	fc_margin := (6.0 * 2.0 * 1_000_000_000_000.0) * fc_u
	fc_f64_min := transmute(f64)FUSED_MIN_NORMAL
	fc_area_k := 8.0 * fc_u

	raw_segs := u64(0)
	planar_total := u64(0)
	tan_total := u64(0)
	deg_total := u64(0)
	exact_total := u64(0)
	collapsed_total := u64(0)
	max_err := f64(0.0)
	if u64(len(ts_v)) < n || u64(len(lz_v)) < layer_n || u64(len(cur_mut)) < layer_n {
		return -1, 0, 0, 0, 0, 0, 0, false, 0.0
	}

	for off in 0 ..< n {
		packed := ts_v[off]
		if packed == 0 {
			continue
		}
		ti := tri_lo + off
		ia := u64(0)
		ib := u64(0)
		ic := u64(0)
		if seq_mesh {
			ia = ti * 3
			ib = ia + 1
			ic = ia + 2
		} else {
			ia = u64(ta_v[ti])
			ib = u64(tb_v[ti])
			ic = u64(tc_v[ti])
		}
		z0 := vz_v[ia]
		z1 := vz_v[ib]
		z2 := vz_v[ic]
		x0 := vx_v[ia]
		x1 := vx_v[ib]
		x2 := vx_v[ic]
		y0 := vy_v[ia]
		y1 := vy_v[ib]
		y2 := vy_v[ic]
		ti_u32 := u32(ti)

		abx_f := x1 - x0
		aby_f := y1 - y0
		acx_f := x2 - x0
		acy_f := y2 - y0
		lxy_f := abx_f * acy_f
		rxy_f := aby_f * acx_f
		bxy := fc_area_k * (math.abs(lxy_f) + math.abs(rxy_f))
		dxy := math.abs(lxy_f - rxy_f)
		tri_has_area := dxy > fc_f64_min && dxy > bxy
		if !tri_has_area {
			abz_f := z1 - z0
			acz_f := z2 - z0
			lyz_f := aby_f * acz_f
			ryz_f := abz_f * acy_f
			lzx_f := abz_f * acx_f
			rzx_f := abx_f * acz_f
			dyz := math.abs(lyz_f - ryz_f)
			byz := fc_area_k * (math.abs(lyz_f) + math.abs(ryz_f))
			dzx := math.abs(lzx_f - rzx_f)
			bzx := fc_area_k * (math.abs(lzx_f) + math.abs(rzx_f))
			tri_has_area = (dyz > fc_f64_min && dyz > byz) || (dzx > fc_f64_min && dzx > bzx)
		}

		fl := u64(0)
		el := u64(0)
		if packed < 0xffff_fffe {
			fl = u64(packed >> 12)
			el = fl + u64(packed & 0x0fff)
			if tri_has_area && xy_safe && step > 0 {
				lx := x0
				ly := y0
				lz_p := z0
				li_id := u8(0)
				mx := x1
				my := y1
				mz_p := z1
				mi_id := u8(1)
				hx := x2
				hy := y2
				hz_p := z2
				hi_id := u8(2)
				if mz_p < lz_p {
					tx := lx
					ty := ly
					tz := lz_p
					td := li_id
					lx = mx
					ly = my
					lz_p = mz_p
					li_id = mi_id
					mx = tx
					my = ty
					mz_p = tz
					mi_id = td
				}
				if hz_p < mz_p {
					tx := mx
					ty := my
					tz := mz_p
					td := mi_id
					mx = hx
					my = hy
					mz_p = hz_p
					mi_id = hi_id
					hx = tx
					hy = ty
					hz_p = tz
					hi_id = td
					if mz_p < lz_p {
						tx2 := lx
						ty2 := ly
						tz2 := lz_p
						td2 := li_id
						lx = mx
						ly = my
						lz_p = mz_p
						li_id = mi_id
						mx = tx2
						my = ty2
						mz_p = tz2
						mi_id = td2
					}
				}
				sz_mid := mz_p * 1000.0
				mid_safe := false
				split := fl
				if sz_mid >= z1_f + 1.0 && sz_mid <= z_last_f - 1.0 {
					q_mid := i64((sz_mid - z1_f) * inv_step)
					lo_mid := f64(z1_l + q_mid * step)
					if sz_mid >= lo_mid + 1.0 && sz_mid <= lo_mid + step_f - 1.0 {
						mid_safe = true
						sp := u64(2 + q_mid)
						if sp < fl {
							split = fl
						} else if sp > el {
							split = el
						} else {
							split = sp
						}
					}
				} else if sz_mid < f64(lz_v[fl]) - 1.0 {
					mid_safe = true
					split = fl
				} else if sz_mid > f64(lz_v[el - 1]) + 1.0 {
					mid_safe = true
					split = el
				}
				if mid_safe {
					e_lh := fp_edge_tag(li_id, hi_id)
					if split > fl {
						e_lm := fp_edge_tag(li_id, mi_id)
						for li in fl ..< split {
							lz_f := f64(lz_v[li])
							r0, r1, r2, r3, lg := fp_emit_fast_seg(
								lx, ly, lz_p, mx, my, mz_p, e_lm,
								lx, ly, lz_p, hx, hy, hz_p, e_lh,
								lz_f, li, ti_u32,
								cur_mut, hot_mut, err_mut,
								collapsed_total, deg_total, raw_segs, max_err,
							)
							collapsed_total = r0
							deg_total = r1
							raw_segs = r2
							max_err = r3
							if lg {
								return 0, 0, 0, 0, 0, 0, 0, true, 0.0
							}
						}
					}
					if el > split {
						e_mh := fp_edge_tag(mi_id, hi_id)
						for li in split ..< el {
							lz_f := f64(lz_v[li])
							r0, r1, r2, r3, lg := fp_emit_fast_seg(
								mx, my, mz_p, hx, hy, hz_p, e_mh,
								lx, ly, lz_p, hx, hy, hz_p, e_lh,
								lz_f, li, ti_u32,
								cur_mut, hot_mut, err_mut,
								collapsed_total, deg_total, raw_segs, max_err,
							)
							collapsed_total = r0
							deg_total = r1
							raw_segs = r2
							max_err = r3
							if lg {
								return 0, 0, 0, 0, 0, 0, 0, true, 0.0
							}
						}
					}
					continue
				}
			}
		} else {
			sd0, sd1, sd2, sd3 := fm1_slow_span_decode(lz_v, layer_n, packed, x0, x1, x2, y0, y1, y2, z0, z1, z2)
			if sd2 == 1 {
				deg_total = deg_total + 1
				continue
			}
			if sd2 == 2 {
				exact_total = exact_total + sd3
				planar_total = planar_total + 1
				continue
			}
			fl = sd0
			el = sd1
		}

		for li in fl ..< el {
			lz := lz_v[li]
			lz_f := f64(lz)
			d0 := intrinsics.fused_mul_add(z0, 1000.0, -lz_f)
			d1 := intrinsics.fused_mul_add(z1, 1000.0, -lz_f)
			d2 := intrinsics.fused_mul_add(z2, 1000.0, -lz_f)
			fx0 := f64(0.0)
			fy0 := f64(0.0)
			fx1 := f64(0.0)
			fy1 := f64(0.0)
			ea_f := u8(0)
			eb_f := u8(0)
			emit := false
			if tri_has_area && math.abs(d0) > fc_margin && math.abs(d1) > fc_margin && math.abs(d2) > fc_margin {
				mask_f := u32(0)
				if d0 > 0.0 {
					mask_f = mask_f | 1
				}
				if d1 > 0.0 {
					mask_f = mask_f | 2
				}
				if d2 > 0.0 {
					mask_f = mask_f | 4
				}
				if mask_f == 0 || mask_f == 7 {
					continue
				}
				ea_f = 1
				eb_f = 3
				a0x := x0
				a0y := y0
				a0d := d0
				a1x := x1
				a1y := y1
				a1d := d1
				b0x := x2
				b0y := y2
				b0d := d2
				b1x := x0
				b1y := y0
				b1d := d0
				if mask_f == 2 || mask_f == 5 {
					ea_f = 1
					eb_f = 2
					b0x = x1
					b0y = y1
					b0d = d1
					b1x = x2
					b1y = y2
					b1d = d2
				} else if mask_f == 3 || mask_f == 4 {
					ea_f = 2
					eb_f = 3
					a0x = x1
					a0y = y1
					a0d = d1
					a1x = x2
					a1y = y2
					a1d = d2
				}
				bel_a := math.abs(a0d)
				abv_a := math.abs(a1d)
				ta_f := math.min(bel_a, abv_a) / (bel_a + abv_a)
				if abv_a < bel_a || (abv_a == bel_a && a0d > 0.0) {
					fx0 = (a1x + ta_f * (a0x - a1x)) + 0.0
					fy0 = (a1y + ta_f * (a0y - a1y)) + 0.0
				} else {
					fx0 = (a0x + ta_f * (a1x - a0x)) + 0.0
					fy0 = (a0y + ta_f * (a1y - a0y)) + 0.0
				}
				bel_b := math.abs(b0d)
				abv_b := math.abs(b1d)
				tb_f := math.min(bel_b, abv_b) / (bel_b + abv_b)
				if abv_b < bel_b || (abv_b == bel_b && b0d > 0.0) {
					fx1 = (b1x + tb_f * (b0x - b1x)) + 0.0
					fy1 = (b1y + tb_f * (b0y - b1y)) + 0.0
				} else {
					fx1 = (b0x + tb_f * (b1x - b0x)) + 0.0
					fy1 = (b0y + tb_f * (b1y - b0y)) + 0.0
				}
				if fx1 < fx0 || (fx1 == fx0 && fy1 < fy0) {
					tfx := fx0
					tfy := fy0
					tfe := ea_f
					fx0 = fx1
					fy0 = fy1
					ea_f = eb_f
					fx1 = tfx
					fy1 = tfy
					eb_f = tfe
				}
				if fx0 == fx1 && fy0 == fy1 {
					deg_total = deg_total + 1
					continue
				}
				emit = true
			} else {
				si0, si1, si2, si3, si4, si5, si6, si7 := fm1_slow_intersect(x0, x1, x2, y0, y1, y2, z0, z1, z2, lz)
				exact_total = exact_total + si7
				if si6 == 1 {
					fx0 = si0
					fy0 = si1
					fx1 = si2
					fy1 = si3
					ea_f = si4
					eb_f = si5
					emit = true
				} else if si6 == 3 || si6 == 4 {
					planar_total = planar_total + 1
				} else if si6 == 2 {
					tan_total = tan_total + 1
				} else if si6 == 5 {
					deg_total = deg_total + 1
				} else if si6 >= 254 {
					return -12, 0, 0, 0, 0, 0, 0, false, 0.0
				}
			}
			if !emit {
				continue
			}
			raw_segs = raw_segs + 1
			x0_um := fx0 * 1000.0
			y0_um := fy0 * 1000.0
			x1_um := fx1 * 1000.0
			y1_um := fy1 * 1000.0
			if !xy_safe &&
			   !(math.abs(x0_um) <= 1_000_000_000_000.0 &&
			     math.abs(y0_um) <= 1_000_000_000_000.0 &&
			     math.abs(x1_um) <= 1_000_000_000_000.0 &&
			     math.abs(y1_um) <= 1_000_000_000_000.0) {
				return -20, 0, 0, 0, 0, 0, 0, false, 0.0
			}
			sx0 := i64(round_half_away(x0_um))
			sy0 := i64(round_half_away(y0_um))
			sx1 := i64(round_half_away(x1_um))
			sy1 := i64(round_half_away(y1_um))
			ex0 := f64(sx0) - x0_um
			ey0 := f64(sy0) - y0_um
			ex1 := f64(sx1) - x1_um
			ey1 := f64(sy1) - y1_um
			if sx1 < sx0 || (sx1 == sx0 && sy1 < sy0) {
				tx := sx0
				ty := sy0
				sx0 = sx1
				sy0 = sy1
				sx1 = tx
				sy1 = ty
				te := ea_f
				ea_f = eb_f
				eb_f = te
				tex := ex0
				ex0 = ex1
				ex1 = tex
				tey := ey0
				ey0 = ey1
				ey1 = tey
			}
			em := math.max(math.max(math.abs(ex0), math.abs(ey0)), math.max(math.abs(ex1), math.abs(ey1)))
			if em > max_err {
				max_err = em
			}
			if sx0 == sx1 && sy0 == sy1 {
				collapsed_total = collapsed_total + 1
				continue
			}
			dx_i := sx1 - sx0
			dy_i := sy1 - sy0
			if dx_i >= FM1_I32_MIN_I64 && dx_i <= FM1_I32_MAX_I64 && dy_i >= FM1_I32_MIN_I64 && dy_i <= FM1_I32_MAX_I64 {
				dst := cur_mut[li]
				hot_mut[dst] = Hot_Seg {
					x0      = sx0,
					y0      = sy0,
					dx      = i32(dx_i),
					dy      = i32(dy_i),
					tri_idx = ti_u32,
					edge_a  = ea_f,
					edge_b  = eb_f,
					flags   = 0,
				}
				err_mut[dst] = Seg_Err{ex0 = ex0, ey0 = ey0, ex1 = ex1, ey1 = ey1}
				cur_mut[li] = dst + 1
			} else {
				return 0, 0, 0, 0, 0, 0, 0, true, 0.0
			}
		}
	}
	return 0, raw_segs, planar_total, tan_total, deg_total, exact_total, collapsed_total, false, max_err
}

// ---------------------------------------------------------------------------
// Segment ordering + emission of the 14 SoA arrays for one layer.
//
// `fm1_sort_pack` + `fm1_emit_layer_a`/`_b`/`_fallback` order segments by
// ascending `(x0, y0, x1, y1, tri_id, edge_a, edge_b, seg_id)` - a total order -
// by `(xk, yk)` then the same tail order when the 40-bit pack window fits (a
// monotone re-encoding of `(x0, y0)`), so one comparator driven index sort
// reproduces the exact same permutation in both cases.
// ---------------------------------------------------------------------------

@(private = "file")
fp_seg_less :: proc(
	hot: []Hot_Seg,
	tids: []u64,
	seq_tids: bool,
	fnv_prefix_1: u64,
	lid: u64,
	ia: u32,
	ib: u32,
) -> bool {
	a := hot[u64(ia)]
	b := hot[u64(ib)]
	if a.x0 != b.x0 {
		return a.x0 < b.x0
	}
	if a.y0 != b.y0 {
		return a.y0 < b.y0
	}
	ax1 := a.x0 + i64(a.dx)
	bx1 := b.x0 + i64(b.dx)
	if ax1 != bx1 {
		return ax1 < bx1
	}
	ay1 := a.y0 + i64(a.dy)
	by1 := b.y0 + i64(b.dy)
	if ay1 != by1 {
		return ay1 < by1
	}
	atid := seq_tids ? u64(a.tri_idx) + 1 : tids[u64(a.tri_idx)]
	btid := seq_tids ? u64(b.tri_idx) + 1 : tids[u64(b.tri_idx)]
	if atid != btid {
		return atid < btid
	}
	if a.edge_a != b.edge_a {
		return a.edge_a < b.edge_a
	}
	if a.edge_b != b.edge_b {
		return a.edge_b < b.edge_b
	}
	asid := fp_fnv_seg_id(fnv_prefix_1, atid, lid)
	bsid := fp_fnv_seg_id(fnv_prefix_1, btid, lid)
	return asid < bsid
}

// Cold fallback only: O(N log N) merge sort used when the layer's
// `(x_span, y_span, cnt)` exceeds the 40-bit pack window (`FUSED_PACK_*`), in
// which case `fp_sort_pack` cannot be used. The hot path is `fp_sort_pack`.
@(private = "file")
fp_sort_idx :: proc(
	ord: []u32,
	tmp: []u32,
	hot: []Hot_Seg,
	tids: []u64,
	seq_tids: bool,
	fnv_prefix_1: u64,
	lid: u64,
	n: u64,
) {
	for i in 0 ..< n {
		ord[i] = u32(i)
	}
	width := u64(1)
	for width < n {
		lo := u64(0)
		for lo < n {
			mid := lo + width
			if mid > n {
				mid = n
			}
			hi := mid + width
			if hi > n {
				hi = n
			}
			i := lo
			j := mid
			k := lo
			for i < mid && j < hi {
				if fp_seg_less(hot, tids, seq_tids, fnv_prefix_1, lid, ord[j], ord[i]) {
					tmp[k] = ord[j]
					j += 1
				} else {
					tmp[k] = ord[i]
					i += 1
				}
				k += 1
			}
			for i < mid {
				tmp[k] = ord[i]
				i += 1
				k += 1
			}
			for j < hi {
				tmp[k] = ord[j]
				j += 1
				k += 1
			}
			lo = hi
		}
		copy(ord[:n], tmp[:n])
		width *= 2
	}
}

// ---------------------------------------------------------------------------
// O(N) pack sort (`FUSED_PACK_*` window) - exact port of `fm1_sort_pack`,
// `fm1_sort_pack_range` and `fm1_pack_less` from `fused_m1.odin` (which are
// `@(private="file")` there). The `large` argument is dropped because a chunk
// only reaches this path after the Phase 1+2 `has_large` bail-out, so every
// `Hot_Seg.flags` is 0. The 40-bit pack key `(xk<<44)|(yk<<24)|k` is a monotone
// re-encoding of `(x0, y0)`, so ordering by `(key >> 24)` then by the full
// `fp_seg_less` tail reproduces the exact same total order as `fp_sort_idx`.
// ---------------------------------------------------------------------------

FUSED_PACK_SPAN :: u64(1_048_575)
FUSED_PACK_MAX_N :: u64(16_777_215)

@(private = "file")
fp_pack_less :: proc(
	segs: []Hot_Seg,
	tids: []u64,
	seq_tids: bool,
	fnv_prefix_1: u64,
	lid: u64,
	ka: u64,
	kb: u64,
) -> bool {
	xya := ka >> 24
	xyb := kb >> 24
	if xya != xyb {
		return xya < xyb
	}
	return fp_seg_less(
		segs, tids, seq_tids, fnv_prefix_1, lid,
		u32(ka & 0x00ff_ffff), u32(kb & 0x00ff_ffff),
	)
}

@(private = "file")
fp_sort_pack_range :: proc(
	keys: []u64,
	segs: []Hot_Seg,
	tids: []u64,
	seq_tids: bool,
	fnv_prefix_1: u64,
	lid: u64,
	lo_in: u64,
	hi_in: u64,
) {
	st_lo: [32]u64
	st_hi: [32]u64
	sp: u64 = 1
	st_lo[0] = lo_in
	st_hi[0] = hi_in
	for sp > 0 {
		sp = sp - 1
		lo := st_lo[sp]
		hi := st_hi[sp]
		for (hi - lo) > 16 {
			mid := lo + ((hi - lo) >> 1)
			last := hi - 1
			if fp_pack_less(segs, tids, seq_tids, fnv_prefix_1, lid, keys[mid], keys[lo]) {
				t := keys[mid]
				keys[mid] = keys[lo]
				keys[lo] = t
			}
			if fp_pack_less(segs, tids, seq_tids, fnv_prefix_1, lid, keys[last], keys[lo]) {
				t := keys[last]
				keys[last] = keys[lo]
				keys[lo] = t
			}
			if fp_pack_less(segs, tids, seq_tids, fnv_prefix_1, lid, keys[last], keys[mid]) {
				t := keys[last]
				keys[last] = keys[mid]
				keys[mid] = t
			}
			piv := keys[mid]
			i := lo
			j := last
			done_empty := false
			for {
				for fp_pack_less(segs, tids, seq_tids, fnv_prefix_1, lid, keys[i], piv) {
					i = i + 1
				}
				for fp_pack_less(segs, tids, seq_tids, fnv_prefix_1, lid, piv, keys[j]) {
					if j == 0 {
						break
					}
					j = j - 1
				}
				if i <= j {
					t := keys[i]
					keys[i] = keys[j]
					keys[j] = t
					i = i + 1
					if j == 0 {
						done_empty = true
						break
					}
					j = j - 1
				} else {
					break
				}
			}
			if done_empty {
				lo = i
				continue
			}
			l_lo := lo
			l_hi := j + 1
			r_lo := i
			r_hi := hi
			lsz: u64 = 0
			if l_hi > l_lo {
				lsz = l_hi - l_lo
			}
			rsz: u64 = 0
			if r_hi > r_lo {
				rsz = r_hi - r_lo
			}
			if lsz < rsz {
				if rsz > 1 {
					st_lo[sp] = r_lo
					st_hi[sp] = r_hi
					sp = sp + 1
				}
				lo = l_lo
				hi = l_hi
			} else {
				if lsz > 1 {
					st_lo[sp] = l_lo
					st_hi[sp] = l_hi
					sp = sp + 1
				}
				lo = r_lo
				hi = r_hi
			}
		}
		if hi > lo + 1 {
			for a in (lo + 1) ..< hi {
				kv := keys[a]
				b := a
				for b > lo && fp_pack_less(segs, tids, seq_tids, fnv_prefix_1, lid, kv, keys[b - 1]) {
					keys[b] = keys[b - 1]
					b = b - 1
				}
				keys[b] = kv
			}
		}
	}
}

// Returns true if the sorted order lives in `tmp`, false if in `keys`.
@(private = "file")
fp_sort_pack :: proc(
	keys: []u64,
	tmp: []u64,
	segs: []Hot_Seg,
	tids: []u64,
	seq_tids: bool,
	fnv_prefix_1: u64,
	lid: u64,
	n: u64,
	x_span: u64,
) -> bool {
	if n <= 1 {
		return false
	}
	if u64(len(keys)) < n || u64(len(tmp)) < n {
		return false
	}
	if n < 64 || x_span == 0 {
		fp_sort_pack_range(keys, segs, tids, seq_tids, fnv_prefix_1, lid, 0, n)
		return false
	}
	sig_bits := 64 - u64(bits.leading_zeros(x_span))
	if n >= 256 {
		sh: u64 = 0
		if sig_bits > 10 {
			sh = sig_bits - 10
		}
		shift := u64(44) + sh
		counts: [1024]u32
		cur: [1024]u32
		for i in 0 ..< n {
			bc := (keys[i] >> shift) & 0x3ff
			counts[bc] = counts[bc] + 1
		}
		run: u32 = 0
		for b in 0 ..< 1024 {
			cur[b] = run
			run = run + counts[b]
		}
		for i in 0 ..< n {
			kv := keys[i]
			bc := (kv >> shift) & 0x3ff
			d := cur[bc]
			tmp[u64(d)] = kv
			cur[bc] = d + 1
		}
		bs: u64 = 0
		for b in 0 ..< 1024 {
			c := u64(counts[b])
			if c > 1 {
				if c <= 16 {
					for a in (bs + 1) ..< (bs + c) {
						kv := tmp[a]
						j := a
						for j > bs && fp_pack_less(segs, tids, seq_tids, fnv_prefix_1, lid, kv, tmp[j - 1]) {
							tmp[j] = tmp[j - 1]
							j = j - 1
						}
						tmp[j] = kv
					}
				} else {
					fp_sort_pack_range(tmp, segs, tids, seq_tids, fnv_prefix_1, lid, bs, bs + c)
				}
			}
			bs = bs + c
		}
		return true
	}
	sh: u64 = 0
	if sig_bits > 8 {
		sh = sig_bits - 8
	}
	shift := u64(44) + sh
	counts: [256]u32
	cur: [256]u32
	for i in 0 ..< n {
		bc := (keys[i] >> shift) & 0xff
		counts[bc] = counts[bc] + 1
	}
	run: u32 = 0
	for b in 0 ..< 256 {
		cur[b] = run
		run = run + counts[b]
	}
	for i in 0 ..< n {
		kv := keys[i]
		bc := (kv >> shift) & 0xff
		d := cur[bc]
		tmp[u64(d)] = kv
		cur[bc] = d + 1
	}
	bs: u64 = 0
	for b in 0 ..< 256 {
		c := u64(counts[b])
		if c > 1 {
			fp_sort_pack_range(tmp, segs, tids, seq_tids, fnv_prefix_1, lid, bs, bs + c)
		}
		bs = bs + c
	}
	return true
}

@(private = "file")
fp_emit_layer :: proc(
	ord: []u32,
	hot: []Hot_Seg,
	err: []Seg_Err,
	tids: []u64,
	lid: u64,
	fnv_prefix_1: u64,
	write_off: u64,
	cnt: u64,
	li_u32: u32,
	o_l, o_t: []u32,
	o_sid, o_tid: []u64,
	o_ea, o_eb: []u8,
	o_x0, o_y0, o_x1, o_y1: []i64,
	o_ex0, o_ey0, o_ex1, o_ey1: []f64,
) -> bool {
	end_dst := write_off + cnt
	if u64(len(ord)) < cnt || u64(len(hot)) < cnt || u64(len(err)) < cnt {
		return false
	}
	if u64(len(o_l)) < end_dst || u64(len(o_t)) < end_dst ||
	   u64(len(o_sid)) < end_dst || u64(len(o_tid)) < end_dst ||
	   u64(len(o_ea)) < end_dst || u64(len(o_eb)) < end_dst ||
	   u64(len(o_x0)) < end_dst || u64(len(o_y0)) < end_dst ||
	   u64(len(o_x1)) < end_dst || u64(len(o_y1)) < end_dst ||
	   u64(len(o_ex0)) < end_dst || u64(len(o_ey0)) < end_dst ||
	   u64(len(o_ex1)) < end_dst || u64(len(o_ey1)) < end_dst {
		return false
	}
	for k in 0 ..< cnt {
		dst := write_off + k
		idx := u64(ord[k])
		sg := hot[idx]
		er := err[idx]
		if sg.flags != 0 {
			// Large segments are excluded by the Phase 1+2 `has_large` bail-out.
			return false
		}
		tid := tids[u64(sg.tri_idx)]
		o_l[dst] = li_u32
		o_ea[dst] = sg.edge_a
		o_eb[dst] = sg.edge_b
		o_t[dst] = sg.tri_idx
		o_tid[dst] = tid
		o_sid[dst] = fp_fnv_seg_id(fnv_prefix_1, tid, lid)
		o_x0[dst] = sg.x0
		o_y0[dst] = sg.y0
		o_x1[dst] = sg.x0 + i64(sg.dx)
		o_y1[dst] = sg.y0 + i64(sg.dy)
		o_ex0[dst] = er.ex0
		o_ey0[dst] = er.ey0
		o_ex1[dst] = er.ex1
		o_ey1[dst] = er.ey1
	}
	return true
}

// Fast emit for the pack-sorted order: `ord[k] & 0x00ff_ffff` is the layer-local
// segment index (monotone in `(x0, y0)`), so no index indirection reload.
@(private = "file")
fp_emit_layer_pack :: proc(
	ord: []u64,
	hot: []Hot_Seg,
	err: []Seg_Err,
	tids: []u64,
	seq_tids: bool,
	lid: u64,
	fnv_prefix_1: u64,
	write_off: u64,
	cnt: u64,
	li_u32: u32,
	o_l, o_t: []u32,
	o_sid, o_tid: []u64,
	o_ea, o_eb: []u8,
	o_x0, o_y0, o_x1, o_y1: []i64,
	o_ex0, o_ey0, o_ex1, o_ey1: []f64,
) -> bool {
	end_dst := write_off + cnt
	if u64(len(ord)) < cnt || u64(len(hot)) < cnt || u64(len(err)) < cnt {
		return false
	}
	if u64(len(o_l)) < end_dst || u64(len(o_t)) < end_dst ||
	   u64(len(o_sid)) < end_dst || u64(len(o_tid)) < end_dst ||
	   u64(len(o_ea)) < end_dst || u64(len(o_eb)) < end_dst ||
	   u64(len(o_x0)) < end_dst || u64(len(o_y0)) < end_dst ||
	   u64(len(o_x1)) < end_dst || u64(len(o_y1)) < end_dst ||
	   u64(len(o_ex0)) < end_dst || u64(len(o_ey0)) < end_dst ||
	   u64(len(o_ex1)) < end_dst || u64(len(o_ey1)) < end_dst {
		return false
	}
	if seq_tids {
		k: u64 = 0
		for k + 4 <= cnt {
			d0 := write_off + k
			g0 := ord[k] & 0x00ff_ffff
			g1 := ord[k + 1] & 0x00ff_ffff
			g2 := ord[k + 2] & 0x00ff_ffff
			g3 := ord[k + 3] & 0x00ff_ffff
			s0 := hot[g0]
			s1 := hot[g1]
			s2 := hot[g2]
			s3 := hot[g3]
			e0 := err[g0]
			e1 := err[g1]
			e2 := err[g2]
			e3 := err[g3]
			if (s0.flags | s1.flags | s2.flags | s3.flags) != 0 {
				return false
			}
			t0 := u64(s0.tri_idx) + 1
			t1 := u64(s1.tri_idx) + 1
			t2 := u64(s2.tri_idx) + 1
			t3 := u64(s3.tri_idx) + 1
			sid0, sid1, sid2, sid3 := fp_fnv_seg_id4(fnv_prefix_1, t0, t1, t2, t3, lid)
			o_l[d0] = li_u32
			o_l[d0 + 1] = li_u32
			o_l[d0 + 2] = li_u32
			o_l[d0 + 3] = li_u32
			o_ea[d0] = s0.edge_a
			o_ea[d0 + 1] = s1.edge_a
			o_ea[d0 + 2] = s2.edge_a
			o_ea[d0 + 3] = s3.edge_a
			o_eb[d0] = s0.edge_b
			o_eb[d0 + 1] = s1.edge_b
			o_eb[d0 + 2] = s2.edge_b
			o_eb[d0 + 3] = s3.edge_b
			o_t[d0] = s0.tri_idx
			o_t[d0 + 1] = s1.tri_idx
			o_t[d0 + 2] = s2.tri_idx
			o_t[d0 + 3] = s3.tri_idx
			o_tid[d0] = t0
			o_tid[d0 + 1] = t1
			o_tid[d0 + 2] = t2
			o_tid[d0 + 3] = t3
			o_sid[d0] = sid0
			o_sid[d0 + 1] = sid1
			o_sid[d0 + 2] = sid2
			o_sid[d0 + 3] = sid3
			o_x0[d0] = s0.x0
			o_x0[d0 + 1] = s1.x0
			o_x0[d0 + 2] = s2.x0
			o_x0[d0 + 3] = s3.x0
			o_y0[d0] = s0.y0
			o_y0[d0 + 1] = s1.y0
			o_y0[d0 + 2] = s2.y0
			o_y0[d0 + 3] = s3.y0
			o_x1[d0] = s0.x0 + i64(s0.dx)
			o_x1[d0 + 1] = s1.x0 + i64(s1.dx)
			o_x1[d0 + 2] = s2.x0 + i64(s2.dx)
			o_x1[d0 + 3] = s3.x0 + i64(s3.dx)
			o_y1[d0] = s0.y0 + i64(s0.dy)
			o_y1[d0 + 1] = s1.y0 + i64(s1.dy)
			o_y1[d0 + 2] = s2.y0 + i64(s2.dy)
			o_y1[d0 + 3] = s3.y0 + i64(s3.dy)
			o_ex0[d0] = e0.ex0
			o_ex0[d0 + 1] = e1.ex0
			o_ex0[d0 + 2] = e2.ex0
			o_ex0[d0 + 3] = e3.ex0
			o_ey0[d0] = e0.ey0
			o_ey0[d0 + 1] = e1.ey0
			o_ey0[d0 + 2] = e2.ey0
			o_ey0[d0 + 3] = e3.ey0
			o_ex1[d0] = e0.ex1
			o_ex1[d0 + 1] = e1.ex1
			o_ex1[d0 + 2] = e2.ex1
			o_ex1[d0 + 3] = e3.ex1
			o_ey1[d0] = e0.ey1
			o_ey1[d0 + 1] = e1.ey1
			o_ey1[d0 + 2] = e2.ey1
			o_ey1[d0 + 3] = e3.ey1
			k += 4
		}
		for k < cnt {
			dst := write_off + k
			idx := ord[k] & 0x00ff_ffff
			sg := hot[idx]
			er := err[idx]
			if sg.flags != 0 {
				// Large segments are excluded by the Phase 1+2 `has_large` bail-out.
				return false
			}
			tid := u64(sg.tri_idx) + 1
			o_l[dst] = li_u32
			o_ea[dst] = sg.edge_a
			o_eb[dst] = sg.edge_b
			o_t[dst] = sg.tri_idx
			o_tid[dst] = tid
			o_sid[dst] = fp_fnv_seg_id(fnv_prefix_1, tid, lid)
			o_x0[dst] = sg.x0
			o_y0[dst] = sg.y0
			o_x1[dst] = sg.x0 + i64(sg.dx)
			o_y1[dst] = sg.y0 + i64(sg.dy)
			o_ex0[dst] = er.ex0
			o_ey0[dst] = er.ey0
			o_ex1[dst] = er.ex1
			o_ey1[dst] = er.ey1
			k += 1
		}
		return true
	}
	for k in 0 ..< cnt {
		dst := write_off + k
		idx := ord[k] & 0x00ff_ffff
		sg := hot[idx]
		er := err[idx]
		if sg.flags != 0 {
			// Large segments are excluded by the Phase 1+2 `has_large` bail-out.
			return false
		}
		tid := seq_tids ? u64(sg.tri_idx) + 1 : tids[u64(sg.tri_idx)]
		o_l[dst] = li_u32
		o_ea[dst] = sg.edge_a
		o_eb[dst] = sg.edge_b
		o_t[dst] = sg.tri_idx
		o_tid[dst] = tid
		o_sid[dst] = fp_fnv_seg_id(fnv_prefix_1, tid, lid)
		o_x0[dst] = sg.x0
		o_y0[dst] = sg.y0
		o_x1[dst] = sg.x0 + i64(sg.dx)
		o_y1[dst] = sg.y0 + i64(sg.dy)
		o_ex0[dst] = er.ex0
		o_ey0[dst] = er.ey0
		o_ex1[dst] = er.ex1
		o_ey1[dst] = er.ey1
	}
	return true
}

// ---------------------------------------------------------------------------
// Fused Phase 3 + Topology over a disjoint layer range (per-chunk scratch).
// ---------------------------------------------------------------------------

@(private = "file")
fp_layer_chunk :: proc(
	pchunks: []Fp_Pass_Chunk,
	actual_p: int,
	lo_ro: []u64,
	lc_ro: []u32,
	lids: []u64,
	tids: []u64,
	seq_mesh: bool,
	ch: ^Fp_Layer_Chunk,
) -> i32 {
	lo_layer := ch.lo_layer
	hi_layer := ch.hi_layer
	max_cnt := ch.max_cnt
	if max_cnt < 16 {
		max_cnt = 16
	}
	tot := ch.total_segs
	max_cap := u64(16)
	target_max := max_cnt * 2 + max_cnt
	for max_cap < target_max {
		max_cap <<= 1
	}
	max_pts := max_cnt * 2

	fp_ensure(&ch.hot_l, max_cnt)
	fp_ensure(&ch.err_l, max_cnt)
	fp_ensure(&ch.ord_l, max_cnt)
	fp_ensure(&ch.tmp_l, max_cnt)
	fp_ensure(&ch.pk_l, max_cnt)
	fp_ensure(&ch.pt_l, max_cnt)

	fp_ensure(&ch.o_l, tot)
	fp_ensure(&ch.o_t, tot)
	fp_ensure(&ch.o_sid, tot)
	fp_ensure(&ch.o_tid, tot)
	fp_ensure(&ch.o_ea, tot)
	fp_ensure(&ch.o_eb, tot)
	fp_ensure(&ch.o_x0, tot)
	fp_ensure(&ch.o_y0, tot)
	fp_ensure(&ch.o_x1, tot)
	fp_ensure(&ch.o_y1, tot)
	fp_ensure(&ch.o_ex0, tot)
	fp_ensure(&ch.o_ey0, tot)
	fp_ensure(&ch.o_ex1, tot)
	fp_ensure(&ch.o_ey1, tot)

	ft_ensure_ht(&ch.ht, max_cap)
	fp_ensure(&ch.ux, max_pts)
	fp_ensure(&ch.uy, max_pts)
	fp_ensure(&ch.uord, max_pts)
	fp_ensure(&ch.uinv, max_pts)
	fp_ensure(&ch.adj0, max_pts)
	fp_ensure(&ch.adj1, max_pts)
	fp_ensure(&ch.seg_ab, max_cnt)
	fp_ensure(&ch.vis, max_cnt)
	fp_ensure(&ch.tpk, max_pts)
	fp_ensure(&ch.tpt, max_pts)
	fp_ensure(&ch.csr_off, max_pts + 1)
	fp_ensure(&ch.csr_cur, max_pts)
	fp_ensure(&ch.csr_seg, max_pts)
	fp_ensure(&ch.csr_nb, max_pts)
	fp_ensure(&ch.csr_ws, max_pts)

	clear(&ch.topo.layers)
	clear(&ch.topo.vertices)
	clear(&ch.topo.paths)
	clear(&ch.topo.path_verts)
	clear(&ch.topo.path_segs)
	ch.topo.open_chain_count = 0
	ch.topo.degen_loop_count = 0
	ch.topo.non_manifold_count = 0
	ch.open_cnt = 0
	ch.degen_cnt = 0
	ch.nm_cnt = 0

	hot_l := ch.hot_l[:]
	err_l := ch.err_l[:]
	ord_l := ch.ord_l[:]
	tmp_l := ch.tmp_l[:]
	pk_l := ch.pk_l[:]
	pt_l := ch.pt_l[:]
	o_l := ch.o_l[:]
	o_t := ch.o_t[:]
	o_sid := ch.o_sid[:]
	o_tid := ch.o_tid[:]
	o_ea := ch.o_ea[:]
	o_eb := ch.o_eb[:]
	o_x0 := ch.o_x0[:]
	o_y0 := ch.o_y0[:]
	o_x1 := ch.o_x1[:]
	o_y1 := ch.o_y1[:]
	o_ex0 := ch.o_ex0[:]
	o_ey0 := ch.o_ey0[:]
	o_ex1 := ch.o_ex1[:]
	o_ey1 := ch.o_ey1[:]
	ht := ch.ht[:]
	ux := ch.ux[:]
	uy := ch.uy[:]
	uord := ch.uord[:]
	uinv := ch.uinv[:]
	adj0 := ch.adj0[:]
	adj1 := ch.adj1[:]
	seg_ab := ch.seg_ab[:]
	vis := ch.vis[:]
	tpk := ch.tpk[:]
	csr_off := ch.csr_off[:]
	csr_cur := ch.csr_cur[:]
	csr_seg := ch.csr_seg[:]
	csr_nb := ch.csr_nb[:]
	csr_ws := ch.csr_ws[:]

	out := &ch.topo
	cur_stamp := ch.stamp
	cur_vis_gen := ch.vis_gen
	open_total := u64(0)
	degen_total := u64(0)
	nm_total := u64(0)
	sentinel := u32(0xffff_ffff)
	base_prefix := fnv_u32_le(FNV_OFFSET, 1)
	write_off := u64(0)
	rc_out := i32(0)

	for li in lo_layer ..< hi_layer {
		global_base := lo_ro[li]
		cnt := u64(lc_ro[li])
		v_off := u64(len(out.vertices))
		p_off := u64(len(out.paths))
		if cnt == 0 {
			append(
				&out.layers,
				Topo_Layer{vertex_offset = v_off, vertex_count = 0, path_offset = p_off, path_count = 0},
			)
			continue
		}
		// Gather layer `li` into L2-hot `hot_l` / `err_l` in exact chunk order.
		gk := u64(0)
		for ci in 0 ..< actual_p {
			src_lo := u64(pchunks[ci].lo_c[li])
			src_cnt := u64(pchunks[ci].cnt_c[li])
			if src_cnt > 0 {
				copy(hot_l[gk:gk + src_cnt], pchunks[ci].hot_c[src_lo:src_lo + src_cnt])
				copy(err_l[gk:gk + src_cnt], pchunks[ci].err_c[src_lo:src_lo + src_cnt])
				gk = gk + src_cnt
			}
		}
		if gk != cnt {
			return -1
		}
		lid := lids[li]
		li_u32 := u32(li)
		fnv_prefix_1 := fnv_u32_le(FNV_OFFSET, 1)
		lid_prefix := fnv_u64_le(base_prefix, lid)

		min_x := hot_l[0].x0
		max_x := min_x
		min_y := hot_l[0].y0
		max_y := min_y
		for k in 1 ..< cnt {
			s0 := hot_l[k]
			if s0.x0 < min_x {
				min_x = s0.x0
			} else if s0.x0 > max_x {
				max_x = s0.x0
			}
			if s0.y0 < min_y {
				min_y = s0.y0
			} else if s0.y0 > max_y {
				max_y = s0.y0
			}
		}
		x_span := u64(max_x - min_x)
		y_span := u64(max_y - min_y)

		if x_span <= FUSED_PACK_SPAN && y_span <= FUSED_PACK_SPAN && cnt <= FUSED_PACK_MAX_N {
			// O(N) radix/quick pack sort - Blood `fm1_sort_pack` parity.
			for k in 0 ..< cnt {
				s0 := hot_l[k]
				xk := u64(s0.x0 - min_x)
				yk := u64(s0.y0 - min_y)
				pk_l[k] = (xk << 44) | (yk << 24) | k
			}
			in_tmp := fp_sort_pack(
				pk_l, pt_l, hot_l, tids, seq_mesh, fnv_prefix_1, lid, cnt, x_span,
			)
			ok := false
			if in_tmp {
				ok = fp_emit_layer_pack(
					pt_l, hot_l, err_l, tids, seq_mesh, lid, fnv_prefix_1, write_off, cnt, li_u32,
					o_l, o_t, o_sid, o_tid, o_ea, o_eb,
					o_x0, o_y0, o_x1, o_y1, o_ex0, o_ey0, o_ex1, o_ey1,
				)
			} else {
				ok = fp_emit_layer_pack(
					pk_l, hot_l, err_l, tids, seq_mesh, lid, fnv_prefix_1, write_off, cnt, li_u32,
					o_l, o_t, o_sid, o_tid, o_ea, o_eb,
					o_x0, o_y0, o_x1, o_y1, o_ex0, o_ey0, o_ex1, o_ey1,
				)
			}
			if !ok {
				return -21
			}
		} else {
			// Cold fallback: span/cnt outside the 40-bit pack window.
			fp_sort_idx(ord_l, tmp_l, hot_l, tids, seq_mesh, fnv_prefix_1, lid, cnt)

			if !fp_emit_layer(
				ord_l, hot_l, err_l, tids, lid, fnv_prefix_1, write_off, cnt, li_u32,
				o_l, o_t, o_sid, o_tid, o_ea, o_eb,
				o_x0, o_y0, o_x1, o_y1, o_ex0, o_ey0, o_ex1, o_ey1,
			) {
				return -21
			}
		}

		// Immediately reconstruct topology while o_*[write_off..] is HOT in L2.
		if cur_stamp >= 0xffff_fffe {
			ft_reset_stamps(ht)
			cur_stamp = 1
		} else {
			cur_stamp = cur_stamp + 1
		}
		cap := u64(16)
		target := cnt * 2 + cnt
		for cap < target {
			cap = cap << 1
		}
		mask := cap - 1
		nv, tmin_x, tmax_x, tmin_y, tmax_y := ft_cluster_layer(
			o_x0, o_y0, o_x1, o_y1, write_off, cnt, mask, cur_stamp,
			ht, ux, uy, seg_ab,
		)
		if nv == max(u64) {
			return -1
		}
		pure_deg2 := nv == cnt
		tx_span := u64(tmax_x - tmin_x)
		ty_span := u64(tmax_y - tmin_y)
		if !ft_pack_verts(uord, uinv, tpk, ch.tpt[:], ux, uy, nv, tmin_x, tmin_y, tx_span, ty_span) {
			for i in 0 ..< nv {
				uord[i] = u32(i)
			}
			ft_sort_verts(uord, ux, uy, nv)
			for r in 0 ..< nv {
				uinv[u64(uord[r])] = u32(r)
			}
		}
		if pure_deg2 {
			for vi in 0 ..< nv {
				adj0[vi] = sentinel
				adj1[vi] = sentinel
			}
			for k in 0 ..< cnt {
				ab := seg_ab[k]
				va := u64(uinv[ab >> 32])
				vb := u64(uinv[ab & 0xffff_ffff])
				seg_ab[k] = (va << 32) | vb
				ku := u32(k)
				if pure_deg2 {
					if adj0[va] == sentinel {
						adj0[va] = ku
					} else if adj1[va] == sentinel {
						adj1[va] = ku
					} else {
						pure_deg2 = false
					}
				}
				if pure_deg2 {
					if adj0[vb] == sentinel {
						adj0[vb] = ku
					} else if adj1[vb] == sentinel {
						adj1[vb] = ku
					} else {
						pure_deg2 = false
					}
				}
			}
			if pure_deg2 {
				for vi in 0 ..< nv {
					if adj1[vi] == sentinel {
						pure_deg2 = false
						break
					}
				}
			}
		}
		if pure_deg2 {
			lim32: i64 = 1_000_000
			lim_i32_max: i64 = 2_000_000_000
			rxy_safe := tmin_x >= -lim_i32_max && tmax_x <= lim_i32_max &&
				tmin_y >= -lim_i32_max && tmax_y <= lim_i32_max
			area64_safe := nv <= 2_000_000 &&
				tmin_x >= -lim32 && tmax_x <= lim32 && tmin_y >= -lim32 && tmax_y <= lim32

			vi_e := u64(0)
			for vi_e + 4 <= nv {
				o0 := u64(uord[vi_e])
				o1 := u64(uord[vi_e + 1])
				o2 := u64(uord[vi_e + 2])
				o3 := u64(uord[vi_e + 3])
				x0 := ux[o0]
				y0 := uy[o0]
				x1 := ux[o1]
				y1 := uy[o1]
				x2 := ux[o2]
				y2 := uy[o2]
				x3 := ux[o3]
				y3 := uy[o3]
				if rxy_safe {
					tpk[vi_e] = (u64(u32(i32(x0))) << 32) | u64(u32(i32(y0)))
					tpk[vi_e + 1] = (u64(u32(i32(x1))) << 32) | u64(u32(i32(y1)))
					tpk[vi_e + 2] = (u64(u32(i32(x2))) << 32) | u64(u32(i32(y2)))
					tpk[vi_e + 3] = (u64(u32(i32(x3))) << 32) | u64(u32(i32(y3)))
				}
				id0, id1, id2, id3 := ft_vid4(lid_prefix, vi_e)
				append(&out.vertices, Topo_Vertex{id = id0, x = x0, y = y0, layer_index = li_u32, degree = 2})
				append(&out.vertices, Topo_Vertex{id = id1, x = x1, y = y1, layer_index = li_u32, degree = 2})
				append(&out.vertices, Topo_Vertex{id = id2, x = x2, y = y2, layer_index = li_u32, degree = 2})
				append(&out.vertices, Topo_Vertex{id = id3, x = x3, y = y3, layer_index = li_u32, degree = 2})
				vi_e = vi_e + 4
			}
			for vi_e < nv {
				old := u64(uord[vi_e])
				vx := ux[old]
				vy := uy[old]
				if rxy_safe {
					tpk[vi_e] = (u64(u32(i32(vx))) << 32) | u64(u32(i32(vy)))
				}
				append(
					&out.vertices,
					Topo_Vertex {
						id = ft_stable_id_child(lid_prefix, 11, vi_e),
						x = vx,
						y = vy,
						layer_index = li_u32,
						degree = 2,
					},
				)
				vi_e = vi_e + 1
			}
			local_loop_id := u64(0)
			if area64_safe {
				for start_v in 0 ..< nv {
					first_s_u32 := adj0[start_v]
					if first_s_u32 == sentinel {
						continue
					}
					s0 := u64(first_s_u32)
					s1 := u64(adj1[start_v])
					ab0 := seg_ab[s0]
					ab1 := seg_ab[s1]
					nv0 := (ab0 >> 32) ~ (ab0 & 0xffff_ffff) ~ start_v
					nv1 := (ab1 >> 32) ~ (ab1 & 0xffff_ffff) ~ start_v
					cur_s := nv1 < nv0 ? s1 : s0
					adj0[start_v] = sentinel
					pv_off := u64(len(out.path_verts))
					ps_off := u64(len(out.path_segs))
					cur_v := start_v
					area64 := i64(0)
					seg_cnt := u32(0)
					p0 := tpk[cur_v]
					px := i64(i32(u32(p0 >> 32)))
					py := i64(i32(u32(p0)))
					for {
						append(&out.path_verts, u32(v_off + cur_v))
						append(&out.path_segs, u32(global_base + cur_s))
						seg_cnt += 1
						ab := seg_ab[cur_s]
						next_v := (ab >> 32) ~ (ab & 0xffff_ffff) ~ cur_v
						pn := tpk[next_v]
						nx := i64(i32(u32(pn >> 32)))
						ny := i64(i32(u32(pn)))
						area64 = area64 + (px * ny - py * nx)
						px = nx
						py = ny
						if next_v == start_v {
							break
						}
						a0 := u64(adj0[next_v])
						a1 := u64(adj1[next_v])
						adj0[next_v] = sentinel
						cur_s = a0 ~ a1 ~ cur_s
						cur_v = next_v
					}
					pid := ft_stable_id_child(lid_prefix, 7, local_loop_id)
					local_loop_id = local_loop_id + 1
					w := i8(0)
					area_out := i128(0)
					if seg_cnt >= 3 {
						area_out = i128(area64)
						if area64 < 0 {
							w = -1
						} else if area64 > 0 {
							w = 1
						} else {
							w = 0
						}
					}
					pkind := u8(1)
					if w == 0 {
						degen_total = degen_total + 1
						pkind = 3
					}
					append(
						&out.paths,
						Topo_Path {
							area = area_out,
							id = pid,
							vertex_offset = pv_off,
							segment_offset = ps_off,
							layer_index = li_u32,
							vertex_count = seg_cnt,
							segment_count = seg_cnt,
							kind = pkind,
							winding = w,
						},
					)
				}
			} else {
				for start_v in 0 ..< nv {
					first_s_u32 := adj0[start_v]
					if first_s_u32 == sentinel {
						continue
					}
					s0 := u64(first_s_u32)
					s1 := u64(adj1[start_v])
					ab0 := seg_ab[s0]
					ab1 := seg_ab[s1]
					nv0 := (ab0 >> 32) ~ (ab0 & 0xffff_ffff) ~ start_v
					nv1 := (ab1 >> 32) ~ (ab1 & 0xffff_ffff) ~ start_v
					cur_s := nv1 < nv0 ? s1 : s0
					adj0[start_v] = sentinel
					pv_off := u64(len(out.path_verts))
					ps_off := u64(len(out.path_segs))
					cur_v := start_v
					area := i128(0)
					seg_cnt := u32(0)
					prev_orig := u64(uord[cur_v])
					px := ux[prev_orig]
					py := uy[prev_orig]
					for {
						append(&out.path_verts, u32(v_off + cur_v))
						append(&out.path_segs, u32(global_base + cur_s))
						seg_cnt += 1
						ab := seg_ab[cur_s]
						next_v := (ab >> 32) ~ (ab & 0xffff_ffff) ~ cur_v
						n_orig := u64(uord[next_v])
						nx := ux[n_orig]
						ny := uy[n_orig]
						area = area + fp_cross_term(px, py, nx, ny)
						px = nx
						py = ny
						if next_v == start_v {
							break
						}
						a0 := u64(adj0[next_v])
						a1 := u64(adj1[next_v])
						adj0[next_v] = sentinel
						cur_s = a0 ~ a1 ~ cur_s
						cur_v = next_v
					}
					pid := ft_stable_id_child(lid_prefix, 7, local_loop_id)
					local_loop_id = local_loop_id + 1
					w := i8(0)
					if seg_cnt >= 3 {
						w = fp_i128_sign(area)
					} else {
						area = 0
						w = 0
					}
					pkind := u8(1)
					if w == 0 {
						degen_total = degen_total + 1
						pkind = 3
					}
					append(
						&out.paths,
						Topo_Path {
							area = area,
							id = pid,
							vertex_offset = pv_off,
							segment_offset = ps_off,
							layer_index = li_u32,
							vertex_count = seg_cnt,
							segment_count = seg_cnt,
							kind = pkind,
							winding = w,
						},
					)
				}
			}
			append(
				&out.layers,
				Topo_Layer {
					vertex_offset = v_off,
					vertex_count = u32(nv),
					path_offset = p_off,
					path_count = u32(u64(len(out.paths)) - p_off),
				},
			)
		} else {
			if cur_vis_gen == 255 {
				for i in 0 ..< len(vis) {
					vis[i] = 0
				}
				cur_vis_gen = 1
			} else {
				cur_vis_gen = cur_vis_gen + 1
			}
			if nv == cnt {
				for r in 0 ..< nv {
					uinv[r] = u32(r)
				}
			}
			ps_before := u64(len(out.path_segs))
			gr_rc, gr_open, gr_degen, gr_nm := ft_topo_general_layer(
				lid_prefix, li_u32, write_off, cnt, nv, v_off, p_off, cur_vis_gen,
				o_sid, ux, uy, uord, uinv, seg_ab,
				adj1, csr_off, csr_cur, csr_seg, csr_nb,
				adj0, csr_ws, vis, out,
			)
			if gr_rc != 0 {
				rc_out = gr_rc
				break
			}
			// Rebase local chunk segment indices onto the global layer base.
			ps_after := u64(len(out.path_segs))
			if ps_after > ps_before {
				delta := u32(global_base - write_off)
				for psi in ps_before ..< ps_after {
					out.path_segs[psi] = out.path_segs[psi] + delta
				}
			}
			open_total = open_total + gr_open
			degen_total = degen_total + gr_degen
			nm_total = nm_total + gr_nm
		}
		write_off = write_off + cnt
	}

	ch.stamp = cur_stamp
	ch.vis_gen = cur_vis_gen
	ch.open_cnt = open_total
	ch.degen_cnt = degen_total
	ch.nm_cnt = nm_total
	return rc_out
}

// ---------------------------------------------------------------------------
// Worker bodies (dynamic atomic work stealing, no locks, no channels).
// ---------------------------------------------------------------------------

@(private = "file")
fp_pass_worker :: proc(data: rawptr, worker_id: int) {
	_ = worker_id
	ctx := cast(^Fp_Pass_Ctx)data
	for {
		i := intrinsics.atomic_add_explicit(&ctx.next_chunk, 1, .Relaxed)
		if int(i) >= len(ctx.chunks) {
			break
		}
		fp_pass_chunk(ctx, int(i))
	}
}

@(private = "file")
fp_pass_chunk :: proc(ctx: ^Fp_Pass_Ctx, ci: int) {
	ch := &ctx.chunks[ci]
	lo := ch.tri_lo
	hi := ch.tri_hi
	cn := hi - lo
	layer_n := ctx.layer_n

	ch.rc = -1
	ch.raw_segs = 0
	ch.planar = 0
	ch.tan = 0
	ch.deg = 0
	ch.exact = 0
	ch.collapsed = 0
	ch.has_large = false
	ch.max_err = 0.0
	ch.pair_total = 0

	// Chunk-local `seq_mesh` / `xy_safe` probes: ZERO serial prologue.
	seq_mesh := ctx.v_n == ctx.tri_n * 3
	if seq_mesh {
		for ti in lo ..< hi {
			exp_a := u32(ti * 3)
			if ctx.ta_v[ti] != exp_a || ctx.tb_v[ti] != exp_a + 1 ||
			   ctx.tc_v[ti] != exp_a + 2 || ctx.tids_v[ti] != ti + 1 {
				seq_mesh = false
				break
			}
		}
	}
	xy_safe := true
	for ti in lo ..< hi {
		ia := u64(ctx.ta_v[ti])
		ib := u64(ctx.tb_v[ti])
		ic := u64(ctx.tc_v[ti])
		if !(math.abs(ctx.vx_v[ia]) <= 999_999_999.0 && math.abs(ctx.vy_v[ia]) <= 999_999_999.0) ||
		   !(math.abs(ctx.vx_v[ib]) <= 999_999_999.0 && math.abs(ctx.vy_v[ib]) <= 999_999_999.0) ||
		   !(math.abs(ctx.vx_v[ic]) <= 999_999_999.0 && math.abs(ctx.vy_v[ic]) <= 999_999_999.0) {
			xy_safe = false
			break
		}
	}

	fp_ensure(&ch.ts_c, cn)
	fp_ensure(&ch.diff_c, layer_n + 1)

	rc := fp_p1_range(
		ctx.vz_v, ctx.ta_v, ctx.tb_v, ctx.tc_v,
		ctx.lz_v, ctx.v_n, lo, hi, layer_n,
		ctx.step, ctx.inv_step, ctx.z0_f, ctx.z1_l, ctx.z1_f, ctx.z_last_f, ctx.step_f,
		seq_mesh,
		ch.ts_c[:], ch.diff_c[:],
	)
	ch.rc = rc
	if rc != 0 {
		return
	}

	fp_ensure(&ch.lo_c, layer_n)
	fp_ensure(&ch.cur_c, layer_n + 1)
	lo_s := ch.lo_c[:]
	cur_s := ch.cur_c[:]
	run := u64(0)
	ptot := u64(0)
	for lk in 0 ..< layer_n {
		run = run + ch.diff_c[lk]
		lo_s[lk] = ptot
		cur_s[lk] = ptot
		ptot = ptot + run
	}
	fp_ensure(&ch.hot_c, ptot)
	fp_ensure(&ch.err_c, ptot)
	p2_rc, p2_raw, p2_planar, p2_tan, p2_deg, p2_exact, p2_col, p2_large, p2_err := fp_p2_range(
		ctx.vx_v, ctx.vy_v, ctx.vz_v,
		ctx.ta_v, ctx.tb_v, ctx.tc_v,
		ctx.lz_v, ch.ts_c[:],
		lo, hi, layer_n,
		ctx.step, ctx.inv_step, ctx.z1_l, ctx.z1_f, ctx.z_last_f, ctx.step_f,
		seq_mesh, xy_safe,
		cur_s, ch.hot_c[:], ch.err_c[:],
	)
	ch.rc = p2_rc
	ch.raw_segs = p2_raw
	ch.planar = p2_planar
	ch.tan = p2_tan
	ch.deg = p2_deg
	ch.exact = p2_exact
	ch.collapsed = p2_col
	ch.has_large = p2_large
	ch.max_err = p2_err
	ch.pair_total = ptot

	fp_ensure(&ch.cnt_c, layer_n)
	for li in 0 ..< layer_n {
		ch.cnt_c[li] = u32(cur_s[li] - lo_s[li])
	}
}

@(private = "file")
fp_layer_worker :: proc(data: rawptr, worker_id: int) {
	_ = worker_id
	ctx := cast(^Fp_Layer_Ctx)data
	for {
		i := intrinsics.atomic_add_explicit(&ctx.next_chunk, 1, .Relaxed)
		if int(i) >= len(ctx.chunks) {
			break
		}
		ch := &ctx.chunks[int(i)]
		ch.rc = fp_layer_chunk(
			ctx.pchunks, ctx.actual_p, ctx.lo_ro, ctx.lc_ro, ctx.lids_v, ctx.tids_v,
			ctx.seq_mesh, ch,
		)
	}
}

// ---------------------------------------------------------------------------
// Parallel deterministic merge (disjoint pre-sized output slices).
// ---------------------------------------------------------------------------

@(private = "file")
fp_merge_worker :: proc(data: rawptr, worker_id: int) {
	_ = worker_id
	ctx := cast(^Fp_Merge_Ctx)data
	fr := ctx.fr
	o := ctx.out
	for {
		i := intrinsics.atomic_add_explicit(&ctx.next_chunk, 1, .Relaxed)
		if int(i) >= len(ctx.chunks) {
			break
		}
		ci := int(i)
		ch := &ctx.chunks[ci]
		tot := ch.total_segs
		seg_off := ctx.lo_ro[ch.lo_layer]
		end_off := seg_off + tot
		if tot > 0 {
			copy(fr.seg_layer_idx[seg_off:end_off], ch.o_l[:tot])
			copy(fr.seg_tri_idx[seg_off:end_off], ch.o_t[:tot])
			copy(fr.seg_ids[seg_off:end_off], ch.o_sid[:tot])
			copy(fr.seg_tri_ids[seg_off:end_off], ch.o_tid[:tot])
			copy(fr.seg_edge_a[seg_off:end_off], ch.o_ea[:tot])
			copy(fr.seg_edge_b[seg_off:end_off], ch.o_eb[:tot])
			copy(fr.seg_x0[seg_off:end_off], ch.o_x0[:tot])
			copy(fr.seg_y0[seg_off:end_off], ch.o_y0[:tot])
			copy(fr.seg_x1[seg_off:end_off], ch.o_x1[:tot])
			copy(fr.seg_y1[seg_off:end_off], ch.o_y1[:tot])
			copy(fr.seg_err_x0[seg_off:end_off], ch.o_ex0[:tot])
			copy(fr.seg_err_y0[seg_off:end_off], ch.o_ey0[:tot])
			copy(fr.seg_err_x1[seg_off:end_off], ch.o_ex1[:tot])
			copy(fr.seg_err_y1[seg_off:end_off], ch.o_ey1[:tot])
		}
		b := ctx.bases[ci]
		if len(ch.topo.vertices) > 0 {
			copy(o.vertices[int(b.v):], ch.topo.vertices[:])
		}
		if len(ch.topo.path_segs) > 0 {
			copy(o.path_segs[int(b.ps):], ch.topo.path_segs[:])
		}
		if len(ch.topo.path_verts) > 0 {
			v_add := u32(b.v)
			pv_lo := int(b.pv)
			for k in 0 ..< len(ch.topo.path_verts) {
				o.path_verts[pv_lo + k] = ch.topo.path_verts[k] + v_add
			}
		}
		if len(ch.topo.paths) > 0 {
			p_lo := int(b.p)
			pv_base := b.pv
			ps_base := b.ps
			for k in 0 ..< len(ch.topo.paths) {
				p := ch.topo.paths[k]
				q := p
				q.vertex_offset = pv_base + p.vertex_offset
				q.segment_offset = ps_base + p.segment_offset
				o.paths[p_lo + k] = q
			}
		}
		if len(ch.topo.layers) > 0 {
			l_lo := int(b.l)
			v_base := b.v
			p_base := b.p
			for k in 0 ..< len(ch.topo.layers) {
				l := ch.topo.layers[k]
				o.layers[l_lo + k] = Topo_Layer {
					vertex_offset = v_base + l.vertex_offset,
					vertex_count  = l.vertex_count,
					path_offset   = p_base + l.path_offset,
					path_count    = l.path_count,
				}
			}
		}
	}
}

// ---------------------------------------------------------------------------
// Seamless `1T` fallback (`fused_m1_build` + `fused_topology_reconstruct`).
// ---------------------------------------------------------------------------

@(private = "file", cold)
fp_fallback_1t :: proc(
	m: Mesh,
	s: Schedule,
	pws: ^Fused_Par_Workspace,
	mws: ^Fused_M1_Workspace,
	tws: ^Fused_Topo_Workspace,
	fr: ^Fused_Result,
	out_t: ^Topo_Result,
) -> i32 {
	rc1 := fused_m1_build(m, s, mws, fr)
	if rc1 != 0 {
		return rc1
	}
	tt0 := time.tick_now()
	rc2 := fused_topology_reconstruct(s, fr^, tws, out_t)
	tt1 := time.tick_now()
	pws.last_p1_us = fr.p1_us
	pws.last_p2_us = fr.p2_us
	pws.last_p3_us = fr.p3_us
	pws.last_m1_us = fr.p1_us + fr.p2_us + fr.p3_us
	pws.last_topo_us = f64(time.duration_microseconds(time.tick_diff(tt0, tt1)))
	pws.last_merge_us = 0.0
	return rc2
}

// ---------------------------------------------------------------------------
// Public entry point (1:1 with `fused_build_and_topo_par`).
// ---------------------------------------------------------------------------

fused_build_and_topo_par :: proc(
	m: Mesh,
	s: Schedule,
	threads: int,
	pws: ^Fused_Par_Workspace,
	mws: ^Fused_M1_Workspace,
	tws: ^Fused_Topo_Workspace,
	fr: ^Fused_Result,
	out_t: ^Topo_Result,
) -> i32 {
	if threads <= 1 || u64(len(s.layer_z)) < 16 || u64(len(m.tri_ids)) < 1024 {
		return fp_fallback_1t(m, s, pws, mws, tws, fr, out_t)
	}
	t0 := time.tick_now()
	tri_n := u64(len(m.tri_ids))
	layer_n := u64(len(s.layer_z))
	v_n := u64(len(m.vertex_z))
	if layer_n == 0 || tri_n == 0 || v_n == 0 {
		return -1
	}
	if u64(len(s.layer_ids)) != layer_n || u64(len(m.tri_a)) != tri_n ||
	   u64(len(m.tri_b)) != tri_n || u64(len(m.tri_c)) != tri_n {
		return -1
	}
	if u64(len(m.vertex_x)) != v_n || u64(len(m.vertex_y)) != v_n {
		return -1
	}

	lz_v := s.layer_z
	lids_v := s.layer_ids
	vx_v := m.vertex_x
	vy_v := m.vertex_y
	vz_v := m.vertex_z
	ta_v := m.tri_a
	tb_v := m.tri_b
	tc_v := m.tri_c
	tids_v := m.tri_ids

	prev_lz := lz_v[0]
	if prev_lz < -MAX_PLANAR_UM || prev_lz > MAX_PLANAR_UM {
		return -5
	}
	for vli in 1 ..< layer_n {
		cur_lz := lz_v[vli]
		if cur_lz < -MAX_PLANAR_UM || cur_lz > MAX_PLANAR_UM || cur_lz <= prev_lz {
			return -5
		}
		prev_lz = cur_lz
	}

	step: i64 = 0
	inv_step := f64(0.0)
	if layer_n >= 2 {
		d0 := lz_v[1] - lz_v[0]
		if d0 > 0 {
			regular := true
			for li in 2 ..< layer_n {
				if (lz_v[li] - lz_v[li - 1]) != d0 {
					regular = false
					break
				}
			}
			if regular {
				step = d0
				inv_step = 1.0 / f64(d0)
			}
		}
	}
	z0_l := lz_v[0]
	z0_f := f64(z0_l)
	z_last_f := f64(lz_v[layer_n - 1])
	z1_l := layer_n >= 2 ? lz_v[1] : z0_l
	z1_f := f64(z1_l)
	step_f := f64(step)

	// --- Persistent worker pool (created once, main thread is worker 0) ---
	n_workers := threads
	fp_pool_ensure(n_workers)

	// --- Phase 1 + 2: `n_workers` contiguous triangle chunks, work stealing ---
	p_n := u64(n_workers)
	tri_chunk := (tri_n + p_n - 1) / p_n
	n_pchunks := (tri_n + tri_chunk - 1) / tri_chunk
	fp_ensure(&g_fp_pchunks, n_pchunks)
	pchunks := g_fp_pchunks[:n_pchunks]
	{
		ci := 0
		ti_cur := u64(0)
		for ti_cur < tri_n {
			hi := ti_cur + tri_chunk
			if hi > tri_n {
				hi = tri_n
			}
			pchunks[ci].tri_lo = ti_cur
			pchunks[ci].tri_hi = hi
			pchunks[ci].rc = -1
			pchunks[ci].has_large = false
			pchunks[ci].raw_segs = 0
			pchunks[ci].planar = 0
			pchunks[ci].tan = 0
			pchunks[ci].deg = 0
			pchunks[ci].exact = 0
			pchunks[ci].collapsed = 0
			pchunks[ci].max_err = 0.0
			pchunks[ci].pair_total = 0
			ci += 1
			ti_cur = hi
		}
	}

	pctx := Fp_Pass_Ctx {
		vx_v       = vx_v,
		vy_v       = vy_v,
		vz_v       = vz_v,
		ta_v       = ta_v,
		tb_v       = tb_v,
		tc_v       = tc_v,
		tids_v     = tids_v,
		lz_v       = lz_v,
		v_n        = v_n,
		tri_n      = tri_n,
		layer_n    = layer_n,
		step       = step,
		inv_step   = inv_step,
		z0_f       = z0_f,
		z1_l       = z1_l,
		z1_f       = z1_f,
		z_last_f   = z_last_f,
		step_f     = step_f,
		chunks     = pchunks,
		next_chunk = 0,
	}
	fp_pool_run(n_workers, rawptr(&pctx), fp_pass_worker)
	t1 := time.tick_now()

	// --- Stitch (serial prefix sum only): exact 1T layer offsets/counts ---
	fp_ensure(&pws.layer_off, layer_n)
	fp_ensure(&pws.layer_cnt, layer_n)
	lo_mut := pws.layer_off[:]
	lc_mut := pws.layer_cnt[:]

	pair_total := u64(0)
	raw_total := u64(0)
	planar_total := u64(0)
	tan_total := u64(0)
	deg_total := u64(0)
	exact_total := u64(0)
	col_total := u64(0)
	max_err := f64(0.0)
	kept_total := u64(0)
	any_large := false
	err_rc := i32(0)
	actual_p := len(pchunks)
	for ci in 0 ..< actual_p {
		if pchunks[ci].rc != 0 {
			err_rc = pchunks[ci].rc
			break
		}
		if pchunks[ci].has_large {
			any_large = true
			break
		}
		pair_total = pair_total + pchunks[ci].pair_total
		raw_total = raw_total + pchunks[ci].raw_segs
		planar_total = planar_total + pchunks[ci].planar
		tan_total = tan_total + pchunks[ci].tan
		deg_total = deg_total + pchunks[ci].deg
		exact_total = exact_total + pchunks[ci].exact
		col_total = col_total + pchunks[ci].collapsed
		if pchunks[ci].max_err > max_err {
			max_err = pchunks[ci].max_err
		}
	}
	if err_rc != 0 {
		return err_rc
	}
	if any_large {
		return fp_fallback_1t(m, s, pws, mws, tws, fr, out_t)
	}
	for li in 0 ..< layer_n {
		sum_c := u64(0)
		for ci in 0 ..< actual_p {
			sum_c = sum_c + u64(pchunks[ci].cnt_c[li])
		}
		lo_mut[li] = kept_total
		lc_mut[li] = u32(sum_c)
		kept_total = kept_total + sum_c
	}
	if kept_total > 0xffff_ffff {
		return -1
	}
	t2 := time.tick_now()

	// --- Phase 3 + Topology FUSED over `4 * threads` layer chunks, parallel ---
	n_chunks := u64(n_workers) * 4
	if n_chunks > layer_n {
		n_chunks = layer_n
	}
	target_per_chunk := u64(1)
	if kept_total != 0 {
		target_per_chunk = (kept_total + n_chunks - 1) / n_chunks
	}
	// NOTE: never `clear(&g_fp_lchunks)` here - that zeroes every cached chunk
	// and would both drop (leak) and cold-realloc all of its buffers.
	actual_t := 0
	{
		li_cur := u64(0)
		for li_cur < layer_n {
			c_lo := li_cur
			seg_sum := u64(0)
			c_max := u64(16)
			for li_cur < layer_n {
				c := u64(lc_mut[li_cur])
				if c > c_max {
					c_max = c
				}
				seg_sum = seg_sum + c
				li_cur = li_cur + 1
				if seg_sum >= target_per_chunk && li_cur < layer_n {
					break
				}
			}
			// Grow only when a NEW chunk slot is needed; on warm calls reset the
			// scalar fields in place and KEEP every dynamic buffer (14 SoA + 17
			// scratch + 5 topo arrays) allocated. `append(&g, {})` here used to
			// overwrite all 32 cached chunks, leaking ~2.1 GB per call.
			if actual_t >= len(g_fp_lchunks) {
				append(&g_fp_lchunks, Fp_Layer_Chunk{})
			}
			cs := &g_fp_lchunks[actual_t]
			cs.lo_layer = c_lo
			cs.hi_layer = li_cur
			cs.max_cnt = c_max
			cs.total_segs = seg_sum
			cs.rc = -1
			cs.open_cnt = 0
			cs.degen_cnt = 0
			cs.nm_cnt = 0
			actual_t += 1
		}
	}
	n_tchunks := actual_t

	// Chunk-local `seq_mesh` probe (serial, cheap): `tid = tri_idx + 1`, so the
	// pack-sort tail comparison can skip the `tids_v[tri_idx]` reload.
	seq_mesh := v_n == tri_n * 3
	if seq_mesh {
		for ti in 0 ..< tri_n {
			if tids_v[ti] != ti + 1 {
				seq_mesh = false
				break
			}
		}
	}

	lctx := Fp_Layer_Ctx {
		pchunks    = pchunks,
		actual_p   = actual_p,
		lo_ro      = lo_mut,
		lc_ro      = lc_mut,
		lids_v     = lids_v,
		tids_v     = tids_v,
		seq_mesh   = seq_mesh,
		chunks     = g_fp_lchunks[:n_tchunks],
		next_chunk = 0,
	}
	fp_pool_run(n_workers, rawptr(&lctx), fp_layer_worker)
	t_p3 := time.tick_now()

	// --- Deterministic merge: serial O(n_tchunks) bases, pre-sized outputs,
	// then parallel disjoint bulk copies / offset loops ---
	fp_ensure(&g_fp_mbases, u64(n_tchunks))
	mbases := g_fp_mbases[:n_tchunks]

	open_total := u64(0)
	degen_total := u64(0)
	nm_total := u64(0)
	tot_v := u64(0)
	tot_p := u64(0)
	tot_pv := u64(0)
	tot_ps := u64(0)
	tot_l := u64(0)
	first_err := i32(0)
	for ci in 0 ..< n_tchunks {
		ch := &g_fp_lchunks[ci]
		mbases[ci] = Fp_Merge_Base{v = tot_v, p = tot_p, pv = tot_pv, ps = tot_ps, l = tot_l}
		tot_v = tot_v + u64(len(ch.topo.vertices))
		tot_p = tot_p + u64(len(ch.topo.paths))
		tot_pv = tot_pv + u64(len(ch.topo.path_verts))
		tot_ps = tot_ps + u64(len(ch.topo.path_segs))
		tot_l = tot_l + u64(len(ch.topo.layers))
		open_total = open_total + ch.open_cnt
		degen_total = degen_total + ch.degen_cnt
		nm_total = nm_total + ch.nm_cnt
		if ch.rc != 0 && first_err == 0 {
			first_err = ch.rc
		}
	}
	if first_err != 0 {
		return first_err
	}

	fp_resize(&fr.layer_off, layer_n)
	fp_resize(&fr.layer_cnt, layer_n)
	fp_resize(&fr.seg_layer_idx, kept_total)
	fp_resize(&fr.seg_tri_idx, kept_total)
	fp_resize(&fr.seg_ids, kept_total)
	fp_resize(&fr.seg_tri_ids, kept_total)
	fp_resize(&fr.seg_edge_a, kept_total)
	fp_resize(&fr.seg_edge_b, kept_total)
	fp_resize(&fr.seg_x0, kept_total)
	fp_resize(&fr.seg_y0, kept_total)
	fp_resize(&fr.seg_x1, kept_total)
	fp_resize(&fr.seg_y1, kept_total)
	fp_resize(&fr.seg_err_x0, kept_total)
	fp_resize(&fr.seg_err_y0, kept_total)
	fp_resize(&fr.seg_err_x1, kept_total)
	fp_resize(&fr.seg_err_y1, kept_total)
	copy(fr.layer_off[:layer_n], lo_mut[:layer_n])
	copy(fr.layer_cnt[:layer_n], lc_mut[:layer_n])

	fp_resize(&out_t.layers, tot_l)
	fp_resize(&out_t.vertices, tot_v)
	fp_resize(&out_t.paths, tot_p)
	fp_resize(&out_t.path_verts, tot_pv)
	fp_resize(&out_t.path_segs, tot_ps)

	mctx := Fp_Merge_Ctx {
		chunks     = g_fp_lchunks[:n_tchunks],
		bases      = mbases,
		lo_ro      = lo_mut,
		fr         = fr,
		out        = out_t,
		next_chunk = 0,
	}
	fp_pool_run(n_workers, rawptr(&mctx), fp_merge_worker)
	t3 := time.tick_now()

	out_t.open_chain_count = open_total
	out_t.degen_loop_count = degen_total
	out_t.non_manifold_count = nm_total

	fr.kept_count = kept_total
	fr.collapsed_count = col_total
	fr.seg_count = raw_total
	fr.pair_count = pair_total
	fr.planar_count = planar_total
	fr.tangent_count = tan_total
	fr.degen_count = deg_total
	fr.exact_pred_count = exact_total
	fr.max_err = max_err

	pws.last_p1_us = f64(time.duration_microseconds(time.tick_diff(t0, t1)))
	pws.last_p2_us = 0.0
	pws.last_p3_us = f64(time.duration_microseconds(time.tick_diff(t2, t_p3)))
	pws.last_m1_us = f64(time.duration_microseconds(time.tick_diff(t0, t_p3)))
	pws.last_topo_us = 0.0
	pws.last_merge_us = f64(time.duration_microseconds(time.tick_diff(t_p3, t3)))
	return 0
}

