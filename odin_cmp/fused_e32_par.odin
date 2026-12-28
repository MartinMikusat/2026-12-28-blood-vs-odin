package main

// === Parallel E32 Vertical Slicer (Wave 16) ===
//
// 1:1 Odin port of `experimental/blood_slice/src/fused_e32_par.blood`
// (Blood `std.tasks.PoolTasks` + `par_for_chunks_mut` -> `core:thread`).
//
// All three phases run in parallel with ZERO locks and ZERO shared mutable
// writes:
// 1. Pass 1 (`tri_n` split into `P` contiguous chunks): each chunk computes
//    `ts_c`, `diff_c`, and per-layer counts `cnt_c[li]` (a serial prefix sum
//    over those counts gives the exact disjoint per-chunk layer runs and the
//    exact `1T` triangle order inside every layer).
// 2. Pass 2 (`P` chunks): each chunk slices its triangles into its own `seg_c`
//    buffer using the exact same fast path (full `round_magic` + cold
//    `e32p_exact_emit_tri`).
// 3. Topology (`<= 4 * threads` segment-balanced layer chunks): each chunk runs
//    `e32p_topo_range` over a disjoint slice of layers with its own per-worker
//    scratch + output vectors, then the per-chunk outputs are merged into
//    disjoint pre-sized slices of `out` in exact layer order -> 100% bit-exact
//    `geom_hash` vs the 1T `e32_slice_to_topo`.
//
// Zero-copy stitch (Wave 17): there is NO `seg_buf`. `e32p_cluster_layer_chunks`
// walks the pass-2 chunks in chunk (triangle) order and inserts their disjoint
// layer runs straight into the shared hash table + pre-sized `seg_ab`
// slices, so vertex numbering and segment order stay bit-identical to `1T`
// while the stitch phase collapses to a serial prefix-sum (~0.01 ms).
//
// Threading: a persistent `core:sync.Barrier` pool (`e32p_pool_run`) is created
// once per worker count and reused by every phase and every call, with the
// calling thread acting as worker 0 (only `n - 1` OS threads). Work stealing is
// a single `intrinsics.atomic_add_explicit(..., .Relaxed)` index per phase; the
// `done_bar` rendezvous is the release/acquire edge that publishes every
// worker's writes to the main thread, so no locks and no channels are needed.
// All per-chunk / per-worker buffers (`g_pchunks`, `g_tchunks`, `g_touts`,
// `g_tscratch`) are cached across calls, so warm calls do zero malloc/free.
//
// This file is 100% standalone: every helper it needs from
// `fused_e2e32.odin` (which keeps them `@(private="file")`) is duplicated here
// as an `e32p_`-prefixed `@(private="file")` copy. `fused_e2e32.odin` is NOT
// modified. Only `package main` types from `types.odin` (`Mesh`, `Schedule`,
// `Topo_*`, `FNV_*`, `round_half_away`, `fnv_u32_le`, `fnv_u64_le`),
// `fused_e2e32.odin` (`E32_Workspace`, `E2e_Seg32`, `Ht_Slot32`,
// `e32_slice_to_topo`) and `fused_m1.odin`/`fused_topo.odin` public
// (`fm1_slow_span_decode`, `fm1_slow_intersect`, `ft_stable_id_child`,
// `ft_sort_verts`, `ft_qsort_u64_keys`) are referenced.

import "base:intrinsics"
import "base:runtime"
import "core:math"
import "core:math/bits"
import "core:sync"
import "core:thread"
import "core:time"

// ---------------------------------------------------------------------------
// Parallel chunk state.
// ---------------------------------------------------------------------------

@(private = "file")
E32P_Pass_Chunk :: struct {
	tri_lo:     u64,
	tri_hi:     u64,
	rc:         i32,
	raw_c:      u64,
	col_c:      u64,
	fb_c:       u64,
	pair_total: u64,
	ts_c:       [dynamic]u32,
	diff_c:     [dynamic]u64,
	lo_c:       [dynamic]u64,
	cur_c:      [dynamic]u64,
	cnt_c:      [dynamic]u32,
	seg_c:      [dynamic]E2e_Seg32,
}

// One 16 B record per clustered vertex. `nb` / `sg` are the XOR of all incident
// neighbour ids / layer-local segment ids, so on a degree-2 vertex the walk
// steps with `next = nb ~ prev` and `seg = sg ~ prev_seg` (one dependent load).
// `first` is the lowest incident segment id, or `0xffff_ffff` once visited.
@(private = "file")
E32P_Vlink :: struct {
	nb:    u32,
	sg:    u32,
	first: u32,
	deg:   u32,
}

// Per-worker topology scratch: 17 reusable buffers, indexed by worker id
// (`0..threads-1`, NOT by chunk), so a worker reuses one set across every chunk
// it steals and warm calls do zero allocation / zero free.
@(private = "file")
E32P_Topo_Scratch :: struct {
	ht_v:      [dynamic]Ht_Slot32,
	ux_v:      [dynamic]i32,
	uy_v:      [dynamic]i32,
	uord_v:    [dynamic]u32,
	uinv_v:    [dynamic]u32,
	adj0_v:    [dynamic]u32,
	adj1_v:    [dynamic]u32,
	// Packed endpoints `(u64(va) << 32) | u64(vb)` (Wave 20), same layout as
	// `E32_Workspace.seg_ab`.
	seg_ab_v:  [dynamic]u64,
	vis_v:     [dynamic]u8,
	pk_v:      [dynamic]u64,
	pt_v:      [dynamic]u64,
	csr_off_v: [dynamic]u32,
	csr_cur_v: [dynamic]u32,
	csr_seg_v: [dynamic]u32,
	csr_nb_v:  [dynamic]u32,
	csr_ws_v:  [dynamic]u32,
	// Per-vertex XOR adjacency in first-seen numbering, filled while clustering.
	vl_v:      [dynamic]E32P_Vlink,
	// Persistent generations: stale stamps/marks from prior calls are
	// already distinct, so clearing only happens on wrap (every 2^32 layers
	// for stamps, every 255 general layers for vis).
	cur_stamp:   u32,
	cur_vis_gen: u8,
}

@(private = "file")
E32P_Pass_Ctx :: struct {
	vx_v, vy_v, vz_v: []f64,
	ta_v, tb_v, tc_v: []u32,
	lz_v:             []i64,
	v_n:              u64,
	layer_n:          u64,
	step:             i64,
	inv_step:         f64,
	z0_f:             f64,
	z1_l:             i64,
	z1_f:             f64,
	z_last_f:         f64,
	step_f:           f64,
	seq_mesh:         bool,
	chunks:           []E32P_Pass_Chunk,
	_pad:             [64]u8,
	next_chunk:       i32,
}

@(private = "file")
E32P_Topo_Chunk :: struct {
	lo_layer: u64,
	hi_layer: u64,
	max_cnt:  u64,
	rc:       i32,
}

@(private = "file")
E32P_Topo_Ctx :: struct {
	pchunks:    []E32P_Pass_Chunk,
	actual_p:   int,
	lo_mut:     []u64,
	lc_mut:     []u32,
	lids_v:     []u64,
	chunks:     []E32P_Topo_Chunk,
	scratch:    []E32P_Topo_Scratch,
	outs:       []Topo_Result,
	_pad:       [64]u8,
	next_chunk: i32,
}

// ---------------------------------------------------------------------------
// Persistent worker pool (created once, reused by every phase and every call).
//
// `threads` workers are spawned on the first call with that count and then park
// on `start_bar`; the calling (main) thread joins as worker 0, so only `n - 1`
// OS threads are ever created. A run is one
// `barrier_wait(start_bar)` -> `routine(data, worker_id)` ->
// `barrier_wait(done_bar)` round trip: no locks, no channels, and `done_bar` is
// the release/acquire edge that publishes every `Relaxed` atomic work-stealing
// write to the main thread.
// ---------------------------------------------------------------------------

@(private = "file")
E32P_Par_Routine :: proc(data: rawptr, worker_id: int)

@(private = "file")
E32P_Pool :: struct {
	threads:   []^thread.Thread,
	n:         int,
	start_bar: sync.Barrier,
	done_bar:  sync.Barrier,
	routine:   E32P_Par_Routine,
	data:      rawptr,
	shutdown:  bool,
	ready:     bool,
}

@(private = "file")
g_pool: E32P_Pool

// Reusable per-chunk / per-worker buffers: warm calls do zero malloc/free.
@(private = "file")
g_pchunks: [dynamic]E32P_Pass_Chunk

@(private = "file")
g_tchunks: [dynamic]E32P_Topo_Chunk

@(private = "file")
g_touts: [dynamic]Topo_Result

@(private = "file")
g_tscratch: [dynamic]E32P_Topo_Scratch

@(private = "file", cold)
e32p_pool_worker :: proc(p: ^E32P_Pool, worker_id: int) {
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
e32p_pool_shutdown :: proc() {
	if !g_pool.ready {
		return
	}
	if len(g_pool.threads) > 0 {
		g_pool.shutdown = true
		sync.barrier_wait(&g_pool.start_bar)
		for i in 0 ..< len(g_pool.threads) {
			if g_pool.threads[i] != nil {
				thread.join(g_pool.threads[i])
				thread.destroy(g_pool.threads[i])
			}
		}
		delete(g_pool.threads)
		g_pool.threads = nil
	}
	g_pool.shutdown = false
	g_pool.ready = false
	g_pool.n = 0
	g_pool.routine = nil
	g_pool.data = nil
}

@(private = "file")
e32p_pool_ensure :: proc(n: int) {
	nn := n
	if nn < 1 {
		nn = 1
	}
	if g_pool.ready && g_pool.n == nn {
		return
	}
	e32p_pool_shutdown()
	if nn <= 1 {
		g_pool.n = 1
		g_pool.ready = true
		return
	}
	sync.barrier_init(&g_pool.start_bar, nn)
	sync.barrier_init(&g_pool.done_bar, nn)
	g_pool.threads = make([]^thread.Thread, nn - 1)
	for i in 0 ..< nn - 1 {
		g_pool.threads[i] = thread.create_and_start_with_poly_data2(&g_pool, i + 1, e32p_pool_worker)
	}
	g_pool.n = nn
	g_pool.shutdown = false
	g_pool.ready = true
}

@(private = "file")
e32p_pool_run :: proc(n: int, data: rawptr, routine: E32P_Par_Routine) {
	if n <= 1 {
		routine(data, 0)
		return
	}
	if !g_pool.ready || g_pool.n != n {
		e32p_pool_ensure(n)
		if !g_pool.ready || g_pool.n != n || g_pool.n <= 1 {
			routine(data, 0)
			return
		}
	}
	g_pool.routine = routine
	g_pool.data = data
	sync.barrier_wait(&g_pool.start_bar)
	routine(data, 0)
	sync.barrier_wait(&g_pool.done_bar)
	g_pool.data = nil
}

// Optional teardown for the coordinator: no-op when the pool was never used.
e32_par_destroy :: proc() {
	e32p_pool_shutdown()
	for i in 0 ..< len(g_pchunks) {
		e32p_free_pass_chunk(&g_pchunks[i])
	}
	delete(g_pchunks)
	g_pchunks = nil
	delete(g_tchunks)
	g_tchunks = nil
	for i in 0 ..< len(g_touts) {
		delete(g_touts[i].layers)
		delete(g_touts[i].vertices)
		delete(g_touts[i].paths)
		delete(g_touts[i].path_verts)
		delete(g_touts[i].path_segs)
	}
	delete(g_touts)
	g_touts = nil
	for i in 0 ..< len(g_tscratch) {
		e32p_free_topo_scratch(&g_tscratch[i])
	}
	delete(g_tscratch)
	g_tscratch = nil
}

// ---------------------------------------------------------------------------
// Small helpers duplicated from `fused_e2e32.odin` (`@(private="file")` there).
// ---------------------------------------------------------------------------

@(private = "file", cold)
e32p_ensure :: proc(v: ^[dynamic]$T, n: u64) {
	cur := len(v^)
	if u64(cur) >= n {
		return
	}
	if resize(v, int(n)) != nil {
		return
	}
	for i in cur ..< int(n) {
		v[i] = T{}
	}
}

// Grow `arr` to `need` elements without the redundant zero-fill that
// `non_zero_resize` performs. Callers must fully write `[old_len, need)`
// before reading it. Returns false only if allocation fails.
@(private = "file")
e32p_grow_len :: #force_inline proc(arr: ^[dynamic]$T, need: int) -> bool {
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

@(private = "file", cold)
e32p_reset_stamps :: proc(ht: []Ht_Slot32) {
	for i in 0 ..< len(ht) {
		ht[i] = Ht_Slot32{}
	}
}

@(private = "file")
e32p_xy_hash_u64 :: #force_inline proc(xy: u64) -> u64 {
	// SplitMix-style finalizer on the packed `(x, y)` key: one 64-bit multiply
	// + one fold instead of two 32-bit multiplies, XOR and a 32-bit fold.
	h := xy * 0xbf58_476d_1ce4_e5b9
	return h ~ (h >> 32)
}

@(private = "file")
e32p_vid4 :: #force_inline proc(lid_prefix: u64, base_vi: u64) -> (u64, u64, u64, u64) {
	p :: u64(1099511628211)
	seed := (lid_prefix ~ 11) * p
	v0 := base_vi
	v1 := base_vi + 1
	v2 := base_vi + 2
	v3 := base_vi + 3
	if v3 < 16_777_216 {
		h0 := (seed ~ (v0 & 0xff)) * p
		h1 := (seed ~ (v1 & 0xff)) * p
		h2 := (seed ~ (v2 & 0xff)) * p
		h3 := (seed ~ (v3 & 0xff)) * p
		h0 = (h0 ~ ((v0 >> 8) & 0xff)) * p
		h1 = (h1 ~ ((v1 >> 8) & 0xff)) * p
		h2 = (h2 ~ ((v2 >> 8) & 0xff)) * p
		h3 = (h3 ~ ((v3 >> 8) & 0xff)) * p
		h0 = (h0 ~ ((v0 >> 16) & 0xff)) * p
		h1 = (h1 ~ ((v1 >> 16) & 0xff)) * p
		h2 = (h2 ~ ((v2 >> 16) & 0xff)) * p
		h3 = (h3 ~ ((v3 >> 16) & 0xff)) * p
		h0 = h0 * FT_FNV_P5
		h1 = h1 * FT_FNV_P5
		h2 = h2 * FT_FNV_P5
		h3 = h3 * FT_FNV_P5
		return h0 == 0 ? 1 : h0, h1 == 0 ? 1 : h1, h2 == 0 ? 1 : h2, h3 == 0 ? 1 : h3
	}
	return ft_stable_id_child(lid_prefix, 11, v0), ft_stable_id_child(lid_prefix, 11, v1), ft_stable_id_child(lid_prefix, 11, v2), ft_stable_id_child(lid_prefix, 11, v3)
}

@(private = "file")
e32p_i128_sign :: #force_inline proc(a: i128) -> i8 {
	if a < 0 {
		return -1
	}
	if a > 0 {
		return 1
	}
	return 0
}

// --- exact predicates for the slow span counter (fused_m1.odin equivalents) ---

// `fm1_plane_side_mag_order` with a native `i128` (exact, same ordering):
// compares `|z| * 1000` (exact `sig * 2^exp` decomposition) against `plane` um.
@(private = "file")
e32p_plane_side_mag_order :: proc(z_mag: f64, plane_mag_um: u64) -> i8 {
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
e32p_plane_side_exact :: proc(z: f64, plane_um: i64) -> i8 {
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
	ord := e32p_plane_side_mag_order(z_mag, p_mag_u)
	if z < 0.0 {
		return -ord
	}
	return ord
}

@(private = "file")
e32p_lower_bound_i64 :: proc(layers: []i64, key: i64) -> u64 {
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

// `fm1_slow_span_count` (private in `fused_m1.odin`).
@(private = "file")
e32p_slow_span_count :: proc(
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
			li2 := e32p_lower_bound_i64(lz, pkey)
			if li2 < layer_n && lz[li2] == pkey {
				diff[li2] = diff[li2] + 1
				diff[li2 + 1] = diff[li2 + 1] - 1
			}
			return
		}
	}
	min_k := i64(math.floor(min_s))
	max_k := i64(math.ceil(max_s))
	fl := e32p_lower_bound_i64(lz, min_k)
	el := e32p_lower_bound_i64(lz, max_k)
	if el < layer_n && lz[el] == max_k && max_s == f64(max_k) {
		max_z2 := math.max(az, math.max(bz, cz))
		if e32p_plane_side_exact(max_z2, max_k) == 1 {
			el = el + 1
		}
	}
	if el > fl {
		diff[fl] = diff[fl] + 1
		diff[el] = diff[el] - 1
	}
}

// --- exact fallback segment (port of `e2e_exact_seg`) ---

@(private = "file", cold)
e32p_exact_seg :: proc(
	a0x, a0y, a0z, a1x, a1y, a1z,
	b0x, b0y, b0z, b1x, b1y, b1z: f64,
	lz_f: f64,
) -> (i64, i64, i64, i64, bool, f64) {
	a0d := intrinsics.fused_mul_add(a0z, 1000.0, -lz_f)
	a1d := intrinsics.fused_mul_add(a1z, 1000.0, -lz_f)
	b0d := intrinsics.fused_mul_add(b0z, 1000.0, -lz_f)
	b1d := intrinsics.fused_mul_add(b1z, 1000.0, -lz_f)
	bel_a := math.abs(a0d)
	abv_a := math.abs(a1d)
	ta := math.min(bel_a, abv_a) / (bel_a + abv_a)
	fx0: f64 = 0.0
	fy0: f64 = 0.0
	if abv_a < bel_a || (abv_a == bel_a && a0d > 0.0) {
		fx0 = (a1x + ta * (a0x - a1x)) + 0.0
		fy0 = (a1y + ta * (a0y - a1y)) + 0.0
	} else {
		fx0 = (a0x + ta * (a1x - a0x)) + 0.0
		fy0 = (a0y + ta * (a1y - a0y)) + 0.0
	}
	bel_b := math.abs(b0d)
	abv_b := math.abs(b1d)
	tb := math.min(bel_b, abv_b) / (bel_b + abv_b)
	fx1: f64 = 0.0
	fy1: f64 = 0.0
	if abv_b < bel_b || (abv_b == bel_b && b0d > 0.0) {
		fx1 = (b1x + tb * (b0x - b1x)) + 0.0
		fy1 = (b1y + tb * (b0y - b1y)) + 0.0
	} else {
		fx1 = (b0x + tb * (b1x - b0x)) + 0.0
		fy1 = (b0y + tb * (b1y - b0y)) + 0.0
	}
	if fx0 == fx1 && fy0 == fy1 {
		return 0, 0, 0, 0, false, 0.0
	}
	x0_um := fx0 * 1000.0
	y0_um := fy0 * 1000.0
	x1_um := fx1 * 1000.0
	y1_um := fy1 * 1000.0
	sx0 := i64(round_half_away(x0_um))
	sy0 := i64(round_half_away(y0_um))
	sx1 := i64(round_half_away(x1_um))
	sy1 := i64(round_half_away(y1_um))
	em := math.max(
		math.max(math.abs(f64(sx0) - x0_um), math.abs(f64(sy0) - y0_um)),
		math.max(math.abs(f64(sx1) - x1_um), math.abs(f64(sy1) - y1_um)),
	)
	if sx0 == sx1 && sy0 == sy1 {
		return 0, 0, 0, 0, false, em
	}
	if sx1 < sx0 || (sx1 == sx0 && sy1 < sy0) {
		return sx1, sy1, sx0, sy0, true, em
	}
	return sx0, sy0, sx1, sy1, true, em
}

@(private = "file", cold)
e32p_exact_emit_tri :: proc(
	vx_v, vy_v, vz_v: []f64,
	ia, ib, ic: u64,
	upper: bool,
	lz_f: f64,
	li: u64,
	cur_mut: []u64,
	seg_mut: []E2e_Seg32,
) -> bool {
	lx := vx_v[ia]
	ly := vy_v[ia]
	lz_p := vz_v[ia]
	mx := vx_v[ib]
	my := vy_v[ib]
	mz_p := vz_v[ib]
	hx := vx_v[ic]
	hy := vy_v[ic]
	hz_p := vz_v[ic]
	if mz_p < lz_p {
		tx := lx
		ty := ly
		tz := lz_p
		lx = mx
		ly = my
		lz_p = mz_p
		mx = tx
		my = ty
		mz_p = tz
	}
	if hz_p < mz_p {
		tx := mx
		ty := my
		tz := mz_p
		mx = hx
		my = hy
		mz_p = hz_p
		hx = tx
		hy = ty
		hz_p = tz
		if mz_p < lz_p {
			tx2 := lx
			ty2 := ly
			tz2 := lz_p
			lx = mx
			ly = my
			lz_p = mz_p
			mx = tx2
			my = ty2
			mz_p = tz2
		}
	}
	ex0: i64
	ex1: i64
	ex2: i64
	ex3: i64
	ex_ok: bool
	if upper {
		ex0, ex1, ex2, ex3, ex_ok, _ = e32p_exact_seg(mx, my, mz_p, hx, hy, hz_p, lx, ly, lz_p, hx, hy, hz_p, lz_f)
	} else {
		ex0, ex1, ex2, ex3, ex_ok, _ = e32p_exact_seg(lx, ly, lz_p, mx, my, mz_p, lx, ly, lz_p, hx, hy, hz_p, lz_f)
	}
	if ex_ok {
		dst := cur_mut[li]
		seg_mut[dst] = E2e_Seg32 {
			x0 = i32(ex0),
			y0 = i32(ex1),
			x1 = i32(ex2),
			y1 = i32(ex3),
		}
		cur_mut[li] = dst + 1
		return true
	}
	return false
}

@(private = "file")
e32p_emit_run :: #force_inline proc(
	cx_a0, cy_a0, cx_b0, cy_b0: f64,
	dxa, dya, dxb, dyb: f64,
	vx_v, vy_v, vz_v: []f64,
	ia, ib, ic: u64,
	upper: bool,
	lz_v: []i64,
	fl, el: u64,
	cur_mut: []u64,
	seg_mut: []E2e_Seg32,
) -> (u64, u64, u64) {
	raw_inc := u64(0)
	col_inc := u64(0)
	fb_inc := u64(0)
	cx_a := cx_a0
	cy_a := cy_a0
	cx_b := cx_b0
	cy_b := cy_b0
	round_magic: f64 = 6755399441055744.0
	half_lim: f64 = 0.499999
	neg_lim: f64 = -0.499999
	for li in fl ..< el {
		rx0 := (cx_a + round_magic) - round_magic
		ry0 := (cy_a + round_magic) - round_magic
		rx1 := (cx_b + round_magic) - round_magic
		ry1 := (cy_b + round_magic) - round_magic
		da0 := rx0 - cx_a
		da1 := ry0 - cy_a
		db0 := rx1 - cx_b
		db1 := ry1 - cy_b
		raw_inc += 1
		if !(da0 >= neg_lim && da0 <= half_lim && da1 >= neg_lim && da1 <= half_lim &&
		     db0 >= neg_lim && db0 <= half_lim && db1 >= neg_lim && db1 <= half_lim) {
			fb_inc += 1
			if !e32p_exact_emit_tri(vx_v, vy_v, vz_v, ia, ib, ic, upper, f64(lz_v[li]), li, cur_mut, seg_mut) {
				col_inc += 1
			}
		} else {
			sx0 := i32(rx0)
			sy0 := i32(ry0)
			sx1 := i32(rx1)
			sy1 := i32(ry1)
			// Biasing `y` makes one signed 64-bit compare equal to the
			// lexicographic `(x, y)` order, so the (unpredictable) endpoint
			// swap becomes a branchless min/max.
			k0 := (i64(sx0) << 32) | i64(u32(sy0) ~ 0x8000_0000)
			k1 := (i64(sx1) << 32) | i64(u32(sy1) ~ 0x8000_0000)
			if k0 == k1 {
				col_inc += 1
			} else {
				dst := cur_mut[li]
				swap := k1 < k0
				seg_mut[dst] = E2e_Seg32 {
					x0 = swap ? sx1 : sx0,
					y0 = swap ? sy1 : sy0,
					x1 = swap ? sx0 : sx1,
					y1 = swap ? sy0 : sy1,
				}
				cur_mut[li] = dst + 1
			}
		}
		cx_a += dxa
		cy_a += dya
		cx_b += dxb
		cy_b += dyb
	}
	return raw_inc, col_inc, fb_inc
}

// ---------------------------------------------------------------------------
// Phase 1: per-chunk span counting (`e32_p1_range`).
// ---------------------------------------------------------------------------

@(private = "file")
e32p_p1_range :: proc(
	vx_v, vy_v, vz_v: []f64,
	ta_v, tb_v, tc_v: []u32,
	lz_v: []i64,
	v_n: u64,
	tri_lo, tri_hi, layer_n: u64,
	step: i64,
	inv_step: f64,
	z0_f: f64,
	z1_l: i64,
	z1_f, z_last_f, step_f: f64,
	seq_mesh: bool,
	ts_mut: []u32,
	diff_mut: []u64,
) -> i32 {
	n := tri_hi - tri_lo
	if u64(len(diff_mut)) < layer_n + 1 || u64(len(ts_mut)) < n {
		return -1
	}
	// Hoist every slice bound the hot loop touches so it can run unchecked.
	if seq_mesh {
		if u64(len(vz_v)) < tri_hi * 3 {
			return -1
		}
	} else {
		if u64(len(ta_v)) < tri_hi || u64(len(tb_v)) < tri_hi || u64(len(tc_v)) < tri_hi ||
		   u64(len(vz_v)) < v_n {
			return -1
		}
	}
	#no_bounds_check for lk in 0 ..< layer_n + 1 {
		diff_mut[lk] = 0
	}
	z0_f_m1 := z0_f - 1.0
	z_last_f_p1 := z_last_f + 1.0
	z1_f_p1 := z1_f + 1.0
	z_last_f_m1 := z_last_f - 1.0
	step_f_m1 := step_f - 1.0
	#no_bounds_check for off in 0 ..< n {
		az: f64 = 0.0
		bz: f64 = 0.0
		cz: f64 = 0.0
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
		if max_s < z0_f_m1 || min_s > z_last_f_p1 {
			ts_mut[off] = 0
			continue
		}
		if step > 0 && min_s >= z1_f_p1 && max_s <= z_last_f_m1 {
			q_min := i64((min_s - z1_f) * inv_step)
			lo_min := f64(z1_l + q_min * step)
			if min_s >= lo_min + 1.0 && min_s <= lo_min + step_f_m1 {
				q_max := i64((max_s - z1_f) * inv_step)
				lo_max := f64(z1_l + q_max * step)
				if max_s >= lo_max + 1.0 && max_s <= lo_max + step_f_m1 {
					if q_min == q_max {
						ts_mut[off] = 0
						continue
					}
					// `2 + q_min` / `2 + q_max` must both be non-negative before
					// the `u64` cast (a negative `q` would wrap to a huge index).
					if q_min >= -2 && q_max >= -2 {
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
							continue
						}
					}
				}
			}
		}
		ts_mut[off] = 0xffff_fffe
		e32p_slow_span_count(lz_v, layer_n, az, bz, cz, min_s, max_s, diff_mut)
	}
	return 0
}

// ---------------------------------------------------------------------------
// Phase 2: per-chunk slicing (`e32_p2_range`).
// ---------------------------------------------------------------------------

@(private = "file")
e32p_p2_range :: proc(
	vx_v, vy_v, vz_v: []f64,
	ta_v, tb_v, tc_v: []u32,
	lz_v: []i64,
	ts_v: []u32,
	tri_lo, tri_hi, layer_n: u64,
	step: i64,
	inv_step: f64,
	z1_l: i64,
	z1_f, z_last_f, step_f: f64,
	seq_mesh: bool,
	cur_mut: []u64,
	seg_mut: []E2e_Seg32,
) -> (i32, u64, u64, u64) {
	n := tri_hi - tri_lo
	fc_u := transmute(f64)FUSED_U_BITS
	fc_margin := (6.0 * 2.0 * 1_000_000_000_000.0) * fc_u
	fc_f64_min := transmute(f64)FUSED_MIN_NORMAL
	fc_area_k := 8.0 * fc_u
	raw_total := u64(0)
	col_total := u64(0)
	fb_total := u64(0)
	if u64(len(ts_v)) < n || u64(len(lz_v)) < layer_n || u64(len(cur_mut)) < layer_n {
		return -1, 0, 0, 0
	}
	if seq_mesh {
		if u64(len(vx_v)) < tri_hi * 3 || u64(len(vy_v)) < tri_hi * 3 || u64(len(vz_v)) < tri_hi * 3 {
			return -1, 0, 0, 0
		}
	} else {
		if u64(len(ta_v)) < tri_hi || u64(len(tb_v)) < tri_hi || u64(len(tc_v)) < tri_hi {
			return -1, 0, 0, 0
		}
	}
	// `seg_mut` is sized to the chunk's `ptot` by `e32p_pass_chunk` before this
	// call (`e32p_ensure(&ch.seg_c, ptot)`), and every `dst = cur_mut[li]` stays
	// below that prefix-sum total, so the unchecked loop below is in bounds.
	v_lim := u64(len(vx_v))
	if u64(len(vy_v)) < v_lim {
		v_lim = u64(len(vy_v))
	}
	if u64(len(vz_v)) < v_lim {
		v_lim = u64(len(vz_v))
	}
	z1_f_p1 := z1_f + 1.0
	z_last_f_m1 := z_last_f - 1.0
	step_f_m1 := step_f - 1.0
	#no_bounds_check for off in 0 ..< n {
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
			if ia >= v_lim || ib >= v_lim || ic >= v_lim {
				return -1, 0, 0, 0
			}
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

		abx_f := x1 - x0
		aby_f := y1 - y0
		acx_f := x2 - x0
		acy_f := y2 - y0
		lxy_f := abx_f * acy_f
		rxy_f := aby_f * acx_f
		tri_has_area := math.abs(lxy_f - rxy_f) > math.max(fc_f64_min, fc_area_k * (math.abs(lxy_f) + math.abs(rxy_f)))
		if !tri_has_area {
			abz_f := z1 - z0
			acz_f := z2 - z0
			lyz_f := aby_f * acz_f
			ryz_f := abz_f * acy_f
			lzx_f := abz_f * acx_f
			rzx_f := abx_f * acz_f
			tri_has_area =
				(math.abs(lyz_f - ryz_f) > math.max(fc_f64_min, fc_area_k * (math.abs(lyz_f) + math.abs(ryz_f)))) ||
				(math.abs(lzx_f - rzx_f) > math.max(fc_f64_min, fc_area_k * (math.abs(lzx_f) + math.abs(rzx_f))))
		}

		fl := u64(0)
		el := u64(0)
		if packed < 0xffff_fffe {
			fl = u64(packed >> 12)
			el = fl + u64(packed & 0x0fff)
			if tri_has_area && step > 0 {
				lx := x0
				ly := y0
				lz_p := z0
				mx := x1
				my := y1
				mz_p := z1
				hx := x2
				hy := y2
				hz_p := z2
				if mz_p < lz_p {
					tx := lx
					ty := ly
					tz := lz_p
					lx = mx
					ly = my
					lz_p = mz_p
					mx = tx
					my = ty
					mz_p = tz
				}
				if hz_p < mz_p {
					tx := mx
					ty := my
					tz := mz_p
					mx = hx
					my = hy
					mz_p = hz_p
					hx = tx
					hy = ty
					hz_p = tz
					if mz_p < lz_p {
						tx2 := lx
						ty2 := ly
						tz2 := lz_p
						lx = mx
						ly = my
						lz_p = mz_p
						mx = tx2
						my = ty2
						mz_p = tz2
					}
				}
				sz_mid := mz_p * 1000.0
				mid_safe := false
				split := fl
				if sz_mid >= z1_f_p1 && sz_mid <= z_last_f_m1 {
					q_mid := i64((sz_mid - z1_f) * inv_step)
					lo_mid := f64(z1_l + q_mid * step)
					if sz_mid >= lo_mid + 1.0 && sz_mid <= lo_mid + step_f_m1 {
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
					dz_lh := hz_p - lz_p
					if split > fl {
						inv_lh := 1.0 / dz_lh
						inv_lm := 1.0 / (mz_p - lz_p)
						sx_lh := (hx - lx) * inv_lh
						sy_lh := (hy - ly) * inv_lh
						sx_lm := (mx - lx) * inv_lm
						sy_lm := (my - ly) * inv_lm
						lz0_f := f64(lz_v[fl])
						dz0 := lz0_f - lz_p * 1000.0
						lx1000 := lx * 1000.0
						ly1000 := ly * 1000.0
						r0_0, r0_1, r0_2 := e32p_emit_run(
							lx1000 + dz0 * sx_lm, ly1000 + dz0 * sy_lm,
							lx1000 + dz0 * sx_lh, ly1000 + dz0 * sy_lh,
							sx_lm * step_f, sy_lm * step_f, sx_lh * step_f, sy_lh * step_f,
							vx_v, vy_v, vz_v, ia, ib, ic, false,
							lz_v, fl, split, cur_mut, seg_mut,
						)
						raw_total += r0_0
						col_total += r0_1
						fb_total += r0_2
						if el > split {
							inv_mh := 1.0 / (hz_p - mz_p)
							sx_mh := (hx - mx) * inv_mh
							sy_mh := (hy - my) * inv_mh
							lzs_f := f64(lz_v[split])
							dz_a1 := lzs_f - mz_p * 1000.0
							dz_b1 := lzs_f - lz_p * 1000.0
							r1_0, r1_1, r1_2 := e32p_emit_run(
								mx * 1000.0 + dz_a1 * sx_mh, my * 1000.0 + dz_a1 * sy_mh,
								lx1000 + dz_b1 * sx_lh, ly1000 + dz_b1 * sy_lh,
								sx_mh * step_f, sy_mh * step_f, sx_lh * step_f, sy_lh * step_f,
								vx_v, vy_v, vz_v, ia, ib, ic, true,
								lz_v, split, el, cur_mut, seg_mut,
							)
							raw_total += r1_0
							col_total += r1_1
							fb_total += r1_2
						}
					} else if el > split {
						inv_lh := 1.0 / dz_lh
						inv_mh := 1.0 / (hz_p - mz_p)
						sx_lh := (hx - lx) * inv_lh
						sy_lh := (hy - ly) * inv_lh
						sx_mh := (hx - mx) * inv_mh
						sy_mh := (hy - my) * inv_mh
						lzs_f := f64(lz_v[split])
						dz_a1 := lzs_f - mz_p * 1000.0
						dz_b1 := lzs_f - lz_p * 1000.0
						r1_0, r1_1, r1_2 := e32p_emit_run(
							mx * 1000.0 + dz_a1 * sx_mh, my * 1000.0 + dz_a1 * sy_mh,
							lx * 1000.0 + dz_b1 * sx_lh, ly * 1000.0 + dz_b1 * sy_lh,
							sx_mh * step_f, sy_mh * step_f, sx_lh * step_f, sy_lh * step_f,
							vx_v, vy_v, vz_v, ia, ib, ic, true,
							lz_v, split, el, cur_mut, seg_mut,
						)
						raw_total += r1_0
						col_total += r1_1
						fb_total += r1_2
					}
					continue
				}
			}
		} else {
			sd0, sd1, sd2, _ := fm1_slow_span_decode(lz_v, layer_n, packed, x0, x1, x2, y0, y1, y2, z0, z1, z2)
			if sd2 != 0 {
				continue
			}
			fl = sd0
			el = sd1
			// Keep the unchecked `lz_v` / `cur_mut` access below in bounds even
			// if `lz_v` is longer than `layer_n`.
			if fl >= layer_n || el > layer_n {
				continue
			}
		}

		for li in fl ..< el {
			lz := lz_v[li]
			lz_f := f64(lz)
			d0 := intrinsics.fused_mul_add(z0, 1000.0, -lz_f)
			d1 := intrinsics.fused_mul_add(z1, 1000.0, -lz_f)
			d2 := intrinsics.fused_mul_add(z2, 1000.0, -lz_f)
			fx0: f64 = 0.0
			fy0: f64 = 0.0
			fx1: f64 = 0.0
			fy1: f64 = 0.0
			emit := false
			if tri_has_area && math.abs(d0) > fc_margin && math.abs(d1) > fc_margin && math.abs(d2) > fc_margin {
				mask_f := u32(0)
				if d0 > 0.0 {
					mask_f |= 1
				}
				if d1 > 0.0 {
					mask_f |= 2
				}
				if d2 > 0.0 {
					mask_f |= 4
				}
				if mask_f == 0 || mask_f == 7 {
					continue
				}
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
					b0x = x1
					b0y = y1
					b0d = d1
					b1x = x2
					b1y = y2
					b1d = d2
				} else if mask_f == 3 || mask_f == 4 {
					a0x = x1
					a0y = y1
					a0d = d1
					a1x = x2
					a1y = y2
					a1d = d2
				}
				bel_a := math.abs(a0d)
				abv_a := math.abs(a1d)
				ta := math.min(bel_a, abv_a) / (bel_a + abv_a)
				if abv_a < bel_a || (abv_a == bel_a && a0d > 0.0) {
					fx0 = (a1x + ta * (a0x - a1x)) + 0.0
					fy0 = (a1y + ta * (a0y - a1y)) + 0.0
				} else {
					fx0 = (a0x + ta * (a1x - a0x)) + 0.0
					fy0 = (a0y + ta * (a1y - a0y)) + 0.0
				}
				bel_b := math.abs(b0d)
				abv_b := math.abs(b1d)
				tb := math.min(bel_b, abv_b) / (bel_b + abv_b)
				if abv_b < bel_b || (abv_b == bel_b && b0d > 0.0) {
					fx1 = (b1x + tb * (b0x - b1x)) + 0.0
					fy1 = (b1y + tb * (b0y - b1y)) + 0.0
				} else {
					fx1 = (b0x + tb * (b1x - b0x)) + 0.0
					fy1 = (b0y + tb * (b1y - b0y)) + 0.0
				}
				if fx0 == fx1 && fy0 == fy1 {
					continue
				}
				emit = true
			} else {
				si0, si1, si2, si3, _, _, si6, _ := fm1_slow_intersect(x0, x1, x2, y0, y1, y2, z0, z1, z2, lz)
				if si6 == 1 {
					fx0 = si0
					fy0 = si1
					fx1 = si2
					fy1 = si3
					emit = true
				} else if si6 >= 254 {
					return -12, 0, 0, 0
				}
			}
			if !emit {
				continue
			}
			raw_total += 1
			sx0 := i32(round_half_away(fx0 * 1000.0))
			sy0 := i32(round_half_away(fy0 * 1000.0))
			sx1 := i32(round_half_away(fx1 * 1000.0))
			sy1 := i32(round_half_away(fy1 * 1000.0))
			if sx0 == sx1 && sy0 == sy1 {
				col_total += 1
				continue
			}
			dst := cur_mut[li]
			if sx1 < sx0 || (sx1 == sx0 && sy1 < sy0) {
				seg_mut[dst] = E2e_Seg32 {
					x0 = sx1,
					y0 = sy1,
					x1 = sx0,
					y1 = sy0,
				}
			} else {
				seg_mut[dst] = E2e_Seg32 {
					x0 = sx0,
					y0 = sy0,
					x1 = sx1,
					y1 = sy1,
				}
			}
			cur_mut[li] = dst + 1
		}
	}
	return 0, raw_total, col_total, fb_total
}

// ---------------------------------------------------------------------------
// Clustering / ranking / adjacency (duplicated from `fused_e2e32.odin`).
// ---------------------------------------------------------------------------

@(private = "file")
e32p_cluster_layer_chunks :: proc(
	pchunks: []E32P_Pass_Chunk,
	actual_p: int,
	li: u64,
	cnt: u64,
	mask: u64,
	cur_stamp: u32,
	ht: []Ht_Slot32,
	ux, uy: []i32,
	seg_ab: []u64,
	vl: []E32P_Vlink,
) -> (u64, i32, i32, i32, i32) {
	need_u := cnt * 2
	if u64(len(vl)) < need_u || u64(len(seg_ab)) < cnt || u64(len(ux)) < need_u || u64(len(uy)) < need_u || u64(len(ht)) <= mask {
		return 0xffff_ffff_ffff_ffff, 0, 0, 0, 0
	}
	if actual_p < 0 || actual_p > len(pchunks) {
		return 0xffff_ffff_ffff_ffff, 0, 0, 0, 0
	}
	pchunks_s := pchunks[:actual_p]
	nv_u32 := u32(0)
	min_x: i32 = 0
	max_x: i32 = 0
	min_y: i32 = 0
	max_y: i32 = 0
	out_k := u64(0)

	// Seed the bounding box from the first non-empty chunk so the hot
	// per-vertex path needs no "is this the first vertex?" branch.
	box_seeded := false
	#no_bounds_check for ci in 0 ..< actual_p {
		ch := &pchunks_s[ci]
		if u64(len(ch.cnt_c)) <= li || u64(len(ch.lo_c)) <= li {
			return 0xffff_ffff_ffff_ffff, 0, 0, 0, 0
		}
		if u64(ch.cnt_c[li]) == 0 {
			continue
		}
		src_lo := ch.lo_c[li]
		segs := ch.seg_c[:]
		if u64(len(segs)) <= src_lo {
			return 0xffff_ffff_ffff_ffff, 0, 0, 0, 0
		}
		sg := segs[src_lo]
		min_x = sg.x0
		max_x = sg.x0
		min_y = sg.y0
		max_y = sg.y0
		box_seeded = true
		break
	}
	if !box_seeded {
		return 0, 0, 0, 0, 0
	}

	// Zero-copy stitch: walk the pass-2 chunks in chunk (triangle) order and
	// insert straight into the shared hash table + the pre-sized output slices.
	// Each chunk owns a disjoint `[src_lo, src_lo + src_cnt)` run of layer
	// `li`, so this reproduces the exact 1T vertex numbering and the exact
	// `seg_ab` order without ever materializing a `seg_buf`.
	#no_bounds_check for ci in 0 ..< actual_p {
		ch := &pchunks_s[ci]
		src_lo := ch.lo_c[li]
		src_cnt := u64(ch.cnt_c[li])
		if src_cnt == 0 {
			continue
		}
		segs := ch.seg_c[:]
		dst_end := out_k + src_cnt
		if u64(len(segs)) < src_lo + src_cnt || dst_end > cnt {
			return 0xffff_ffff_ffff_ffff, 0, 0, 0, 0
		}
		s_slice := segs[src_lo:src_lo + src_cnt]
		ab_s := seg_ab[out_k:dst_end]
		#no_bounds_check for k in 0 ..< src_cnt {
			sg := s_slice[k]
			x0 := sg.x0
			y0 := sg.y0
			x1 := sg.x1
			y1 := sg.y1
			// "New vertex or already seen" is close to a coin flip on closed
			// contours, so both outcomes share one branchless path: the
			// next free vertex record is written speculatively at `nv_u32`
			// and only kept (`nv_u32 += 1`) when the slot was empty. At most
			// `2 * cnt - 1` vertices exist before any endpoint, so the
			// speculative index is always `< need_u`. The only branch left
			// is the rarely taken "occupied by another key" probe step.
			xy0 := (u64(u32(x0)) << 32) | u64(u32(y0))
			xy1 := (u64(u32(x1)) << 32) | u64(u32(y1))
			ku := u32(out_k + k)
			// A repeated point is already inside the box: no-op on a hit.
			min_x = min(min_x, x0, x1)
			max_x = max(max_x, x0, x1)
			min_y = min(min_y, y0, y1)
			max_y = max(max_y, y0, y1)

			slot := e32p_xy_hash_u64(xy0) & mask
			s0 := ht[slot]
			for (u32(s0.stamp == cur_stamp) & u32(s0.xy != xy0)) != 0 {
				slot = (slot + 1) & mask
				s0 = ht[slot]
			}
			new0 := s0.stamp != cur_stamp
			va := new0 ? nv_u32 : s0.val
			ux[nv_u32] = x0
			uy[nv_u32] = y0
			vl[nv_u32] = E32P_Vlink{first = ku}
			ht[slot] = Ht_Slot32{xy = xy0, val = va, stamp = cur_stamp}
			nv_u32 += u32(new0)

			// Loaded after the first endpoint's store, so a shared slot is seen.
			slot1 := e32p_xy_hash_u64(xy1) & mask
			s1 := ht[slot1]
			for (u32(s1.stamp == cur_stamp) & u32(s1.xy != xy1)) != 0 {
				slot1 = (slot1 + 1) & mask
				s1 = ht[slot1]
			}
			new1 := s1.stamp != cur_stamp
			vb := new1 ? nv_u32 : s1.val
			ux[nv_u32] = x1
			uy[nv_u32] = y1
			vl[nv_u32] = E32P_Vlink{first = ku}
			ht[slot1] = Ht_Slot32{xy = xy1, val = vb, stamp = cur_stamp}
			nv_u32 += u32(new1)

			la := &vl[va]
			la.nb ~= vb
			la.sg ~= ku
			la.deg += 1
			lb := &vl[vb]
			lb.nb ~= va
			lb.sg ~= ku
			lb.deg += 1
			ab_s[k] = (u64(va) << 32) | u64(vb)
		}
		out_k = dst_end
	}
	return u64(nv_u32), min_x, max_x, min_y, max_y
}

// Packed `(x, y)` from a sort key `(x - min_x) << 44 | (y - min_y) << 24 | id`.
@(private = "file")
e32p_key_xy :: #force_inline proc(key: u64, min_x, min_y: i32) -> u64 {
	x := u32(min_x) + u32(key >> 44)
	y := u32(min_y) + u32((key >> 24) & 0x000f_ffff)
	return (u64(x) << 32) | u64(y)
}

@(private = "file")
e32p_pack_verts :: proc(
	uord, uinv: []u32,
	keys, tmp: []u64,
	ux, uy: []i32,
	nv: u64,
	min_x: i32,
	min_y: i32,
	x_span, y_span: u64,
) -> bool {
	if nv == 0 {
		return true
	}
	if nv > 16_777_215 || x_span > 1_048_575 || y_span > 1_048_575 {
		return false
	}
	if u64(len(keys)) < nv || u64(len(tmp)) < nv || u64(len(uord)) < nv || u64(len(uinv)) < nv || u64(len(ux)) < nv || u64(len(uy)) < nv {
		return false
	}
	for i in 0 ..< nv {
		xk := u64(i64(ux[i]) - i64(min_x))
		yk := u64(i64(uy[i]) - i64(min_y))
		keys[i] = (xk << 44) | (yk << 24) | i
	}
	// On success `keys[r]` holds the packed `(x, y)` of rank `r`, decoded from
	// the sorted key itself instead of gathering `ux` / `uy` through `uord`.
	if nv == 1 {
		uord[0] = 0
		uinv[0] = 0
		keys[0] = (u64(u32(ux[0])) << 32) | u64(u32(uy[0]))
		return true
	}
	if nv < 64 {
		for a in 1 ..< nv {
			kv := keys[a]
			kk := kv >> 24
			j := a
			for j > 0 && (keys[j - 1] >> 24) > kk {
				keys[j] = keys[j - 1]
				j -= 1
			}
			keys[j] = kv
		}
		for r in 0 ..< nv {
			key := keys[r]
			u := u32(key & 0x00ff_ffff)
			uord[r] = u
			uinv[u64(u)] = u32(r)
			keys[r] = e32p_key_xy(key, min_x, min_y)
		}
		return true
	}
	span40 := (x_span << 20) | y_span
	sig := u64(0)
	if span40 != 0 {
		sig = 64 - u64(bits.leading_zeros(span40))
	}
	if nv < 512 {
		sh8 := sig > 8 ? sig - 8 : u64(0)
		shift8 := 24 + sh8
		bcnt8: [256]u32
		for i in 0 ..< nv {
			b := (keys[i] >> shift8) & 255
			bcnt8[b] += 1
		}
		acc8 := u32(0)
		for b in 0 ..< 256 {
			c := bcnt8[b]
			bcnt8[b] = acc8
			acc8 += c
		}
		for i in 0 ..< nv {
			k := keys[i]
			b := (k >> shift8) & 255
			p := u64(bcnt8[b])
			tmp[p] = k
			bcnt8[b] += 1
		}
		lo_b := u64(0)
		for b in 0 ..< 256 {
			hi_b := u64(bcnt8[b])
			m := hi_b - lo_b
			if m > 1 {
				if m <= 24 {
					for a in (lo_b + 1) ..< hi_b {
						kv := tmp[a]
						kk := kv >> 24
						j := a
						for j > lo_b && (tmp[j - 1] >> 24) > kk {
							tmp[j] = tmp[j - 1]
							j -= 1
						}
						tmp[j] = kv
					}
				} else {
					ft_qsort_u64_keys(tmp, lo_b, hi_b)
				}
			}
			lo_b = hi_b
		}
		for r in 0 ..< nv {
			key := tmp[r]
			u := u32(key & 0x00ff_ffff)
			uord[r] = u
			uinv[u64(u)] = u32(r)
			keys[r] = e32p_key_xy(key, min_x, min_y)
		}
		return true
	}
	sh := sig > 10 ? sig - 10 : u64(0)
	shift := 24 + sh
	bcnt: [1024]u32
	for i in 0 ..< nv {
		b := (keys[i] >> shift) & 1023
		bcnt[b] += 1
	}
	acc := u32(0)
	for b in 0 ..< 1024 {
		c := bcnt[b]
		bcnt[b] = acc
		acc += c
	}
	for i in 0 ..< nv {
		k := keys[i]
		b := (k >> shift) & 1023
		p := u64(bcnt[b])
		tmp[p] = k
		bcnt[b] += 1
	}
	lo_b := u64(0)
	for b in 0 ..< 1024 {
		hi_b := u64(bcnt[b])
		m := hi_b - lo_b
		if m > 1 {
			if m <= 24 {
				for a in (lo_b + 1) ..< hi_b {
					kv := tmp[a]
					kk := kv >> 24
					j := a
					for j > lo_b && (tmp[j - 1] >> 24) > kk {
						tmp[j] = tmp[j - 1]
						j -= 1
					}
					tmp[j] = kv
				}
			} else {
				ft_qsort_u64_keys(tmp, lo_b, hi_b)
			}
		}
		lo_b = hi_b
	}
	for r in 0 ..< nv {
		key := tmp[r]
		u := u32(key & 0x00ff_ffff)
		uord[r] = u
		uinv[u64(u)] = u32(r)
		keys[r] = e32p_key_xy(key, min_x, min_y)
	}
	return true
}

@(private = "file", cold)
e32p_sort_verts_fallback :: proc(uord: []u32, ux, uy: []i32, n: u64) {
	ix := make([]i64, int(n))
	defer delete(ix)
	iy := make([]i64, int(n))
	defer delete(iy)
	for k in 0 ..< n {
		ix[k] = i64(ux[k])
		iy[k] = i64(uy[k])
	}
	ft_sort_verts(uord, ix, iy, n)
}

// Every vertex of the layer has degree exactly 2.
@(private = "file")
e32p_all_deg2 :: proc(vl: []E32P_Vlink) -> bool {
	bad := u32(0)
	for i in 0 ..< len(vl) {
		bad |= vl[i].deg ~ 2
	}
	return bad == 0
}

// All-degree-2 layer (`nv == cnt`). `rxy` is in rank order; `ux`, `uy`, `uinv`,
// `seg_ab` and `vl` are in first-seen vertex numbering, so the walk needs no
// remap pass. `Acc` is the area accumulator: `i64` when it cannot overflow,
// else `i128`.
@(private = "file")
e32p_topo_pure_layer :: proc(
	$Acc: typeid,
	lid_prefix: u64,
	li_u32: u32,
	base, cnt, nv: u64,
	v_off, p_off: u64,
	ux, uy: []i32,
	uord, uinv: []u32,
	seg_ab: []u64,
	vl: []E32P_Vlink,
	rxy: []u64,
	out: ^Topo_Result,
) -> u64 {
	if nv != cnt || u64(len(vl)) < nv || u64(len(uord)) < nv || u64(len(uinv)) < nv ||
	   u64(len(rxy)) < nv || u64(len(ux)) < nv || u64(len(uy)) < nv ||
	   u64(len(seg_ab)) < cnt {
		return 0xffff_ffff_ffff_ffff
	}
	pv_base := u64(len(out.path_verts))
	ps_base := u64(len(out.path_segs))
	v_end := v_off + nv
	pv_end := pv_base + cnt
	ps_end := ps_base + cnt
	if !e32p_grow_len(&out.vertices, int(v_end)) ||
	   !e32p_grow_len(&out.path_verts, int(pv_end)) ||
	   !e32p_grow_len(&out.path_segs, int(ps_end)) {
		return 0xffff_ffff_ffff_ffff
	}
	v_dst := out.vertices[v_off:v_end]
	pv_dst := out.path_verts[pv_base:pv_end]
	ps_dst := out.path_segs[ps_base:ps_end]
	vi := u64(0)
	for vi + 4 <= nv {
		p0 := rxy[vi]
		p1 := rxy[vi + 1]
		p2 := rxy[vi + 2]
		p3 := rxy[vi + 3]
		x0 := i32(u32(p0 >> 32))
		y0 := i32(u32(p0))
		x1 := i32(u32(p1 >> 32))
		y1 := i32(u32(p1))
		x2 := i32(u32(p2 >> 32))
		y2 := i32(u32(p2))
		x3 := i32(u32(p3 >> 32))
		y3 := i32(u32(p3))
		id0, id1, id2, id3 := e32p_vid4(lid_prefix, vi)
		v_dst[vi] = Topo_Vertex{id = id0, x = i64(x0), y = i64(y0), layer_index = li_u32, degree = 2}
		v_dst[vi + 1] = Topo_Vertex{id = id1, x = i64(x1), y = i64(y1), layer_index = li_u32, degree = 2}
		v_dst[vi + 2] = Topo_Vertex{id = id2, x = i64(x2), y = i64(y2), layer_index = li_u32, degree = 2}
		v_dst[vi + 3] = Topo_Vertex{id = id3, x = i64(x3), y = i64(y3), layer_index = li_u32, degree = 2}
		vi += 4
	}
	for vi < nv {
		p := rxy[vi]
		vx := i32(u32(p >> 32))
		vy := i32(u32(p))
		v_dst[vi] = Topo_Vertex {
			id          = ft_stable_id_child(lid_prefix, 11, vi),
			x           = i64(vx),
			y           = i64(vy),
			layer_index = li_u32,
			degree      = 2,
		}
		vi += 1
	}
	degen_inc := u64(0)
	local_loop_id := u64(0)
	step_i := u64(0)
	sentinel: u32 = 0xffff_ffff

	// Every vertex is on exactly one cycle and is visited once, so the walks
	// below write exactly `nv == cnt` entries of `pv_dst` / `ps_dst`.
	v_off32 := u32(v_off)
	base32 := u32(base)
	for start_r in 0 ..< nv {
		start_v := uord[start_r]
		sl := vl[start_v]
		if sl.first == sentinel {
			continue
		}
		// Leave towards the lower-ranked neighbour (ties: the lower segment).
		s0 := sl.first
		ab0 := seg_ab[s0]
		n0 := u32(ab0 >> 32) ~ u32(ab0) ~ start_v
		n1 := sl.nb ~ n0
		use_n1 := uinv[n1] < uinv[n0]
		cur_s := use_n1 ? sl.sg ~ s0 : s0
		next_v := use_n1 ? n1 : n0
		vl[start_v].first = sentinel
		step_0 := step_i
		pv_off := pv_base + step_i
		ps_off := ps_base + step_i
		cur_v := start_v
		area: Acc = 0
		px := i64(ux[start_v])
		py := i64(uy[start_v])
		for {
			pv_dst[step_i] = v_off32 + uinv[cur_v]
			ps_dst[step_i] = base32 + cur_s
			step_i += 1
			nx := i64(ux[next_v])
			ny := i64(uy[next_v])
			area += Acc(px) * Acc(ny) - Acc(py) * Acc(nx)
			px = nx
			py = ny
			if next_v == start_v {
				break
			}
			l := &vl[next_v]
			after := l.nb ~ cur_v
			cur_s ~= l.sg
			l.first = sentinel
			cur_v = next_v
			next_v = after
		}
		seg_cnt := u32(step_i - step_0)
		pid := ft_stable_id_child(lid_prefix, 7, local_loop_id)
		local_loop_id += 1
		w: i8 = 0
		area_out: i128 = 0
		if seg_cnt >= 3 {
			area_out = i128(area)
			w = e32p_i128_sign(area_out)
		}
		pkind: u8 = 1
		if w == 0 {
			degen_inc += 1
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
	append(
		&out.layers,
		Topo_Layer {
			vertex_offset = v_off,
			vertex_count = u32(nv),
			path_offset = p_off,
			path_count = u32(u64(len(out.paths)) - p_off),
		},
	)
	return degen_inc
}

@(private = "file")
e32p_cross_term :: #force_inline proc(ax, ay, bx, by: i64) -> i128 {
	lim :: i64(1_000_000_000)
	if ax >= -lim && ax <= lim && ay >= -lim && ay <= lim &&
	   bx >= -lim && bx <= lim && by >= -lim && by <= lim {
		return i128(ax * by - ay * bx)
	}
	return i128(ax) * i128(by) - i128(ay) * i128(bx)
}

@(private = "file", cold)
e32p_topo_general_layer :: proc(
	lid_prefix: u64,
	li_u32: u32,
	base, cnt, nv: u64,
	v_off, p_off: u64,
	vis_mark: u8,
	ux, uy: []i32,
	uord, uinv: []u32,
	seg_ab: []u64,
	deg, csr_off, csr_cur, csr_seg, csr_nb: []u32,
	walk_next, walk_seg: []u32,
	vis: []u8,
	rxy: []u64,
	out: ^Topo_Result,
) -> (i32, u64, u64, u64) {
	e2 := cnt * 2
	if nv > u64(len(uinv)) || nv + 1 > u64(len(csr_off)) || nv > u64(len(csr_cur)) ||
	   nv > u64(len(deg)) || nv > u64(len(walk_next)) || nv > u64(len(walk_seg)) ||
	   e2 > u64(len(csr_seg)) || e2 > u64(len(csr_nb)) || cnt > u64(len(seg_ab)) ||
	   cnt > u64(len(vis)) || nv > u64(len(uord)) ||
	   nv > u64(len(ux)) || nv > u64(len(uy)) || nv > u64(len(rxy)) {
		return -1, 0, 0, 0
	}
	for vi in 0 ..< nv {
		deg[vi] = 0
		walk_next[vi] = 0
		walk_seg[vi] = 0
	}
	for k in 0 ..< cnt {
		ab := seg_ab[k]
		va := u64(uinv[ab >> 32])
		vb := u64(uinv[ab & 0xffff_ffff])
		seg_ab[k] = (va << 32) | vb
		deg[va] += 1
		deg[vb] += 1
	}
	acc := u32(0)
	nm_inc := u64(0)
	for vi in 0 ..< nv {
		csr_off[vi] = acc
		csr_cur[vi] = acc
		d := deg[vi]
		if d > 2 {
			nm_inc += 1
		}
		acc += d
		old := u64(uord[vi])
		vx := ux[old]
		vy := uy[old]
		rxy[vi] = (u64(u32(vx)) << 32) | u64(u32(vy))
		append(
			&out.vertices,
			Topo_Vertex {
				id = ft_stable_id_child(lid_prefix, 11, vi),
				x = i64(vx),
				y = i64(vy),
				layer_index = li_u32,
				degree = d,
			},
		)
	}
	csr_off[nv] = acc
	for k in 0 ..< cnt {
		ab := seg_ab[k]
		va := ab >> 32
		vb := ab & 0xffff_ffff
		ku := u32(k)
		p := u64(csr_cur[va])
		csr_seg[p] = ku
		csr_nb[p] = u32(vb)
		csr_cur[va] = u32(p + 1)
		q := u64(csr_cur[vb])
		csr_seg[q] = ku
		csr_nb[q] = u32(va)
		csr_cur[vb] = u32(q + 1)
	}
	open_inc := u64(0)
	degen_inc := u64(0)
	segs_emitted := u64(0)
	local_loops := u64(0)
	local_chains := u64(0)
	cursor0 := u64(0)
	cursor1 := u64(0)
	for segs_emitted < cnt {
		start_v := u64(0)
		found_start := false
		for cursor0 < nv {
			if deg[cursor0] == 1 {
				s0 := u64(csr_seg[u64(csr_off[cursor0])])
				if vis[s0] != vis_mark {
					start_v = cursor0
					found_start = true
					break
				}
			}
			cursor0 += 1
		}
		if !found_start {
			for cursor1 < nv {
				os := u64(csr_off[cursor1])
				oe := u64(csr_off[cursor1 + 1])
				has_u := false
				for sc in os ..< oe {
					if vis[u64(csr_seg[sc])] != vis_mark {
						has_u = true
						break
					}
				}
				if has_u {
					start_v = cursor1
					found_start = true
					break
				}
				cursor1 += 1
			}
		}
		if !found_start {
			break
		}
		cur_v := start_v
		for {
			os := u64(csr_off[cur_v])
			oe := u64(csr_off[cur_v + 1])
			best_seg := u64(0)
			best_nv := u64(0)
			has_best := false
			for sc in os ..< oe {
				cs := u64(csr_seg[sc])
				if vis[cs] == vis_mark {
					continue
				}
				cnv := u64(csr_nb[sc])
				if !has_best || cnv < best_nv {
					best_seg = cs
					best_nv = cnv
					has_best = true
				}
			}
			if !has_best {
				if cur_v != start_v {
					pv_st := u64(len(out.path_verts))
					ps_st := u64(len(out.path_segs))
					ev := start_v
					for {
						append(&out.path_verts, u32(v_off + ev))
						wn := walk_next[ev]
						if wn == 0 {
							break
						}
						append(&out.path_segs, u32(base + u64(walk_seg[ev])))
						walk_next[ev] = 0
						walk_seg[ev] = 0
						ev = u64(wn - 1)
					}
					sc_c := u64(len(out.path_segs)) - ps_st
					segs_emitted += sc_c
					cid := ft_stable_id_child(lid_prefix, 12, local_chains)
					local_chains += 1
					open_inc += 1
					append(
						&out.paths,
						Topo_Path {
							area = 0,
							id = cid,
							vertex_offset = pv_st,
							segment_offset = ps_st,
							layer_index = li_u32,
							vertex_count = u32(u64(len(out.path_verts)) - pv_st),
							segment_count = u32(sc_c),
							kind = 2,
							winding = 0,
						},
					)
				}
				break
			}
			vis[best_seg] = vis_mark
			walk_next[cur_v] = u32(best_nv + 1)
			walk_seg[cur_v] = u32(best_seg)
			if walk_next[best_nv] != 0 {
				pv_st2 := u64(len(out.path_verts))
				ps_st2 := u64(len(out.path_segs))
				ev2 := best_nv
				area: i128 = 0
				fx: i64 = 0
				fy: i64 = 0
				px: i64 = 0
				py: i64 = 0
				first_pt := true
				for {
					append(&out.path_verts, u32(v_off + ev2))
					pp := rxy[ev2]
					vx := i64(i32(u32(pp >> 32)))
					vy := i64(i32(u32(pp)))
					if first_pt {
						fx = vx
						fy = vy
						px = vx
						py = vy
						first_pt = false
					} else {
						area += e32p_cross_term(px, py, vx, vy)
						px = vx
						py = vy
					}
					wn2 := walk_next[ev2]
					if wn2 == 0 {
						break
					}
					append(&out.path_segs, u32(base + u64(walk_seg[ev2])))
					walk_next[ev2] = 0
					walk_seg[ev2] = 0
					ev2 = u64(wn2 - 1)
					if ev2 == best_nv {
						break
					}
				}
				pvc := u64(len(out.path_verts)) - pv_st2
				psc := u64(len(out.path_segs)) - ps_st2
				segs_emitted += psc
				w: i8 = 0
				if pvc >= 3 {
					area += e32p_cross_term(px, py, fx, fy)
					w = e32p_i128_sign(area)
				} else {
					area = 0
				}
				pid := ft_stable_id_child(lid_prefix, 7, local_loops)
				local_loops += 1
				pkind: u8 = 1
				if w == 0 {
					degen_inc += 1
					pkind = 3
				}
				append(
					&out.paths,
					Topo_Path {
						area = area,
						id = pid,
						vertex_offset = pv_st2,
						segment_offset = ps_st2,
						layer_index = li_u32,
						vertex_count = u32(pvc),
						segment_count = u32(psc),
						kind = pkind,
						winding = w,
					},
				)
				if best_nv == start_v {
					break
				}
			}
			cur_v = best_nv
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
	return 0, open_inc, degen_inc, nm_inc
}

// ---------------------------------------------------------------------------
// Topology over a disjoint layer range (own scratch + own output vectors).
// ---------------------------------------------------------------------------

@(private = "file")
e32p_topo_range :: proc(
	scratch: ^E32P_Topo_Scratch,
	pchunks: []E32P_Pass_Chunk,
	actual_p: int,
	lo_mut: []u64,
	lc_mut: []u32,
	lids_v: []u64,
	lo_layer, hi_layer, max_cnt_in: u64,
	out: ^Topo_Result,
) -> i32 {
	max_cnt := max_cnt_in
	if max_cnt < 16 {
		max_cnt = 16
	}
	max_cap := u64(16)
	target_max := max_cnt * 2 + max_cnt
	if target_max > max_cap {
		max_cap = u64(1) << (64 - u64(bits.leading_zeros(target_max - 1)))
	}
	max_pts := max_cnt * 2

	// Reused output: reset before re-filling (empty vectors, zero counters).
	clear(&out.layers)
	clear(&out.vertices)
	clear(&out.paths)
	clear(&out.path_verts)
	clear(&out.path_segs)
	out.open_chain_count = 0
	out.degen_loop_count = 0
	out.non_manifold_count = 0

	e32p_ensure(&scratch.ht_v, max_cap)
	e32p_ensure(&scratch.ux_v, max_pts)
	e32p_ensure(&scratch.uy_v, max_pts)
	e32p_ensure(&scratch.uord_v, max_pts)
	e32p_ensure(&scratch.uinv_v, max_pts)
	e32p_ensure(&scratch.adj0_v, max_pts)
	e32p_ensure(&scratch.adj1_v, max_pts)
	e32p_ensure(&scratch.seg_ab_v, max_cnt)
	e32p_ensure(&scratch.vis_v, max_cnt)
	e32p_ensure(&scratch.pk_v, max_pts)
	e32p_ensure(&scratch.pt_v, max_pts)
	e32p_ensure(&scratch.csr_off_v, max_pts + 1)
	e32p_ensure(&scratch.csr_cur_v, max_pts)
	e32p_ensure(&scratch.csr_seg_v, max_pts)
	e32p_ensure(&scratch.csr_nb_v, max_pts)
	e32p_ensure(&scratch.csr_ws_v, max_pts)
	e32p_ensure(&scratch.vl_v, max_pts)

	ht := scratch.ht_v[:]
	ux := scratch.ux_v[:]
	uy := scratch.uy_v[:]
	uord := scratch.uord_v[:]
	uinv := scratch.uinv_v[:]
	adj0 := scratch.adj0_v[:]
	adj1 := scratch.adj1_v[:]
	seg_ab := scratch.seg_ab_v[:]
	vis := scratch.vis_v[:]
	pk := scratch.pk_v[:]
	pt := scratch.pt_v[:]
	csr_off := scratch.csr_off_v[:]
	csr_cur := scratch.csr_cur_v[:]
	csr_seg := scratch.csr_seg_v[:]
	csr_nb := scratch.csr_nb_v[:]
	csr_ws := scratch.csr_ws_v[:]
	vl := scratch.vl_v[:]

	// Generations persist in scratch across calls. Stamps/marks left by a prior
	// call are strictly below the next generation, and slots added by
	// `e32p_ensure` are zero-filled, so growth needs no clearing either: only
	// wrap-around (every 2^32 layers for stamps, 255 general layers for vis)
	// clears the buffer.
	cur_stamp := scratch.cur_stamp
	cur_vis_gen := scratch.cur_vis_gen
	open_total := u64(0)
	degen_total := u64(0)
	nm_total := u64(0)
	base_prefix := fnv_u32_le(FNV_OFFSET, 1)
	if hi_layer > u64(len(lo_mut)) || hi_layer > u64(len(lc_mut)) || hi_layer > u64(len(lids_v)) {
		return -1
	}

	#no_bounds_check for li in lo_layer ..< hi_layer {
		base := lo_mut[li]
		cnt := u64(lc_mut[li])
		v_off := u64(len(out.vertices))
		p_off := u64(len(out.paths))
		if cnt == 0 {
			append(
				&out.layers,
				Topo_Layer{vertex_offset = v_off, vertex_count = 0, path_offset = p_off, path_count = 0},
			)
			continue
		}
		lid := lids_v[li]
		lid_prefix := fnv_u64_le(base_prefix, lid)
		li_u32 := u32(li)
		if cur_stamp >= 0xffff_fffe {
			e32p_reset_stamps(ht)
			cur_stamp = 1
		} else {
			cur_stamp += 1
		}
		cap := u64(16)
		target := cnt * 2 + cnt
		if target > cap {
			cap = u64(1) << (64 - u64(bits.leading_zeros(target - 1)))
		}
		mask := cap - 1

		nv, min_x, max_x, min_y, max_y := e32p_cluster_layer_chunks(
			pchunks, actual_p, u64(li), cnt, mask, cur_stamp, ht, ux, uy, seg_ab, vl,
		)
		if nv == 0xffff_ffff_ffff_ffff {
			scratch.cur_stamp = cur_stamp
			scratch.cur_vis_gen = cur_vis_gen
			return -1
		}
		pure_deg2 := nv == cnt && e32p_all_deg2(vl[:nv])
		x_span := u64(i64(max_x) - i64(min_x))
		y_span := u64(i64(max_y) - i64(min_y))
		if !e32p_pack_verts(uord, uinv, pk, pt, ux, uy, nv, min_x, min_y, x_span, y_span) {
			#no_bounds_check for i in 0 ..< nv {
				uord[i] = u32(i)
			}
			e32p_sort_verts_fallback(uord, ux, uy, nv)
			#no_bounds_check for r in 0 ..< nv {
				u := u64(uord[r])
				uinv[u] = u32(r)
				pk[r] = (u64(u32(ux[u])) << 32) | u64(u32(uy[u]))
			}
		}
		if pure_deg2 {
			lim32: i32 = 1_000_000
			area64_safe := nv <= 2_000_000 &&
				min_x >= -lim32 && max_x <= lim32 && min_y >= -lim32 && max_y <= lim32
			dinc := u64(0)
			if area64_safe {
				dinc = e32p_topo_pure_layer(
					i64, lid_prefix, li_u32, base, cnt, nv, v_off, p_off,
					ux, uy, uord, uinv, seg_ab, vl, pk, out,
				)
			} else {
				dinc = e32p_topo_pure_layer(
					i128, lid_prefix, li_u32, base, cnt, nv, v_off, p_off,
					ux, uy, uord, uinv, seg_ab, vl, pk, out,
				)
			}
			if dinc == 0xffff_ffff_ffff_ffff {
				scratch.cur_stamp = cur_stamp
				scratch.cur_vis_gen = cur_vis_gen
				return -1
			}
			degen_total += dinc
		} else {
			if cur_vis_gen == 255 {
				#no_bounds_check for i in 0 ..< len(vis) {
					vis[i] = 0
				}
				cur_vis_gen = 1
			} else {
				cur_vis_gen += 1
			}
			gr_rc, gr_open, gr_degen, gr_nm := e32p_topo_general_layer(
				lid_prefix, li_u32, base, cnt, nv, v_off, p_off, cur_vis_gen,
				ux, uy, uord, uinv, seg_ab,
				adj1, csr_off, csr_cur, csr_seg, csr_nb,
				adj0, csr_ws, vis, pk, out,
			)
			if gr_rc != 0 {
				scratch.cur_stamp = cur_stamp
				scratch.cur_vis_gen = cur_vis_gen
				return gr_rc
			}
			open_total += gr_open
			degen_total += gr_degen
			nm_total += gr_nm
		}
	}
	out.open_chain_count = open_total
	out.degen_loop_count = degen_total
	out.non_manifold_count = nm_total
	scratch.cur_stamp = cur_stamp
	scratch.cur_vis_gen = cur_vis_gen
	return 0
}

// ---------------------------------------------------------------------------
// Worker bodies (dynamic atomic work stealing, no locks, no channels).
// ---------------------------------------------------------------------------

@(private = "file")
e32p_pass_worker :: proc(data: rawptr, worker_id: int) {
	_ = worker_id
	ctx := cast(^E32P_Pass_Ctx)data
	for {
		i := intrinsics.atomic_add_explicit(&ctx.next_chunk, 1, .Relaxed)
		if int(i) >= len(ctx.chunks) {
			break
		}
		e32p_pass_chunk(ctx, int(i))
	}
}

@(private = "file")
e32p_pass_chunk :: proc(ctx: ^E32P_Pass_Ctx, ci: int) {
	ch := &ctx.chunks[ci]
	lo := ch.tri_lo
	hi := ch.tri_hi
	cn := hi - lo
	layer_n := ctx.layer_n

	ch.rc = -1
	ch.raw_c = 0
	ch.col_c = 0
	ch.fb_c = 0
	ch.pair_total = 0

	// Buffers live on the chunk and are reused across calls (grow-only).
	e32p_ensure(&ch.ts_c, cn)
	e32p_ensure(&ch.diff_c, layer_n + 1)

	rc := e32p_p1_range(
		ctx.vx_v, ctx.vy_v, ctx.vz_v,
		ctx.ta_v, ctx.tb_v, ctx.tc_v,
		ctx.lz_v, ctx.v_n, lo, hi, layer_n,
		ctx.step, ctx.inv_step, ctx.z0_f, ctx.z1_l, ctx.z1_f, ctx.z_last_f, ctx.step_f,
		ctx.seq_mesh,
		ch.ts_c[:], ch.diff_c[:],
	)
	ch.rc = rc
	if rc != 0 {
		return
	}

	e32p_ensure(&ch.lo_c, layer_n)
	e32p_ensure(&ch.cur_c, layer_n + 1)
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
	e32p_ensure(&ch.seg_c, ptot)
	p2_rc, p2_raw, p2_col, p2_fb := e32p_p2_range(
		ctx.vx_v, ctx.vy_v, ctx.vz_v,
		ctx.ta_v, ctx.tb_v, ctx.tc_v,
		ctx.lz_v, ch.ts_c[:],
		lo, hi, layer_n,
		ctx.step, ctx.inv_step, ctx.z1_l, ctx.z1_f, ctx.z_last_f, ctx.step_f,
		ctx.seq_mesh,
		cur_s, ch.seg_c[:],
	)
	ch.rc = p2_rc
	ch.raw_c = p2_raw
	ch.col_c = p2_col
	ch.fb_c = p2_fb
	ch.pair_total = ptot

	e32p_ensure(&ch.cnt_c, layer_n)
	for li in 0 ..< layer_n {
		ch.cnt_c[li] = u32(cur_s[li] - lo_s[li])
	}
}

// ---------------------------------------------------------------------------
// Topology workers (dynamic atomic work stealing, no locks, no channels).
// ---------------------------------------------------------------------------

@(private = "file")
e32p_topo_worker :: proc(data: rawptr, worker_id: int) {
	ctx := cast(^E32P_Topo_Ctx)data
	scratch := &ctx.scratch[worker_id]
	pchunks := ctx.pchunks
	actual_p := ctx.actual_p
	lo_mut := ctx.lo_mut
	lc_mut := ctx.lc_mut
	lids_v := ctx.lids_v
	chunks := ctx.chunks
	outs := ctx.outs
	next_chunk := &ctx.next_chunk
	n_chunks := len(chunks)
	for {
		i := intrinsics.atomic_add_explicit(next_chunk, 1, .Relaxed)
		ci := int(i)
		if ci >= n_chunks {
			break
		}
		ch := &chunks[ci]
		ch.rc = e32p_topo_range(
			scratch,
			pchunks, actual_p, lo_mut, lc_mut, lids_v,
			ch.lo_layer, ch.hi_layer, ch.max_cnt,
			&outs[ci],
		)
	}
}

// ---------------------------------------------------------------------------
// Parallel deterministic merge (disjoint pre-sized output slices).
// ---------------------------------------------------------------------------

@(private = "file")
E32P_Merge_Base :: struct {
	v:  u64,
	p:  u64,
	pv: u64,
	ps: u64,
	l:  u64,
}

@(private = "file")
E32P_Merge_Ctx :: struct {
	outs:       []Topo_Result,
	bases:      []E32P_Merge_Base,
	out:        ^Topo_Result,
	next_chunk: i32,
}

// Reusable per-chunk merge bases (5 offsets x `n_tchunks`).
@(private = "file")
g_mbases: [dynamic]E32P_Merge_Base

@(private = "file")
e32p_merge_worker :: proc(data: rawptr, worker_id: int) {
	_ = worker_id
	ctx := cast(^E32P_Merge_Ctx)data
	o := ctx.out
	for {
		i := intrinsics.atomic_add_explicit(&ctx.next_chunk, 1, .Relaxed)
		if int(i) >= len(ctx.outs) {
			break
		}
		ci := int(i)
		ch := &ctx.outs[ci]
		b := ctx.bases[ci]
		if len(ch.vertices) > 0 {
			copy(o.vertices[int(b.v):], ch.vertices[:])
		}
		if len(ch.path_segs) > 0 {
			copy(o.path_segs[int(b.ps):], ch.path_segs[:])
		}
		if len(ch.path_verts) > 0 {
			v_add := u32(b.v)
			pv_lo := int(b.pv)
			for k in 0 ..< len(ch.path_verts) {
				o.path_verts[pv_lo + k] = ch.path_verts[k] + v_add
			}
		}
		if len(ch.paths) > 0 {
			p_lo := int(b.p)
			pv_base := b.pv
			ps_base := b.ps
			for k in 0 ..< len(ch.paths) {
				p := ch.paths[k]
				q := p
				q.vertex_offset = pv_base + p.vertex_offset
				q.segment_offset = ps_base + p.segment_offset
				o.paths[p_lo + k] = q
			}
		}
		if len(ch.layers) > 0 {
			l_lo := int(b.l)
			v_base := b.v
			p_base := b.p
			for k in 0 ..< len(ch.layers) {
				l := ch.layers[k]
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

@(private = "file")
e32p_free_pass_chunk :: proc(c: ^E32P_Pass_Chunk) {
	delete(c.ts_c)
	delete(c.diff_c)
	delete(c.lo_c)
	delete(c.cur_c)
	delete(c.cnt_c)
	delete(c.seg_c)
	c^ = {}
}

@(private = "file", cold)
e32p_free_topo_scratch :: proc(s: ^E32P_Topo_Scratch) {
	delete(s.ht_v)
	delete(s.ux_v)
	delete(s.uy_v)
	delete(s.uord_v)
	delete(s.uinv_v)
	delete(s.adj0_v)
	delete(s.adj1_v)
	delete(s.seg_ab_v)
	delete(s.vis_v)
	delete(s.pk_v)
	delete(s.pt_v)
	delete(s.csr_off_v)
	delete(s.csr_cur_v)
	delete(s.csr_seg_v)
	delete(s.csr_nb_v)
	delete(s.csr_ws_v)
	delete(s.vl_v)
	s^ = {}
}

// ---------------------------------------------------------------------------
// Public entry point (1:1 with `e32_slice_to_topo_par`).
// Returns (rc, p1_us, p2_us, topo_us, pair_count, raw_segs, kept, collapsed).
// ---------------------------------------------------------------------------

e32_slice_to_topo_par :: proc(
	m: Mesh,
	s: Schedule,
	threads: int,
	ws: ^E32_Workspace,
	out: ^Topo_Result,
) -> (rc: i32, p1_us, p2_us, topo_us: f64, pairs, raw, kept, collapsed: u64) {
	if threads <= 1 || u64(len(s.layer_z)) < 16 || u64(len(m.tri_ids)) < 1024 {
		return e32_slice_to_topo(m, s, ws, out)
	}
	t0 := time.tick_now()
	tri_n := u64(len(m.tri_ids))
	layer_n := u64(len(s.layer_z))
	v_n := u64(len(m.vertex_z))
	if layer_n == 0 || tri_n == 0 || v_n == 0 {
		return -1, 0, 0, 0, 0, 0, 0, 0
	}
	if u64(len(s.layer_ids)) != layer_n || u64(len(m.tri_a)) != tri_n || u64(len(m.tri_b)) != tri_n || u64(len(m.tri_c)) != tri_n {
		return -1, 0, 0, 0, 0, 0, 0, 0
	}
	if u64(len(m.vertex_x)) != v_n || u64(len(m.vertex_y)) != v_n {
		return -1, 0, 0, 0, 0, 0, 0, 0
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
		return -5, 0, 0, 0, 0, 0, 0, 0
	}
	for vli in 1 ..< layer_n {
		cur_lz := lz_v[vli]
		if cur_lz < -MAX_PLANAR_UM || cur_lz > MAX_PLANAR_UM || cur_lz <= prev_lz {
			return -5, 0, 0, 0, 0, 0, 0, 0
		}
		prev_lz = cur_lz
	}

	step: i64 = 0
	inv_step: f64 = 0.0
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
	z_last_l := lz_v[layer_n - 1]
	z_last_f := f64(z_last_l)
	z1_l := layer_n >= 2 ? lz_v[1] : z0_l
	z1_f := f64(z1_l)
	step_f := f64(step)

	seq_mesh := v_n == tri_n * 3
	if seq_mesh {
		for ti in 0 ..< tri_n {
			exp_a := u32(ti * 3)
			if ta_v[ti] != exp_a || tb_v[ti] != exp_a + 1 || tc_v[ti] != exp_a + 2 || tids_v[ti] != ti + 1 {
				seq_mesh = false
				break
			}
		}
	}

	// --- Persistent worker pool (created once, main thread is worker 0) ---
	e32p_pool_ensure(int(threads))
	n_workers := int(threads)

	// --- Phase 1 + 2: `p_n` contiguous triangle chunks, atomic work stealing ---
	p_n := u64(n_workers)
	tri_chunk := (tri_n + p_n - 1) / p_n
	n_pchunks := (tri_n + tri_chunk - 1) / tri_chunk
	e32p_ensure(&g_pchunks, n_pchunks)
	pchunks := g_pchunks[:n_pchunks]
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
			pchunks[ci].raw_c = 0
			pchunks[ci].col_c = 0
			pchunks[ci].fb_c = 0
			pchunks[ci].pair_total = 0
			ci += 1
			ti_cur = hi
		}
	}

	pctx := E32P_Pass_Ctx {
		vx_v      = vx_v,
		vy_v      = vy_v,
		vz_v      = vz_v,
		ta_v      = ta_v,
		tb_v      = tb_v,
		tc_v      = tc_v,
		lz_v      = lz_v,
		v_n       = v_n,
		layer_n   = layer_n,
		step      = step,
		inv_step  = inv_step,
		z0_f      = z0_f,
		z1_l      = z1_l,
		z1_f      = z1_f,
		z_last_f  = z_last_f,
		step_f    = step_f,
		seq_mesh  = seq_mesh,
		chunks    = pchunks,
	}
	e32p_pool_run(n_workers, rawptr(&pctx), e32p_pass_worker)
	t1 := time.tick_now()

	// --- Stitch (serial prefix sum only): exact 1T layer offsets/counts. The
	// segments themselves are never copied -- Topology reads each pass-2 chunk's
	// disjoint run in place (zero-copy stitch) ---
	e32p_ensure(&ws.layer_off, layer_n)
	e32p_ensure(&ws.layer_cnt, layer_n)
	lo_mut := ws.layer_off[:]
	lc_mut := ws.layer_cnt[:]

	pair_total := u64(0)
	raw_total := u64(0)
	col_total := u64(0)
	kept_total := u64(0)
	actual_p := len(pchunks)
	for ci in 0 ..< actual_p {
		if pchunks[ci].rc != 0 {
			return pchunks[ci].rc, 0, 0, 0, 0, 0, 0, 0
		}
		pair_total = pair_total + pchunks[ci].pair_total
		raw_total = raw_total + pchunks[ci].raw_c
		col_total = col_total + pchunks[ci].col_c
	}
	for li in 0 ..< layer_n {
		s_sum := u64(0)
		for ci in 0 ..< actual_p {
			s_sum = s_sum + u64(pchunks[ci].cnt_c[li])
		}
		lo_mut[li] = kept_total
		lc_mut[li] = u32(s_sum)
		kept_total = kept_total + s_sum
	}
	// `path_verts` / `layer` counts are `u32`: refuse silent truncation.
	if kept_total > 0xffff_ffff {
		return -1, 0, 0, 0, 0, 0, 0, 0
	}
	t2 := time.tick_now()

	// --- Phase 3: segment-balanced layer chunks (`<= 4 * threads`), parallel ---
	n_chunks := u64(n_workers) * 4
	if n_chunks > layer_n {
		n_chunks = layer_n
	}
	target_per_chunk := u64(1)
	if kept_total != 0 {
		target_per_chunk = (kept_total + n_chunks - 1) / n_chunks
	}
	clear(&g_tchunks)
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
			append(
				&g_tchunks,
				E32P_Topo_Chunk{lo_layer = c_lo, hi_layer = li_cur, max_cnt = c_max, rc = -1},
			)
		}
	}
	n_tchunks := len(g_tchunks)
	e32p_ensure(&g_touts, u64(n_tchunks))
	e32p_ensure(&g_tscratch, u64(n_workers))
	touts := g_touts[:n_tchunks]

	tctx := E32P_Topo_Ctx {
		pchunks  = pchunks,
		actual_p = actual_p,
		lo_mut   = lo_mut,
		lc_mut   = lc_mut,
		lids_v   = lids_v,
		chunks   = g_tchunks[:],
		scratch  = g_tscratch[:n_workers],
		outs     = touts,
	}
	e32p_pool_run(n_workers, rawptr(&tctx), e32p_topo_worker)

	// --- Deterministic merge in exact layer order: serial O(n_tchunks) bases,
	// pre-sized outputs, then parallel disjoint bulk copies / offset loops ---
	e32p_ensure(&g_mbases, u64(n_tchunks))
	mbases := g_mbases[:n_tchunks]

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
		ch := &touts[ci]
		mbases[ci] = E32P_Merge_Base{v = tot_v, p = tot_p, pv = tot_pv, ps = tot_ps, l = tot_l}
		tot_v = tot_v + u64(len(ch.vertices))
		tot_p = tot_p + u64(len(ch.paths))
		tot_pv = tot_pv + u64(len(ch.path_verts))
		tot_ps = tot_ps + u64(len(ch.path_segs))
		tot_l = tot_l + u64(len(ch.layers))
		open_total = open_total + ch.open_chain_count
		degen_total = degen_total + ch.degen_loop_count
		nm_total = nm_total + ch.non_manifold_count
		ch_rc := g_tchunks[ci].rc
		if ch_rc != 0 && first_err == 0 {
			first_err = ch_rc
		}
	}
	if first_err != 0 {
		return first_err, 0, 0, 0, 0, 0, 0, 0
	}

	clear(&out.layers)
	clear(&out.vertices)
	clear(&out.paths)
	clear(&out.path_verts)
	clear(&out.path_segs)
	if resize(&out.layers, int(tot_l)) != nil ||
	   resize(&out.vertices, int(tot_v)) != nil ||
	   resize(&out.paths, int(tot_p)) != nil ||
	   resize(&out.path_verts, int(tot_pv)) != nil ||
	   resize(&out.path_segs, int(tot_ps)) != nil {
		return -1, 0, 0, 0, 0, 0, 0, 0
	}

	mctx := E32P_Merge_Ctx {
		outs  = touts,
		bases = mbases,
		out   = out,
	}
	e32p_pool_run(n_workers, rawptr(&mctx), e32p_merge_worker)

	out.open_chain_count = open_total
	out.degen_loop_count = degen_total
	out.non_manifold_count = nm_total
	t3 := time.tick_now()

	return 0,
		f64(time.duration_microseconds(time.tick_diff(t0, t1))),
		f64(time.duration_microseconds(time.tick_diff(t1, t2))),
		f64(time.duration_microseconds(time.tick_diff(t2, t3))),
		pair_total,
		raw_total,
		kept_total,
		col_total
}
