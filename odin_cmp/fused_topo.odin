package main

import "core:math/bits"

// === O(N) Hash-Clustered M2 Topology Reconstruct — Wave 2 (1T, bit-exact topo_hash) ===
//
// 1:1 Odin port of `experimental/blood_slice/src/fused_topo.blood`.
//
// 1. `ft_ht_insert` was 12.3% of TOTAL program wall time (11-arg un-inlined call +
//    4 separate random cache-line lookups per probe: ht_stamp, ht_x, ht_y, ht_val).
//    Wave 2 packs `{ x: i64, y: i64, val: u32, stamp: u32 }` into ONE 24-byte `Ht_Slot`
//    and inlines the probe loop directly inside `fused_topology_reconstruct`!
// 2. Exploits sorted `(x0, y0)` order from M1 `snap`: reuses `va` immediately when
//    consecutive segments share `(x0, y0)` (cuts endpoint-A hash probes ~2x!).
// 3. Flattened inline `ft_stable_id_child` (eliminates nested fnv_u8 calls).
// 4. Keeps the non-degree-2 fallback cold so hot loops stay compact & spill-free.
//
// Wave 3 (vertex sort was 8.7% of TOTAL wall time):
// 5. `ft_cluster_layer` now also returns the `(min_x, max_x, min_y, max_y)` bounding
//    box of the unique vertices in 4 registers (free, tracked while inserting).
// 6. `ft_sort_verts` random-gather quicksort is replaced on the hot path by
//    `ft_pack_verts`: a division-free 1024-bucket MSB radix scatter over
//    `(x-min_x, y-min_y, u)` packed in one `u64`, with each bucket sorted in place
//    comparing only `key >> 24` (zero gathers into `ux`/`uy`). Both `uord` and `uinv`
//    are filled in ONE final loop with no `tmp -> keys` copy-back. The quicksort stays
//    as the cold fallback for layers outside the 40-bit packing window.
//    Wave 7: `ft_pack_verts` gained a 256-bucket path for `64 <= nv < 512` (1 KiB of
//    counters + 256 prefix-sum steps instead of 4 KiB + 1024), and the redundant
//    per-vertex `xk/yk > 1_048_575` window test inside the pack loop is gone — the
//    entry `x_span/y_span` check plus the caller's `[min_x, max_x]` guarantee make it
//    unreachable.
// 7. Hash table target is `3 * cnt` (rounded up to a power of two) instead of `4 * cnt`:
//    a layer has at most `2 * cnt` unique vertices, so termination is still guaranteed
//    while the table fits L1D much better.
//
// Wave 14A (parity with `src/fused_topo.blood`):
// 8. `vis_gen: u8` generation stamp replaces the per-layer `vis` zero-fill (only a
//    `255 -> 1` wrap clears `vis`); one bump per non-empty layer.
// 9. `ft_cluster_layer` gained the entry guard (`len(ht) > mask`, `end_src = base + cnt`,
//    `need_u = cnt * 2` slice checks) returning the `max(u64)` sentinel on failure.
// 10. `ft_vid4` emits 4 vertex IDs per call on the pure degree-2 path (24-bit window,
//    `FT_FNV_P5` last step).
// 11. `ft_topo_general_layer` (CSR general-degree walker) replaces the
//    `ft_fallback_layer` / `m2_ref_layer_from_fused` allocations for non-manifold and
//    open layers, tie-breaking on `(cnv, seg_ids[base + cs])` for bit-exact `topo_hash`.
//
// Wave 102 (W101 `e32p_pack_verts` key-decode + 1-load contour walk):
// 12. `ft_pack_verts` builds every sort key in one upfront loop, reuses each
//    bucket-counter array as its own scatter cursor (counts -> starts -> ends,
//    no second `bpos` array), and — inside the caller's i32 coordinate window —
//    leaves `keys[r]` holding the packed `(x, y)` of rank `r` decoded by
//    `ft_key_xy` from the sorted key, so the pure degree-2 emit needs no
//    `ux`/`uy` gathers through `uord`.
// 13. The pure degree-2 remap fills rank-space `Ft_Vlink` XOR links
//    (`nb`/`sg`/`first`/`deg`) in the same pass that remaps `seg_ab`; the
//    all-degree-2 test is a branchless OR-accumulate and the contour walk
//    steps with one dependent link load per vertex instead of `seg_ab` plus
//    two adjacency loads. Start-vertex/segment choice, emit order, and the
//    `area64`/`i128` accumulation order are unchanged (0-ULP).

Ht_Slot :: struct {
	x:     i64,
	y:     i64,
	val:   u32,
	stamp: u32,
}

// One 16 B record per vertex in rank space for the pure degree-2 walk.
// `nb` / `sg` are the XOR of both incident neighbours / layer-local segment
// ids, so the walk steps with `next = nb ~ prev` and `seg = sg ~ prev_seg`
// (one dependent load per vertex, E32P_Vlink-style). `first` is the lowest
// incident segment id, or `0xffff_ffff` once visited.
@(private = "file")
Ft_Vlink :: struct {
	nb:    u32,
	sg:    u32,
	first: u32,
	deg:   u32,
}

Fused_Topo_Workspace :: struct {
	ht:        [dynamic]Ht_Slot,
	stamp:     u32,
	ux:        [dynamic]i64,
	uy:        [dynamic]i64,
	uord:      [dynamic]u32,
	uinv:      [dynamic]u32,
	adj0:      [dynamic]u32,
	adj1:      [dynamic]u32,
	// Packed endpoints: one `seg_ab[k] = (u64(va) << 32) | u64(vb)` replaces the
	// `seg_va` + `seg_vb` pair (ONE 64-bit store per segment instead of two 32-bit).
	seg_ab:    [dynamic]u64,
	vis:       [dynamic]u8,
	vis_gen:   u8,
	pack_keys: [dynamic]u64,
	pack_tmp:  [dynamic]u64,
	csr_off:   [dynamic]u32,
	csr_cur:   [dynamic]u32,
	csr_seg:   [dynamic]u32,
	csr_nb:    [dynamic]u32,
	csr_ws:    [dynamic]u32,
	vl:        [dynamic]Ft_Vlink,
}

fused_topo_workspace_new :: proc() -> Fused_Topo_Workspace {
	return Fused_Topo_Workspace {
		ht = make([dynamic]Ht_Slot),
		stamp = 0,
		ux = make([dynamic]i64),
		uy = make([dynamic]i64),
		uord = make([dynamic]u32),
		uinv = make([dynamic]u32),
		adj0 = make([dynamic]u32),
		adj1 = make([dynamic]u32),
		seg_ab = make([dynamic]u64),
		vis = make([dynamic]u8),
		vis_gen = 0,
		pack_keys = make([dynamic]u64),
		pack_tmp = make([dynamic]u64),
		csr_off = make([dynamic]u32),
		csr_cur = make([dynamic]u32),
		csr_seg = make([dynamic]u32),
		csr_nb = make([dynamic]u32),
		csr_ws = make([dynamic]u32),
		vl = make([dynamic]Ft_Vlink),
	}
}

fused_topo_workspace_destroy :: proc(ws: ^Fused_Topo_Workspace) {
	delete(ws.ht)
	delete(ws.ux)
	delete(ws.uy)
	delete(ws.uord)
	delete(ws.uinv)
	delete(ws.adj0)
	delete(ws.adj1)
	delete(ws.seg_ab)
	delete(ws.vis)
	delete(ws.pack_keys)
	delete(ws.pack_tmp)
	delete(ws.csr_off)
	delete(ws.csr_cur)
	delete(ws.csr_seg)
	delete(ws.csr_nb)
	delete(ws.csr_ws)
	delete(ws.vl)
	ws^ = Fused_Topo_Workspace{}
}

@(private = "file")
ft_xy_hash :: proc "contextless" (x: i64, y: i64) -> u64 {
	h := u64(x) * 0x9e37_79b9_7f4a_7c15
	h = h ~ (u64(y) * 0xbf58_476d_1ce4_e5b9)
	h = h ~ (h >> 30)
	h = h * 0xbf58_476d_1ce4_e5b9
	return h ~ (h >> 27)
}

ft_stable_id_child :: proc "contextless" (lid_prefix: u64, kind: u8, local_id: u64) -> u64 {
	p: u64 = 1099511628211
	h := (lid_prefix ~ u64(kind)) * p
	if local_id < 16_777_216 {
		h = (h ~ (local_id & 0xff)) * p
		h = (h ~ ((local_id >> 8) & 0xff)) * p
		h = (h ~ ((local_id >> 16) & 0xff)) * p
		h = h * FT_FNV_P5
		if h == 0 {
			return 1
		}
		return h
	}
	h = (h ~ (local_id & 0xff)) * p
	h = (h ~ ((local_id >> 8) & 0xff)) * p
	h = (h ~ ((local_id >> 16) & 0xff)) * p
	h = (h ~ ((local_id >> 24) & 0xff)) * p
	h = (h ~ ((local_id >> 32) & 0xff)) * p
	h = (h ~ ((local_id >> 40) & 0xff)) * p
	h = (h ~ ((local_id >> 48) & 0xff)) * p
	h = (h ~ ((local_id >> 56) & 0xff)) * p
	if h == 0 {
		return 1
	}
	return h
}

@(private = "file")
ft_cross_term :: proc "contextless" (ax: i64, ay: i64, bx: i64, by: i64) -> i128 {
	lim: i64 = 1_000_000_000
	if ax >= -lim && ax <= lim && ay >= -lim && ay <= lim &&
	   bx >= -lim && bx <= lim && by >= -lim && by <= lim {
		return i128(ax * by - ay * bx)
	}
	return i128(ax) * i128(by) - i128(ay) * i128(bx)
}

@(private = "file")
ft_i128_sign :: proc "contextless" (a: i128) -> i8 {
	if a < 0 {
		return -1
	}
	if a > 0 {
		return 1
	}
	return 0
}

@(cold)
ft_ensure_ht :: proc(ht: ^[dynamic]Ht_Slot, cap: u64) {
	if u64(len(ht^)) < cap {
		reserve(ht, int(cap))
		z := Ht_Slot{}
		for u64(len(ht^)) < cap {
			append(ht, z)
		}
	}
}

@(cold)
ft_reset_stamps :: proc(ht: []Ht_Slot) {
	z := Ht_Slot{}
	for i in 0 ..< len(ht) {
		ht[i] = z
	}
}

@(cold)
ft_sort_verts :: proc(ord: []u32, ux: []i64, uy: []i64, n: u64) {
	if n <= 1 {
		return
	}
	// Quick linear check: sorted (x0, y0) makes unique vertices nearly sorted!
	sorted := true
	px0 := ux[u64(ord[0])]
	py0 := uy[u64(ord[0])]
	for i in u64(1) ..< n {
		u := u64(ord[i])
		x := ux[u]
		y := uy[u]
		if x < px0 || (x == px0 && y < py0) {
			sorted = false
			break
		}
		px0 = x
		py0 = y
	}
	if sorted {
		return
	}

	st_lo: [64]u64
	st_hi: [64]u64
	sp: u64 = 1
	st_lo[0] = 0
	st_hi[0] = n
	for sp > 0 {
		sp = sp - 1
		lo := st_lo[sp]
		hi := st_hi[sp]
		for (hi - lo) > 16 {
			mid := lo + ((hi - lo) >> 1)
			last := hi - 1
			a := u64(ord[lo])
			b := u64(ord[mid])
			c := u64(ord[last])
			if ux[b] < ux[a] || (ux[b] == ux[a] && uy[b] < uy[a]) {
				t := ord[mid]
				ord[mid] = ord[lo]
				ord[lo] = t
				a = u64(ord[lo])
				b = u64(ord[mid])
			}
			if ux[c] < ux[a] || (ux[c] == ux[a] && uy[c] < uy[a]) {
				t := ord[last]
				ord[last] = ord[lo]
				ord[lo] = t
				a = u64(ord[lo])
				c = u64(ord[last])
			}
			if ux[c] < ux[b] || (ux[c] == ux[b] && uy[c] < uy[b]) {
				t := ord[last]
				ord[last] = ord[mid]
				ord[mid] = t
				b = u64(ord[mid])
			}
			px := ux[b]
			py := uy[b]
			i := lo
			j := last
			done_empty := false
			for {
				for {
					ui := u64(ord[i])
					if ux[ui] < px || (ux[ui] == px && uy[ui] < py) {
						i = i + 1
					} else {
						break
					}
				}
				for {
					uj := u64(ord[j])
					if px < ux[uj] || (px == ux[uj] && py < uy[uj]) {
						if j == 0 {
							break
						}
						j = j - 1
					} else {
						break
					}
				}
				if i <= j {
					t := ord[i]
					ord[i] = ord[j]
					ord[j] = t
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
			lsz: u64 = l_hi > l_lo ? l_hi - l_lo : 0
			rsz: u64 = r_hi > r_lo ? r_hi - r_lo : 0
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
				kv := ord[a]
				ku := u64(kv)
				kx := ux[ku]
				ky := uy[ku]
				b := a
				for b > lo {
					pu := u64(ord[b - 1])
					if kx < ux[pu] || (kx == ux[pu] && ky < uy[pu]) {
						ord[b] = ord[b - 1]
						b = b - 1
					} else {
						break
					}
				}
				ord[b] = kv
			}
		}
	}
}

ft_qsort_u64_keys :: proc(arr: []u64, lo_in: u64, hi_in: u64) {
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
			if arr[mid] < arr[lo] {
				t := arr[mid]
				arr[mid] = arr[lo]
				arr[lo] = t
			}
			if arr[last] < arr[lo] {
				t := arr[last]
				arr[last] = arr[lo]
				arr[lo] = t
			}
			if arr[last] < arr[mid] {
				t := arr[last]
				arr[last] = arr[mid]
				arr[mid] = t
			}
			piv := arr[mid]
			i := lo
			j := last
			done_empty := false
			for {
				for arr[i] < piv {
					i = i + 1
				}
				for piv < arr[j] {
					if j == 0 {
						break
					}
					j = j - 1
				}
				if i <= j {
					t := arr[i]
					arr[i] = arr[j]
					arr[j] = t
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
			lsz: u64 = l_hi > l_lo ? l_hi - l_lo : 0
			rsz: u64 = r_hi > r_lo ? r_hi - r_lo : 0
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
				kv := arr[a]
				b := a
				for b > lo && kv < arr[b - 1] {
					arr[b] = arr[b - 1]
					b = b - 1
				}
				arr[b] = kv
			}
		}
	}
}

// Packed `(x, y)` decoded from a sort key `(x - min_x) << 44 | (y - min_y) << 24 | id`.
// Only stored into `keys` when every coordinate fits the caller's i32 window.
@(private = "file")
ft_key_xy :: proc "contextless" (key: u64, min_x: i64, min_y: i64) -> u64 {
	x := min_x + i64(key >> 44)
	y := min_y + i64((key >> 24) & 0x000f_ffff)
	return (u64(u32(i32(x))) << 32) | u64(u32(i32(y)))
}

// === Packed 40-bit (x, y | u) MSB radix scatter — 1024 buckets, division-free ===
// Sorts the unique vertices of one layer ascending by `(x, y)` (ties by original
// vertex id, which cannot occur since `(x, y)` are unique per layer) without ANY
// random gathers into `ux`/`uy`: the scatter reads `keys` sequentially and the
// per-bucket order is decided from `key >> 24` alone. Returns `false` when the
// layer does not fit the 40-bit packing window (caller falls back to quicksort).
ft_pack_verts :: proc(
	uord: []u32,
	uinv: []u32,
	keys: []u64,
	tmp: []u64,
	ux: []i64,
	uy: []i64,
	nv: u64,
	min_x: i64,
	min_y: i64,
	x_span: u64,
	y_span: u64,
) -> bool {
	if nv == 0 {
		return true
	}
	if nv > 16_777_215 {
		return false
	}
	if x_span > 1_048_575 || y_span > 1_048_575 {
		return false
	}
	if u64(len(keys)) < nv || u64(len(tmp)) < nv {
		return false
	}
	if u64(len(uord)) < nv || u64(len(uinv)) < nv {
		return false
	}
	if u64(len(ux)) < nv || u64(len(uy)) < nv {
		return false
	}

	// `x_span <= 1_048_575 && y_span <= 1_048_575` at entry means every `ux[i]`
	// (written by `ft_cluster_layer` / `e2e_cluster_layer`) already satisfies
	// `min_x <= ux[i] <= min_x + x_span`, i.e. `0 <= xk <= 2^20 - 1` (same for y),
	// so the pack loop needs no per-vertex window test -> one branch per vertex less.
	// When every coordinate also fits the caller's i32 window, `keys[r]` ends up
	// holding the packed `(x, y)` of rank `r`, decoded from the sorted key itself
	// instead of gathering `ux` / `uy` through `uord` at the caller.
	xy_safe := min_x >= -2_000_000_000 && min_x <= 2_000_000_000 - i64(x_span) &&
	           min_y >= -2_000_000_000 && min_y <= 2_000_000_000 - i64(y_span)
	for i in u64(0) ..< nv {
		xk := u64(ux[i] - min_x)
		yk := u64(uy[i] - min_y)
		keys[i] = (xk << 44) | (yk << 24) | i
	}

	// Fast path for tiny layers: skip zero-initializing 4 KB of bucket counters.
	if nv < 64 {
		for a in u64(1) ..< nv {
			kv := keys[a]
			kk := kv >> 24
			j := a
			for j > 0 && (keys[j - 1] >> 24) > kk {
				keys[j] = keys[j - 1]
				j = j - 1
			}
			keys[j] = kv
		}
		for r in u64(0) ..< nv {
			key := keys[r]
			u := u32(key & 0x00ff_ffff)
			uord[r] = u
			uinv[u64(u)] = u32(r)
			if xy_safe {
				keys[r] = ft_key_xy(key, min_x, min_y)
			}
		}
		return true
	}

	// Bit length of the 40-bit `(x, y)` span picks the bucket shift in 1 instruction.
	span40 := (x_span << 20) | y_span
	sig: u64 = span40 == 0 ? 0 : u64(64 - bits.leading_zeros(span40))

	// Mid-size layers (64 <= nv < 512): a 256-bucket scatter only zeroes 1 KiB of
	// counters and runs 256 prefix-sum + 256 bucket steps instead of 4 KiB / 1024.
	// Same packed key layout, same in-place per-bucket ordering -> bit-exact result.
	if nv < 512 {
		sh8: u64 = sig > 8 ? sig - 8 : 0
		shift8 := 24 + sh8

		bcnt8: [256]u32
		for i in u64(0) ..< nv {
			b := (keys[i] >> shift8) & 255
			bcnt8[b] = bcnt8[b] + 1
		}
		// Counts become bucket starts in place, then scatter cursors; after the
		// scatter `bcnt8[b]` is bucket `b`'s end, so no second counter array.
		acc8: u32 = 0
		for b in u64(0) ..< 256 {
			c8 := bcnt8[b]
			bcnt8[b] = acc8
			acc8 = acc8 + c8
		}
		for i in u64(0) ..< nv {
			k := keys[i]
			b := (k >> shift8) & 255
			p := u64(bcnt8[b])
			tmp[p] = k
			bcnt8[b] = bcnt8[b] + 1
		}

		lo_b8: u64 = 0
		for b in u64(0) ..< 256 {
			hi_b8 := u64(bcnt8[b])
			m := hi_b8 - lo_b8
			if m > 1 {
				if m <= 24 {
					for a in (lo_b8 + 1) ..< hi_b8 {
						kv := tmp[a]
						kk := kv >> 24
						j := a
						for j > lo_b8 && (tmp[j - 1] >> 24) > kk {
							tmp[j] = tmp[j - 1]
							j = j - 1
						}
						tmp[j] = kv
					}
				} else {
					ft_qsort_u64_keys(tmp, lo_b8, hi_b8)
				}
			}
			lo_b8 = hi_b8
		}
		for r in u64(0) ..< nv {
			key := tmp[r]
			u := u32(key & 0x00ff_ffff)
			uord[r] = u
			uinv[u64(u)] = u32(r)
			if xy_safe {
				keys[r] = ft_key_xy(key, min_x, min_y)
			}
		}
		return true
	}

	sh: u64 = sig > 10 ? sig - 10 : 0
	shift := 24 + sh

	bcnt: [1024]u32
	for i in u64(0) ..< nv {
		b := (keys[i] >> shift) & 1023
		bcnt[b] = bcnt[b] + 1
	}
	// Counts become bucket starts in place, then scatter cursors; after the
	// scatter `bcnt[b]` is bucket `b`'s end, so no second counter array.
	acc: u32 = 0
	for b in u64(0) ..< 1024 {
		c := bcnt[b]
		bcnt[b] = acc
		acc = acc + c
	}
	for i in u64(0) ..< nv {
		k := keys[i]
		b := (k >> shift) & 1023
		p := u64(bcnt[b])
		tmp[p] = k
		bcnt[b] = bcnt[b] + 1
	}

	// Sort every bucket in place inside `tmp` (no `tmp -> keys` copy back).
	lo_b: u64 = 0
	for b in u64(0) ..< 1024 {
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
						j = j - 1
					}
					tmp[j] = kv
				}
			} else {
				ft_qsort_u64_keys(tmp, lo_b, hi_b)
			}
		}
		lo_b = hi_b
	}
	for r in u64(0) ..< nv {
		key := tmp[r]
		u := u32(key & 0x00ff_ffff)
		uord[r] = u
		uinv[u64(u)] = u32(r)
		if xy_safe {
			keys[r] = ft_key_xy(key, min_x, min_y)
		}
	}
	return true
}

// 4-way unrolled FNV-1a vertex-ID emit for the pure degree-2 fast path. Only taken
// when the whole 4-vertex group stays inside the 24-bit 3-byte window, where the
// last step is the precomputed `FT_FNV_P5` constant instead of a byte mix.
ft_vid4 :: proc "contextless" (lid_prefix: u64, base_vi: u64) -> (u64, u64, u64, u64) {
	p: u64 = 1099511628211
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

// === CSR general-degree walker (Wave 14A) ===
// Replaces the `ft_fallback_layer` / `m2_ref_layer_from_fused` allocations for
// non-manifold / open layers: one CSR build, then an O(cnt) chain + loop walk.
// Ties on neighbor rank `cnv` break by ascending `seg_ids[base + k]` so the emitted
// `topo_hash` stays 100% bit-exact with `m2_topology_reconstruct`.
@(cold)
ft_topo_general_layer :: proc(
	lid_prefix: u64,
	li_u32: u32,
	base: u64,
	cnt: u64,
	nv: u64,
	v_off: u64,
	p_off: u64,
	vis_mark: u8,
	seg_ids: []u64,
	ux: []i64,
	uy: []i64,
	uord: []u32,
	uinv: []u32,
	seg_ab: []u64,
	deg: []u32,
	csr_off: []u32,
	csr_cur: []u32,
	csr_seg: []u32,
	csr_nb: []u32,
	walk_next: []u32,
	walk_seg: []u32,
	vis: []u8,
	out: ^Topo_Result,
) -> (i32, u64, u64, u64) {
	e2 := cnt * 2
	if nv > u64(len(uinv)) ||
	   nv + 1 > u64(len(csr_off)) ||
	   nv > u64(len(csr_cur)) ||
	   nv > u64(len(deg)) ||
	   nv > u64(len(walk_next)) ||
	   nv > u64(len(walk_seg)) ||
	   e2 > u64(len(csr_seg)) ||
	   e2 > u64(len(csr_nb)) ||
	   cnt > u64(len(seg_ab)) ||
	   cnt > u64(len(vis)) ||
	   nv > u64(len(uord)) ||
	   nv > u64(len(ux)) ||
	   nv > u64(len(uy)) ||
	   base + cnt > u64(len(seg_ids)) {
		return -1, 0, 0, 0
	}
	for vi in u64(0) ..< nv {
		deg[vi] = 0
		walk_next[vi] = 0
		walk_seg[vi] = 0
	}
	for k in u64(0) ..< cnt {
		ab := seg_ab[k]
		va := u64(uinv[ab >> 32])
		vb := u64(uinv[ab & 0xffff_ffff])
		seg_ab[k] = (va << 32) | vb
		deg[va] = deg[va] + 1
		deg[vb] = deg[vb] + 1
	}
	acc: u32 = 0
	nm_inc: u64 = 0
	for vi in u64(0) ..< nv {
		csr_off[vi] = acc
		csr_cur[vi] = acc
		d := deg[vi]
		if d > 2 {
			nm_inc = nm_inc + 1
		}
		acc = acc + d
		old := u64(uord[vi])
		append(
			&out.vertices,
			Topo_Vertex {
				id = ft_stable_id_child(lid_prefix, 11, vi),
				x = ux[old],
				y = uy[old],
				layer_index = li_u32,
				degree = d,
			},
		)
	}
	csr_off[nv] = acc
	for k in u64(0) ..< cnt {
		ab := seg_ab[k]
		va := ab >> 32
		vb := ab & 0xffff_ffff
		ku := u32(k)
		pp := u64(csr_cur[va])
		csr_seg[pp] = ku
		csr_nb[pp] = u32(vb)
		csr_cur[va] = u32(pp + 1)
		q := u64(csr_cur[vb])
		csr_seg[q] = ku
		csr_nb[q] = u32(va)
		csr_cur[vb] = u32(q + 1)
	}
	// Note: in `m2_topology_reconstruct`, ties on neighbor rank `cnv` break by ascending
	// `(seg_ids[base + k], endpoint)`. Compare `(cnv, seg_id)` explicitly so exact
	// `topo_hash` parity holds even if `seg_ids` are not strictly monotonic in `k`.
	open_inc: u64 = 0
	degen_inc: u64 = 0
	segs_emitted: u64 = 0
	local_loops: u64 = 0
	local_chains: u64 = 0
	cursor0: u64 = 0
	cursor1: u64 = 0
	for segs_emitted < cnt {
		start_v: u64 = 0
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
			cursor0 = cursor0 + 1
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
				cursor1 = cursor1 + 1
			}
		}
		if !found_start {
			break
		}
		cur_v := start_v
		for {
			os := u64(csr_off[cur_v])
			oe := u64(csr_off[cur_v + 1])
			best_seg: u64 = 0
			best_nv: u64 = 0
			best_sid: u64 = 0
			has_best := false
			for sc in os ..< oe {
				cs := u64(csr_seg[sc])
				if vis[cs] == vis_mark {
					continue
				}
				cnv := u64(csr_nb[sc])
				csid := seg_ids[base + cs]
				if !has_best || cnv < best_nv || (cnv == best_nv && csid < best_sid) {
					best_seg = cs
					best_nv = cnv
					best_sid = csid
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
					segs_emitted = segs_emitted + sc_c
					cid := ft_stable_id_child(lid_prefix, 12, local_chains)
					local_chains = local_chains + 1
					open_inc = open_inc + 1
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
					o_ev := u64(uord[ev2])
					vx := ux[o_ev]
					vy := uy[o_ev]
					if first_pt {
						fx = vx
						fy = vy
						px = vx
						py = vy
						first_pt = false
					} else {
						area = area + ft_cross_term(px, py, vx, vy)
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
				segs_emitted = segs_emitted + psc
				w: i8 = 0
				if pvc >= 3 {
					area = area + ft_cross_term(px, py, fx, fy)
					w = ft_i128_sign(area)
				} else {
					area = 0
				}
				pid := ft_stable_id_child(lid_prefix, 7, local_loops)
				local_loops = local_loops + 1
				pkind: u8 = 1
				if w == 0 {
					degen_inc = degen_inc + 1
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

@(cold)
ft_fallback_layer :: proc(
	f: Fused_Result,
	li_u32: u32,
	lid: u64,
	base: u64,
	cnt: u64,
	v_off: u64,
	p_off: u64,
	out: ^Topo_Result,
) -> (i32, u64, u64, u64) {
	return m2_ref_layer_from_fused(f, li_u32, lid, base, cnt, v_off, p_off, out)
}

ft_cluster_layer :: proc(
	sx0_v: []i64,
	sy0_v: []i64,
	sx1_v: []i64,
	sy1_v: []i64,
	base: u64,
	cnt: u64,
	mask: u64,
	cur_stamp: u32,
	ht: []Ht_Slot,
	ux: []i64,
	uy: []i64,
	seg_ab: []u64,
) -> (
	nv_out: u64,
	min_x_out: i64,
	max_x_out: i64,
	min_y_out: i64,
	max_y_out: i64,
) {
	end_src := base + cnt
	need_u := cnt * 2
	if u64(len(sx0_v)) < end_src ||
	   u64(len(sy0_v)) < end_src ||
	   u64(len(sx1_v)) < end_src ||
	   u64(len(sy1_v)) < end_src ||
	   u64(len(seg_ab)) < cnt ||
	   u64(len(ux)) < need_u ||
	   u64(len(uy)) < need_u ||
	   u64(len(ht)) <= mask {
		return max(u64), 0, 0, 0, 0
	}
	nv_u32: u32 = 0
	has_prev := false
	prev_x0: i64 = 0
	prev_y0: i64 = 0
	prev_va: u32 = 0
	// Bounding box of the unique vertices, tracked in registers while inserting.
	if cnt == 0 {
		return 0, 0, 0, 0, 0
	}
	min_x := sx0_v[base]
	max_x := min_x
	min_y := sy0_v[base]
	max_y := min_y

	for k in u64(0) ..< cnt {
		si := base + k
		x0 := sx0_v[si]
		y0 := sy0_v[si]
		va: u32 = 0
		if has_prev && x0 == prev_x0 && y0 == prev_y0 {
			va = prev_va
		} else {
			slot := ft_xy_hash(x0, y0) & mask
			for {
				s0 := ht[slot]
				if s0.stamp != cur_stamp {
					va = nv_u32
					uid := u64(va)
					ux[uid] = x0
					uy[uid] = y0
					if x0 < min_x {min_x = x0} else if x0 > max_x {max_x = x0}
					if y0 < min_y {min_y = y0} else if y0 > max_y {max_y = y0}
					ht[slot] = Ht_Slot{x = x0, y = y0, val = va, stamp = cur_stamp}
					nv_u32 = va + 1
					break
				}
				if s0.x == x0 && s0.y == y0 {
					va = s0.val
					break
				}
				slot = (slot + 1) & mask
			}
			has_prev = true
			prev_x0 = x0
			prev_y0 = y0
			prev_va = va
		}
		vb_out: u32 = 0
		x1 := sx1_v[si]
		y1 := sy1_v[si]
		slot1 := ft_xy_hash(x1, y1) & mask
		for {
			s1 := ht[slot1]
			if s1.stamp != cur_stamp {
				vb := nv_u32
				vb_out = vb
				uid1 := u64(vb)
				ux[uid1] = x1
				uy[uid1] = y1
				if x1 < min_x {min_x = x1} else if x1 > max_x {max_x = x1}
				if y1 < min_y {min_y = y1} else if y1 > max_y {max_y = y1}
				ht[slot1] = Ht_Slot{x = x1, y = y1, val = vb, stamp = cur_stamp}
				nv_u32 = vb + 1
				break
			}
			if s1.x == x1 && s1.y == y1 {
				vb_out = s1.val
				break
			}
			slot1 = (slot1 + 1) & mask
		}
		// ONE packed 64-bit store instead of the previous two 32-bit stores.
		seg_ab[k] = (u64(va) << 32) | u64(vb_out)
	}
	return u64(nv_u32), min_x, max_x, min_y, max_y
}

fused_topology_reconstruct :: proc(s: Schedule, f: Fused_Result, ws: ^Fused_Topo_Workspace, out: ^Topo_Result) -> i32 {
	layer_n := u64(len(s.layer_z))
	lids_v := s.layer_ids
	lo_v := f.layer_off
	lc_v := f.layer_cnt
	sx0_v := f.seg_x0
	sy0_v := f.seg_y0
	sx1_v := f.seg_x1
	sy1_v := f.seg_y1

	clear(&out.layers)
	clear(&out.vertices)
	clear(&out.paths)
	clear(&out.path_verts)
	clear(&out.path_segs)
	out.open_chain_count = 0
	out.degen_loop_count = 0
	out.non_manifold_count = 0

	reserve(&out.layers, int(layer_n))
	kept_count := u64(len(sx0_v))
	reserve(&out.vertices, int(kept_count))
	reserve(&out.path_verts, int(kept_count))
	reserve(&out.path_segs, int(kept_count))

	max_cnt: u64 = 16
	for li in u64(0) ..< layer_n {
		c := u64(lc_v[li])
		if c > max_cnt {
			max_cnt = c
		}
	}
	max_cap: u64 = 16
	// A layer has at most `2 * cnt` unique vertices, so `3 * cnt` (rounded up to a
	// power of two) is strictly greater than the worst-case fill -> never loops.
	target_max := max_cnt * 2 + max_cnt
	for max_cap < target_max {
		max_cap = max_cap << 1
	}
	max_pts := max_cnt * 2

	ft_ensure_ht(&ws.ht, max_cap)
	fm1_ensure_i64_len(&ws.ux, max_pts)
	fm1_ensure_i64_len(&ws.uy, max_pts)
	fm1_ensure_u32_len(&ws.uord, max_pts)
	fm1_ensure_u32_len(&ws.uinv, max_pts)
	fm1_ensure_u32_len(&ws.adj0, max_pts)
	fm1_ensure_u32_len(&ws.adj1, max_pts)
	fm1_ensure_u64_len(&ws.seg_ab, max_cnt)
	fm1_ensure_u8_len(&ws.vis, max_cnt)
	fm1_ensure_u64_len(&ws.pack_keys, max_pts)
	fm1_ensure_u64_len(&ws.pack_tmp, max_pts)
	fm1_ensure_u32_len(&ws.csr_off, max_pts + 1)
	fm1_ensure_u32_len(&ws.csr_cur, max_pts)
	fm1_ensure_u32_len(&ws.csr_seg, max_pts)
	fm1_ensure_u32_len(&ws.csr_nb, max_pts)
	fm1_ensure_u32_len(&ws.csr_ws, max_pts)
	if u64(len(ws.vl)) < max_pts {
		_ = resize(&ws.vl, int(max_pts))
	}

	ht := ws.ht[:]
	ux := ws.ux[:]
	uy := ws.uy[:]
	uord := ws.uord[:]
	uinv := ws.uinv[:]
	adj0 := ws.adj0[:]
	adj1 := ws.adj1[:]
	seg_ab := ws.seg_ab[:]
	vis := ws.vis[:]
	pk := ws.pack_keys[:]
	pt := ws.pack_tmp[:]
	csr_off := ws.csr_off[:]
	csr_cur := ws.csr_cur[:]
	csr_seg := ws.csr_seg[:]
	csr_nb := ws.csr_nb[:]
	csr_ws := ws.csr_ws[:]
	vl := ws.vl[:]
	sids_v := f.seg_ids[:]

	cur_stamp := ws.stamp
	cur_vis_gen := ws.vis_gen
	open_total: u64 = 0
	degen_total: u64 = 0
	nm_total: u64 = 0
	sentinel: u32 = 0xffff_ffff
	base_prefix := fnv_u32_le(FNV_OFFSET, 1)

	for li in u64(0) ..< layer_n {
		base := lo_v[li]
		cnt := u64(lc_v[li])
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
			ft_reset_stamps(ht)
			cur_stamp = 1
		} else {
			cur_stamp = cur_stamp + 1
		}
		hcap: u64 = 16
		target := cnt * 2 + cnt
		for hcap < target {
			hcap = hcap << 1
		}
		mask := hcap - 1

		nv, min_x, max_x, min_y, max_y := ft_cluster_layer(
			sx0_v[:],
			sy0_v[:],
			sx1_v[:],
			sy1_v[:],
			base,
			cnt,
			mask,
			cur_stamp,
			ht,
			ux,
			uy,
			seg_ab,
		)
		if nv == max(u64) {
			return -1
		}

		pure_deg2 := nv == cnt
		// Every non-empty layer is packed (or quicksorted) before the degree check, so
		// both the pure degree-2 path and `ft_topo_general_layer` see sorted vertices.
		x_span := u64(max_x - min_x)
		y_span := u64(max_y - min_y)
		packed := ft_pack_verts(
			uord,
			uinv,
			pk,
			pt,
			ux,
			uy,
			nv,
			min_x,
			min_y,
			x_span,
			y_span,
		)
		if !packed {
			for i in u64(0) ..< nv {
				uord[i] = u32(i)
			}
			ft_sort_verts(uord, ux, uy, nv)
			for r in u64(0) ..< nv {
				uinv[u64(uord[r])] = u32(r)
			}
		}
		// Same i32-window test as `ft_pack_verts`: when it holds and packing
		// succeeded, `pk[r]` already is the packed `(x, y)` of rank `r`.
		xy_decoded := packed && min_x >= -2_000_000_000 && min_x <= 2_000_000_000 - i64(x_span) &&
		              min_y >= -2_000_000_000 && min_y <= 2_000_000_000 - i64(y_span)
		if pure_deg2 {
			for vi in u64(0) ..< nv {
				vl[vi] = Ft_Vlink{first = sentinel}
			}
			// Remap ALL `0..<cnt` segments before giving up: the general walker needs a
			// fully remapped `seg_ab` even when `pure_deg2` flips to false. The XOR
			// links are filled in the same pass; the degree check below is branchless.
			for k in u64(0) ..< cnt {
				ab := seg_ab[k]
				va := u64(uinv[ab >> 32])
				vb := u64(uinv[ab & 0xffff_ffff])
				seg_ab[k] = (va << 32) | vb
				ku := u32(k)
				la := &vl[va]
				if la.deg == 0 {
					la.first = ku
				}
				la.nb ~= u32(vb)
				la.sg ~= ku
				la.deg += 1
				lb := &vl[vb]
				if lb.deg == 0 {
					lb.first = ku
				}
				lb.nb ~= u32(va)
				lb.sg ~= ku
				lb.deg += 1
			}
			bad_deg: u32 = 0
			for vi in u64(0) ..< nv {
				bad_deg |= vl[vi].deg ~ 2
			}
			if bad_deg != 0 {
				pure_deg2 = false
			}
		}

		if pure_deg2 {
			lim32: i64 = 1_000_000
			lim_i32_max: i64 = 2_000_000_000
			rxy_safe := min_x >= -lim_i32_max && max_x <= lim_i32_max && min_y >= -lim_i32_max && max_y <= lim_i32_max
			area64_safe := nv <= 2_000_000 && min_x >= -lim32 && max_x <= lim32 && min_y >= -lim32 && max_y <= lim32
			v_end := v_off + nv
			if u64(len(out.vertices)) < v_end {
				_ = resize(&out.vertices, int(v_end))
			}
			pv_base := u64(len(out.path_verts))
			ps_base := u64(len(out.path_segs))
			pv_end := pv_base + cnt
			ps_end := ps_base + cnt
			if u64(len(out.path_verts)) < pv_end {
				_ = resize(&out.path_verts, int(pv_end))
			}
			if u64(len(out.path_segs)) < ps_end {
				_ = resize(&out.path_segs, int(ps_end))
			}
			v_mut := out.vertices[:]
			pv_mut := out.path_verts[:]
			ps_mut := out.path_segs[:]
			vi_e: u64 = 0
			for vi_e + 4 <= nv {
				x0: i64 = 0
				y0: i64 = 0
				x1: i64 = 0
				y1: i64 = 0
				x2: i64 = 0
				y2: i64 = 0
				x3: i64 = 0
				y3: i64 = 0
				if xy_decoded {
					p0 := pk[vi_e]
					p1 := pk[vi_e + 1]
					p2 := pk[vi_e + 2]
					p3 := pk[vi_e + 3]
					x0 = i64(i32(u32(p0 >> 32)))
					y0 = i64(i32(u32(p0)))
					x1 = i64(i32(u32(p1 >> 32)))
					y1 = i64(i32(u32(p1)))
					x2 = i64(i32(u32(p2 >> 32)))
					y2 = i64(i32(u32(p2)))
					x3 = i64(i32(u32(p3 >> 32)))
					y3 = i64(i32(u32(p3)))
				} else {
					o0 := u64(uord[vi_e])
					o1 := u64(uord[vi_e + 1])
					o2 := u64(uord[vi_e + 2])
					o3 := u64(uord[vi_e + 3])
					x0 = ux[o0]
					y0 = uy[o0]
					x1 = ux[o1]
					y1 = uy[o1]
					x2 = ux[o2]
					y2 = uy[o2]
					x3 = ux[o3]
					y3 = uy[o3]
					if rxy_safe {
						pk[vi_e] = (u64(u32(i32(x0))) << 32) | u64(u32(i32(y0)))
						pk[vi_e + 1] = (u64(u32(i32(x1))) << 32) | u64(u32(i32(y1)))
						pk[vi_e + 2] = (u64(u32(i32(x2))) << 32) | u64(u32(i32(y2)))
						pk[vi_e + 3] = (u64(u32(i32(x3))) << 32) | u64(u32(i32(y3)))
					}
				}
				id0, id1, id2, id3 := ft_vid4(lid_prefix, vi_e)
				v_mut[v_off + vi_e] = Topo_Vertex{id = id0, x = x0, y = y0, layer_index = li_u32, degree = 2}
				v_mut[v_off + vi_e + 1] = Topo_Vertex{id = id1, x = x1, y = y1, layer_index = li_u32, degree = 2}
				v_mut[v_off + vi_e + 2] = Topo_Vertex{id = id2, x = x2, y = y2, layer_index = li_u32, degree = 2}
				v_mut[v_off + vi_e + 3] = Topo_Vertex{id = id3, x = x3, y = y3, layer_index = li_u32, degree = 2}
				vi_e = vi_e + 4
			}
			for vi_e < nv {
				xv: i64 = 0
				yv: i64 = 0
				if xy_decoded {
					pv := pk[vi_e]
					xv = i64(i32(u32(pv >> 32)))
					yv = i64(i32(u32(pv)))
				} else {
					old := u64(uord[vi_e])
					xv = ux[old]
					yv = uy[old]
					if rxy_safe {
						pk[vi_e] = (u64(u32(i32(xv))) << 32) | u64(u32(i32(yv)))
					}
				}
				v_mut[v_off + vi_e] = Topo_Vertex {
					id = ft_stable_id_child(lid_prefix, 11, vi_e),
					x = xv,
					y = yv,
					layer_index = li_u32,
					degree = 2,
				}
				vi_e = vi_e + 1
			}
			local_loop_id: u64 = 0
			pv_cur := pv_base
			ps_cur := ps_base
			for start_v in u64(0) ..< nv {
				sl := vl[start_v]
				if sl.first == sentinel {
					continue
				}
				// Leave towards the lower-ranked neighbour (ties: the first segment).
				s0 := sl.first
				ab0 := seg_ab[s0]
				n0 := u32(ab0 >> 32) ~ u32(ab0) ~ u32(start_v)
				n1 := sl.nb ~ n0
				use_n1 := n1 < n0
				cur_s := use_n1 ? sl.sg ~ s0 : s0
				next_v := use_n1 ? n1 : n0
				vl[start_v].first = sentinel
				pv_off := pv_cur
				ps_off := ps_cur
				cur_v := start_v
				area: i128 = 0
				area64: i64 = 0
				seg_cnt: u32 = 0
				px: i64 = 0
				py: i64 = 0
				if area64_safe {
					pc := pk[cur_v]
					px = i64(i32(u32(pc >> 32)))
					py = i64(i32(u32(pc)))
				} else {
					prev_orig := u64(uord[cur_v])
					px = ux[prev_orig]
					py = uy[prev_orig]
				}
				for {
					pv_mut[pv_cur] = u32(v_off + cur_v)
					ps_mut[ps_cur] = u32(base + u64(cur_s))
					pv_cur = pv_cur + 1
					ps_cur = ps_cur + 1
					seg_cnt = seg_cnt + 1
					if area64_safe {
						pn := pk[next_v]
						nx := i64(i32(u32(pn >> 32)))
						ny := i64(i32(u32(pn)))
						area64 = area64 + px * ny - py * nx
						px = nx
						py = ny
					} else {
						n_orig := u64(uord[next_v])
						nx := ux[n_orig]
						ny := uy[n_orig]
						area = area + ft_cross_term(px, py, nx, ny)
						px = nx
						py = ny
					}
					if u64(next_v) == start_v {
						break
					}
					// One dependent link load steps to the next vertex/segment.
					l := &vl[next_v]
					after := l.nb ~ u32(cur_v)
					cur_s ~= l.sg
					l.first = sentinel
					cur_v = u64(next_v)
					next_v = after
				}
				pid := ft_stable_id_child(lid_prefix, 7, local_loop_id)
				local_loop_id = local_loop_id + 1
				w: i8 = 0
				if area64_safe {
					area = i128(area64)
				}
				if seg_cnt >= 3 {
					w = ft_i128_sign(area)
				} else {
					area = 0
					w = 0
				}
				pkind: u8 = 0
				if w == 0 {
					degen_total = degen_total + 1
					pkind = 3
				} else {
					pkind = 1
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
			if pv_cur != pv_end {
				_ = resize(&out.path_verts, int(pv_cur))
			}
			if ps_cur != ps_end {
				_ = resize(&out.path_segs, int(ps_cur))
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
			// Generation-stamped `vis`: one bump per non-empty layer, zeroed only on wrap.
			// CSR general-degree walker: no `M1_Result` / `Topo_Result` allocation per
			// non-manifold or open layer.
			if cur_vis_gen == 255 {
				for vi in 0 ..< len(vis) {
					vis[vi] = 0
				}
				cur_vis_gen = 1
			} else {
				cur_vis_gen = cur_vis_gen + 1
			}
			if nv == cnt {
				for r in u64(0) ..< nv {
					uinv[r] = u32(r)
				}
			}
			rc, o, d, nm := ft_topo_general_layer(
				lid_prefix,
				li_u32,
				base,
				cnt,
				nv,
				v_off,
				p_off,
				cur_vis_gen,
				sids_v,
				ux,
				uy,
				uord,
				uinv,
				seg_ab,
				adj1,
				csr_off,
				csr_cur,
				csr_seg,
				csr_nb,
				adj0,
				csr_ws,
				vis,
				out,
			)
			if rc != 0 {
				return rc
			}
			open_total = open_total + o
			degen_total = degen_total + d
			nm_total = nm_total + nm
		}
	}

	out.open_chain_count = open_total
	out.degen_loop_count = degen_total
	out.non_manifold_count = nm_total

	ws.stamp = cur_stamp
	ws.vis_gen = cur_vis_gen
	return 0
}
