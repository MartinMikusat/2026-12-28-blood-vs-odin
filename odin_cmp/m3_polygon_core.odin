package main

// Exact 1:1 mirror of `src/m3_polygon_core.blood`: polygon canonicalization
// (minimum rotation, lexicographic path ordering, FNV order hash).

Poly_Canon_Result :: struct {
	px:           [dynamic]i64,
	py:           [dynamic]i64,
	offset:       [dynamic]u64,
	count:        [dynamic]u64,
	area_lo:      [dynamic]u64,
	area_hi:      [dynamic]i64,
	rot:          [dynamic]u64,
	is_canonical: bool,
	hash:         u64,
	error:        i32,
}

poly_canon_result_new :: proc() -> Poly_Canon_Result {
	return Poly_Canon_Result{
		px           = make([dynamic]i64),
		py           = make([dynamic]i64),
		offset       = make([dynamic]u64),
		count        = make([dynamic]u64),
		area_lo      = make([dynamic]u64),
		area_hi      = make([dynamic]i64),
		rot          = make([dynamic]u64),
		is_canonical = false,
		hash         = 0,
		error        = 0,
	}
}

@(private = "file")
p_validate_set :: proc(
	in_px, in_py: []i64,
	in_offset, in_count: []u64,
	max_pts, max_paths: u64,
) -> i32 {
	n_pts := u64(len(in_px))
	n_paths := u64(len(in_offset))
	if len(in_py) != len(in_px) || len(in_count) != len(in_offset) { return 1 }
	if n_pts > max_pts || n_paths > max_paths { return 2 }
	if n_paths == 0 && n_pts != 0 { return 1 }
	limit := MAX_PLANAR_UM
	expected: u64 = 0
	for pi in 0 ..< n_paths {
		off := in_offset[pi]
		cnt := in_count[pi]
		if off != expected || cnt < 3 || expected > n_pts || cnt > n_pts - expected { return 1 }
		prev_x := in_px[off + cnt - 1]
		prev_y := in_py[off + cnt - 1]
		for k in 0 ..< cnt {
			x := in_px[off + k]
			y := in_py[off + k]
			if x < -limit || x > limit || y < -limit || y > limit { return 4 }
			if x == prev_x && y == prev_y { return 1 }
			prev_x = x
			prev_y = y
		}
		expected = expected + cnt
	}
	if expected != n_pts { return 1 }
	return 0
}

@(private = "file")
p_path_area_2 :: proc(in_px, in_py: []i64, offset, count: u64) -> i128 {
	if count == 0 { return 0 }
	prev_x := in_px[offset + count - 1]
	prev_y := in_py[offset + count - 1]
	if count <= 1_000_000 {
		LIM :: i64(1_000_000)
		safe := prev_x >= -LIM && prev_x <= LIM && prev_y >= -LIM && prev_y <= LIM
		acc64: i64 = 0
		if safe {
			for k in 0 ..< count {
				x := in_px[offset + k]
				y := in_py[offset + k]
				if x < -LIM || x > LIM || y < -LIM || y > LIM {
					safe = false
					break
				}
				acc64 += prev_x * y - prev_y * x
				prev_x = x
				prev_y = y
			}
		}
		if safe {return i128(acc64)}
		prev_x = in_px[offset + count - 1]
		prev_y = in_py[offset + count - 1]
	}
	acc := i128(0)
	for k in 0 ..< count {
		x := in_px[offset + k]
		y := in_py[offset + k]
		t1 := i128(prev_x) * i128(y)
		t2 := i128(prev_y) * i128(x)
		acc = acc + (t1 - t2)
		prev_x = x
		prev_y = y
	}
	return acc
}

@(private = "file")
p_min_rotation :: proc(in_px, in_py: []i64, offset, count: u64) -> u64 {
	if count < 2 { return 0 }
	first: u64 = 0
	second: u64 = 1
	off: u64 = 0
	for first < count && second < count && off < count {
		ai := first + off >= count ? first + off - count : first + off
		bi := second + off >= count ? second + off - count : second + off
		ax := in_px[offset + ai]
		ay := in_py[offset + ai]
		bx := in_px[offset + bi]
		by := in_py[offset + bi]
		if ax == bx && ay == by {
			off = off + 1
			continue
		}
		if ax < bx || (ax == bx && ay < by) {
			second = second + off + 1
			if second == first { second = second + 1 }
		} else {
			first = first + off + 1
			if first == second { first = first + 1 }
		}
		off = 0
	}
	if first < second { return first }
	return second
}

@(private = "file")
p_path_less :: proc(
	in_px, in_py: []i64,
	in_offset, in_count: []u64,
	rot, area_lo: []u64,
	area_hi: []i64,
	ia, ib: u64,
) -> bool {
	off_a := in_offset[ia]
	cnt_a := in_count[ia]
	rot_a := rot[ia]
	off_b := in_offset[ib]
	cnt_b := in_count[ib]
	rot_b := rot[ib]
	lim := cnt_b < cnt_a ? cnt_b : cnt_a
	for k in 0 ..< lim {
		ka := rot_a + k >= cnt_a ? rot_a + k - cnt_a : rot_a + k
		kb := rot_b + k >= cnt_b ? rot_b + k - cnt_b : rot_b + k
		ax := in_px[off_a + ka]
		ay := in_py[off_a + ka]
		bx := in_px[off_b + kb]
		by := in_py[off_b + kb]
		if ax != bx { return ax < bx }
		if ay != by { return ay < by }
	}
	if cnt_a != cnt_b { return cnt_a < cnt_b }
	// Signed 128-bit compare of the (lo, hi) area pairs (i128_cmp order).
	if area_hi[ia] != area_hi[ib] { return area_hi[ia] < area_hi[ib] }
	return area_lo[ia] < area_lo[ib]
}

// Blood `sort_idx.sort_by { ... }` with the total comparator from
// `m3_polygon_canonicalize`: `p_path_less` is a strict total order once the
// final `a.cmp(b)` index tie-break is included, so an explicit merge sort with
// context arguments yields the identical permutation.
@(private = "file")
p_sort_path_indices :: proc(
	sort_idx: ^[dynamic]u32,
	in_px, in_py: []i64,
	in_offset, in_count: []u64,
	rot, area_lo: []u64,
	area_hi: []i64,
) {
	n := len(sort_idx)
	if n < 2 { return }
	tmp := make([]u32, n)
	defer delete(tmp)
	for width := 1; width < n; width *= 2 {
		for lo := 0; lo < n; lo += 2 * width {
			mid := min(lo + width, n)
			hi := min(lo + 2 * width, n)
			i, j, k := lo, mid, lo
			for i < mid && j < hi {
				a := sort_idx[i]
				b := sort_idx[j]
				if p_path_less(in_px, in_py, in_offset, in_count, rot, area_lo, area_hi, u64(a), u64(b)) {
					tmp[k] = a
					i += 1
				} else {
					tmp[k] = b
					j += 1
				}
				k += 1
			}
			for i < mid {
				tmp[k] = sort_idx[i]
				i += 1
				k += 1
			}
			for j < hi {
				tmp[k] = sort_idx[j]
				j += 1
				k += 1
			}
		}
		copy(sort_idx^[:], tmp)
	}
}

m3_polygon_canonicalize :: proc(
	in_px, in_py: []i64,
	in_offset, in_count: []u64,
	max_pts, max_paths: u64,
	out: ^Poly_Canon_Result,
) -> i32 {
	clear(&out.px)
	clear(&out.py)
	clear(&out.offset)
	clear(&out.count)
	clear(&out.area_lo)
	clear(&out.area_hi)
	clear(&out.rot)
	out.is_canonical = false
	out.hash = 0
	out.error = 0
	verr := p_validate_set(in_px, in_py, in_offset, in_count, max_pts, max_paths)
	if verr != 0 {
		out.error = verr
		return verr
	}

	n_pts := u64(len(in_px))
	n_paths := u64(len(in_offset))
	is_canon := true
	sort_idx := make([dynamic]u32, 0, int(n_paths))
	defer delete(sort_idx)
	for pi in 0 ..< n_paths {
		off := in_offset[pi]
		cnt := in_count[pi]
		r := p_min_rotation(in_px, in_py, off, cnt)
		if r != 0 { is_canon = false }
		area := p_path_area_2(in_px, in_py, off, cnt)
		area_lo := u64(area)
		area_hi := i64(area >> 64)
		if area_lo == 0 && area_hi == 0 { is_canon = false }
		append(&out.rot, r)
		append(&out.area_lo, area_lo)
		append(&out.area_hi, area_hi)
		append(&sort_idx, u32(pi))
		if pi > 0 && p_path_less(in_px, in_py, in_offset, in_count, out.rot[:], out.area_lo[:], out.area_hi[:], pi, pi - 1) {
			is_canon = false
		}
	}
	if n_paths >= 2 {
		p_sort_path_indices(&sort_idx, in_px, in_py, in_offset, in_count, out.rot[:], out.area_lo[:], out.area_hi[:])
	}
	write: u64 = 0
	for oi in 0 ..< n_paths {
		pi := u64(sort_idx[oi])
		off := in_offset[pi]
		cnt := in_count[pi]
		r := out.rot[pi]
		append(&out.offset, write)
		append(&out.count, cnt)
		for k in 0 ..< cnt {
			rk := r + k >= cnt ? r + k - cnt : r + k
			append(&out.px, in_px[off + rk])
			append(&out.py, in_py[off + rk])
		}
		write = write + cnt
	}
	h := FNV_OFFSET
	h = (h ~ n_paths) * FNV_PRIME
	for oi in 0 ..< n_paths {
		h = (h ~ out.offset[oi]) * FNV_PRIME
		h = (h ~ out.count[oi]) * FNV_PRIME
	}
	h = (h ~ n_pts) * FNV_PRIME
	for i in 0 ..< n_pts {
		h = (h ~ u64(out.px[i])) * FNV_PRIME
		h = (h ~ u64(out.py[i])) * FNV_PRIME
	}
	out.is_canonical = is_canon
	out.hash = h
	return 0
}
