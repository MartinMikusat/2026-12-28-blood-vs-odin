package main

// 1:1 port of `experimental/blood_slice/src/m3_boolean.blood` lines 395..725:
// turn comparator, binary-heap sorts for segments / boundary edges / raw paths,
// edge-start binary search, minimum-rotation scan, path area (native `i128`),
// and winding-side tally. `Bool_Ctx` lives in `m3_boolean_types.odin`.

// --- Turn comparator ---

b_cw_turn_less :: proc(rx, ry, ax, ay, bx, by: i64) -> bool {
	lim := i64(1_000_000_000)
	if rx >= -lim && rx <= lim && ry >= -lim && ry <= lim &&
	   ax >= -lim && ax <= lim && ay >= -lim && ay <= lim &&
	   bx >= -lim && bx <= lim && by >= -lim && by <= lim {
		a_cr := rx * ay - ry * ax
		b_cr := rx * by - ry * bx
		a_dt := rx * ax + ry * ay
		b_dt := rx * bx + ry * by
		a_first_s := a_cr < 0 || (a_cr == 0 && a_dt < 0)
		b_first_s := b_cr < 0 || (b_cr == 0 && b_dt < 0)
		if a_first_s != b_first_s {return a_first_s}
		return (ax * by - ay * bx) < 0
	}
	a_cross := i128(rx) * i128(ay) - i128(ry) * i128(ax)
	b_cross := i128(rx) * i128(by) - i128(ry) * i128(bx)
	a_dot := i128(rx) * i128(ax) + i128(ry) * i128(ay)
	b_dot := i128(rx) * i128(bx) + i128(ry) * i128(by)
	ac: i8 = a_cross < 0 ? -1 : (a_cross > 0 ? 1 : 0)
	bc: i8 = b_cross < 0 ? -1 : (b_cross > 0 ? 1 : 0)
	a_first_b := ac < 0 || (ac == 0 && a_dot < 0)
	b_first_b := bc < 0 || (bc == 0 && b_dot < 0)
	if a_first_b != b_first_b {return a_first_b}
	turn := i128(ax) * i128(by) - i128(ay) * i128(bx)
	return turn < 0
}

// === Sorts (iterative median-of-3 quicksort, insertion cutoff 24) ===

// Strict total order `(seg_min_x[i], i)` ascending.
b_seg_idx_less :: #force_inline proc(seg_min_x: []i64, ia, ib: u64) -> bool {
	ax := seg_min_x[ia]
	bx := seg_min_x[ib]
	if ax != bx {return ax < bx}
	return ia < ib
}

b_sort_segs :: proc(ctx: ^Bool_Ctx, n: u64) -> i32 {
	seg_order := ctx.seg_order[:]
	seg_min_x := ctx.seg_min_x[:]
	for i in u64(0) ..< n {seg_order[i] = u32(i)}
	if n < 2 {return 0}
	stk_lo: [64]u64
	stk_hi: [64]u64
	stk_lo[0] = 0
	stk_hi[0] = n
	sp := 1
	for sp > 0 {
		sp -= 1
		lo := stk_lo[sp]
		hi := stk_hi[sp]
		for hi - lo > 24 {
			mid := lo + ((hi - lo) >> 1)
			// Median-of-3 network, placed at seg_order[lo].
			if b_seg_idx_less(seg_min_x, u64(seg_order[lo]), u64(seg_order[mid])) {
				t := seg_order[lo]; seg_order[lo] = seg_order[mid]; seg_order[mid] = t
			}
			if b_seg_idx_less(seg_min_x, u64(seg_order[mid]), u64(seg_order[hi - 1])) {
				t := seg_order[mid]; seg_order[mid] = seg_order[hi - 1]; seg_order[hi - 1] = t
			}
			if b_seg_idx_less(seg_min_x, u64(seg_order[lo]), u64(seg_order[mid])) {
				t := seg_order[lo]; seg_order[lo] = seg_order[mid]; seg_order[mid] = t
			}
			t := seg_order[lo]; seg_order[lo] = seg_order[mid]; seg_order[mid] = t
			piv := u64(seg_order[lo])
			i := lo
			j := hi
			for {
				for {
					if i + 1 >= hi {break}
					i += 1
					if !b_seg_idx_less(seg_min_x, u64(seg_order[i]), piv) {break}
				}
				for {
					if j <= lo {break}
					j -= 1
					if !b_seg_idx_less(seg_min_x, piv, u64(seg_order[j])) {break}
				}
				if i >= j {break}
				t2 := seg_order[i]; seg_order[i] = seg_order[j]; seg_order[j] = t2
			}
			t3 := seg_order[lo]; seg_order[lo] = seg_order[j]; seg_order[j] = t3
			left_len := j - lo
			right_len := hi - (j + 1)
			if left_len > right_len {
				stk_lo[sp] = lo; stk_hi[sp] = j; sp += 1
				lo = j + 1
			} else {
				stk_lo[sp] = j + 1; stk_hi[sp] = hi; sp += 1
				hi = j
			}
		}
		for i in lo + 1 ..< hi {
			v := u64(seg_order[i])
			j := i
			for j > lo {
				p := u64(seg_order[j - 1])
				if !b_seg_idx_less(seg_min_x, v, p) {break}
				seg_order[j] = seg_order[j - 1]
				j -= 1
			}
			seg_order[j] = u32(v)
		}
	}
	return 0
}

b_edge_less :: #force_inline proc(ctx: ^Bool_Ctx, ia: u64, ib: u64) -> bool {
	if ctx.b_ax[ia] != ctx.b_ax[ib] {return ctx.b_ax[ia] < ctx.b_ax[ib]}
	if ctx.b_ay[ia] != ctx.b_ay[ib] {return ctx.b_ay[ia] < ctx.b_ay[ib]}
	if ctx.b_bx[ia] != ctx.b_bx[ib] {return ctx.b_bx[ia] < ctx.b_bx[ib]}
	return ctx.b_by[ia] < ctx.b_by[ib]
}

// Tuple comparison `(ax, ay, bx, by, original index)` ascending.
b_edge_cmp :: #force_inline proc(b_ax, b_ay, b_bx, b_by: []i64, ia, ib: u64) -> i32 {
	av := b_ax[ia]; bv := b_ax[ib]
	if av != bv {return av < bv ? -1 : 1}
	av = b_ay[ia]; bv = b_ay[ib]
	if av != bv {return av < bv ? -1 : 1}
	av = b_bx[ia]; bv = b_bx[ib]
	if av != bv {return av < bv ? -1 : 1}
	av = b_by[ia]; bv = b_by[ib]
	if av != bv {return av < bv ? -1 : 1}
	if ia != ib {return ia < ib ? -1 : 1}
	return 0
}

// Strict total order `(ax, ay, bx, by, index)` ascending.
b_edge_idx_less :: #force_inline proc(b_ax, b_ay, b_bx, b_by: []i64, ia, ib: u64) -> bool {
	return b_edge_cmp(b_ax, b_ay, b_bx, b_by, ia, ib) < 0
}

b_sort_b_edges :: proc(ctx: ^Bool_Ctx, n: u64) -> i32 {
	b_order := ctx.b_order[:]
	b_ax := ctx.b_ax[:]
	b_ay := ctx.b_ay[:]
	b_bx := ctx.b_bx[:]
	b_by := ctx.b_by[:]
	for i in u64(0) ..< n {b_order[i] = u32(i)}
	if n < 2 {return 0}
	stk_lo: [64]u64
	stk_hi: [64]u64
	stk_lo[0] = 0
	stk_hi[0] = n
	sp := 1
	for sp > 0 {
		sp -= 1
		lo := stk_lo[sp]
		hi := stk_hi[sp]
		for hi - lo > 24 {
			mid := lo + ((hi - lo) >> 1)
			if b_edge_idx_less(b_ax, b_ay, b_bx, b_by, u64(b_order[lo]), u64(b_order[mid])) {
				t := b_order[lo]; b_order[lo] = b_order[mid]; b_order[mid] = t
			}
			if b_edge_idx_less(b_ax, b_ay, b_bx, b_by, u64(b_order[mid]), u64(b_order[hi - 1])) {
				t := b_order[mid]; b_order[mid] = b_order[hi - 1]; b_order[hi - 1] = t
			}
			if b_edge_idx_less(b_ax, b_ay, b_bx, b_by, u64(b_order[lo]), u64(b_order[mid])) {
				t := b_order[lo]; b_order[lo] = b_order[mid]; b_order[mid] = t
			}
			t := b_order[lo]; b_order[lo] = b_order[mid]; b_order[mid] = t
			piv := u64(b_order[lo])
			i := lo
			j := hi
			for {
				for {
					if i + 1 >= hi {break}
					i += 1
					if !b_edge_idx_less(b_ax, b_ay, b_bx, b_by, u64(b_order[i]), piv) {break}
				}
				for {
					if j <= lo {break}
					j -= 1
					if !b_edge_idx_less(b_ax, b_ay, b_bx, b_by, piv, u64(b_order[j])) {break}
				}
				if i >= j {break}
				t2 := b_order[i]; b_order[i] = b_order[j]; b_order[j] = t2
			}
			t3 := b_order[lo]; b_order[lo] = b_order[j]; b_order[j] = t3
			left_len := j - lo
			right_len := hi - (j + 1)
			if left_len > right_len {
				stk_lo[sp] = lo; stk_hi[sp] = j; sp += 1
				lo = j + 1
			} else {
				stk_lo[sp] = j + 1; stk_hi[sp] = hi; sp += 1
				hi = j
			}
		}
		for i in lo + 1 ..< hi {
			v := u64(b_order[i])
			j := i
			for j > lo {
				p := u64(b_order[j - 1])
				if !b_edge_idx_less(b_ax, b_ay, b_bx, b_by, v, p) {break}
				b_order[j] = b_order[j - 1]
				j -= 1
			}
			b_order[j] = u32(v)
		}
	}
	return 0
}

b_raw_less :: proc(ctx: ^Bool_Ctx, ia: u64, ib: u64) -> bool {
	off_a := ctx.raw_off[ia]
	cnt_a := ctx.raw_cnt[ia]
	rot_a := ctx.raw_rot[ia]
	off_b := ctx.raw_off[ib]
	cnt_b := ctx.raw_cnt[ib]
	rot_b := ctx.raw_rot[ib]
	lim := cnt_a
	if cnt_b < lim {lim = cnt_b}
	for k in u64(0) ..< lim {
		ka := rot_a + k
		if ka >= cnt_a {ka = ka - cnt_a}
		kb := rot_b + k
		if kb >= cnt_b {kb = kb - cnt_b}
		ax := ctx.raw_px[off_a + ka]
		ay := ctx.raw_py[off_a + ka]
		bx := ctx.raw_px[off_b + kb]
		by := ctx.raw_py[off_b + kb]
		if ax != bx {return ax < bx}
		if ay != by {return ay < by}
	}
	if cnt_a != cnt_b {return cnt_a < cnt_b}
	aa := i128(ctx.raw_area_lo[ia]) | (i128(ctx.raw_area_hi[ia]) << 64)
	ab := i128(ctx.raw_area_lo[ib]) | (i128(ctx.raw_area_hi[ib]) << 64)
	return aa < ab
}

b_raw_sift :: proc(ctx: ^Bool_Ctx, n: u64, start: u64) -> i32 {
	pos := start
	for {
		left := pos * 2 + 1
		if left >= n {break}
		best := left
		right := left + 1
		if right < n {
			ri := u64(ctx.sort_idx[right])
			bi := u64(ctx.sort_idx[best])
			if b_raw_less(ctx, bi, ri) || (bi < ri && !b_raw_less(ctx, ri, bi)) {
				best = right
			}
		}
		pi := u64(ctx.sort_idx[pos])
		bi2 := u64(ctx.sort_idx[best])
		if b_raw_less(ctx, bi2, pi) || (bi2 <= pi && !b_raw_less(ctx, pi, bi2)) {break}
		t := ctx.sort_idx[pos]
		ctx.sort_idx[pos] = ctx.sort_idx[best]
		ctx.sort_idx[best] = t
		pos = best
	}
	return 0
}

b_sort_raw :: proc(ctx: ^Bool_Ctx, n: u64) -> i32 {
	for i in u64(0) ..< n {ctx.sort_idx[i] = u32(i)}
	if n < 2 {return 0}
	s := (n - 2) >> 1
	for {
		b_raw_sift(ctx, n, s)
		if s == 0 {break}
		s = s - 1
	}
	end := n - 1
	for {
		top := ctx.sort_idx[0]
		ctx.sort_idx[0] = ctx.sort_idx[end]
		ctx.sort_idx[end] = top
		if end == 1 {break}
		b_raw_sift(ctx, end, 0)
		end = end - 1
	}
	return 0
}

// === Edge / loop helpers ===

b_find_edge_start :: proc(ctx: ^Bool_Ctx, n_kept: u64, x: i64, y: i64) -> u64 {
	lo := u64(0)
	hi := n_kept
	for {
		if lo >= hi {break}
		mid := (lo + hi) >> 1
		ei := u64(ctx.b_order[mid])
		ex := ctx.b_ax[ei]
		ey := ctx.b_ay[ei]
		if ex < x || (ex == x && ey < y) {
			lo = mid + 1
		} else {
			hi = mid
		}
	}
	return lo
}

b_min_rot :: proc(ctx: ^Bool_Ctx, off: u64, cnt: u64) -> u64 {
	if cnt < 2 {return 0}
	first := u64(0)
	second := u64(1)
	o := u64(0)
	for first < cnt && second < cnt && o < cnt {
		ai := first + o
		if ai >= cnt {ai = ai - cnt}
		bi := second + o
		if bi >= cnt {bi = bi - cnt}
		ax := ctx.raw_px[off + ai]
		ay := ctx.raw_py[off + ai]
		bx := ctx.raw_px[off + bi]
		by := ctx.raw_py[off + bi]
		if ax == bx && ay == by {
			o = o + 1
			continue
		}
		if ax < bx || (ax == bx && ay < by) {
			second = second + o + 1
			if second == first {second = second + 1}
		} else {
			first = first + o + 1
			if first == second {first = first + 1}
		}
		o = 0
	}
	if first < second {return first}
	return second
}

b_path_area_2 :: proc(ctx: ^Bool_Ctx, off: u64, cnt: u64) -> i128 {
	if cnt == 0 {return 0}
	if cnt <= 4_000_000 {
		// Exact i64 bounds: 40_000 * 2e14 = 8e18 < i64.max;
		// 4_000_000 * 2e12 = 8e18 < i64.max.
		lim: i64 = 1_000_000
		if cnt <= 40_000 {
			lim = 10_000_000
		}
		px := ctx.raw_px[off + cnt - 1]
		py := ctx.raw_py[off + cnt - 1]
		safe := px >= -lim && px <= lim && py >= -lim && py <= lim
		acc64: i64 = 0
		if safe {
			for k in u64(0) ..< cnt {
				x := ctx.raw_px[off + k]
				y := ctx.raw_py[off + k]
				if x < -lim || x > lim || y < -lim || y > lim {
					safe = false
					break
				}
				acc64 += px * y - py * x
				px = x
				py = y
			}
		}
		if safe {return i128(acc64)}
	}
	px := ctx.raw_px[off + cnt - 1]
	py := ctx.raw_py[off + cnt - 1]
	acc := i128(0)
	for k in u64(0) ..< cnt {
		x := ctx.raw_px[off + k]
		y := ctx.raw_py[off + k]
		acc = acc + (i128(px) * i128(y) - i128(py) * i128(x))
		px = x
		py = y
	}
	return acc
}

b_sort_w_by_miny :: proc(ctx: ^Bool_Ctx, start, end_i: u64) {
	if end_i <= start + 1 {return}
	w_ax := ctx.w_ax[:]
	w_ay := ctx.w_ay[:]
	w_bx := ctx.w_bx[:]
	w_by := ctx.w_by[:]
	split_px := ctx.split_px[:]
	split_py := ctx.split_py[:]
	n := end_i - start
	gap := n / 2
	// Precompute sorted min_y and prefix_max_y into dead split_py / split_px
	// buffers (length BOOL_MAX_SPLITS == max_w) for exact O(log n + active) scan.
	if int(end_i) <= len(split_px) && int(end_i) <= len(split_py) {
		for ei in start ..< end_i {
			ay := w_ay[ei]
			by := w_by[ei]
			split_py[ei] = ay < by ? ay : by
		}
		for gap > 0 {
			for k in gap ..< n {
				i := start + k
				ax := w_ax[i]; ay := w_ay[i]
				bx := w_bx[i]; by := w_by[i]
				km := split_py[i]
				j := k
				for j >= gap {
					pi := start + j - gap
					pm := split_py[pi]
					if pm <= km {break}
					di := start + j
					split_py[di] = pm
					w_ax[di] = w_ax[pi]; w_ay[di] = w_ay[pi]
					w_bx[di] = w_bx[pi]; w_by[di] = w_by[pi]
					j -= gap
				}
				di := start + j
				split_py[di] = km
				w_ax[di] = ax; w_ay[di] = ay
				w_bx[di] = bx; w_by[di] = by
			}
			gap /= 2
		}
		// BLOCK = 16 per-block `(max_y, max_x)` stored in dead split_px:
		// split_px[start + b] = max_y of block b, split_px[start + n_blk + b] = max_x.
		// For n >= 32, 2*ceil(n/16) <= n so both arrays fit inside split_px[start..<end_i].
		if n >= 32 {
			n_blk := (n + 15) / 16
			for b in u64(0) ..< n_blk {
				blo := start + b * 16
				bhi := blo + 16
				if bhi > end_i {bhi = end_i}
				my := i64(min(i64))
				mx := i64(min(i64))
				for k in blo ..< bhi {
					ay := w_ay[k]
					by := w_by[k]
					v := ay > by ? ay : by
					if v > my {my = v}
					ax := w_ax[k]
					bx := w_bx[k]
					vx := ax > bx ? ax : bx
					if vx > mx {mx = vx}
				}
				split_px[start + b] = my
				split_px[start + n_blk + b] = mx
			}
		}
		return
	}
	for gap > 0 {
		for k in gap ..< n {
			i := start + k
			ax := w_ax[i]; ay := w_ay[i]
			bx := w_bx[i]; by := w_by[i]
			km := ay < by ? ay : by
			j := k
			for j >= gap {
				pi := start + j - gap
				pay := w_ay[pi]; pby := w_by[pi]
				pm := pay < pby ? pay : pby
				if pm <= km {break}
				di := start + j
				w_ax[di] = w_ax[pi]; w_ay[di] = pay
				w_bx[di] = w_bx[pi]; w_by[di] = pby
				j -= gap
			}
			di := start + j
			w_ax[di] = ax; w_ay[di] = ay
			w_bx[di] = bx; w_by[di] = by
		}
		gap /= 2
	}
}

b_winding_both :: proc(
	mx2: i64,
	my2: i64,
	nx: i64,
	ny: i64,
	ctx: ^Bool_Ctx,
	start: u64,
	end_i: u64,
	all_fast: bool,
) -> (wl: i32, wr: i32) {
	LIM :: i64(1_000_000_000)
	if all_fast && mx2 >= -LIM && mx2 <= LIM && my2 >= -LIM && my2 <= LIM && nx >= -LIM && nx <= LIM && ny >= -LIM && ny <= LIM {
		split_px := ctx.split_px[:]
		split_py := ctx.split_py[:]
		w_ax := ctx.w_ax[:]
		w_ay := ctx.w_ay[:]
		w_bx := ctx.w_bx[:]
		w_by := ctx.w_by[:]
		// Find first index in [start, end_i) with 2*min_y > my2 (exact upper bound).
		lo := start
		hi := end_i
		if end_i - start >= 32 && int(end_i) <= len(split_px) && int(end_i) <= len(split_py) {
			for lo < hi {
				mid := lo + ((hi - lo) >> 1)
				if 2 * split_py[mid] <= my2 {
					lo = mid + 1
				} else {
					hi = mid
				}
			}
			if hi == start {return wl, wr}
			n := end_i - start
			n_blk := (n + 15) / 16
			last_blk := (hi - 1 - start) / 16
			b := last_blk + 1
			for b > 0 {
				b -= 1
				// Skip whole block if its max_y or max_x lies strictly left/below.
				if 2 * split_px[start + b] < my2 || 2 * split_px[start + n_blk + b] < mx2 {continue}
				blk_lo := start + b * 16
				blk_hi := blk_lo + 16
				if blk_hi > hi {blk_hi = hi}
				for k in blk_lo ..< blk_hi {
					eay := w_ay[k]
					eby := w_by[k]
					ay2 := 2 * eay
					by2 := 2 * eby
					maxy2 := ay2 > by2 ? ay2 : by2
					if maxy2 < my2 {continue}
					eax := w_ax[k]
					ebx := w_bx[k]
					if 2 * (eax > ebx ? eax : ebx) < mx2 {continue}
					a_bl := ay2 < my2 || (ay2 == my2 && ny >= 0)
					b_bl := by2 < my2 || (by2 == my2 && ny >= 0)
					a_br := ay2 < my2 || (ay2 == my2 && ny <= 0)
					b_br := by2 < my2 || (by2 == my2 && ny <= 0)
					dl := a_bl != b_bl
					dr := a_br != b_br
					if !dl && !dr {continue}
					dx := ebx - eax
					dy := eby - eay
					c64 := dx * (my2 - ay2) - dy * (mx2 - 2 * eax)
					sgn_l, sgn_r: i32
					if c64 != 0 {
						s: i32 = c64 > 0 ? 1 : -1
						sgn_l = s
						sgn_r = s
					} else {
						cn64 := dx * ny - dy * nx
						s: i32 = cn64 > 0 ? 1 : (cn64 < 0 ? -1 : 0)
						sgn_l = s
						sgn_r = -s
					}
					if dl {
						if a_bl && sgn_l > 0 {wl += 1}
						if b_bl && sgn_l < 0 {wl -= 1}
					}
					if dr {
						if a_br && sgn_r > 0 {wr += 1}
						if b_br && sgn_r < 0 {wr -= 1}
					}
				}
			}
			return wl, wr
		}
		for ei in start ..< end_i {
			eax := w_ax[ei]
			eay := w_ay[ei]
			ebx := w_bx[ei]
			eby := w_by[ei]
			ay2 := 2 * eay
			by2 := 2 * eby
			miny2 := ay2
			maxy2 := by2
			if by2 < ay2 {
				miny2 = by2
				maxy2 = ay2
			}
			if miny2 > my2 {break}
			if maxy2 < my2 {continue}
			if 2 * (eax > ebx ? eax : ebx) < mx2 {continue}
			a_bl := ay2 < my2 || (ay2 == my2 && ny >= 0)
			b_bl := by2 < my2 || (by2 == my2 && ny >= 0)
			a_br := ay2 < my2 || (ay2 == my2 && ny <= 0)
			b_br := by2 < my2 || (by2 == my2 && ny <= 0)
			dl := a_bl != b_bl
			dr := a_br != b_br
			if !dl && !dr {continue}
			dx := ebx - eax
			dy := eby - eay
			c64 := dx * (my2 - ay2) - dy * (mx2 - 2 * eax)
			sgn_l, sgn_r: i32
			if c64 != 0 {
				s: i32 = c64 > 0 ? 1 : -1
				sgn_l = s
				sgn_r = s
			} else {
				cn64 := dx * ny - dy * nx
				s: i32 = cn64 > 0 ? 1 : (cn64 < 0 ? -1 : 0)
				sgn_l = s
				sgn_r = -s
			}
			if dl {
				if a_bl && sgn_l > 0 {wl += 1}
				if b_bl && sgn_l < 0 {wl -= 1}
			}
			if dr {
				if a_br && sgn_r > 0 {wr += 1}
				if b_br && sgn_r < 0 {wr -= 1}
			}
		}
		return wl, wr
	}
	for ei in start ..< end_i {
		eax := ctx.w_ax[ei]
		eay := ctx.w_ay[ei]
		ebx := ctx.w_bx[ei]
		eby := ctx.w_by[ei]
		ay2 := 2 * eay
		by2 := 2 * eby
		miny2 := ay2
		maxy2 := by2
		if by2 < ay2 {
			miny2 = by2
			maxy2 = ay2
		}
		if miny2 > my2 {break}
		if maxy2 < my2 {continue}
		a_bl := ay2 < my2 || (ay2 == my2 && ny >= 0)
		b_bl := by2 < my2 || (by2 == my2 && ny >= 0)
		a_br := ay2 < my2 || (ay2 == my2 && ny <= 0)
		b_br := by2 < my2 || (by2 == my2 && ny <= 0)
		dl := a_bl != b_bl
		dr := a_br != b_br
		if !dl && !dr {continue}
		dx := ebx - eax
		dy := eby - eay
		c := i128(dx) * i128(my2 - ay2) - i128(dy) * i128(mx2 - 2 * eax)
		sgn_l, sgn_r: i32
		if c != 0 {
			s: i32 = c > 0 ? 1 : -1
			sgn_l = s
			sgn_r = s
		} else {
			cn := i128(dx) * i128(ny) - i128(dy) * i128(nx)
			s: i32 = cn > 0 ? 1 : (cn < 0 ? -1 : 0)
			sgn_l = s
			sgn_r = -s
		}
		if dl {
			if a_bl && sgn_l > 0 {wl += 1}
			if b_bl && sgn_l < 0 {wl -= 1}
		}
		if dr {
			if a_br && sgn_r > 0 {wr += 1}
			if b_br && sgn_r < 0 {wr -= 1}
		}
	}
	return wl, wr
}

b_winding_side :: proc(
	mx2: i64,
	my2: i64,
	nx: i64,
	ny: i64,
	ctx: ^Bool_Ctx,
	start: u64,
	end_i: u64,
	want_left: bool,
) -> i32 {
	w: i32 = 0
	for ei in start ..< end_i {
		eax := ctx.w_ax[ei]
		eay := ctx.w_ay[ei]
		ebx := ctx.w_bx[ei]
		eby := ctx.w_by[ei]
		if eay == eby {continue}
		ay2 := 2 * eay
		by2 := 2 * eby
		miny2 := ay2
		maxy2 := by2
		if by2 < ay2 {
			miny2 = by2
			maxy2 = ay2
		}
		if my2 < miny2 || my2 > maxy2 {continue}
		a_below := false
		b_below := false
		if want_left {
			a_below = ay2 < my2 || (ay2 == my2 && ny >= 0)
			b_below = by2 < my2 || (by2 == my2 && ny >= 0)
		} else {
			a_below = ay2 < my2 || (ay2 == my2 && ny <= 0)
			b_below = by2 < my2 || (by2 == my2 && ny <= 0)
		}
		if a_below == b_below {continue}
		dx := ebx - eax
		dy := eby - eay
		dy_m := my2 - ay2
		dx_m := mx2 - 2 * eax
		LIM :: i64(2_000_000_000)
		if dx >= -LIM && dx <= LIM && dy >= -LIM && dy <= LIM && dy_m >= -LIM && dy_m <= LIM && dx_m >= -LIM && dx_m <= LIM {
			c64 := dx * dy_m - dy * dx_m
			if c64 != 0 {
				if a_below && c64 > 0 {w = w + 1}
				if b_below && c64 < 0 {w = w - 1}
				continue
			}
			if nx >= -LIM && nx <= LIM && ny >= -LIM && ny <= LIM {
				cn64 := dx * ny - dy * nx
				if !want_left {cn64 = -cn64}
				if a_below && cn64 > 0 {w = w + 1}
				if b_below && cn64 < 0 {w = w - 1}
				continue
			}
		}
		c := i128(dx) * i128(dy_m) - i128(dy) * i128(dx_m)
		if c == 0 {
			c = i128(dx) * i128(ny) - i128(dy) * i128(nx)
			if !want_left {c = -c}
		}
		sgn: i8 = c < 0 ? -1 : (c > 0 ? 1 : 0)
		if a_below && sgn > 0 {w = w + 1}
		if b_below && sgn < 0 {w = w - 1}
	}
	return w
}
