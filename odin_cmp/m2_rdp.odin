package main

import "core:math"

// Exact 1:1 mirror of `src/m2_rdp.blood`: iterative Ramer-Douglas-Peucker
// simplification of a closed ring (ring closure handled by wrapping `r_hi == n`
// back to index 0). Same IEEE arithmetic, same thresholds (`1e-12`), same
// fast paths, same return codes.

@(private = "file")
rdp_chain_mark :: proc(
	xs: []f64, ys: []f64,
	keep: ^[dynamic]u8,
	stack_lo: ^[dynamic]u64,
	stack_hi: ^[dynamic]u64,
	first: u64, last: u64, n: u64, tol_sq: f64,
) {
	if last <= first + 1 {return}
	stack_lo^[0] = first
	stack_hi^[0] = last
	pending: u64 = 1
	for pending > 0 {
		pending = pending - 1
		r_lo := stack_lo^[pending]
		r_hi := stack_hi^[pending]
		if r_hi <= r_lo + 1 {continue}
		ax := xs[r_lo]
		ay := ys[r_lo]
		b_idx := r_hi == n ? u64(0) : r_hi
		bx := xs[b_idx]
		by := ys[b_idx]
		dx := bx - ax
		dy := by - ay
		len_sq := dx * dx + dy * dy
		threshold := len_sq > 1e-12 ? tol_sq * len_sq : tol_sq
		best_pos := n
		best_scaled: f64 = -1.0
		if len_sq > 1e-12 {
			for k in (r_lo + 1) ..< r_hi {
				apx := xs[k] - ax
				apy := ys[k] - ay
				dot := apx * dx + apy * dy
				scaled: f64
				if dot <= 0.0 {
					scaled = (apx * apx + apy * apy) * len_sq
				} else if dot >= len_sq {
					bpx := xs[k] - bx
					bpy := ys[k] - by
					scaled = (bpx * bpx + bpy * bpy) * len_sq
				} else {
					cross := apx * dy - apy * dx
					scaled = cross * cross
				}
				if scaled > best_scaled {
					best_scaled = scaled
					best_pos = k
				}
			}
		} else {
			for k in (r_lo + 1) ..< r_hi {
				ex := xs[k] - ax
				ey := ys[k] - ay
				d := ex * ex + ey * ey
				if d > best_scaled {
					best_scaled = d
					best_pos = k
				}
			}
		}
		if best_pos < n && best_scaled > threshold {
			keep^[best_pos] = 1
			if best_pos > r_lo + 1 {
				stack_lo^[pending] = r_lo
				stack_hi^[pending] = best_pos
				pending = pending + 1
			}
			if r_hi > best_pos + 1 {
				stack_lo^[pending] = best_pos
				stack_hi^[pending] = r_hi
				pending = pending + 1
			}
		}
	}
}

m2_rdp_simplify_ring :: proc(
	xs: []f64, ys: []f64, tol_sq: f64,
	keep: ^[dynamic]u8,
	stack_lo: ^[dynamic]u64,
	stack_hi: ^[dynamic]u64,
) -> i64 {
	n := u64(len(xs))
	if u64(len(ys)) != n {return -1}
	if tol_sq < 0.0 || math.is_nan(tol_sq) {return -2}
	clear(keep)
	clear(stack_lo)
	clear(stack_hi)
	for _ in 0 ..< n {
		append(keep, 0)
		append(stack_lo, 0)
		append(stack_hi, 0)
	}
	if n <= 4 {
		for k in 0 ..< n {keep^[k] = 1}
		return i64(n)
	}
	far_idx: u64 = 1
	far_d2: f64 = -1.0
	for k in 1 ..< n {
		dx := xs[k] - xs[0]
		dy := ys[k] - ys[0]
		d2 := dx * dx + dy * dy
		if d2 > far_d2 {
			far_d2 = d2
			far_idx = k
		}
	}
	keep^[0] = 1
	keep^[far_idx] = 1
	rdp_chain_mark(xs, ys, keep, stack_lo, stack_hi, 0, far_idx, n, tol_sq)
	rdp_chain_mark(xs, ys, keep, stack_lo, stack_hi, far_idx, n, n, tol_sq)
	kept: i64 = 0
	for k in 0 ..< n {
		if keep^[k] != 0 {kept = kept + 1}
	}
	return kept
}
