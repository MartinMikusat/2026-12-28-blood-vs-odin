package main

import "core:math"

// Consume the fixed-point values that were just formatted. Only accept the
// rigid G1 X... Y... E... grammar of tp_try_feed_g1_xye_fast. On failure
// the caller supplies the original complete line to tp_feed.
motion_submit :: #force_inline proc(p: ^Tp_Path, x3, y3, e5: i64, end: int) -> bool {
	if x3 <= -1_000_000_000_000 || x3 >= 1_000_000_000_000 ||
	   y3 <= -1_000_000_000_000 || y3 >= 1_000_000_000_000 ||
	   e5 < 0 || e5 >= 100_000_000_000 { return false }
	x := f64(x3) / 1000.0
	y := f64(y3) / 1000.0
	e := f64(e5) / 100000.0
	z := p.last[2]
	dx, dy := x-p.commanded[0], y-p.commanded[1]
	d := math.sqrt(dx*dx + dy*dy)
	if !(d > 1e-6) { return false }
	if !tp_submit_move_planar_fast(p, x, y, z, e, d, min(p.speed, p.limits.max_velocity), p.line_offset) {
		return false
	}
	p.parsed = i64(end)
	p.line_offset = p.parsed
	return true
}

motion_ready :: #force_inline proc(p: ^Tp_Path) -> bool {
	if p.line_len != 0 || p.line_overflow { return false }
	z := p.last[2]
	// Run-invariant parser preconditions for `tp_try_feed_g1_xye_fast`.
	xye_ok := p.absolute && !p.absolute_e && p.extrude_factor == 1.0 &&
	          p.base[0] == 0 && p.base[1] == 0 && p.base[2] == 0 && p.base[3] == 0
	max_v := p.limits.max_velocity
	max_a := p.limits.max_accel
	vel := min(p.speed, max_v)
	f32_max := f64(max(f32))
	// Run-invariant `tp_submit_move_planar_fast` preconditions. `p.last == p.commanded`
	// and `p.last[2] == z` are preserved by every accepted planar move; a generic fallback
	// ends the tight run below, so they hold for the whole run.
	planar_ok := p.last == p.commanded &&
	             !p.record_moves && !p.record_deposits &&
	             !p.next_barrier && p.next_dwell == 0 &&
	             vel >= 1e-100 && vel <= 1e100 &&
	             max_v > 0 && max_v <= f32_max && max_a > 0 && max_a <= f32_max &&
	             abs(z) <= f32_max && f32(vel) > 0 && vel <= f32_max * max_a
	return xye_ok && planar_ok
}
