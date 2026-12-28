package main

import "base:runtime"
import "core:math"
import "core:time"

// Exact 1:1 mirror of `src/walls_infill.blood`: miter-limited wall/perimeter
// inset, exact integer ±45° scanline skin & rectilinear infill (u = x+y, v = y-x),
// and deterministic motion plan generation.

MP_TRAVEL    :: u8(0)
MP_WALL_OUTER :: u8(1)
MP_WALL_INNER :: u8(2)
MP_SKIN      :: u8(3)
MP_INFILL    :: u8(4)
MP_RETRACT   :: u8(5)
MP_UNRETRACT :: u8(6)

Slice_Config :: struct {
	layer_height_um:       i64,
	line_width_um:         i64,
	wall_count:            u32,
	bottom_layers:         u32,
	top_layers:            u32,
	infill_step_um:        i64,
	filament_diam_mm:      f64,
	retract_mm:            f64,
	retract_min_travel_mm: f64,
	outer_wall_f:          f64,
	inner_wall_f:          f64,
	skin_f:                f64,
	infill_f:              f64,
	travel_f:              f64,
	retract_f:             f64,
}

slice_config_default :: proc(layer_height_um: i64) -> Slice_Config {
	return Slice_Config{
		layer_height_um       = layer_height_um,
		line_width_um         = 420,
		wall_count            = 2,
		bottom_layers         = 3,
		top_layers            = 3,
		infill_step_um        = 2800,
		filament_diam_mm      = 1.75,
		retract_mm            = 0.8,
		retract_min_travel_mm = 1.5,
		outer_wall_f          = 2400.0,
		inner_wall_f          = 4800.0,
		skin_f                = 3600.0,
		infill_f              = 6000.0,
		travel_f              = 18000.0,
		retract_f             = 2700.0,
	}
}

Motion_Plan :: struct {
	x:           [dynamic]f64,
	y:           [dynamic]f64,
	z:           [dynamic]f64,
	e:           [dynamic]f64,
	f:           [dynamic]f64,
	kind:        [dynamic]u8,
	layer:       [dynamic]u32,
	wall_hash:   u64,
	infill_hash: u64,
	wall_segs:   u64,
	infill_segs: u64,
	walls_us:    f64,
	infill_us:   f64,
	motion_us:   f64,
	min_x_mm:    f64,
	min_y_mm:    f64,
	max_x_mm:    f64,
	max_y_mm:    f64,
}

motion_plan_destroy :: proc(mp: ^Motion_Plan) {
	delete(mp.x)
	delete(mp.y)
	delete(mp.z)
	delete(mp.e)
	delete(mp.f)
	delete(mp.kind)
	delete(mp.layer)
	mp^ = {}
}

wi_ring_signed_area :: #force_inline proc(rx, ry: []i64, n: int) -> i128 {
	acc: i128 = 0
	if n < 3 {
		return acc
	}
	if n <= 500_000 && len(rx) >= n && len(ry) >= n {
		LIM :: i64(1_048_575)
		MASK :: u64(0xffff_ffff_ffe0_0000)
		prev_x := rx[n - 1]
		prev_y := ry[n - 1]
		chk: u64 = 0
		acc64: i64 = 0
		#no_bounds_check {
			for i in 0 ..< n {
				x := rx[i]
				y := ry[i]
				chk |= u64(x + LIM) | u64(y + LIM)
				acc64 += prev_x * y - prev_y * x
				prev_x = x
				prev_y = y
			}
		}
		if (chk & MASK) == 0 {
			return i128(acc64)
		}
	}
	j := n - 1
	for i in 0 ..< n {
		acc += i128(rx[j]) * i128(ry[i]) - i128(ry[j]) * i128(rx[i])
		j = i
	}
	return acc
}

// Grow `arr` to `need` elements without zeroing. Every caller below fully
// writes slots [old_len, need) before reading them, so skipping the zeroing
// that `resize`/`non_zero_resize` would do is unobservable. Returns false only
// if the allocation failed.
@(private = "file")
wi_s_grow_len :: #force_inline proc(arr: ^[dynamic]$T, need: int) -> bool {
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

wi_reverse_ring :: proc(rx, ry: ^[dynamic]i64) {
	n := len(rx^)
	i := 0
	j := n
	#no_bounds_check {
		for i + 1 < j {
			j -= 1
			rx[i], rx[j] = rx[j], rx[i]
			ry[i], ry[j] = ry[j], ry[i]
			i += 1
		}
	}
}

wi_load_ring :: proc(
	vert_x, vert_y: []i64,
	path_v_offset, path_v_count, path_vidx: []u32,
	p_idx: u64,
	is_hole: bool,
	rx, ry: ^[dynamic]i64,
) -> bool {
	clear(rx)
	clear(ry)
	v_off := u64(path_v_offset[p_idx])
	v_cnt := u64(path_v_count[p_idx])
	if v_cnt < 3 {
		return false
	}
	if !wi_s_grow_len(rx, int(v_cnt)) || !wi_s_grow_len(ry, int(v_cnt)) {
		clear(rx)
		clear(ry)
		return false
	}
	rxs := rx^[:]
	rys := ry^[:]
	v0 := int(v_off)
	vl := int(v_cnt)
	vidxs := path_vidx[v0 : v0 + vl]
	out_n := 1
	lim: i64 = 1_048_575
	mask: u64 = 0xffff_ffff_ffe0_0000
	chk: u64 = 0
	acc64: i64 = 0
	prev_x, prev_y: i64
	rx0, ry0: i64
	#no_bounds_check {
		vi0 := u64(vidxs[0])
		rx0 = vert_x[vi0]
		ry0 = vert_y[vi0]
		prev_x = rx0
		prev_y = ry0
		chk = u64(rx0 + lim) | u64(ry0 + lim)
		rxs[0] = rx0
		rys[0] = ry0
		for k in 1 ..< vl {
			vi := u64(vidxs[k])
			x := vert_x[vi]
			y := vert_y[vi]
			if prev_x == x && prev_y == y {
				continue
			}
			chk |= u64(x + lim) | u64(y + lim)
			acc64 += prev_x * y - prev_y * x
			rxs[out_n] = x
			rys[out_n] = y
			prev_x, prev_y = x, y
			out_n += 1
		}
	}
	#no_bounds_check {
		for out_n > 2 && rxs[out_n - 1] == rx0 && rys[out_n - 1] == ry0 {
			out_n -= 1
		}
	}
	(cast(^runtime.Raw_Dynamic_Array)rx).len = out_n
	(cast(^runtime.Raw_Dynamic_Array)ry).len = out_n
	n := out_n
	if n < 3 {
		return false
	}
	neg: bool
	if n <= 500_000 && (chk & mask) == 0 {
		total := acc64 + (prev_x * ry0 - prev_y * rx0)
		if total == 0 {
			return false
		}
		neg = total < 0
	} else {
		a := wi_ring_signed_area(rx^[:], ry^[:], n)
		if a == 0 {
			return false
		}
		neg = a < 0
	}
	if (!is_hole && neg) || (is_hole && !neg) {
		wi_reverse_ring(rx, ry)
	}
	return true
}

wi_compute_edge_normals :: proc(
	src_x, src_y: []i64,
	n: int,
	enx, eny: ^[dynamic]f64,
) {
	if n <= 0 {
		clear(enx)
		clear(eny)
		return
	}
	if !wi_s_grow_len(enx, n) || !wi_s_grow_len(eny, n) {
		clear(enx)
		clear(eny)
		return
	}
	ex := enx^[:]
	ey := eny^[:]
	x0, y0: f64
	#no_bounds_check {
		x0 = f64(src_x[0])
		y0 = f64(src_y[0])
	}
	sx0, sy0 := x0, y0
	#no_bounds_check {
		for i in 0 ..< n - 1 {
			x1 := f64(src_x[i + 1])
			y1 := f64(src_y[i + 1])
			dx := x1 - x0
			dy := y1 - y0
			l := math.sqrt(dx * dx + dy * dy)
			if l > 1e-6 {
				ex[i] = -dy / l
				ey[i] = dx / l
			} else {
				ex[i] = 0.0
				ey[i] = 0.0
			}
			x0, y0 = x1, y1
		}
		dx := sx0 - x0
		dy := sy0 - y0
		l := math.sqrt(dx * dx + dy * dy)
		if l > 1e-6 {
			ex[n - 1] = -dy / l
			ey[n - 1] = dx / l
		} else {
			ex[n - 1] = 0.0
			ey[n - 1] = 0.0
		}
	}
}

wi_offset_ring :: proc(
	src_x, src_y: []i64,
	n: int,
	enx, eny: []f64,
	dist_um: f64,
	is_hole: bool,
	dst_x, dst_y: ^[dynamic]i64,
) -> bool {
	if n < 3 {
		clear(dst_x)
		clear(dst_y)
		return false
	}
	if !wi_s_grow_len(dst_x, n) || !wi_s_grow_len(dst_y, n) {
		clear(dst_x)
		clear(dst_y)
		return false
	}
	miter_max := 2.0
	cap_len := dist_um * miter_max
	cap_len2 := cap_len * cap_len
	eff_cap2 := cap_len2 if cap_len2 > 1e-12 else 1e-12
	dxs := dst_x^[:]
	dys := dst_y^[:]
	out_n := 0
	prev_px, prev_py: i64
	LIM :: i64(1_048_575)
	MASK :: u64(0xffff_ffff_ffe0_0000)
	chk: u64 = 0
	acc64: i64 = 0
	#no_bounds_check {
		nx0 := enx[n - 1]
		ny0 := eny[n - 1]
		for i in 0 ..< n {
			x1 := f64(src_x[i])
			y1 := f64(src_y[i])
			nx1 := enx[i]
			ny1 := eny[i]
			bx := nx0 + nx1
			by := ny0 + ny1
			dot := nx0 * nx1 + ny0 * ny1
			ox := 0.0
			oy := 0.0
			denom := 1.0 + dot
			if denom > 0.5 {
				scale := dist_um / denom
				mx := bx * scale
				my := by * scale
				mlen2 := mx * mx + my * my
				if mlen2 > eff_cap2 {
					k := cap_len / math.sqrt(mlen2)
					ox = mx * k
					oy = my * k
				} else {
					ox = mx
					oy = my
				}
			} else {
				blen := math.sqrt(bx * bx + by * by)
				if blen > 1e-6 {
					k := cap_len / blen
					ox = bx * k
					oy = by * k
				} else {
					ox = nx0 * dist_um
					oy = ny0 * dist_um
				}
			}
			px := i64(hw_round_f64(x1 + ox))
			py := i64(hw_round_f64(y1 + oy))
			nx0, ny0 = nx1, ny1
			if out_n > 0 && prev_px == px && prev_py == py {
				continue
			}
			dxs[out_n] = px
			dys[out_n] = py
			chk |= u64(px + LIM) | u64(py + LIM)
			acc64 += prev_px * py - prev_py * px
			prev_px, prev_py = px, py
			out_n += 1
		}
	}
	#no_bounds_check {
		if out_n > 0 {
			acc64 += prev_px * dys[0] - prev_py * dxs[0]
		}
		for out_n > 2 && dxs[out_n - 1] == dxs[0] && dys[out_n - 1] == dys[0] {
			out_n -= 1
		}
	}
	(cast(^runtime.Raw_Dynamic_Array)dst_x).len = out_n
	(cast(^runtime.Raw_Dynamic_Array)dst_y).len = out_n
	m := out_n
	if m < 3 {
		return false
	}
	if out_n <= 500_000 && (chk & MASK) == 0 {
		a_ok := (is_hole && acc64 < 0) || (!is_hole && acc64 > 0)
		if !a_ok {
			return false
		}
		return true
	}
	a := wi_ring_signed_area(dst_x^[:], dst_y^[:], m)
	if (!is_hole && a <= 0) || (is_hole && a >= 0) {
		return false
	}
	return true
}

wi_push_move :: proc(mp: ^Motion_Plan, x, y, z, e, f: f64, kind: u8, li: u32) {
	lo := len(mp.x)
	// Hot path: `wi_generate_motion_plan` pre-reserves mp.* before the infill
	// loop, so when every capacity is already there write the 7 slots in place
	// and bump the lengths instead of paying 7 `append` capacity checks plus 7
	// length/data reloads. Exact mirror of W122 `wi_chunk_push_move_run`.
	if cap(mp.x) > lo && cap(mp.y) > lo && cap(mp.z) > lo && cap(mp.e) > lo &&
	   cap(mp.f) > lo && cap(mp.kind) > lo && cap(mp.layer) > lo {
		#no_bounds_check {
			(cast(^runtime.Raw_Dynamic_Array)&mp.x).len = lo + 1
			(cast(^runtime.Raw_Dynamic_Array)&mp.y).len = lo + 1
			(cast(^runtime.Raw_Dynamic_Array)&mp.z).len = lo + 1
			(cast(^runtime.Raw_Dynamic_Array)&mp.e).len = lo + 1
			(cast(^runtime.Raw_Dynamic_Array)&mp.f).len = lo + 1
			(cast(^runtime.Raw_Dynamic_Array)&mp.kind).len = lo + 1
			(cast(^runtime.Raw_Dynamic_Array)&mp.layer).len = lo + 1
			mp.x[lo] = x
			mp.y[lo] = y
			mp.z[lo] = z
			mp.e[lo] = e
			mp.f[lo] = f
			mp.kind[lo] = kind
			mp.layer[lo] = li
		}
		return
	}
	append(&mp.x, x)
	append(&mp.y, y)
	append(&mp.z, z)
	append(&mp.e, e)
	append(&mp.f, f)
	append(&mp.kind, kind)
	append(&mp.layer, li)
}

wi_emit_travel_and_retract :: proc(
	mp: ^Motion_Plan,
	cur_x, cur_y, cur_z, tx, ty, tz: f64,
	cfg: Slice_Config,
	have_pos: bool,
) -> bool {
	dx := tx - cur_x
	dy := ty - cur_y
	dist := math.sqrt(dx * dx + dy * dy)
	need_retract := have_pos && dist > cfg.retract_min_travel_mm
	if need_retract {
		wi_push_move(mp, cur_x, cur_y, cur_z, -cfg.retract_mm, cfg.retract_f, MP_RETRACT, 0)
	}
	if !have_pos || dist > 1e-4 || math.abs(tz - cur_z) > 1e-4 {
		wi_push_move(mp, tx, ty, tz, 0.0, cfg.travel_f, MP_TRAVEL, 0)
	}
	return need_retract
}

wi_insertion_sort_f64 :: proc(xs: []f64) {
	n := len(xs)
	for i in 1 ..< n {
		key := xs[i]
		j := i
		for j > 0 && xs[j - 1] > key {
			xs[j] = xs[j - 1]
			j -= 1
		}
		xs[j] = key
	}
}

wi_hash_pt :: #force_inline proc(h: u64, x_um, y_um: i64, kind: u8) -> u64 {
	return fnv_u8(fnv_i64_le(fnv_i64_le(h, x_um), y_um), kind)
}

// Bulk wall-ring hash fold. Deliberately a real (NOT `#force_inline`) proc:
// `wi_generate_motion_plan` has a huge live set, so inlining the per-point
// `wi_hash_pt` chain there spills `wall_h` and reloads `FNV_PRIME` on every
// vertex. Keeping the fold out of line puts `h`, `p` and the two ring
// pointers in callee-saved GPRs for the whole ring (~15 insns/vertex).
// Sequential FNV-1a byte order is preserved exactly: LE bytes of
// `u64(dx[k])`, then LE bytes of `u64(dy[k])`, then `knd`.
wi_hash_ring :: proc(h: u64, dx, dy: []i64, knd: u8) -> u64 {
	p := FNV_PRIME
	n := len(dx)
	if len(dy) < n {
		n = len(dy)
	}
	acc := h
	#no_bounds_check {
		for k in 0 ..< n {
			vx := transmute(u64)dx[k]
			acc = (acc ~ (vx & 0xff)) * p
			acc = (acc ~ ((vx >> 8) & 0xff)) * p
			acc = (acc ~ ((vx >> 16) & 0xff)) * p
			acc = (acc ~ ((vx >> 24) & 0xff)) * p
			acc = (acc ~ ((vx >> 32) & 0xff)) * p
			acc = (acc ~ ((vx >> 40) & 0xff)) * p
			acc = (acc ~ ((vx >> 48) & 0xff)) * p
			acc = (acc ~ (vx >> 56)) * p
			vy := transmute(u64)dy[k]
			acc = (acc ~ (vy & 0xff)) * p
			acc = (acc ~ ((vy >> 8) & 0xff)) * p
			acc = (acc ~ ((vy >> 16) & 0xff)) * p
			acc = (acc ~ ((vy >> 24) & 0xff)) * p
			acc = (acc ~ ((vy >> 32) & 0xff)) * p
			acc = (acc ~ ((vy >> 40) & 0xff)) * p
			acc = (acc ~ ((vy >> 48) & 0xff)) * p
			acc = (acc ~ (vy >> 56)) * p
			acc = (acc ~ u64(knd)) * p
		}
	}
	return acc
}

wi_generate_motion_plan :: proc(
	layer_z_um: []i64,
	vert_x, vert_y: []i64,
	path_v_offset, path_v_count, path_vidx: []u32,
	rb: ^Rb_Result,
	cfg: Slice_Config,
	mp: ^Motion_Plan,
) -> i32 {
	clear(&mp.x)
	clear(&mp.y)
	clear(&mp.z)
	clear(&mp.e)
	clear(&mp.f)
	clear(&mp.kind)
	clear(&mp.layer)
	mp.wall_hash = FNV_OFFSET
	mp.infill_hash = FNV_OFFSET
	mp.wall_segs = 0
	mp.infill_segs = 0

	n_layers := len(rb.layers)
	if n_layers == 0 {
		return 0
	}

	pi := 3.14159265358979323846
	r_fil := 0.5 * cfg.filament_diam_mm
	fil_area := pi * r_fil * r_fil
	width_mm := f64(cfg.line_width_um) * 0.001
	height_mm := f64(cfg.layer_height_um) * 0.001
	e_per_mm := (width_mm * height_mm) / fil_area
	sqrt2 := 1.41421356237309504880
	solid_step_u := i64(hw_round_f64(f64(cfg.line_width_um) * sqrt2))
	sparse_step_u := i64(hw_round_f64(f64(cfg.infill_step_um) * sqrt2))
	if solid_step_u < 100 {
		solid_step_u = 100
	}
	if sparse_step_u < solid_step_u {
		sparse_step_u = solid_step_u
	}

	walls_ns := i64(0)
	infill_ns := i64(0)
	motion_ns := i64(0)
	wall_h := FNV_OFFSET
	inf_h := FNV_OFFSET
	w_segs := u64(0)
	i_segs := u64(0)

	have_pos := false
	have_box := false
	min_xm, min_ym, max_xm, max_ym := 0.0, 0.0, 0.0, 0.0
	cur_x, cur_y, cur_z := 0.0, 0.0, 0.0

	src_x := make([dynamic]i64)
	src_y := make([dynamic]i64)
	dst_x := make([dynamic]i64)
	dst_y := make([dynamic]i64)
	enx := make([dynamic]f64)
	eny := make([dynamic]f64)
	defer {
		delete(src_x)
		delete(src_y)
		delete(dst_x)
		delete(dst_y)
		delete(enx)
		delete(eny)
	}

	seg_u0 := make([dynamic]i64)
	seg_v0 := make([dynamic]i64)
	seg_u1 := make([dynamic]i64)
	seg_v1 := make([dynamic]i64)
	hits_v := make([dynamic]f64)
	emit_x0 := make([dynamic]i64)
	emit_y0 := make([dynamic]i64)
	emit_x1 := make([dynamic]i64)
	emit_y1 := make([dynamic]i64)
	defer {
		delete(seg_u0)
		delete(seg_v0)
		delete(seg_u1)
		delete(seg_v1)
		delete(hits_v)
		delete(emit_x0)
		delete(emit_y0)
		delete(emit_x1)
		delete(emit_y1)
	}

	// Active-edge scanline sweep scratch (reused across regions).
	bucket_head := make([dynamic]i32)
	seg_next := make([dynamic]i32)
	act_hi := make([dynamic]i64)
	act_u0 := make([dynamic]i64)
	act_du := make([dynamic]f64)
	act_sv0 := make([dynamic]f64)
	act_dsv := make([dynamic]f64)
	defer {
		delete(bucket_head)
		delete(seg_next)
		delete(act_hi)
		delete(act_u0)
		delete(act_du)
		delete(act_sv0)
		delete(act_dsv)
	}

	wall_rx := make([dynamic]i64)
	wall_ry := make([dynamic]i64)
	wall_off := make([dynamic]int)
	wall_cnt := make([dynamic]int)
	wall_knd := make([dynamic]u8)
	defer {
		delete(wall_rx)
		delete(wall_ry)
		delete(wall_off)
		delete(wall_cnt)
		delete(wall_knd)
	}

	for li in 0 ..< n_layers {
		lay := rb.layers[li]
		reg_off := int(lay.region_offset)
		reg_cnt := int(lay.region_count)
		if reg_cnt == 0 {
			continue
		}
		lz_um := li < len(layer_z_um) ? layer_z_um[li] : i64(li + 1) * cfg.layer_height_um
		lz_mm := f64(lz_um) * 0.001
		li_u32 := u32(li)
		is_solid := u32(li) < cfg.bottom_layers || u32(li) + cfg.top_layers >= u32(n_layers)
		step_u := is_solid ? solid_step_u : sparse_step_u
		flip_dir := (li & 1) != 0
		inf_kind := is_solid ? MP_SKIN : MP_INFILL
		inf_feed := is_solid ? cfg.skin_f : cfg.infill_f

		for ri in 0 ..< reg_cnt {
			reg := rb.regions[reg_off + ri]
			rc_off := int(reg.contour_offset)
			rc_cnt := int(reg.contour_count)
			if rc_cnt == 0 {
				continue
			}
			tw0 := time.tick_now()
			clear(&wall_rx)
			clear(&wall_ry)
			clear(&wall_off)
			clear(&wall_cnt)
			clear(&wall_knd)
			clear(&seg_u0)
			clear(&seg_v0)
			clear(&seg_u1)
			clear(&seg_v1)
			have_uv := false
			u_min, u_max := i64(0), i64(0)

			for ci in 0 ..< rc_cnt {
				c_idx := int(rb.region_contour_indices[rc_off + ci])
				c := rb.contours[c_idx]
				is_hole := c.role == 2
				if !wi_load_ring(vert_x, vert_y, path_v_offset, path_v_count, path_vidx, u64(c.path_idx), is_hole, &src_x, &src_y) {
					continue
				}
				sn := len(src_x)
				wi_compute_edge_normals(src_x[:], src_y[:], sn, &enx, &eny)
				wi_idx := cfg.wall_count
				for wi_idx > 0 {
					wi_idx -= 1
					inset := (f64(wi_idx) + 0.5) * f64(cfg.line_width_um)
					if wi_offset_ring(src_x[:], src_y[:], sn, enx[:], eny[:], inset, is_hole, &dst_x, &dst_y) {
						off := len(wall_rx)
						dn := len(dst_x)
						knd := wi_idx == 0 ? MP_WALL_OUTER : MP_WALL_INNER
						// Bulk-copy the ring instead of `dn` append pairs (2 capacity
						// checks + 2 length/data reloads each). Every slot
						// [off, off+dn) is fully written by `copy` before it is read,
						// so skipping the zeroing is unobservable.
						if wi_s_grow_len(&wall_rx, off + dn) && wi_s_grow_len(&wall_ry, off + dn) {
							copy(wall_rx[off:], dst_x[:dn])
							copy(wall_ry[off:], dst_y[:dn])
							dx_s := dst_x[:dn]
							dy_s := dst_y[:dn]
							// Same sequential FNV fold order as before => identical wall_h;
							// the fold lives in `wi_hash_ring` so the ring loop stays in GPRs
							// instead of spilling `wall_h` / reloading `FNV_PRIME` per vertex.
							wall_h = wi_hash_ring(wall_h, dx_s, dy_s, knd)
						}
						append(&wall_off, off)
						append(&wall_cnt, dn)
						append(&wall_knd, knd)
						w_segs += u64(dn)
					}
				}
				inf_inset := f64(cfg.wall_count) * f64(cfg.line_width_um)
				if wi_offset_ring(src_x[:], src_y[:], sn, enx[:], eny[:], inf_inset, is_hole, &dst_x, &dst_y) {
					dn := len(dst_x)
					s_base := len(seg_u0)
					need := s_base + dn
					if wi_s_grow_len(&seg_u0, need) &&
					   wi_s_grow_len(&seg_v0, need) &&
					   wi_s_grow_len(&seg_u1, need) &&
					   wi_s_grow_len(&seg_v1, need) {
						su0_w := seg_u0[s_base:need]
						sv0_w := seg_v0[s_base:need]
						su1_w := seg_u1[s_base:need]
						sv1_w := seg_v1[s_base:need]
						ns := 0
						#no_bounds_check {
							fx0, fy0 := dst_x[0], dst_y[0]
							if !flip_dir {
								u_first := fx0 + fy0
								v_first := fy0 - fx0
								if !have_uv { u_min = u_first; u_max = u_first; have_uv = true }
								else if u_first < u_min { u_min = u_first } else if u_first > u_max { u_max = u_first }
								u0, v0 := u_first, v_first
								for k in 1 ..< dn {
									xk, yk := dst_x[k], dst_y[k]
									u1 := xk + yk
									v1 := yk - xk
									if u1 < u_min { u_min = u1 } else if u1 > u_max { u_max = u1 }
									if u0 != u1 {
										su0_w[ns] = u0; sv0_w[ns] = v0
										su1_w[ns] = u1; sv1_w[ns] = v1
										ns += 1
									}
									u0, v0 = u1, v1
								}
								if u0 != u_first {
									su0_w[ns] = u0; sv0_w[ns] = v0
									su1_w[ns] = u_first; sv1_w[ns] = v_first
									ns += 1
								}
							} else {
								u_first := fy0 - fx0
								v_first := fx0 + fy0
								if !have_uv { u_min = u_first; u_max = u_first; have_uv = true }
								else if u_first < u_min { u_min = u_first } else if u_first > u_max { u_max = u_first }
								u0, v0 := u_first, v_first
								for k in 1 ..< dn {
									xk, yk := dst_x[k], dst_y[k]
									u1 := yk - xk
									v1 := xk + yk
									if u1 < u_min { u_min = u1 } else if u1 > u_max { u_max = u1 }
									if u0 != u1 {
										su0_w[ns] = u0; sv0_w[ns] = v0
										su1_w[ns] = u1; sv1_w[ns] = v1
										ns += 1
									}
									u0, v0 = u1, v1
								}
								if u0 != u_first {
									su0_w[ns] = u0; sv0_w[ns] = v0
									su1_w[ns] = u_first; sv1_w[ns] = v_first
									ns += 1
								}
							}
						}
						if ns < dn {
							new_len := s_base + ns
							(cast(^runtime.Raw_Dynamic_Array)&seg_u0).len = new_len
							(cast(^runtime.Raw_Dynamic_Array)&seg_v0).len = new_len
							(cast(^runtime.Raw_Dynamic_Array)&seg_u1).len = new_len
							(cast(^runtime.Raw_Dynamic_Array)&seg_v1).len = new_len
						}
					} else {
						(cast(^runtime.Raw_Dynamic_Array)&seg_u0).len = s_base
						(cast(^runtime.Raw_Dynamic_Array)&seg_v0).len = s_base
						(cast(^runtime.Raw_Dynamic_Array)&seg_u1).len = s_base
						(cast(^runtime.Raw_Dynamic_Array)&seg_v1).len = s_base
						for k in 0 ..< dn {
							kn := k + 1 == dn ? 0 : k + 1
							x0, y0 := dst_x[k], dst_y[k]
							x1, y1 := dst_x[kn], dst_y[kn]
							u0 := !flip_dir ? x0 + y0 : y0 - x0
							v0 := !flip_dir ? y0 - x0 : x0 + y0
							u1 := !flip_dir ? x1 + y1 : y1 - x1
							v1 := !flip_dir ? y1 - x1 : x1 + y1
							if !have_uv {
								u_min = u0
								u_max = u0
								have_uv = true
							}
							if u0 < u_min {u_min = u0} else if u0 > u_max {u_max = u0}
							if u1 < u_min {u_min = u1} else if u1 > u_max {u_max = u1}
							if u0 != u1 {
								append(&seg_u0, u0)
								append(&seg_v0, v0)
								append(&seg_u1, u1)
								append(&seg_v1, v1)
							}
						}
					}
				}
			}
			tw1 := time.tick_now()
			walls_ns += i64(time.tick_diff(tw0, tw1))

			clear(&emit_x0)
			clear(&emit_y0)
			clear(&emit_x1)
			clear(&emit_y1)
			n_segs := len(seg_u0)
			if have_uv && n_segs >= 2 {
				su0 := seg_u0[:]
				sv0 := seg_v0[:]
				su1 := seg_u1[:]
				sv1 := seg_v1[:]
				if !wi_s_grow_len(&hits_v, n_segs) {
					resize(&hits_v, n_segs)
				}
				hv := hits_v[:]
				first_u := ((u_min + step_u) / step_u) * step_u
				// Active-edge scanline sweep: each segment is bucketed once by
				// the first scan index it covers, then rides the resident
				// `act` list until `hi <= u`. Exactly the same candidate set as
				// the O(n_segs) predicate per scan, but amortized O(1) per scan.
				n_scan := 0
				if first_u < u_max {
					n_scan = int((u_max - 1 - first_u) / step_u) + 1
				}
				if n_scan > 0 {
					// All scratch arrays are fully written before use
					// (active slots only read below `al`), so skip zero-fill on growth.
					if !wi_s_grow_len(&bucket_head, n_scan) {resize(&bucket_head, n_scan)}
					if !wi_s_grow_len(&seg_next, n_segs) {resize(&seg_next, n_segs)}
					if !wi_s_grow_len(&act_hi, n_segs) {resize(&act_hi, n_segs)}
					if !wi_s_grow_len(&act_u0, n_segs) {resize(&act_u0, n_segs)}
					if !wi_s_grow_len(&act_du, n_segs) {resize(&act_du, n_segs)}
					if !wi_s_grow_len(&act_sv0, n_segs) {resize(&act_sv0, n_segs)}
					if !wi_s_grow_len(&act_dsv, n_segs) {resize(&act_dsv, n_segs)}
					bh_fill := bucket_head[:]
					snext_fill := seg_next[:]
					#no_bounds_check {
						for k in 0 ..< n_scan {
							bh_fill[k] = -1
						}
						for si in 0 ..< n_segs {
							u0, u1 := su0[si], su1[si]
							lo, hi: i64
							if u0 < u1 {
								lo, hi = u0, u1
							} else {
								lo, hi = u1, u0
							}
							k0 := lo <= first_u ? 0 : int((lo - first_u + step_u - 1) / step_u)
							if k0 < n_scan && first_u + i64(k0) * step_u < hi {
								snext_fill[si] = bh_fill[k0]
								bh_fill[k0] = i32(si)
							}
						}
					}
				}
				bh := bucket_head[:]
				snext := seg_next[:]
				ahi := act_hi[:]
				au0 := act_u0[:]
				adu := act_du[:]
				asv0 := act_sv0[:]
				adsv := act_dsv[:]
				u := first_u
				rev := false
				min_span_v := f64(cfg.line_width_um) * 0.5
				al := 0
				for k in 0 ..< n_scan {
					#no_bounds_check {
						// Drop segments whose half-open span ended (swap-remove).
						ei := 0
						for ei < al {
							if ahi[ei] <= u {
								al -= 1
								ahi[ei] = ahi[al]
								au0[ei] = au0[al]
								adu[ei] = adu[al]
								asv0[ei] = asv0[al]
								adsv[ei] = adsv[al]
							} else {
								ei += 1
							}
						}
						// Activate the segments whose span starts at this scan.
						s := bh[k]
						for s >= 0 {
							si := int(s)
							u0, u1 := su0[si], su1[si]
							ahi[al] = u0 < u1 ? u1 : u0
							au0[al] = u0
							adu[al] = f64(u1 - u0)
							asv0[al] = f64(sv0[si])
							adsv[al] = f64(sv1[si] - sv0[si])
							al += 1
							s = snext[si]
						}
					}
					// `hv` is filled exactly `al` slots (one per active edge),
					// so the write index IS the loop index: no second counter.
					nh := al
					#no_bounds_check {
						for ai in 0 ..< al {
							t := f64(u - au0[ai]) / adu[ai]
							v := asv0[ai] + t * adsv[ai]
							hv[ai] = v
						}
					}
					if nh >= 2 {
						wi_insertion_sort_f64(hv[:nh])
						pairs := nh / 2
						uf := f64(u)
						#no_bounds_check {
							for pk in 0 ..< pairs {
								pi_i := rev ? pairs - 1 - pk : pk
								va := hv[pi_i * 2]
								vb := hv[pi_i * 2 + 1]
								if vb - va >= min_span_v {
									v_start := rev ? vb : va
									v_end := rev ? va : vb
									ax, ay, bx, by: i64
									if !flip_dir {
										ax = i64(hw_round_f64((uf - v_start) * 0.5))
										ay = i64(hw_round_f64((uf + v_start) * 0.5))
										bx = i64(hw_round_f64((uf - v_end) * 0.5))
										by = i64(hw_round_f64((uf + v_end) * 0.5))
									} else {
										ax = i64(hw_round_f64((v_start - uf) * 0.5))
										ay = i64(hw_round_f64((v_start + uf) * 0.5))
										bx = i64(hw_round_f64((v_end - uf) * 0.5))
										by = i64(hw_round_f64((v_end + uf) * 0.5))
									}
									append(&emit_x0, ax)
									append(&emit_y0, ay)
									append(&emit_x1, bx)
									append(&emit_y1, by)
									inf_h = wi_hash_pt(inf_h, ax, ay, inf_kind)
									inf_h = wi_hash_pt(inf_h, bx, by, inf_kind)
									i_segs += 1
								}
							}
						}
					}
					rev = !rev
					u += step_u
				}
			}
			tw2 := time.tick_now()
			infill_ns += i64(time.tick_diff(tw1, tw2))

			nw := len(wall_off)
			for w_i in 0 ..< nw {
				off := wall_off[w_i]
				cnt := wall_cnt[w_i]
				knd := wall_knd[w_i]
				wf := knd == MP_WALL_OUTER ? cfg.outer_wall_f : cfg.inner_wall_f
				if cnt < 3 {
					continue
				}
				sx := f64(wall_rx[off]) * 0.001
				sy := f64(wall_ry[off]) * 0.001
				did_r := wi_emit_travel_and_retract(mp, cur_x, cur_y, cur_z, sx, sy, lz_mm, cfg, have_pos)
				if did_r {
					wi_push_move(mp, sx, sy, lz_mm, cfg.retract_mm, cfg.retract_f, MP_UNRETRACT, li_u32)
				}
				cur_x, cur_y, cur_z = sx, sy, lz_mm
				have_pos = true
				if !have_box {
					min_xm, max_xm = sx, sx
					min_ym, max_ym = sy, sy
					have_box = true
				}
				// Grow all 7 in lockstep once per ring, then write the moves with a
				// plain cursor instead of 7 `append` capacity checks per move. Every
				// emitted slot [mp_base, mp_base+out_m) is fully written before the
				// length is shrunk back, so skipping the zeroing is unobservable.
				// Exact mirror of walls_infill_par.odin.
				mp_base := len(mp.x)
				mp_need := mp_base + cnt
				if wi_s_grow_len(&mp.x, mp_need) &&
				   wi_s_grow_len(&mp.y, mp_need) &&
				   wi_s_grow_len(&mp.z, mp_need) &&
				   wi_s_grow_len(&mp.e, mp_need) &&
				   wi_s_grow_len(&mp.f, mp_need) &&
				   wi_s_grow_len(&mp.kind, mp_need) &&
				   wi_s_grow_len(&mp.layer, mp_need) {
					mp_x_s, mp_y_s, mp_z_s, mp_e_s, mp_f_s: []f64
					mp_k_s: []u8
					mp_l_s: []u32
					#no_bounds_check {
						mp_x_s = mp.x[mp_base:mp_need]
						mp_y_s = mp.y[mp_base:mp_need]
						mp_z_s = mp.z[mp_base:mp_need]
						mp_e_s = mp.e[mp_base:mp_need]
						mp_f_s = mp.f[mp_base:mp_need]
						mp_k_s = mp.kind[mp_base:mp_need]
						mp_l_s = mp.layer[mp_base:mp_need]
					}
					out_m := 0
					#no_bounds_check {
						for k in 1 ..< cnt {
							nx := f64(wall_rx[off + k]) * 0.001
							ny := f64(wall_ry[off + k]) * 0.001
							dwx := nx - cur_x
							dwy := ny - cur_y
							dlen := math.sqrt(dwx * dwx + dwy * dwy)
							if dlen > 1e-6 {
								mp_x_s[out_m] = nx
								mp_y_s[out_m] = ny
								mp_z_s[out_m] = lz_mm
								mp_e_s[out_m] = dlen * e_per_mm
								mp_f_s[out_m] = wf
								mp_k_s[out_m] = knd
								mp_l_s[out_m] = li_u32
								out_m += 1
								cur_x, cur_y = nx, ny
								if nx < min_xm {min_xm = nx} else if nx > max_xm {max_xm = nx}
								if ny < min_ym {min_ym = ny} else if ny > max_ym {max_ym = ny}
							}
						}
						// Peeled closing edge (kk = 0) so the hot loop has no wrap branch.
						nx := f64(wall_rx[off]) * 0.001
						ny := f64(wall_ry[off]) * 0.001
						dwx := nx - cur_x
						dwy := ny - cur_y
						dlen := math.sqrt(dwx * dwx + dwy * dwy)
						if dlen > 1e-6 {
							mp_x_s[out_m] = nx
							mp_y_s[out_m] = ny
							mp_z_s[out_m] = lz_mm
							mp_e_s[out_m] = dlen * e_per_mm
							mp_f_s[out_m] = wf
							mp_k_s[out_m] = knd
							mp_l_s[out_m] = li_u32
							out_m += 1
							cur_x, cur_y = nx, ny
							if nx < min_xm {min_xm = nx} else if nx > max_xm {max_xm = nx}
							if ny < min_ym {min_ym = ny} else if ny > max_ym {max_ym = ny}
						}
					}
					if out_m < cnt {
						new_len := mp_base + out_m
						(cast(^runtime.Raw_Dynamic_Array)&mp.x).len = new_len
						(cast(^runtime.Raw_Dynamic_Array)&mp.y).len = new_len
						(cast(^runtime.Raw_Dynamic_Array)&mp.z).len = new_len
						(cast(^runtime.Raw_Dynamic_Array)&mp.e).len = new_len
						(cast(^runtime.Raw_Dynamic_Array)&mp.f).len = new_len
						(cast(^runtime.Raw_Dynamic_Array)&mp.kind).len = new_len
						(cast(^runtime.Raw_Dynamic_Array)&mp.layer).len = new_len
					}
				} else {
					for k in 1 ..= cnt {
						kk := k == cnt ? 0 : k
						nx := f64(wall_rx[off + kk]) * 0.001
						ny := f64(wall_ry[off + kk]) * 0.001
						dx := nx - cur_x
						dy := ny - cur_y
						dlen := math.sqrt(dx * dx + dy * dy)
						if dlen > 1e-6 {
							wi_push_move(mp, nx, ny, lz_mm, dlen * e_per_mm, wf, knd, li_u32)
							cur_x, cur_y = nx, ny
							if nx < min_xm {min_xm = nx} else if nx > max_xm {max_xm = nx}
							if ny < min_ym {min_ym = ny} else if ny > max_ym {max_ym = ny}
						}
					}
				}
			}

			ne := len(emit_x0)
			if ne > 0 {
				// Over-reserve once per layer so `wi_push_move`'s capacity fast path
				// always hits (per travel: retract + travel + unretract/move + move).
				mp_need := len(mp.x) + ne * 3
				if cap(mp.x) < mp_need {reserve(&mp.x, mp_need)}
				if cap(mp.y) < mp_need {reserve(&mp.y, mp_need)}
				if cap(mp.z) < mp_need {reserve(&mp.z, mp_need)}
				if cap(mp.e) < mp_need {reserve(&mp.e, mp_need)}
				if cap(mp.f) < mp_need {reserve(&mp.f, mp_need)}
				if cap(mp.kind) < mp_need {reserve(&mp.kind, mp_need)}
				if cap(mp.layer) < mp_need {reserve(&mp.layer, mp_need)}
			}
			for e_i in 0 ..< ne {
				ax := f64(emit_x0[e_i]) * 0.001
				ay := f64(emit_y0[e_i]) * 0.001
				bx := f64(emit_x1[e_i]) * 0.001
				by := f64(emit_y1[e_i]) * 0.001
				did_r := wi_emit_travel_and_retract(mp, cur_x, cur_y, cur_z, ax, ay, lz_mm, cfg, have_pos)
				if did_r {
					wi_push_move(mp, ax, ay, lz_mm, cfg.retract_mm, cfg.retract_f, MP_UNRETRACT, li_u32)
				}
				cur_x, cur_y, cur_z = ax, ay, lz_mm
				have_pos = true
				dx := bx - ax
				dy := by - ay
				dlen := math.sqrt(dx * dx + dy * dy)
				if dlen > 1e-6 {
					wi_push_move(mp, bx, by, lz_mm, dlen * e_per_mm, inf_feed, inf_kind, li_u32)
					cur_x, cur_y = bx, by
					if ax < min_xm {min_xm = ax} else if ax > max_xm {max_xm = ax}
					if ay < min_ym {min_ym = ay} else if ay > max_ym {max_ym = ay}
					if bx < min_xm {min_xm = bx} else if bx > max_xm {max_xm = bx}
					if by < min_ym {min_ym = by} else if by > max_ym {max_ym = by}
				}
			}
			tw3 := time.tick_now()
			motion_ns += i64(time.tick_diff(tw2, tw3))
		}
	}

	mp.wall_hash = wall_h
	mp.infill_hash = inf_h
	mp.wall_segs = w_segs
	mp.infill_segs = i_segs
	mp.walls_us = f64(walls_ns) / 1000.0
	mp.infill_us = f64(infill_ns) / 1000.0
	mp.motion_us = f64(motion_ns) / 1000.0
	mp.min_x_mm, mp.min_y_mm, mp.max_x_mm, mp.max_y_mm = min_xm, min_ym, max_xm, max_ym
	return 0
}
