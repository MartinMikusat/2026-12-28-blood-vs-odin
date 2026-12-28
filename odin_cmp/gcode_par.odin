package main

import "base:runtime"
import "core:sync"

// Parallel chunked Klipper G-code emission (100% byte-identical with gc_emit_klipper;
// reuses stack line buffer, GC_DIGITS2, and fp_pool_run).

// Inlined append fast path: `ch.bytes` is pre-reserved per chunk, so the length bump claims the
// tail slots and the copy below never reallocates; every later append still sees the committed len.
@(private = "file")
gc_par_append_bytes :: #force_inline proc(dst: ^[dynamic]u8, src: []u8) {
	raw := cast(^runtime.Raw_Dynamic_Array)dst
	n := int(raw.len)
	m := len(src)
	if n + m <= int(raw.cap) {
		raw.len = n + m
		#no_bounds_check {copy(dst[n:], src)}
	} else {
		append(dst, ..src)
	}
}

Gc_Chunk :: struct {
	lo:          int,
	hi:          int,
	last_layer:  u32,
	last_kind:   u8,
	last_f_i:    i64,
	last_z_um:   i64,
	fan_on:      bool,
	is_first:    bool,
	is_last:     bool,
	layer_count: u32,
	min_x_mm:    f64,
	min_y_mm:    f64,
	max_x_mm:    f64,
	max_y_mm:    f64,
	bytes:       [dynamic]u8,
	cmds:        u64,
}

Gc_Par_Ctx :: struct {
	mp:         ^Motion_Plan,
	chunks:     []Gc_Chunk,
	next_chunk: int,
}

Gc_Copy_Ctx :: struct {
	chunks:  []Gc_Chunk,
	offsets: []int,
	dst:     []u8,
	stride:  int,
}

gc_copy_worker :: proc(raw: rawptr, tid: int) {
	ctx := (^Gc_Copy_Ctx)(raw)
	n_c := len(ctx.chunks)
	stride := ctx.stride
	if stride <= 0 {stride = 1}
	for ci := tid; ci < n_c; ci += stride {
		off := ctx.offsets[ci]
		cb := ctx.chunks[ci].bytes[:]
		copy(ctx.dst[off:off + len(cb)], cb)
	}
}

gc_par_worker :: proc(raw: rawptr, _tid: int) {
	ctx := (^Gc_Par_Ctx)(raw)
	n_chunks := len(ctx.chunks)
	mp := ctx.mp
	mp_layer := mp.layer[:]
	mp_kind := mp.kind[:]
	mp_x := mp.x[:]
	mp_y := mp.y[:]
	mp_z := mp.z[:]
	mp_e := mp.e[:]
	mp_f := mp.f[:]

	for {
		ci := sync.atomic_add(&ctx.next_chunk, 1)
		if ci >= n_chunks {
			break
		}
		ch := &ctx.chunks[ci]
		est := (ch.hi - ch.lo) * 32 + 256
		if cap(ch.bytes) < est {
			reserve(&ch.bytes, est)
		}
		line: [1024]u8
		ln := 0
		cmds := u64(0)

		if ch.is_first {
			ln += gc_buf_str(line[ln:], "; hw_slicer klipper\n")
			ln += gc_buf_str(line[ln:], "SET_PRINT_STATS_INFO TOTAL_LAYER=")
			ln += gc_buf_u64(line[ln:], u64(ch.layer_count))
			ln += gc_buf_str(line[ln:], "\n")
			gc_par_append_bytes(&ch.bytes, line[:ln]); ln = 0
			ln += gc_buf_str(line[ln:], "START_PRINT EXTRUDER_TEMP=215 BED_TEMP=60 X0=")
			ln += gc_buf_fixed3(line[ln:], ch.min_x_mm)
			ln += gc_buf_str(line[ln:], " Y0=")
			ln += gc_buf_fixed3(line[ln:], ch.min_y_mm)
			ln += gc_buf_str(line[ln:], " X1=")
			ln += gc_buf_fixed3(line[ln:], ch.max_x_mm)
			ln += gc_buf_str(line[ln:], " Y1=")
			ln += gc_buf_fixed3(line[ln:], ch.max_y_mm)
			ln += gc_buf_str(line[ln:], "\nG21\nG90\nM83\nSET_VELOCITY_LIMIT VELOCITY=300 ACCEL=5000 SQUARE_CORNER_VELOCITY=5 MINIMUM_CRUISE_RATIO=0.5\n")
			gc_par_append_bytes(&ch.bytes, line[:ln]); ln = 0
			cmds += 7
		}

		last_layer := ch.last_layer
		last_kind := ch.last_kind
		last_f_i := ch.last_f_i
		last_z_um := ch.last_z_um
		fan_on := ch.fan_on
		last_f_raw := f64(-1.0e300)
		cur_f_i := i64(-1)
		last_z_raw := f64(-1.0e300)
		cur_z_um := i64(-1_000_000)

		for i in ch.lo ..< ch.hi {
			li := mp_layer[i]
			knd := mp_kind[i]
			if knd != MP_RETRACT && knd != MP_TRAVEL && li != last_layer {
				last_layer = li
				ln += gc_buf_str(line[ln:], ";LAYER:")
				ln += gc_buf_u64(line[ln:], u64(li))
				ln += gc_buf_str(line[ln:], "\nSET_PRINT_STATS_INFO CURRENT_LAYER=")
				ln += gc_buf_u64(line[ln:], u64(li) + 1)
				line[ln] = '\n'; ln += 1
				cmds += 1
				if !fan_on && li >= 1 {
					fan_on = true
					ln += gc_buf_str(line[ln:], "M106 S255\n")
					cmds += 1
				}
			}
			if knd != last_kind {
				last_kind = knd
				switch knd {
				case MP_WALL_OUTER: ln += gc_buf_str(line[ln:], ";TYPE:Outer wall\n")
				case MP_WALL_INNER: ln += gc_buf_str(line[ln:], ";TYPE:Inner wall\n")
				case MP_SKIN:       ln += gc_buf_str(line[ln:], ";TYPE:Top surface\n")
				case MP_INFILL:     ln += gc_buf_str(line[ln:], ";TYPE:Internal infill\n")
				}
			}
			x, y, z, e := mp_x[i], mp_y[i], mp_z[i], mp_e[i]
			fv := mp_f[i]
			if fv != last_f_raw {
				last_f_raw = fv
				cur_f_i = i64(hw_round_f64(fv))
			}
			f_i := cur_f_i
			if z != last_z_raw {
				last_z_raw = z
				cur_z_um = i64(hw_round_f64(z * 1000.0))
			}
			z_um := cur_z_um

			if knd == MP_RETRACT || knd == MP_UNRETRACT {
				ln += gc_buf_str(line[ln:], "G1 E")
				ln += gc_buf_fixed5(line[ln:], e)
				if f_i != last_f_i {
					ln += gc_buf_str(line[ln:], " F")
					ln += gc_buf_u64(line[ln:], u64(f_i))
					last_f_i = f_i
				}
				line[ln] = '\n'; ln += 1
				if ln >= 864 {
					gc_par_append_bytes(&ch.bytes, line[:ln]); ln = 0
				}
				cmds += 1
				continue
			}
			if knd == MP_TRAVEL {
				ln += gc_buf_str(line[ln:], "G0 X")
			} else {
				ln += gc_buf_str(line[ln:], "G1 X")
			}
			ln += gc_buf_fixed3(line[ln:], x)
			ln += gc_buf_str(line[ln:], " Y")
			ln += gc_buf_fixed3(line[ln:], y)
			if z_um != last_z_um {
				ln += gc_buf_str(line[ln:], " Z")
				ln += gc_buf_fixed3(line[ln:], z)
				last_z_um = z_um
			}
			if knd != MP_TRAVEL {
				ln += gc_buf_str(line[ln:], " E")
				ln += gc_buf_fixed5(line[ln:], e)
			}
			if f_i != last_f_i {
				ln += gc_buf_str(line[ln:], " F")
				ln += gc_buf_u64(line[ln:], u64(f_i))
				last_f_i = f_i
			}
			line[ln] = '\n'; ln += 1
			if ln >= 864 {
				gc_par_append_bytes(&ch.bytes, line[:ln]); ln = 0
			}
			cmds += 1
		}
		if ln > 0 {
			gc_par_append_bytes(&ch.bytes, line[:ln]); ln = 0
		}
		if ch.is_last {
			ln += gc_buf_str(line[ln:], "END_PRINT\n")
			gc_par_append_bytes(&ch.bytes, line[:ln])
			cmds += 1
		}
		ch.cmds = cmds
	}
}

gc_emit_klipper_par :: proc(mp: ^Motion_Plan, layer_count: u32, threads: int, out: ^Gcode_Result) -> i32 {
	n := len(mp.x)
	if threads <= 1 || n < 16384 {
		return gc_emit_klipper(mp, layer_count, out)
	}
	n_chunks := min(threads * 2, max(1, n / 4096))
	if n_chunks <= 1 {
		return gc_emit_klipper(mp, layer_count, out)
	}
	chunks := make([]Gc_Chunk, n_chunks)
	defer {
		for i in 0 ..< n_chunks {delete(chunks[i].bytes)}
		delete(chunks)
	}
	for ci in 0 ..< n_chunks {
		lo := (ci * n) / n_chunks
		hi := ((ci + 1) * n) / n_chunks
		last_layer := u32(0xffff_ffff)
		last_kind := u8(255)
		last_f_i := i64(-1)
		last_z_um := i64(-1_000_000)
		fan_on := false
		if lo > 0 {
			last_kind = mp.kind[lo - 1]
			last_f_i = i64(hw_round_f64(mp.f[lo - 1]))
			for j := lo - 1; j >= 0; j -= 1 {
				kj := mp.kind[j]
				if last_layer == 0xffff_ffff && kj != MP_RETRACT && kj != MP_TRAVEL {
					last_layer = mp.layer[j]
					if last_layer >= 1 {fan_on = true}
				}
				if last_z_um == -1_000_000 && kj != MP_RETRACT && kj != MP_UNRETRACT {
					last_z_um = i64(hw_round_f64(mp.z[j] * 1000.0))
				}
				if last_layer != 0xffff_ffff && last_z_um != -1_000_000 {break}
			}
		}
		chunks[ci] = Gc_Chunk{
			lo = lo, hi = hi,
			last_layer = last_layer, last_kind = last_kind,
			last_f_i = last_f_i, last_z_um = last_z_um, fan_on = fan_on,
			is_first = ci == 0, is_last = ci + 1 == n_chunks,
			layer_count = layer_count,
			min_x_mm = mp.min_x_mm, min_y_mm = mp.min_y_mm,
			max_x_mm = mp.max_x_mm, max_y_mm = mp.max_y_mm,
		}
	}

	ctx := Gc_Par_Ctx{mp = mp, chunks = chunks, next_chunk = 0}
	fp_pool_run(threads, rawptr(&ctx), gc_par_worker)

	offsets := make([]int, n_chunks)
	defer delete(offsets)
	total_bytes := 0
	total_cmds := u64(0)
	for ci in 0 ..< n_chunks {
		offsets[ci] = total_bytes
		total_bytes += len(chunks[ci].bytes)
		total_cmds += chunks[ci].cmds
	}
	resize(&out.bytes, total_bytes)
	cctx := Gc_Copy_Ctx{
		chunks  = chunks,
		offsets = offsets,
		dst     = out.bytes[:],
		stride  = threads,
	}
	fp_pool_run(threads, rawptr(&cctx), gc_copy_worker)
	h := FNV_OFFSET
	p := FNV_PRIME
	#no_bounds_check {
		for b in out.bytes {
			h = (h ~ u64(b)) * p
		}
	}
	out.cmd_count = total_cmds
	out.gcode_hash = h
	return 0
}
