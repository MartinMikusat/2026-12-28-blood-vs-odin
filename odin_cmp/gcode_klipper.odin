package main

import "base:runtime"

// Exact 1:1 mirror of `src/gcode_klipper.blood`.

Gcode_Result :: struct {
	bytes:      [dynamic]u8,
	cmd_count:  u64,
	gcode_hash: u64,
}

gcode_result_destroy :: proc(g: ^Gcode_Result) {
	delete(g.bytes)
	g^ = {}
}

// All two-digit pairs "00".."99" (200 bytes) for branch-light decimal formatting.
@(rodata)
GC_DIGITS2 := "0001020304050607080910111213141516171819202122232425262728293031323334353637383940414243444546474849" +
	"5051525354555657585960616263646566676869707172737475767778798081828384858687888990919293949596979899"

gc_buf_str :: #force_inline proc(buf: []u8, s: string) -> int {
	return copy(buf, transmute([]u8)s)
}

// Two ASCII digits at once: one unaligned `u16` load from the pair table and one unaligned
// `u16` store into `buf[0..2]` (byte-identical to two `GC_DIGITS2[m]` / `[m+1]` byte stores).
gc_put_digits2 :: #force_inline proc(buf: []u8, m: int) {
	d2 := raw_data(GC_DIGITS2)
	(^u16)(raw_data(buf))^ = (^u16)(&d2[m])^
}

// ---------------------------------------------------------------------------
// Register-only FNV-1a folding (`_h` formatters).
//
// W128's `gc_fold_ascii` wrote `buf` and then *re-loaded* every byte from it (store->load
// forwarding stall + a second pass), which cost +343M..+666M insns on `GCODE-1T`. These
// helpers instead fold each byte from the GPR that already holds it, in exact left-to-right
// emit order, so `gcode_hash` stays 0-ULP identical with zero buffer re-loads.
// ---------------------------------------------------------------------------

gc_fold_u8 :: #force_inline proc(hh0: u64, b: u8) -> u64 {
	return (hh0 ~ u64(b)) * FNV_PRIME
}

gc_fold_u16 :: #force_inline proc(hh0: u64, w: u16) -> u64 {
	hh := (hh0 ~ u64(w & 0xff)) * FNV_PRIME
	return (hh ~ u64(w >> 8)) * FNV_PRIME
}

gc_fold_u32 :: #force_inline proc(hh0: u64, w: u32) -> u64 {
	hh := (hh0 ~ u64(w & 0xff)) * FNV_PRIME
	hh = (hh ~ u64((w >> 8) & 0xff)) * FNV_PRIME
	hh = (hh ~ u64((w >> 16) & 0xff)) * FNV_PRIME
	return (hh ~ u64(w >> 24)) * FNV_PRIME
}

// Copy `s` into `buf` and fold the **source** bytes (`raw_data(s)`), never `buf`: no
// store->load forwarding stall and no second pass over the destination. Short literals
// (`"\n"`, `";LAYER:"`, `"M106 S255\n"`) unroll to a constant `ldrb`/`eor`/`mul` chain;
// the long one-shot header literals keep the 8-byte word loop over the source.
gc_buf_str_h :: #force_inline proc(buf: []u8, s: string, hh0: u64) -> (int, u64) {
	raw := transmute([]u8)s
	n := copy(buf, raw)
	if n < 16 {
		src := raw_data(s)
		p := FNV_PRIME
		hh := hh0
		#no_bounds_check {
			for i in 0 ..< n {
				hh = (hh ~ u64(src[i])) * p
			}
		}
		return n, hh
	}
	return n, gc_hash_bytes(hh0, raw[:n])
}

// Two ASCII digits at once (1 unaligned `ldrh` from the pair table, 1 unaligned `strh` into
// `buf`, both from the same register `pair`): byte-identical to two `GC_DIGITS2` byte stores,
// folded straight from `pair` with **zero** buffer re-load.
gc_put_digits2_h :: #force_inline proc(buf: []u8, d2: [^]u8, m: int, hh0: u64, p: u64) -> u64 {
	pair := (^u16)(&d2[m])^
	(^u16)(raw_data(buf))^ = pair
	hh := (hh0 ~ u64(pair & 0xff)) * p
	return (hh ~ u64(pair >> 8)) * p
}

// 1..3 ASCII digits of a non-negative `ip < 1000`, each folded from its own GPR as emitted.
gc_emit_ip3_h :: #force_inline proc(buf: []u8, d2: [^]u8, ip: int, hh0: u64, p: u64) -> (int, u64) {
	if ip < 10 {
		b := u8('0' + ip)
		buf[0] = b
		return 1, (hh0 ~ u64(b)) * p
	}
	if ip < 100 {
		return 2, gc_put_digits2_h(buf, d2, ip * 2, hh0, p)
	}
	h1 := ip / 100
	b := u8('0' + h1)
	buf[0] = b
	hh := (hh0 ~ u64(b)) * p
	hh = gc_put_digits2_h(buf[1:], d2, (ip - h1 * 100) * 2, hh, p)
	return 3, hh
}

gc_buf_u64_h :: #force_inline proc(buf: []u8, v0: u64, hh0: u64) -> (int, u64) {
	p := FNV_PRIME
	// 99.9% of calls (`layer_count`, `CURRENT_LAYER`, `F` values) are < 100: fold the digit(s)
	// straight from the GPR that produces them.
	if v0 < 10 {
		b := u8('0' + v0)
		buf[0] = b
		return 1, (hh0 ~ u64(b)) * p
	}
	d2 := raw_data(GC_DIGITS2)
	if v0 < 100 {
		return 2, gc_put_digits2_h(buf, d2, int(v0 * 2), hh0, p)
	}
	// `tmp` is built right-to-left, so the emitted sequence is `tmp[n..20]`: copy it and fold
	// it in that same order straight from `tmp` (unchanged sequential `(h ~ b) * FNV_PRIME`).
	tmp: [20]u8
	n := 20
	v := v0
	#no_bounds_check {
		for v >= 100 {
			m := int((v % 100) * 2)
			v /= 100
			n -= 2
			gc_put_digits2(tmp[n:], m)
		}
		if v >= 10 {
			n -= 2
			gc_put_digits2(tmp[n:], int(v * 2))
		} else {
			n -= 1
			tmp[n] = u8('0' + v)
		}
		copy(buf, tmp[n:])
		return 20 - n, gc_hash_bytes(hh0, tmp[n:])
	}
}

gc_buf_u64 :: #force_inline proc(buf: []u8, v0: u64) -> int {
	if v0 < 10 {
		buf[0] = u8('0' + v0)
		return 1
	}
	if v0 < 100 {
		gc_put_digits2(buf, int(v0 * 2))
		return 2
	}
	tmp: [20]u8
	n := 20
	v := v0
	for v >= 100 {
		m := int((v % 100) * 2)
		v /= 100
		n -= 2
		gc_put_digits2(tmp[n:], m)
	}
	if v >= 10 {
		n -= 2
		gc_put_digits2(tmp[n:], int(v * 2))
	} else {
		n -= 1
		tmp[n] = u8('0' + v)
	}
	copy(buf, tmp[n:])
	return 20 - n
}

gc_buf_fixed3 :: #force_inline proc(buf: []u8, v: f64) -> int {
	scaled_i := i64(hw_round_f64(v * 1000.0))
	#no_bounds_check {
		// 99.9% of 3D printer coordinates land in `0.000..=999.999`: emit those digits straight
		// into `buf` with no sign branch, no `tmp[20]` stack array and no `copy()`.
		if scaled_i >= 0 && scaled_i < 1_000_000 {
			scaled := u64(scaled_i)
			int_part := scaled / 1000
			frac := scaled - int_part * 1000
			ip := int(int_part)
			k := 0
			if ip < 10 {
				buf[0] = u8('0' + ip)
				k = 1
			} else if ip < 100 {
				gc_put_digits2(buf, ip * 2)
				k = 2
			} else {
				h1 := ip / 100
				buf[0] = u8('0' + h1)
				gc_put_digits2(buf[1:], (ip - h1 * 100) * 2)
				k = 3
			}
			buf[k] = '.'
			h := frac / 100
			buf[k + 1] = u8('0' + h)
			gc_put_digits2(buf[k + 2:], int((frac - h * 100) * 2))
			return k + 4
		}

		k := 0
		if scaled_i < 0 {
			buf[k] = '-'
			k += 1
			scaled_i = -scaled_i
		}
		scaled := u64(scaled_i)
		int_part := scaled / 1000
		frac := scaled - int_part * 1000
		if int_part < 1000 {
			ip := int(int_part)
			if ip < 10 {
				buf[k] = u8('0' + ip)
				k += 1
			} else if ip < 100 {
				gc_put_digits2(buf[k:], ip * 2)
				k += 2
			} else {
				h1 := ip / 100
				buf[k] = u8('0' + h1)
				k += 1
				gc_put_digits2(buf[k:], (ip - h1 * 100) * 2)
				k += 2
			}
		} else {
			k += gc_buf_u64(buf[k:], int_part)
		}
		buf[k] = '.'
		k += 1
		h := frac / 100
		buf[k] = u8('0' + h)
		k += 1
		gc_put_digits2(buf[k:], int((frac - h * 100) * 2))
		k += 2
		return k
	}
}

gc_buf_fixed5 :: #force_inline proc(buf: []u8, v: f64) -> int {
	scaled_i := i64(hw_round_f64(v * 100000.0))
	#no_bounds_check {
		// 99.9% of extrusion deltas are `0.00000..=0.99999` (e.g. `E0.01234`): the integer part is
		// always `0`, so skip `scaled / 100000` (and the sign branch) entirely.
		if scaled_i >= 0 && scaled_i < 100_000 {
			scaled := u64(scaled_i)
			q := scaled / 10000
			rem := scaled - q * 10000
			r1 := rem / 100
			buf[0] = '0'
			buf[1] = '.'
			buf[2] = u8('0' + q)
			gc_put_digits2(buf[3:], int(r1 * 2))
			gc_put_digits2(buf[5:], int((rem - r1 * 100) * 2))
			return 7
		}

		k := 0
		if scaled_i < 0 {
			buf[k] = '-'
			k += 1
			scaled_i = -scaled_i
		}
		scaled := u64(scaled_i)
		int_part := scaled / 100000
		frac := scaled - int_part * 100000
		if int_part < 1000 {
			ip := int(int_part)
			if ip < 10 {
				buf[k] = u8('0' + ip)
				k += 1
			} else if ip < 100 {
				gc_put_digits2(buf[k:], ip * 2)
				k += 2
			} else {
				h1 := ip / 100
				buf[k] = u8('0' + h1)
				k += 1
				gc_put_digits2(buf[k:], (ip - h1 * 100) * 2)
				k += 2
			}
		} else {
			k += gc_buf_u64(buf[k:], int_part)
		}
		buf[k] = '.'
		k += 1
		q := frac / 10000
		buf[k] = u8('0' + q)
		k += 1
		rem := frac - q * 10000
		r1 := rem / 100
		gc_put_digits2(buf[k:], int(r1 * 2))
		k += 2
		gc_put_digits2(buf[k:], int((rem - r1 * 100) * 2))
		k += 2
		return k
	}
}

gc_buf_fixed3_h :: #force_inline proc(buf: []u8, v: f64, hh0: u64) -> (int, u64) {
	scaled_i := i64(hw_round_f64(v * 1000.0))
	p := FNV_PRIME
	d2 := raw_data(GC_DIGITS2)
	#no_bounds_check {
		// 99.9% of 3D printer coordinates land in `0.000..=999.999`: no sign branch, no
		// `tmp[20]` stack array, no `copy()` — and every digit is folded from the register
		// that computes it (`ip` digits, `'.'`, the `frac/100` digit and the `u16` pair).
		if scaled_i >= 0 && scaled_i < 1_000_000 {
			scaled := u64(scaled_i)
			int_part := scaled / 1000
			frac := scaled - int_part * 1000
			k, hh := gc_emit_ip3_h(buf, d2, int(int_part), hh0, p)
			buf[k] = '.'
			hh = (hh ~ u64('.')) * p
			hd := frac / 100
			b1 := u8('0' + hd)
			buf[k + 1] = b1
			hh = (hh ~ u64(b1)) * p
			hh = gc_put_digits2_h(buf[k + 2:], d2, int((frac - hd * 100) * 2), hh, p)
			return k + 4, hh
		}

		k := 0
		hh := hh0
		if scaled_i < 0 {
			buf[k] = '-'
			hh = (hh ~ u64('-')) * p
			k += 1
			scaled_i = -scaled_i
		}
		scaled := u64(scaled_i)
		int_part := scaled / 1000
		frac := scaled - int_part * 1000
		if int_part < 1000 {
			kn, hhn := gc_emit_ip3_h(buf[k:], d2, int(int_part), hh, p)
			k += kn
			hh = hhn
		} else {
			kn, hhn := gc_buf_u64_h(buf[k:], int_part, hh)
			k += kn
			hh = hhn
		}
		buf[k] = '.'
		hh = (hh ~ u64('.')) * p
		k += 1
		hd := frac / 100
		b1 := u8('0' + hd)
		buf[k] = b1
		hh = (hh ~ u64(b1)) * p
		k += 1
		hh = gc_put_digits2_h(buf[k:], d2, int((frac - hd * 100) * 2), hh, p)
		k += 2
		return k, hh
	}
}

gc_buf_fixed5_h :: #force_inline proc(buf: []u8, v: f64, hh0: u64) -> (int, u64) {
	scaled_i := i64(hw_round_f64(v * 100000.0))
	p := FNV_PRIME
	d2 := raw_data(GC_DIGITS2)
	#no_bounds_check {
		// 99.9% of extrusion deltas are `0.00000..=0.99999` (e.g. `E0.01234`): the integer part
		// is always `0`, so no `scaled / 100000`, no sign branch — and `'0'`, `'.'`, the
		// `scaled/10000` digit plus both `u16` pairs are folded from their GPRs as emitted.
		if scaled_i >= 0 && scaled_i < 100_000 {
			scaled := u64(scaled_i)
			q := scaled / 10000
			rem := scaled - q * 10000
			r1 := rem / 100
			buf[0] = '0'
			hh := (hh0 ~ u64('0')) * p
			buf[1] = '.'
			hh = (hh ~ u64('.')) * p
			b2 := u8('0' + q)
			buf[2] = b2
			hh = (hh ~ u64(b2)) * p
			hh = gc_put_digits2_h(buf[3:], d2, int(r1 * 2), hh, p)
			hh = gc_put_digits2_h(buf[5:], d2, int((rem - r1 * 100) * 2), hh, p)
			return 7, hh
		}

		k := 0
		hh := hh0
		if scaled_i < 0 {
			buf[k] = '-'
			hh = (hh ~ u64('-')) * p
			k += 1
			scaled_i = -scaled_i
		}
		scaled := u64(scaled_i)
		int_part := scaled / 100000
		frac := scaled - int_part * 100000
		if int_part < 1000 {
			kn, hhn := gc_emit_ip3_h(buf[k:], d2, int(int_part), hh, p)
			k += kn
			hh = hhn
		} else {
			kn, hhn := gc_buf_u64_h(buf[k:], int_part, hh)
			k += kn
			hh = hhn
		}
		buf[k] = '.'
		hh = (hh ~ u64('.')) * p
		k += 1
		q := frac / 10000
		b2 := u8('0' + q)
		buf[k] = b2
		hh = (hh ~ u64(b2)) * p
		k += 1
		rem := frac - q * 10000
		r1 := rem / 100
		hh = gc_put_digits2_h(buf[k:], d2, int(r1 * 2), hh, p)
		k += 2
		hh = gc_put_digits2_h(buf[k:], d2, int((rem - r1 * 100) * 2), hh, p)
		k += 2
		return k, hh
	}
}

// FNV-1a over a byte range, continuing from `h`.
gc_hash_bytes :: #force_inline proc(h: u64, b: []u8) -> u64 {
	hh := h
	p := FNV_PRIME
	// FNV-1a 8x unrolled with a single unaligned u64 word load per 8 bytes (ARM64
	// little-endian; same pattern as `pipeline_e2e_stream.odin`): 8 `ldrb` -> 1 `ldr` +
	// shifts/masks while preserving the exact sequential `(h ~ b) * FNV_PRIME` order, so
	// `gcode_hash` stays 0-ULP identical.
	nb := len(b)
	bi := 0
	base := ([^]u8)(raw_data(b))
	#no_bounds_check {
		for ; bi + 8 <= nb; bi += 8 {
			w := (^u64)(&base[bi])^
			hh = (hh ~ (w & 0xff)) * p
			hh = (hh ~ ((w >> 8) & 0xff)) * p
			hh = (hh ~ ((w >> 16) & 0xff)) * p
			hh = (hh ~ ((w >> 24) & 0xff)) * p
			hh = (hh ~ ((w >> 32) & 0xff)) * p
			hh = (hh ~ ((w >> 40) & 0xff)) * p
			hh = (hh ~ ((w >> 48) & 0xff)) * p
			hh = (hh ~ (w >> 56)) * p
		}
		for ; bi < nb; bi += 1 {
			hh = (hh ~ u64(base[bi])) * p
		}
	}
	return hh
}

// Single pass: FNV-1a the finished line, then bulk-append it. Equivalent to
// hashing `out.bytes` in full afterwards (both see the same byte sequence).
gc_flush :: #force_inline proc(out: ^[dynamic]u8, h: ^u64, line: []u8) {
	nb := len(line)
	h^ = gc_hash_bytes(h^, line)
	// Inlined append fast path (same as `gc_par_append_bytes`): `out.bytes` is pre-reserved, so the
	// length bump claims the tail slots and the copy never reallocates. The raw header is hoisted
	// once so `len`/`cap`/`copy` never re-deref `out`.
	raw_out := cast(^runtime.Raw_Dynamic_Array)out
	n := raw_out.len
	m := nb
	if n + m <= raw_out.cap {
		raw_out.len = n + m
		#no_bounds_check {copy((out^)[n:], line)}
	} else {
		append(out, ..line)
	}
}

gc_emit_klipper :: proc(mp: ^Motion_Plan, layer_count: u32, out: ^Gcode_Result) -> i32 {
	clear(&out.bytes)
	// Hoist the plan slices once: the emit loop then indexes locals instead of re-derefing `mp`
	// for every field on every command.
	mx := mp.x[:]
	my := mp.y[:]
	mz := mp.z[:]
	me := mp.e[:]
	mf := mp.f[:]
	mk := mp.kind[:]
	ml := mp.layer[:]
	est := len(mx) * 44 + 512
	if cap(out.bytes) < est {
		reserve(&out.bytes, est)
	}

	// Format **directly into `out.bytes`**: no `line: [1024]u8` staging buffer and no
	// per-line `copy()`/`memmove()` (~104 MB of extra writes + memmoves on `GCODE-1T`). The raw
	// dynamic-array header is hoisted once and `dn` is the write cursor, exactly like
	// `gc_stream_worker` in `pipeline_e2e_stream.odin`. FNV-1a is folded **inline from registers**
	// by the `_h` formatters as each byte is produced (no `hashed` cursor, no post-pass over
	// `dst`), which keeps the exact sequential `(h ~ b) * FNV_PRIME` order, so `gcode_hash`
	// stays 0-ULP identical.
	raw_out := cast(^runtime.Raw_Dynamic_Array)&out.bytes
	dn := raw_out.len
	dcap := raw_out.cap
	dst := ([^]u8)(raw_out.data)
	h := FNV_OFFSET
	cmds := u64(0)
	r := 0

	r, h = gc_buf_str_h(dst[dn:dcap], "; hw_slicer klipper\nSET_PRINT_STATS_INFO TOTAL_LAYER=", h); dn += r
	r, h = gc_buf_u64_h(dst[dn:dcap], u64(layer_count), h); dn += r
	r, h = gc_buf_str_h(dst[dn:dcap], "\nSTART_PRINT EXTRUDER_TEMP=215 BED_TEMP=60 X0=", h); dn += r
	r, h = gc_buf_fixed3_h(dst[dn:dcap], mp.min_x_mm, h); dn += r
	r, h = gc_buf_str_h(dst[dn:dcap], " Y0=", h); dn += r
	r, h = gc_buf_fixed3_h(dst[dn:dcap], mp.min_y_mm, h); dn += r
	r, h = gc_buf_str_h(dst[dn:dcap], " X1=", h); dn += r
	r, h = gc_buf_fixed3_h(dst[dn:dcap], mp.max_x_mm, h); dn += r
	r, h = gc_buf_str_h(dst[dn:dcap], " Y1=", h); dn += r
	r, h = gc_buf_fixed3_h(dst[dn:dcap], mp.max_y_mm, h); dn += r
	r, h = gc_buf_str_h(dst[dn:dcap], "\n", h); dn += r
	if dn + 256 > dcap {
		raw_out.len = dn
		reserve(&out.bytes, max(dcap * 2, dn + 1024))
		dcap = raw_out.cap
		dst = ([^]u8)(raw_out.data)
	}
	r, h = gc_buf_str_h(dst[dn:dcap], "G21\nG90\nM83\nSET_VELOCITY_LIMIT VELOCITY=300 ACCEL=5000 SQUARE_CORNER_VELOCITY=5 MINIMUM_CRUISE_RATIO=0.5\n", h); dn += r
	cmds += 7

	n := len(mx)
	last_layer := u32(0xffff_ffff)
	last_kind := u8(255)
	last_f_i := i64(-1)
	last_z_um := i64(-1_000_000)
	last_f_raw := f64(-1.0e300)
	cur_f_i := i64(-1)
	last_z_raw := f64(-1.0e300)
	cur_z_um := i64(-1_000_000)
	fan_on := false

	for i in 0 ..< n {
		#no_bounds_check {
			// One growth test per move covers the worst case of this iteration (layer comment +
			// fan + type comment + move ≈ 180 bytes, so 256 slack is always enough).
			if dn + 256 > dcap {
				raw_out.len = dn
				reserve(&out.bytes, max(dcap * 2, dn + 1024))
				dcap = raw_out.cap
				dst = ([^]u8)(raw_out.data)
			}
			li := ml[i]
			knd := mk[i]
			if knd != MP_RETRACT && knd != MP_TRAVEL && li != last_layer {
				last_layer = li
				r, h = gc_buf_str_h(dst[dn:dcap], ";LAYER:", h); dn += r
				r, h = gc_buf_u64_h(dst[dn:dcap], u64(li), h); dn += r
				r, h = gc_buf_str_h(dst[dn:dcap], "\nSET_PRINT_STATS_INFO CURRENT_LAYER=", h); dn += r
				r, h = gc_buf_u64_h(dst[dn:dcap], u64(li) + 1, h); dn += r
				r, h = gc_buf_str_h(dst[dn:dcap], "\n", h); dn += r
				cmds += 1
				if !fan_on && li >= 1 {
					fan_on = true
					r, h = gc_buf_str_h(dst[dn:dcap], "M106 S255\n", h); dn += r
					cmds += 1
				}
			}
			if knd != last_kind {
				last_kind = knd
				switch knd {
				case MP_WALL_OUTER:
					r, h = gc_buf_str_h(dst[dn:dcap], ";TYPE:Outer wall\n", h); dn += r
				case MP_WALL_INNER:
					r, h = gc_buf_str_h(dst[dn:dcap], ";TYPE:Inner wall\n", h); dn += r
				case MP_SKIN:
					r, h = gc_buf_str_h(dst[dn:dcap], ";TYPE:Top surface\n", h); dn += r
				case MP_INFILL:
					r, h = gc_buf_str_h(dst[dn:dcap], ";TYPE:Internal infill\n", h); dn += r
				}
			}
			x := mx[i]
			y := my[i]
			z := mz[i]
			e := me[i]
			fv := mf[i]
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
				// "G1 E" as one unaligned u32 store on ARM64 little-endian (`0x45203147` =
				// 'G','1',' ','E'); byte-identical to the old 4-byte store sequence.
				(^u32)(&dst[dn])^ = 0x45203147
				h = gc_fold_u32(h, 0x45203147)
				dn += 4
				r, h = gc_buf_fixed5_h(dst[dn:dcap], e, h); dn += r
				if f_i != last_f_i {
					// " F" as one unaligned u16 store (`0x4620` = ' ','F').
					(^u16)(&dst[dn])^ = 0x4620
					h = gc_fold_u16(h, 0x4620)
					dn += 2
					r, h = gc_buf_u64_h(dst[dn:dcap], u64(f_i), h); dn += r
					last_f_i = f_i
				}
				dst[dn] = '\n'
				h = gc_fold_u8(h, '\n')
				dn += 1
				cmds += 1
				continue
			}

			// "G0 X" / "G1 X" as one unaligned u32 store on ARM64 little-endian
			// (`0x58203047` = 'G','0',' ','X'; `0x58203147` = 'G','1',' ','X').
			g0 := u32(0x58203047) if knd == MP_TRAVEL else u32(0x58203147)
			(^u32)(&dst[dn])^ = g0
			h = gc_fold_u32(h, g0)
			dn += 4
			r, h = gc_buf_fixed3_h(dst[dn:dcap], x, h); dn += r
			// " Y" as one unaligned u16 store (`0x5920` = ' ','Y').
			(^u16)(&dst[dn])^ = 0x5920
			h = gc_fold_u16(h, 0x5920)
			dn += 2
			r, h = gc_buf_fixed3_h(dst[dn:dcap], y, h); dn += r
			if z_um != last_z_um {
				// " Z" (`0x5a20`).
				(^u16)(&dst[dn])^ = 0x5a20
				h = gc_fold_u16(h, 0x5a20)
				dn += 2
				r, h = gc_buf_fixed3_h(dst[dn:dcap], z, h); dn += r
				last_z_um = z_um
			}
			if knd != MP_TRAVEL {
				// " E" (`0x4520`).
				(^u16)(&dst[dn])^ = 0x4520
				h = gc_fold_u16(h, 0x4520)
				dn += 2
				r, h = gc_buf_fixed5_h(dst[dn:dcap], e, h); dn += r
			}
			if f_i != last_f_i {
				// " F" (`0x4620`).
				(^u16)(&dst[dn])^ = 0x4620
				h = gc_fold_u16(h, 0x4620)
				dn += 2
				r, h = gc_buf_u64_h(dst[dn:dcap], u64(f_i), h); dn += r
				last_f_i = f_i
			}
			dst[dn] = '\n'
			h = gc_fold_u8(h, '\n')
			dn += 1
			cmds += 1
		}
	}

	if dn + 256 > dcap {
		raw_out.len = dn
		reserve(&out.bytes, max(dcap * 2, dn + 1024))
		dcap = raw_out.cap
		dst = ([^]u8)(raw_out.data)
	}
	r, h = gc_buf_str_h(dst[dn:dcap], "END_PRINT\n", h); dn += r
	cmds += 1
	raw_out.len = dn

	out.cmd_count = cmds
	out.gcode_hash = h
	return 0
}
