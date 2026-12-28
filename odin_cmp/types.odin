package main

import "core:math"
import "core:slice"

// Hardware half-away-from-zero round(): emits a single `fcvtas` on LLVM and
// `frinta`+`fcvtzs` on asgard-odin, vs 16 software bit-twiddle insns from
// `core:math.round_f64` (identical IEEE-754 result on all f64 values).
foreign import hw_libc "system:c"
@(default_calling_convention = "c")
foreign hw_libc {
	@(link_name = "round")
	hw_round_f64 :: proc(x: f64) -> f64 ---
}

FNV_OFFSET :: u64(14695981039346656037)
FNV_PRIME :: u64(1099511628211)
FT_FNV_P5 :: u64(0x0caee32a7d4f6a63)
FM1_FNV_P5 :: u64(0x0caee32a7d4f6a63)
FUSED_U_BITS :: u64(0x3ca0_0000_0000_0000)
FUSED_MIN_NORMAL :: u64(0x0010_0000_0000_0000)
MAX_PLANAR_UM :: i64(1_000_000_000_000)

Mesh :: struct {
	vertex_x: []f64,
	vertex_y: []f64,
	vertex_z: []f64,
	tri_a:    []u32,
	tri_b:    []u32,
	tri_c:    []u32,
	tri_ids:  []u64,
	min_x:    f64,
	max_x:    f64,
	min_y:    f64,
	max_y:    f64,
	min_z:    f64,
	max_z:    f64,
}

Schedule :: struct {
	minimum_z:          i64,
	maximum_z:          i64,
	first_plane_z:      i64,
	first_layer_height: i64,
	layer_step:         i64,
	layer_z:            []i64,
	print_z:            []i64,
	layer_ids:          []u64,
}

Topo_Layer :: struct {
	vertex_offset: u64,
	vertex_count:  u32,
	path_offset:   u64,
	path_count:    u32,
}

Topo_Vertex :: struct {
	id:          u64,
	x:           i64,
	y:           i64,
	layer_index: u32,
	degree:      u32,
}

Topo_Path :: struct {
	area:           i128,
	id:             u64,
	vertex_offset:  u64,
	segment_offset: u64,
	layer_index:    u32,
	vertex_count:   u32,
	segment_count:  u32,
	kind:           u8,
	winding:        i8,
}

Topo_Result :: struct {
	layers:             [dynamic]Topo_Layer,
	vertices:           [dynamic]Topo_Vertex,
	paths:              [dynamic]Topo_Path,
	path_verts:         [dynamic]u32,
	path_segs:          [dynamic]u32,
	open_chain_count:   u64,
	degen_loop_count:   u64,
	non_manifold_count: u64,
}

mesh_destroy :: proc(m: ^Mesh) {
	delete(m.vertex_x)
	delete(m.vertex_y)
	delete(m.vertex_z)
	delete(m.tri_a)
	delete(m.tri_b)
	delete(m.tri_c)
	delete(m.tri_ids)
	m^ = {}
}

schedule_destroy :: proc(s: ^Schedule) {
	delete(s.layer_z)
	delete(s.print_z)
	delete(s.layer_ids)
	s^ = {}
}

topo_result_destroy :: proc(t: ^Topo_Result) {
	delete(t.layers)
	delete(t.vertices)
	delete(t.paths)
	delete(t.path_verts)
	delete(t.path_segs)
	t^ = {}
}

// Blood std.f64.round matches C round(): halves away from zero, preserves -0.0,
// and 0.49999999999999994 -> 0.0.
round_half_away :: #force_inline proc(x: f64) -> f64 {
	r := math.trunc(x)
	frac := math.abs(x - r)
	if frac >= 0.5 {
		if x < 0.0 {
			return r - 1.0
		}
		return r + 1.0
	}
	return r
}

fnv_u8 :: #force_inline proc(h: u64, v: u8) -> u64 {
	return (h ~ u64(v)) * FNV_PRIME
}

fnv_u32_le :: #force_inline proc(h: u64, v: u32) -> u64 {
	vu := u64(v)
	x := (h ~ (vu & 0xff)) * FNV_PRIME
	x = (x ~ ((vu >> 8) & 0xff)) * FNV_PRIME
	x = (x ~ ((vu >> 16) & 0xff)) * FNV_PRIME
	return (x ~ (vu >> 24)) * FNV_PRIME
}

fnv_u64_le :: #force_inline proc(h: u64, v: u64) -> u64 {
	x := (h ~ (v & 0xff)) * FNV_PRIME
	x = (x ~ ((v >> 8) & 0xff)) * FNV_PRIME
	x = (x ~ ((v >> 16) & 0xff)) * FNV_PRIME
	x = (x ~ ((v >> 24) & 0xff)) * FNV_PRIME
	x = (x ~ ((v >> 32) & 0xff)) * FNV_PRIME
	x = (x ~ ((v >> 40) & 0xff)) * FNV_PRIME
	x = (x ~ ((v >> 48) & 0xff)) * FNV_PRIME
	return (x ~ (v >> 56)) * FNV_PRIME
}

fnv_i64_le :: #force_inline proc(h: u64, v: i64) -> u64 {
	return fnv_u64_le(h, transmute(u64)v)
}

median_f64 :: proc(xs: []f64) -> f64 {
	if len(xs) == 0 {
		return 0.0
	}
	slice.sort(xs)
	n := len(xs)
	return (xs[(n - 1) / 2] + xs[n / 2]) * 0.5
}

hash_topology :: proc(t: Topo_Result) -> u64 {
	h := FNV_OFFSET
	for l in t.layers {
		h = fnv_u64_le(h, l.vertex_offset)
		h = fnv_u32_le(h, l.vertex_count)
		h = fnv_u64_le(h, l.path_offset)
		h = fnv_u32_le(h, l.path_count)
	}
	for v in t.vertices {
		h = fnv_u64_le(h, v.id)
		h = fnv_i64_le(h, v.x)
		h = fnv_i64_le(h, v.y)
		h = fnv_u32_le(h, v.layer_index)
		h = fnv_u32_le(h, v.degree)
	}
	for p in t.paths {
		h = fnv_u64_le(h, u64(p.area))
		h = fnv_u64_le(h, u64(p.area >> 64))
		h = fnv_u64_le(h, p.id)
		h = fnv_u64_le(h, p.vertex_offset)
		h = fnv_u64_le(h, p.segment_offset)
		h = fnv_u32_le(h, p.layer_index)
		h = fnv_u32_le(h, p.vertex_count)
		h = fnv_u32_le(h, p.segment_count)
		h = fnv_u8(h, p.kind)
		h = fnv_u8(h, transmute(u8)p.winding)
	}
	for vi in t.path_verts {
		h = fnv_u32_le(h, vi)
	}
	for si in t.path_segs {
		h = fnv_u32_le(h, si)
	}
	return h
}

hash_topo_geom :: proc(t: Topo_Result) -> u64 {
	h := FNV_OFFSET
	#no_bounds_check {
		for l in t.layers {
			h = fnv_u64_le(h, l.vertex_offset)
			h = fnv_u32_le(h, l.vertex_count)
			h = fnv_u64_le(h, l.path_offset)
			h = fnv_u32_le(h, l.path_count)
		}
		for v in t.vertices {
			h = fnv_u64_le(h, v.id)
			h = fnv_i64_le(h, v.x)
			h = fnv_i64_le(h, v.y)
			h = fnv_u32_le(h, v.layer_index)
			h = fnv_u32_le(h, v.degree)
		}
		for p in t.paths {
			h = fnv_u64_le(h, u64(p.area))
			h = fnv_u64_le(h, u64(p.area >> 64))
			h = fnv_u64_le(h, p.id)
			h = fnv_u64_le(h, p.vertex_offset)
			h = fnv_u32_le(h, p.layer_index)
			h = fnv_u32_le(h, p.vertex_count)
			h = fnv_u32_le(h, p.segment_count)
			h = fnv_u8(h, p.kind)
			h = fnv_u8(h, transmute(u8)p.winding)
		}
		for vi in t.path_verts {
			h = fnv_u32_le(h, vi)
		}
	}
	return h
}
