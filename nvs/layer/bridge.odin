package main
import "base:intrinsics"
import "core:mem"

foreign import layer "layer.o"
Layer_Slice :: struct { data: rawptr, count: u64 }
Layer_Result :: struct { count, low, high: u64 }
Layer_Trap :: #type proc "c" (user, problem: rawptr)
foreign layer {
	nvs_layer_remap :: proc "c" (ctx: rawptr, inv, edges, first, second: Layer_Slice, out: ^bool) -> i32 ---
	nvs_layer_ctx_init :: proc "c" (ctx: rawptr, size: uintptr, buffer: rawptr, bytes: uintptr, depth: u32, on_error: Layer_Trap, user: rawptr) -> i32 ---
	nvs_layer_cluster :: proc "c" (ctx: rawptr, points: Layer_Slice, stamp: u64, slots, edges, xs, ys, keys, tmp, bins, ord, inv: Layer_Slice, out: ^Layer_Result) -> i32 ---
}

abort_layer :: proc "c" (user, problem: rawptr) {
	intrinsics.trap()
}
Layer_Context :: struct #align(16) {
	state: [4096]u8,
	arena: [4096]u8,
	bins: [4096]u64,
}
layer_view :: #force_inline proc(data: []$T) -> Layer_Slice {
	return {raw_data(data), u64(len(data))}
}

start_layers :: proc(c: ^Layer_Context) {
	if nvs_layer_ctx_init(&c.state, size_of(c.state), &c.arena, size_of(c.arena), 64, abort_layer, nil) != 0 {
		intrinsics.trap()
	}
}
run_layer :: proc(c: ^Layer_Context, segs: []E2e_Seg32, stamp: u32, ht: []Ht_Slot32, ab: []u64, ux, uy: []i32, pk, pt: []u64, ord, inv: []u32) -> (u64, i32, i32, i32, i32) {
	r: Layer_Result
	status := nvs_layer_cluster(&c.state, layer_view(mem.slice_data_cast([]u64, segs)), u64(stamp),
		layer_view(mem.slice_data_cast([]u64, ht)), layer_view(ab), layer_view(ux), layer_view(uy), layer_view(pk),
		layer_view(pt), layer_view(c.bins[:]), layer_view(ord), layer_view(inv), &r)
	if status != 0 { intrinsics.trap() }
	return r.count, i32(r.low >> 32), i32(r.high >> 32), i32(r.low), i32(r.high)
}
