package main

import "base:intrinsics"
import "core:mem"

foreign import motion "motion.o"
foreign motion {
	nvs_motion_ctx_init :: proc "c" (ctx: rawptr, size: uintptr, buffer: rawptr, bytes: uintptr, depth: u32, on_error: Layer_Trap, user: rawptr) -> i32 ---
	nvs_motion_runs :: proc "c" (ctx: rawptr, kinds, layers, z, feed, ends: Layer_Slice, count: ^u64) -> i32 ---
}

Motion_Ranges :: struct #align(16) {
	state, arena: [4096]u8,
	ends: [1024]u64,
	base, next, count: int,
}

motion_start :: proc(r: ^Motion_Ranges) {
	if nvs_motion_ctx_init(&r.state, size_of(r.state), &r.arena, size_of(r.arena), 64, abort_layer, nil) != 0 {
		intrinsics.trap()
	}
}

// Read only one small window of the existing motion plan at a time. Splitting
// a run at a window boundary simply sends its first line to the generic path.
motion_end :: proc(r: ^Motion_Ranges, mp: ^Motion_Plan, i: int) -> int {
	if r.next == r.count {
		stop := min(len(mp.kind), i + len(r.ends))
		r.base, r.next = i, 0
		count: u64
		if nvs_motion_runs(&r.state, layer_view(mp.kind[i:stop]), layer_view(mp.layer[i:stop]),
			layer_view(mem.slice_data_cast([]u64, mp.z[i:stop])),
			layer_view(mem.slice_data_cast([]u64, mp.f[i:stop])),
			layer_view(r.ends[:]), &count) != 0 || count == 0 || count > u64(stop-i) {
			intrinsics.trap()
		}
		r.count = int(count)
	}
	word := r.ends[r.next]
	r.next += 1
	window := u64(min(len(mp.kind)-r.base, len(r.ends)))
	if word <= u64(i-r.base) || word > window || (r.next == r.count) != (word == window) {
		intrinsics.trap()
	}
	return r.base + int(word)
}
