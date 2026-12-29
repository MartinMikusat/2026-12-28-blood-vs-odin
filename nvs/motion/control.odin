package main

// Same boundaries as the NVS scanner, computed inline by the Odin-only build.
Motion_Ranges :: struct {}
motion_start :: proc(_: ^Motion_Ranges) {}

motion_end :: #force_inline proc(_: ^Motion_Ranges, mp: ^Motion_Plan, i: int) -> int {
	limit := min(len(mp.kind), (i/1024 + 1)*1024)
	end := i + 1
	for end < limit && mp.kind[end] == mp.kind[i] && mp.layer[end] == mp.layer[i] &&
	    transmute(u64)mp.z[end] == transmute(u64)mp.z[i] &&
	    transmute(u64)mp.f[end] == transmute(u64)mp.f[i] {
		end += 1
	}
	return end
}
