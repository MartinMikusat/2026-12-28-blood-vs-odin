package main

import "core:slice"

// Reference fallback layer builder for non-degree-2 layers (exact match to m2_topology.blood).
@(private = "file")
Ref_Occ :: struct {
	x:             i64,
	y:             i64,
	segment_id:    u64,
	segment_index: u32,
	endpoint:      u8,
}

@(private = "file")
Ref_Vert :: struct {
	occ_offset:   u32,
	occ_count:    u32,
	walk_next:    u32,
	walk_segment: u32,
}

@(private = "file")
ref_occ_less :: #force_inline proc(a, b: Ref_Occ) -> bool {
	if a.x != b.x { return a.x < b.x }
	if a.y != b.y { return a.y < b.y }
	if a.segment_id != b.segment_id { return a.segment_id < b.segment_id }
	return a.endpoint < b.endpoint
}

@(private = "file")
ref_cross :: #force_inline proc(ax, ay, bx, by: i64) -> i128 {
	lim :: i64(1_000_000_000)
	if ax >= -lim && ax <= lim && ay >= -lim && ay <= lim &&
	   bx >= -lim && bx <= lim && by >= -lim && by <= lim {
		return i128(ax * by - ay * bx)
	}
	return i128(ax) * i128(by) - i128(ay) * i128(bx)
}

@(private = "file")
ref_build_layer_from_occs :: proc(
	occs: []Ref_Occ, cnt: u64, li_u32: u32, lid, base, v_off, p_off: u64,
	out: ^Topo_Result,
) -> (i32, u64, u64, u64) {
	if cnt == 0 {
		append(&out.layers, Topo_Layer{vertex_offset = v_off, vertex_count = 0, path_offset = p_off, path_count = 0})
		return 0, 0, 0, 0
	}
	slice.sort_by(occs, ref_occ_less)

	local_verts := make([dynamic]Ref_Vert, 0, int(cnt))
	defer delete(local_verts)
	seg_va := make([]u32, int(cnt)); defer delete(seg_va)
	seg_vb := make([]u32, int(cnt)); defer delete(seg_vb)
	visited := make([]u8, int(cnt)); defer delete(visited)

	base_prefix := fnv_u32_le(FNV_OFFSET, 1)
	lid_prefix := fnv_u64_le(base_prefix, lid)

	occ_cnt := cnt * 2
	lv_n: u64 = 0
	nm_total: u64 = 0
	run_start: u64 = 0
	for run_start < occ_cnt {
		head := occs[run_start]
		run_end := run_start + 1
		for run_end < occ_cnt && occs[run_end].x == head.x && occs[run_end].y == head.y {
			run_end += 1
		}
		deg := run_end - run_start
		for ri := run_start; ri < run_end; ri += 1 {
			oc := occs[ri]
			if oc.endpoint == 0 {
				seg_va[oc.segment_index] = u32(lv_n)
			} else {
				seg_vb[oc.segment_index] = u32(lv_n)
			}
		}
		vid := ft_stable_id_child(lid_prefix, 11, lv_n)
		append(&local_verts, Ref_Vert{occ_offset = u32(run_start), occ_count = u32(deg)})
		append(&out.vertices, Topo_Vertex{id = vid, x = head.x, y = head.y, layer_index = li_u32, degree = u32(deg)})
		if deg > 2 { nm_total += 1 }
		lv_n += 1
		run_start = run_end
	}

	open_total: u64 = 0
	degen_total: u64 = 0
	layer_segs_emitted: u64 = 0
	layer_loops: u64 = 0
	layer_chains: u64 = 0
	cursor0: u64 = 0
	cursor1: u64 = 0

	for layer_segs_emitted < cnt {
		start_v: u64 = 0
		found_start := false
		for cursor0 < lv_n {
			lvc0 := local_verts[cursor0]
			if lvc0.occ_count == 1 {
				osi := occs[lvc0.occ_offset].segment_index
				if visited[osi] == 0 {
					start_v = cursor0
					found_start = true
					break
				}
			}
			cursor0 += 1
		}
		if !found_start {
			for cursor1 < lv_n {
				lvc1 := local_verts[cursor1]
				os := u64(lvc1.occ_offset)
				oe := os + u64(lvc1.occ_count)
				has_u := false
				for sc := os; sc < oe; sc += 1 {
					if visited[occs[sc].segment_index] == 0 { has_u = true; break }
				}
				if has_u { start_v = cursor1; found_start = true; break }
				cursor1 += 1
			}
		}
		if !found_start { break }
		cur_v := start_v
		for {
			lv_cur := local_verts[cur_v]
			os := u64(lv_cur.occ_offset)
			oe := os + u64(lv_cur.occ_count)
			best_seg: u64 = 0
			best_nv: u64 = 0
			has_best := false
			for sc := os; sc < oe; sc += 1 {
				oc2 := occs[sc]
				cseg := u64(oc2.segment_index)
				if visited[cseg] != 0 { continue }
				cnv := u64(seg_va[cseg])
				if oc2.endpoint == 0 { cnv = u64(seg_vb[cseg]) }
				if !has_best || cnv < best_nv {
					best_seg = cseg; best_nv = cnv; has_best = true
				}
			}
			if !has_best {
				if cur_v != start_v {
					pv_st := u64(len(out.path_verts))
					ps_st := u64(len(out.path_segs))
					ev := start_v
					for {
						append(&out.path_verts, u32(v_off + ev))
						lk := local_verts[ev]
						if lk.walk_next == 0 { break }
						append(&out.path_segs, u32(base + u64(lk.walk_segment)))
						nxt_ev := u64(lk.walk_next - 1)
						local_verts[ev].walk_next = 0
						local_verts[ev].walk_segment = 0
						ev = nxt_ev
					}
					sc_c := u64(len(out.path_segs)) - ps_st
					layer_segs_emitted += sc_c
					cid := ft_stable_id_child(lid_prefix, 12, layer_chains)
					layer_chains += 1
					open_total += 1
					append(&out.paths, Topo_Path{
						area = 0, id = cid, vertex_offset = pv_st, segment_offset = ps_st,
						layer_index = li_u32, vertex_count = u32(u64(len(out.path_verts)) - pv_st),
						segment_count = u32(sc_c), kind = 2, winding = 0,
					})
				}
				break
			}
			visited[best_seg] = 1
			local_verts[cur_v].walk_next = u32(best_nv + 1)
			local_verts[cur_v].walk_segment = u32(best_seg)
			if local_verts[best_nv].walk_next != 0 {
				pv_st2 := u64(len(out.path_verts))
				ps_st2 := u64(len(out.path_segs))
				ev2 := best_nv
				area: i128 = 0
				fx, fy, px, py: i64
				first_pt := true
				for {
					append(&out.path_verts, u32(v_off + ev2))
					vtx := out.vertices[v_off + ev2]
					if first_pt {
						fx = vtx.x; fy = vtx.y; px = vtx.x; py = vtx.y; first_pt = false
					} else {
						area += ref_cross(px, py, vtx.x, vtx.y)
						px = vtx.x; py = vtx.y
					}
					lk2 := local_verts[ev2]
					if lk2.walk_next == 0 { break }
					append(&out.path_segs, u32(base + u64(lk2.walk_segment)))
					nxt_ev2 := u64(lk2.walk_next - 1)
					local_verts[ev2].walk_next = 0
					local_verts[ev2].walk_segment = 0
					ev2 = nxt_ev2
					if ev2 == best_nv { break }
				}
				pvc := u64(len(out.path_verts)) - pv_st2
				psc := u64(len(out.path_segs)) - ps_st2
				layer_segs_emitted += psc
				wind: i8 = 0
				if pvc >= 3 {
					area += ref_cross(px, py, fx, fy)
					if area < 0 { wind = -1 } else if area > 0 { wind = 1 }
				} else {
					area = 0
				}
				lid_p := ft_stable_id_child(lid_prefix, 7, layer_loops)
				layer_loops += 1
				pkind: u8 = 1
				if wind == 0 { pkind = 3; degen_total += 1 }
				append(&out.paths, Topo_Path{
					area = area, id = lid_p, vertex_offset = pv_st2, segment_offset = ps_st2,
					layer_index = li_u32, vertex_count = u32(pvc), segment_count = u32(psc),
					kind = pkind, winding = wind,
				})
				if best_nv == start_v { break }
			}
			cur_v = best_nv
		}
	}
	append(&out.layers, Topo_Layer{
		vertex_offset = v_off, vertex_count = u32(lv_n),
		path_offset = p_off, path_count = u32(u64(len(out.paths)) - p_off),
	})
	return 0, open_total, degen_total, nm_total
}

m2_ref_layer_from_segs32 :: proc(
	segs: []E2e_Seg32, li_u32: u32, lid, base, v_off, p_off: u64, out: ^Topo_Result,
) -> (i32, u64, u64, u64) {
	cnt := u64(len(segs))
	occs := make([]Ref_Occ, int(cnt * 2)); defer delete(occs)
	for k in 0..<cnt {
		sg := segs[k]
		occs[2 * k]     = Ref_Occ{x = i64(sg.x0), y = i64(sg.y0), segment_id = k + 1, segment_index = u32(k), endpoint = 0}
		occs[2 * k + 1] = Ref_Occ{x = i64(sg.x1), y = i64(sg.y1), segment_id = k + 1, segment_index = u32(k), endpoint = 1}
	}
	return ref_build_layer_from_occs(occs, cnt, li_u32, lid, base, v_off, p_off, out)
}

m2_ref_layer_from_fused :: proc(
	f: Fused_Result, li_u32: u32, lid, base, cnt, v_off, p_off: u64, out: ^Topo_Result,
) -> (i32, u64, u64, u64) {
	occs := make([]Ref_Occ, int(cnt * 2)); defer delete(occs)
	for k in 0..<cnt {
		si := base + k
		sid := f.seg_ids[si]
		occs[2 * k]     = Ref_Occ{x = f.seg_x0[si], y = f.seg_y0[si], segment_id = sid, segment_index = u32(k), endpoint = 0}
		occs[2 * k + 1] = Ref_Occ{x = f.seg_x1[si], y = f.seg_y1[si], segment_id = sid, segment_index = u32(k), endpoint = 1}
	}
	return ref_build_layer_from_occs(occs, cnt, li_u32, lid, base, v_off, p_off, out)
}
