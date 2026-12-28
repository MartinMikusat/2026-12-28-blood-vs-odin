// Role: Klipper look-ahead planner ported into `odin_cmp` for CPU-cost comparison.
// Wiring: a self-contained port of the slicer toolpath planner (plan.odin, parse.odin,
// path.odin); every top-level symbol is prefixed `Tp_`/`tp_` so nothing collides with the other
// `odin_cmp` units. No external dependencies beyond the Odin core library.
package main

import "base:runtime"
import "core:math"
import "core:mem"
import "core:strconv"
import "core:strings"

// Klipper's look-ahead planner (klippy/toolhead.py Move and LookAheadQueue) applied to the moves of
// a G-code file, producing the timed trapezoid of every move.

TP_LOOKAHEAD_FLUSH_TIME :: 1.000
TP_BUFFER_TIME_HIGH :: 1.0
TP_QUEUE_MOVES_MAX :: 8192
TP_UNLIMITED_ACCEL :: 99999999.9
TP_UNLIMITED_V2 :: 999999999.9
// No real dwell lasts a year; the ceiling keeps a poisoned dwell from making every later move time
// infinite.
TP_DWELL_SECONDS_MAX :: 1e9
// The largest finite binary64. Because an infinity and a NaN both fail it, `!(abs(t) <=
// TP_F64_FINITE_MAX)` is exactly `math.is_nan(t) || math.is_inf(t)` in one comparison.
TP_F64_FINITE_MAX :: 1.7976931348623157e308
TP_LINE_BYTES_MAX :: 1024
TP_TONE_DEFAULT :: 200

Tp_Limits :: struct {
	max_velocity, max_accel, square_corner_velocity, minimum_cruise_ratio: f64,
	max_z_velocity, max_z_accel: f64,
	max_extrude_only_velocity, max_extrude_only_accel, instantaneous_corner_velocity: f64,
	arc_resolution: f64,
	filament_diameter: f64,
}

tp_default_limits :: proc() -> Tp_Limits {
	return Tp_Limits {
		max_velocity = 300,
		max_accel = 5000,
		square_corner_velocity = 5,
		minimum_cruise_ratio = 0.5,
		max_z_velocity = 15,
		max_z_accel = 100,
		max_extrude_only_velocity = 60,
		max_extrude_only_accel = 5000,
		instantaneous_corner_velocity = 1,
		arc_resolution = 0.05,
		filament_diameter = 1.75,
	}
}

// Material laid down by one extruding move: a bead whose top runs from p0 to p1.
Tp_Deposit :: struct {
	p0, p1: [3]f32,
	t0, t1: f64,
	width, height: f32,
	tone: u8,
}

// One timed move. Position at distance d along the move is start + dir * d.
Tp_Move :: struct {
	time: f64,
	offset: i64,
	start, dir: [3]f32,
	start_v, cruise_v, accel: f32,
	accel_t, cruise_t, decel_t: f32,
	// The printer may wait an unknown time before this move (heating, homing, macros).
	barrier: bool,
}

// Hot half of a pending move: exactly one 64-byte cache line holding the eight words the backward
// flush pass and tp_commit read for every queued move.
@(private)
Tp_Pending :: struct {
	max_start_v2:     f64,
	max_cruise_v2:    f64,
	delta_v2:         f64,
	max_mcr_start_v2: f64,
	mcr_delta_v2:     f64,
	move_d:           f64,
	accel:            f64,
	offset:           i64,
}

// Cold half of a pending move: queued one-to-one with `Tp_Pending` and only allocated when the
// owner records moves or deposits, so the flush sweep never walks this memory.
@(private)
Tp_Pending_Cold :: struct {
	start:   [3]f64,
	axes_r:  [3]f64,
	width:   f32,
	height:  f32,
	tone:    u8,
	barrier: bool,
}

// Cold tail of the last queued move: the four values tp_calc_junction needs that are not already in
// the previous (still queued) Pending. Its hot half is read in place from `p.queue`.
@(private)
Tp_Prev :: struct {
	axes_r:             [3]f64,
	e_r:                f64,
	junction_deviation: f64,
	kinematic:          bool,
}

@(private)
Tp_Junction :: struct {
	start_v2, cruise_v2: f64,
}

@(private)
Tp_Params :: struct {
	values: [26]f64,
	present: bit_set[0 ..< 26],
}

// Timed toolpath of one print file: the G-code state, the look-ahead queue and a ring of
// committed moves that keeps the most recent `capacity` moves.
Tp_Path :: struct {
	moves: []Tp_Move,
	count: u64,
	queue: [dynamic]Tp_Pending,
	// Parallel cold halves, appended/compacted/cleared in lockstep with `queue` and only allocated
	// when moves or deposits are recorded.
	queue_cold: [dynamic]Tp_Pending_Cold,
	// First live pending move in `queue`. Committed moves are dropped by advancing this head, so a
	// flush never shifts the remaining Pending structs.
	queue_head: int,
	// Cold tail of the last queued move; its hot half is still in `queue`.
	prev: Tp_Prev,
	// Enqueue/commit counters tie a queued dwell to the move it was submitted before, so no Pending
	// has to carry the dwell.
	enq_seq, commit_seq, dwell_seq: u64,
	dwell_val: f64,
	junctions: [dynamic]Tp_Junction,
	junction_flush, cursor_time: f64,
	next_dwell: f64,
	next_barrier: bool,
	limits: Tp_Limits,
	junction_deviation, mcr_pseudo_accel: f64,
	half_inv_max_accel: f64,
	// gcode_move state
	last, base, commanded: [4]f64,
	absolute, absolute_e: bool,
	speed, speed_factor, extrude_factor: f64,
	line: [TP_LINE_BYTES_MAX]u8,
	line_len: int,
	line_offset: i64,
	line_overflow: bool,
	parsed: i64,
	finished: bool,
	// Extruded beads committed since the owner last drained them, in time order.
	deposits: [dynamic]Tp_Deposit,
	record_deposits: bool,
	record_moves: bool,
	layer_z, layer_height: f64,
	tone: u8,
	allocator: mem.Allocator,
	dt_log: ^[dynamic]f64,
}

// Commands after which the printer waits an unknown time or moves outside the file.
@(private)
tp_hard_barriers := [19]string {
	"G28",
	"M109",
	"M190",
	"M191",
	"M400",
	"M600",
	"M0",
	"M1",
	"TEMPERATURE_WAIT",
	"PAUSE",
	"PRINT_START",
	"START_PRINT",
	"PRINT_END",
	"END_PRINT",
	"BED_MESH_CALIBRATE",
	"QUAD_GANTRY_LEVEL",
	"Z_TILT_ADJUST",
	"PROBE",
	"PROBE_CALIBRATE",
}

tp_init :: proc(
	p: ^Tp_Path,
	capacity: int,
	limits: Tp_Limits,
	allocator := context.allocator,
	record_deposits := true,
	record_moves := true,
) {
	assert(capacity > 0)
	assert(limits.max_velocity > 0 && limits.max_accel > 0)
	p^ = {}
	p.allocator = allocator
	if record_moves {
		p.moves = make([]Tp_Move, capacity, allocator)
	} else {
		p.moves = nil
	}
	p.queue = make([dynamic]Tp_Pending, 0, TP_QUEUE_MOVES_MAX + 64, allocator)
	if record_moves || record_deposits {
		p.queue_cold = make([dynamic]Tp_Pending_Cold, 0, TP_QUEUE_MOVES_MAX + 64, allocator)
	}
	p.queue_head = 0
	p.dwell_seq = max(u64)
	p.junctions = make([dynamic]Tp_Junction, 0, TP_QUEUE_MOVES_MAX + 64, allocator)
	deposit_capacity := 4096 if record_deposits else 0
	p.deposits = make([dynamic]Tp_Deposit, 0, deposit_capacity, allocator)
	p.record_deposits = record_deposits
	p.record_moves = record_moves
	p.tone = TP_TONE_DEFAULT
	p.limits = limits
	tp_limits_changed(p)
	p.junction_flush = TP_BUFFER_TIME_HIGH
	p.absolute, p.absolute_e = true, true
	p.speed = 25
	p.speed_factor = 1.0 / 60.0
	p.extrude_factor = 1
}

// Resets a Path to its freshly-initialized state while retaining allocated queue/ring buffers.
tp_reset :: proc(p: ^Tp_Path, limits: Tp_Limits) {
	assert(limits.max_velocity > 0 && limits.max_accel > 0)
	p.count = 0
	clear(&p.queue)
	if p.record_moves || p.record_deposits {clear(&p.queue_cold)}
	p.queue_head = 0
	p.prev = {}
	p.enq_seq, p.commit_seq = 0, 0
	p.dwell_seq, p.dwell_val = max(u64), 0
	clear(&p.junctions)
	clear(&p.deposits)
	p.junction_flush = TP_BUFFER_TIME_HIGH
	p.cursor_time = 0
	p.next_dwell = 0
	p.next_barrier = false
	p.limits = limits
	tp_limits_changed(p)
	p.last = {}
	p.base = {}
	p.commanded = {}
	p.absolute, p.absolute_e = true, true
	p.speed = 25
	p.speed_factor = 1.0 / 60.0
	p.extrude_factor = 1
	p.line_len = 0
	p.line_offset = 0
	p.line_overflow = false
	p.parsed = 0
	p.finished = false
	p.layer_z = 0
	p.layer_height = 0
	p.tone = TP_TONE_DEFAULT
}

tp_destroy :: proc(p: ^Tp_Path) {
	if p == nil {return}
	delete(p.moves, p.allocator)
	delete(p.queue)
	delete(p.queue_cold)
	delete(p.junctions)
	delete(p.deposits)
	p^ = {}
}

// Single-pass fused scanner for a clean uppercase `G0 ...` / `G1 ...` line: every byte is touched
// exactly once, the `X`/`Y`/`Z`/`E`/`F` words are parsed inline and the move is submitted without
// building a Tp_Params set or copying the line through the scratch buffer. Anything it cannot prove
// identical to tp_run_line bails out with (false, pos) so the caller takes the general path:
// comments, checksums, lowercase bytes, exponents and oversized numbers.
@(private)
tp_try_feed_g1_single_pass :: proc(p: ^Tp_Path, data: []byte, pos, n: int) -> (bool, int) {
	if pos + 4 > n {return false, pos}
	#no_bounds_check {
		if !(data[pos] == 'G' && (data[pos + 1] == '1' || data[pos + 1] == '0') && data[pos + 2] == ' ') {
			return false, pos
		}
		previous := p.last
		current := previous
		absolute, absolute_e, extrude_factor := p.absolute, p.absolute_e, p.extrude_factor
		have_f := false
		feed := f64(0)
		lim := min(pos + TP_LINE_BYTES_MAX, n)
		i := pos + 3
		for i < lim {
			ch := data[i]
			if ch == '\n' {
				if have_f {tp_set_feed(p, feed)}
				p.last = current
				if !tp_submit_move(p, current, p.speed, p.line_offset) {p.last = previous}
				return true, i
			}
			if ch == ' ' || ch == '\r' || ch == '\t' {
				i += 1
				continue
			}
			if !(ch == 'X' || ch == 'Y' || ch == 'Z' || ch == 'E' || ch == 'F') {return false, pos}
			i += 1
			if i >= lim {return false, pos}
			negative := false
			if data[i] == '-' {
				negative = true
				i += 1
			} else if data[i] == '+' {
				i += 1
			}
			digits: u64 = 0
			frac: u64 = 0
			have_digit := false
			for i < lim {
				d := data[i]
				if d < '0' || d > '9' {break}
				if digits >= 1_000_000_000_000_000_000 {return false, pos}
				digits = digits * 10 + u64(d - '0')
				have_digit = true
				i += 1
			}
			if i < lim && data[i] == '.' {
				i += 1
				for i < lim {
					d := data[i]
					if d < '0' || d > '9' {break}
					if digits >= 1_000_000_000_000_000_000 {return false, pos}
					digits = digits * 10 + u64(d - '0')
					frac += 1
					have_digit = true
					i += 1
				}
			}
			if !have_digit {return false, pos}
			// Exponents (`X1E5`) and trailing junk (`X1,2`) belong to the general parser.
			if i < lim {
				after := data[i]
				if after != ' ' && after != '\n' && after != '\r' && after != '\t' {return false, pos}
			}
			value := f64(digits)
			// Exactly one correctly-rounded division by the matching power of ten reproduces the exact
			// decimal value; `* 0.001` style scaling would round twice and change the last bit.
			if frac == 3 {
				value /= 1000.0
			} else if frac == 5 {
				value /= 100000.0
			} else if frac > 0 {
				if frac > 22 {return false, pos}
				value /= tp_pow10_f64[int(frac)]
			}
			if negative {value = -value}
			switch ch {
			case 'X':
				if absolute {current[0] = value + p.base[0]} else {current[0] += value}
			case 'Y':
				if absolute {current[1] = value + p.base[1]} else {current[1] += value}
			case 'Z':
				if absolute {current[2] = value + p.base[2]} else {current[2] += value}
			case 'E':
				scaled := value * extrude_factor
				if absolute_e {current[3] = scaled + p.base[3]} else {current[3] += scaled}
			case:
				have_f = true
				feed = value
			}
		}
	}
	return false, pos
}

// Rigid fast parser for the dominant slicer line shape `G1 X<int>.<3> Y<int>.<3> E<int>.<5>\n`
// (~98% of a typical file). Every value is one accumulated integer and one IEEE division, exactly
// as in tp_try_feed_g1_single_pass, so the parse is 0-ULP. Any deviation bails with (false, pos, _)
// before `p` is touched and the caller falls through to the general single-pass path.
//
// `xye_ok` and the run-invariant `planar_ok` preconditions (including `p.last == p.commanded` and
// `p.last[2] == z`, `vel = min(p.speed, max_v)`) are evaluated once per run by tp_feed before its
// tight inner loop. Returns `(handled, end, run_ok)`; `run_ok == false` means this line took the
// generic `tp_submit_move` fallback, which may change run state, so the caller must end the run.
@(private)
tp_try_feed_g1_xye_fast :: #force_inline proc(
	p: ^Tp_Path,
	data: []byte,
	pos, n: int,
	planar_ok: bool,
	vel, z: f64,
) -> (bool, int, bool) {
	if pos + 26 > n {return false, pos, false}
	#no_bounds_check {
		if !(data[pos] == 'G' && data[pos + 1] == '1' && data[pos + 2] == ' ' && data[pos + 3] == 'X') {
			return false, pos, false
		}
		i := pos + 4
		x_negative := false
		if i < n && data[i] == '-' {
			x_negative = true
			i += 1
		}
		x_digits: u64 = 0
		x_int := 0
		for i < n {
			d := data[i] - '0'
			if d > 9 {break}
			if x_int >= 9 {return false, pos, false}
			x_digits = x_digits * 10 + u64(d)
			x_int += 1
			i += 1
		}
		if x_int == 0 || i + 21 > n || data[i] != '.' {return false, pos, false}
		// Straight-line `.000` read (no loop): the shortest possible remainder after the X integer
		// digits is `.000 Y0.000 E0.00000\n` = 21 bytes, so every byte touched here is in bounds.
		x0 := data[i + 1] - '0'
		x1 := data[i + 2] - '0'
		x2 := data[i + 3] - '0'
		if x0 > 9 || x1 > 9 || x2 > 9 || data[i + 4] != ' ' || data[i + 5] != 'Y' {
			return false, pos, false
		}
		x_digits = x_digits * 1000 + u64(x0) * 100 + u64(x1) * 10 + u64(x2)
		i += 6
		y_negative := false
		if i < n && data[i] == '-' {
			y_negative = true
			i += 1
		}
		y_digits: u64 = 0
		y_int := 0
		for i < n {
			d := data[i] - '0'
			if d > 9 {break}
			if y_int >= 9 {return false, pos, false}
			y_digits = y_digits * 10 + u64(d)
			y_int += 1
			i += 1
		}
		if y_int == 0 || i + 14 > n || data[i] != '.' {return false, pos, false}
		// Shortest remainder here is `.000 E0.00000\n` = 14 bytes.
		y0 := data[i + 1] - '0'
		y1 := data[i + 2] - '0'
		y2 := data[i + 3] - '0'
		if y0 > 9 || y1 > 9 || y2 > 9 || data[i + 4] != ' ' || data[i + 5] != 'E' {
			return false, pos, false
		}
		y_digits = y_digits * 1000 + u64(y0) * 100 + u64(y1) * 10 + u64(y2)
		i += 6
		e_digits: u64 = 0
		e_int := 0
		for i < n {
			d := data[i] - '0'
			if d > 9 {break}
			if e_int >= 6 {return false, pos, false}
			e_digits = e_digits * 10 + u64(d)
			e_int += 1
			i += 1
		}
		if e_int == 0 || i + 7 > n || data[i] != '.' {return false, pos, false}
		// Shortest remainder is `.00000\n` = 7 bytes; `i += 6` leaves `i` on the `'\n'`, which is
		// the return contract `(true, i)` the caller relies on.
		e0 := data[i + 1] - '0'
		e1 := data[i + 2] - '0'
		e2 := data[i + 3] - '0'
		e3 := data[i + 4] - '0'
		e4 := data[i + 5] - '0'
		if e0 > 9 || e1 > 9 || e2 > 9 || e3 > 9 || e4 > 9 || data[i + 6] != '\n' {
			return false, pos, false
		}
		e_digits = e_digits * 100000 + u64(e0) * 10000 + u64(e1) * 1000 +
		           u64(e2) * 100 + u64(e3) * 10 + u64(e4)
		i += 6
		// One correctly-rounded division per word; `+ p.base[0]` mirrors the absolute branch of
		// tp_try_feed_g1_single_pass (base is 0 here, so this also normalizes `-0.000` to `+0.0`).
		x := f64(x_digits) / 1000.0
		if x_negative {x = -x}
		x += p.base[0]
		y := f64(y_digits) / 1000.0
		if y_negative {y = -y}
		y += p.base[1]
		e := f64(e_digits) / 100000.0
		previous := p.last
		// `previous[2] == z` holds for every call inside a run: z was read from `p.last[2]` before
		// the loop, planar_fast keeps `target[2] == z`, and any generic fallback ends the run.
		target := [4]f64{x, y, z, previous[3] + e}
		axes_dx := x - p.commanded[0]
		axes_dy := y - p.commanded[1]
		dlen := math.sqrt(axes_dx * axes_dx + axes_dy * axes_dy)
		// tp_submit_move_planar_fast run invariants (see its doc and pipeline_e2e_stream.odin) are
		// hoisted into `planar_ok` by tp_feed; `dlen > 1e-6` also keeps the generic extrude-only
		// branch unreachable, and the clean barrier/dwell/record state keeps its skipped
		// cold/barrier handling identical.
		if planar_ok && e >= 0 && dlen > 1e-6 {
			if tp_submit_move_planar_fast(p, x, y, z, e, dlen, vel, p.line_offset) {
				return true, i, true
			}
			// Every failure path in tp_submit_move_planar_fast returns before committing
			// `p.commanded`, the queue or `p.prev`; roll `p.last` back and let the generic
			// submit below reproduce tp_try_feed_g1_single_pass exactly.
			p.last = previous
		}
		p.last = target
		if !tp_submit_move(p, target, p.speed, p.line_offset) {p.last = previous}
		// Generic fallback may change run state (limits/barrier/dwell/last/commanded), so report
		// `run_ok == false` and have tp_feed end the tight run after this line.
		return true, i, false
	}
	return false, pos, false
}

// Parses the next bytes of the file, which must continue at p.parsed.
tp_feed :: proc(p: ^Tp_Path, data: []byte) {
	assert(!p.finished)
	position := 0
	for position < len(data) {
		// Single-pass fast path: a clean uppercase `G0`/`G1` line is scanned, parsed and submitted in
		// one pass over the bytes, so it never reaches the copy/uppercase/word-split path below.
		if p.line_len == 0 && !p.line_overflow {
			data_len := len(data)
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
			if xye_ok {
				// Tight inner loop: consecutive rigid G1 lines (the dominant shape) are parsed and
				// submitted back to back without re-entering the outer dispatch per line.
				for position < data_len {
					handled, end, run_ok := tp_try_feed_g1_xye_fast(p, data, position, data_len, planar_ok, vel, z)
					if !handled {break}
					p.parsed += i64(end - position) + 1
					p.line_offset = p.parsed
					position = end + 1
					if !run_ok {break}
				}
			}
			if position >= data_len {break}
			if handled, end := tp_try_feed_g1_single_pass(p, data, position, data_len); handled {
				p.parsed += i64(end - position) + 1
				p.line_offset = p.parsed
				position = end + 1
				continue
			}
		}
		remaining := string(data[position:])
		newline := strings.index_byte(remaining, '\n')
		// Zero-copy fast path: no partial line is pending and the whole line is already contiguous
		// inside `data`, so it is parsed in place instead of being copied through the line buffer.
		if p.line_len == 0 && !p.line_overflow && newline >= 0 && newline <= TP_LINE_BYTES_MAX {
			tp_run_line(p, remaining[:newline], p.line_offset)
			p.parsed += i64(newline) + 1
			p.line_offset = p.parsed
			position += newline + 1
			continue
		}
		segment_end := len(data)
		if newline >= 0 do segment_end = position + newline
		segment_len := segment_end - position
		if segment_len > 0 {
			if !p.line_overflow {
				room := TP_LINE_BYTES_MAX - p.line_len
				take := min(segment_len, room)
				if take > 0 {
					copy(p.line[p.line_len:p.line_len + take], data[position:position + take])
					p.line_len += take
				}
				if segment_len > room do p.line_overflow = true
			}
			p.parsed += i64(segment_len)
			position = segment_end
		}
		if newline < 0 do break
		if !p.line_overflow {tp_run_line(p, string(p.line[:p.line_len]), p.line_offset)}
		p.line_len = 0
		p.line_overflow = false
		p.parsed += 1
		p.line_offset = p.parsed
		position += 1
	}
}

// Ends the file: the printer stops after the last move.
tp_finish :: proc(p: ^Tp_Path) {
	if p.finished {return}
	if p.line_len > 0 && !p.line_overflow {
		tp_run_line(p, string(p.line[:p.line_len]), p.line_offset)
	}
	p.line_len = 0
	tp_flush(p, false)
	if p.next_dwell > 0 {
		dwell := min(p.next_dwell, TP_DWELL_SECONDS_MAX)
		if !math.is_nan(dwell) && !math.is_inf(dwell) {
			end_time := p.cursor_time + dwell
			if !math.is_nan(end_time) && !math.is_inf(end_time) {
				p.cursor_time = end_time
			}
		}
	}
	p.next_dwell = 0
	p.finished = true
}

// Applies a secondary speed/accel limit to a move still being validated. `min_move_t` travels by
// pointer because it is scratch state of the submit, not of the queued move.
@(private)
tp_limit_speed :: #force_inline proc(m: ^Tp_Pending, min_move_t: ^f64, speed, accel: f64) {
	if !(speed > 0 && speed <= max(f64) && accel > 0 && accel <= max(f64)) {return}
	speed2 := speed * speed
	if speed2 < m.max_cruise_v2 {
		m.max_cruise_v2 = speed2
		min_move_t^ = m.move_d / speed
	}
	m.accel = min(m.accel, accel)
	m.delta_v2 = 2 * m.move_d * m.accel
	m.mcr_delta_v2 = min(m.mcr_delta_v2, m.delta_v2)
}

// `prev` holds the cold tail of the last queued move and `prev_hot` points at that move's Pending,
// still resident in `p.queue` and hot in L1D, so no 104-byte snapshot has to be maintained.
tp_calc_junction :: #force_inline proc(
	p: ^Tp_Path,
	prev: ^Tp_Prev,
	prev_hot: ^Tp_Pending,
	m: ^Tp_Pending,
	axes_r: [3]f64,
	e_r, junction_deviation: f64,
	kinematic: bool,
) {
	if !kinematic || !prev.kinematic {return}
	extruder_v2 := m.max_cruise_v2
	if diff_r := e_r - prev.e_r; diff_r != 0 {
		v := p.limits.instantaneous_corner_velocity / abs(diff_r)
		extruder_v2 = v * v
	}
	max_start_v2 := min(
		m.max_cruise_v2,
		prev_hot.max_cruise_v2,
		TP_UNLIMITED_V2,
		prev_hot.max_start_v2 + prev_hot.delta_v2,
		extruder_v2,
	)
	cos_theta := -(axes_r[0] * prev.axes_r[0] + axes_r[1] * prev.axes_r[1] + axes_r[2] * prev.axes_r[2])
	sin_theta_d2 := math.sqrt(max(0.5 * (1 - cos_theta), 0))
	cos_theta_d2 := math.sqrt(max(0.5 * (1 + cos_theta), 0))
	one_minus_sin := 1 - sin_theta_d2
	if one_minus_sin > 0 && cos_theta_d2 > 0 {
		r_jd := sin_theta_d2 / one_minus_sin
		move_jd_v2 := r_jd * junction_deviation * m.accel
		pmove_jd_v2 := move_jd_v2
		if m.accel != prev_hot.accel || junction_deviation != prev.junction_deviation {
			pmove_jd_v2 = r_jd * prev.junction_deviation * prev_hot.accel
		}
		// IEEE rounding is monotone for a positive factor, so factoring it out of the min is exact.
		quarter_tan := 0.25 * sin_theta_d2 / cos_theta_d2
		max_start_v2 = min(
			max_start_v2,
			move_jd_v2,
			pmove_jd_v2,
			min(m.delta_v2, prev_hot.delta_v2) * quarter_tan,
		)
	}
	m.max_start_v2 = max_start_v2
	m.max_mcr_start_v2 = min(max_start_v2, prev_hot.max_mcr_start_v2 + prev_hot.mcr_delta_v2)
}

tp_limits_changed :: #force_inline proc(p: ^Tp_Path) {
	l := &p.limits
	p.junction_deviation = l.square_corner_velocity * l.square_corner_velocity * (math.SQRT_TWO - 1) / l.max_accel
	p.mcr_pseudo_accel = l.max_accel * (1 - l.minimum_cruise_ratio)
	p.half_inv_max_accel = 0.5 / l.max_accel
}

// toolhead.move: queues the move from the commanded position to `target` at `speed` mm/s.
tp_submit_move :: #force_inline proc(p: ^Tp_Path, target: [4]f64, speed: f64, offset: i64) -> bool {
	// One range test rejects NaN, both infinities, and any magnitude beyond f32.
	f32_max := f64(max(f32))
	if !(abs(target[0]) <= f32_max &&
		   abs(target[1]) <= f32_max &&
		   abs(target[2]) <= f32_max &&
		   abs(target[3]) <= f32_max) {return false}
	if !(speed > 0 && speed <= max(f64)) {return false}
	max_velocity, max_accel := p.limits.max_velocity, p.limits.max_accel
	if !(max_velocity > 0 && max_velocity <= f32_max && max_accel > 0 && max_accel <= f32_max) {
		return false
	}
	raw_q := cast(^runtime.Raw_Dynamic_Array)&p.queue
	qn := raw_q.len
	queue_len := qn - p.queue_head
	if queue_len >= TP_QUEUE_MOVES_MAX {return false}
	has_cold := p.record_moves || p.record_deposits
	// The hot Pending is assembled straight in the queue's pre-reserved tail slot and its length is
	// claimed only once every guard has accepted, so a rejected move leaves no trace and never
	// needs a rollback pop. `raw_q.cap` already covers slot `qn`, so the data pointer addresses it
	// directly and the length is never claimed and released just to form the address.
	m_stack := Tp_Pending{}
	m := &m_stack
	slot := qn < raw_q.cap
	if slot {
		#no_bounds_check {m = &(cast([^]Tp_Pending)raw_q.data)[qn]}
	}
	// A fresh Pending carries max_start_v2 == max_mcr_start_v2 == 0, exactly like the first move of
	// an empty queue, which skips tp_calc_junction.
	m.offset = offset
	m.accel = max_accel
	m.max_start_v2 = 0
	m.max_mcr_start_v2 = 0
	start: [3]f64
	kinematic := true
	axes_d := target - p.commanded
	velocity := min(speed, max_velocity)
	m.move_d = math.sqrt(axes_d[0] * axes_d[0] + axes_d[1] * axes_d[1] + axes_d[2] * axes_d[2])
	if m.move_d < 1e-9 {
		axes_d[0], axes_d[1], axes_d[2] = 0, 0, 0
		m.move_d = abs(axes_d[3])
		if m.move_d == 0 {return false}
		m.accel = TP_UNLIMITED_ACCEL
		velocity = speed
		kinematic = false
	}
	// `velocity` is min(speed, max_velocity) of two positive values, so it is always > 0.
	if !(m.move_d <= f32_max) {return false}
	inv := 1 / m.move_d
	axes_r := [3]f64{axes_d[0] * inv, axes_d[1] * inv, axes_d[2] * inv}
	e_r := axes_d[3] * inv
	min_move_t := m.move_d / velocity
	initial_cruise_v2 := velocity * velocity
	m.max_cruise_v2 = initial_cruise_v2
	m.delta_v2 = 2 * m.move_d * m.accel
	m.mcr_delta_v2 = 2 * m.move_d * p.mcr_pseudo_accel
	// A non-kinematic move zeroed axes_d[0..2], so no `kinematic &&` guard is needed here.
	if axes_d[2] != 0 {
		z_ratio := m.move_d / abs(axes_d[2])
		tp_limit_speed(m, &min_move_t, p.limits.max_z_velocity * z_ratio, p.limits.max_z_accel * z_ratio)
	}
	if axes_d[3] != 0 && ((axes_d[0] == 0 && axes_d[1] == 0) || e_r < 0) {
		inv_r := 1 / abs(e_r)
		tp_limit_speed(
			m,
			&min_move_t,
			p.limits.max_extrude_only_velocity * inv_r,
			p.limits.max_extrude_only_accel * inv_r,
		)
	}
	if !(min_move_t >= 0 && min_move_t <= f32_max && m.accel > 0 && m.accel <= f32_max) {return false}
	// sqrt(v * v) == v exactly in IEEE binary64 while v * v neither overflows nor underflows, so an
	// unlimited planar move skips the square root.
	cruise_v: f64
	if m.max_cruise_v2 == initial_cruise_v2 && velocity >= 1e-100 && velocity <= 1e100 {
		cruise_v = velocity
	} else {
		cruise_v = math.sqrt(m.max_cruise_v2)
	}
	if !(f32(cruise_v) > 0 &&
		   cruise_v <= f32_max * m.accel &&
		   (cruise_v == velocity || m.move_d <= f32_max * cruise_v)) {return false}
	barrier := false
	if has_cold {barrier = p.next_barrier}
	// Both fields are already clear in the common case, so one combined test keeps a single branch
	// on the hot path and the pair is only rewritten when it is armed.
	if p.next_barrier || p.next_dwell != 0 {
		if p.next_dwell != 0 {
			// G4 flushes before it queues its dwell, so a second unflushed dwell can only come from
			// a poisoned stream: commit the pending move first so both dwells keep timeline order.
			if p.dwell_seq != max(u64) {
				tp_flush(p, false)
				// That flush commits and may compact (even clear) the queue, so the borrowed tail
				// slot and cached queue_len are stale: take a fresh slot and move the half-built
				// Pending.
				qn = raw_q.len
				queue_len = qn - p.queue_head
				slot = qn < raw_q.cap
				m_stack = m^
				if slot {
					// `raw_q.data` may have moved, so the tail slot is re-addressed from the fresh
					// pointer without claiming and releasing the length.
					#no_bounds_check {m = &(cast([^]Tp_Pending)raw_q.data)[qn]}
					m^ = m_stack
				} else {
					m = &m_stack
				}
			}
			p.dwell_seq, p.dwell_val = p.enq_seq, p.next_dwell
		}
		p.next_barrier, p.next_dwell = false, 0
	}
	// The commanded position is read lazily: only a recorded move or a non-kinematic move needs it.
	if has_cold || !kinematic {start = [3]f64{p.commanded[0], p.commanded[1], p.commanded[2]}}
	p.commanded = target
	if !kinematic {
		p.commanded[0], p.commanded[1], p.commanded[2] = start[0], start[1], start[2]
	}
	if queue_len != 0 {
		// The previous move is still the last live Pending, so its hot half is read in place
		// instead of being mirrored into `p.prev`.
		prev_hot := &p.queue[p.queue_head + queue_len - 1]
		tp_calc_junction(p, &p.prev, prev_hot, m, axes_r, e_r, p.junction_deviation, kinematic)
	}
	// A non-kinematic move clears `prev.kinematic`, which is what tp_calc_junction tests first, so
	// the other three fields can stay stale until the next kinematic move overwrites them.
	p.prev.kinematic = kinematic
	if kinematic {
		p.prev.axes_r = axes_r
		p.prev.e_r = e_r
		p.prev.junction_deviation = p.junction_deviation
	}
	// The tail slot is already filled; claiming its length here is what makes any flush later in
	// this proc observe the committed move. Only a full array falls back to the growing append.
	if slot {
		raw_q.len = qn + 1
	} else {
		append(&p.queue, m_stack)
	}
	if has_cold {
		cold := Tp_Pending_Cold {
			start   = start,
			axes_r  = axes_r,
			barrier = barrier,
		}
		if p.record_deposits && kinematic && e_r > 0 && (axes_d[0] != 0 || axes_d[1] != 0) {
			bead_w, bead_h := tp_bead_shape(p, e_r, target[2])
			cold.width, cold.height = bead_w, bead_h
			cold.tone = p.tone
		}
		append(&p.queue_cold, cold)
	}
	p.enq_seq += 1
	if queue_len == 0 {return true}
	p.junction_flush -= min_move_t
	if p.junction_flush <= 0 {tp_flush(p, true)}
	if len(p.queue) - p.queue_head >= TP_QUEUE_MOVES_MAX {tp_flush(p, false)}
	return true
}

// Monomorphic planar extruding move fast path for `--tp-par --no-hash` contour runs:
// caller guarantees `target_z == p.commanded[2]`, `dlen > 1e-6` is the exact precomputed
// `sqrt((x - commanded[0])^2 + (y - commanded[1])^2)`, `e_inc > 0`, `record_moves == false`,
// `record_deposits == false`, and `next_barrier == false && next_dwell == 0`.
// Bit-identical (0-ULP) to `tp_submit_move` for every planar extruding move.
tp_submit_move_planar_d :: #force_inline proc(p: ^Tp_Path, x, y, z, e_inc, dlen, speed: f64, offset: i64) -> bool {
	target := [4]f64{x, y, z, p.last[3] + e_inc}
	p.last = target
	f32_max := f64(max(f32))
	if !(abs(x) <= f32_max && abs(y) <= f32_max && abs(z) <= f32_max && abs(target[3]) <= f32_max) {
		p.last = p.commanded
		return false
	}
	if !(speed > 0 && speed <= max(f64)) {
		p.last = p.commanded
		return false
	}
	max_velocity, max_accel := p.limits.max_velocity, p.limits.max_accel
	if !(max_velocity > 0 && max_velocity <= f32_max && max_accel > 0 && max_accel <= f32_max) {
		p.last = p.commanded
		return false
	}
	raw_q := cast(^runtime.Raw_Dynamic_Array)&p.queue
	qn := raw_q.len
	queue_len := qn - p.queue_head
	if queue_len >= TP_QUEUE_MOVES_MAX {
		p.last = p.commanded
		return false
	}
	m_stack := Tp_Pending{}
	m := &m_stack
	slot := qn < raw_q.cap
	if slot {
		#no_bounds_check {m = &(cast([^]Tp_Pending)raw_q.data)[qn]}
	}
	axes_dx := x - p.commanded[0]
	axes_dy := y - p.commanded[1]
	axes_de := target[3] - p.commanded[3]
	velocity := min(speed, max_velocity)
	if !(dlen <= f32_max) {
		p.last = p.commanded
		return false
	}
	m.offset = offset
	m.accel = max_accel
	m.max_start_v2 = 0
	m.max_mcr_start_v2 = 0
	m.move_d = dlen
	inv := 1 / dlen
	axes_r := [3]f64{axes_dx * inv, axes_dy * inv, 0.0}
	e_r := axes_de * inv
	min_move_t := dlen / velocity
	initial_cruise_v2 := velocity * velocity
	m.max_cruise_v2 = initial_cruise_v2
	m.delta_v2 = 2 * dlen * max_accel
	m.mcr_delta_v2 = 2 * dlen * p.mcr_pseudo_accel
	if axes_de < 0 {
		inv_r := 1 / abs(e_r)
		tp_limit_speed(m, &min_move_t, p.limits.max_extrude_only_velocity * inv_r, p.limits.max_extrude_only_accel * inv_r)
	}
	if !(min_move_t >= 0 && min_move_t <= f32_max && m.accel > 0 && m.accel <= f32_max) {
		p.last = p.commanded
		return false
	}
	cruise_v: f64
	if m.max_cruise_v2 == initial_cruise_v2 && velocity >= 1e-100 && velocity <= 1e100 {
		cruise_v = velocity
	} else {
		cruise_v = math.sqrt(m.max_cruise_v2)
	}
	if !(f32(cruise_v) > 0 &&
		   cruise_v <= f32_max * m.accel &&
		   (cruise_v == velocity || dlen <= f32_max * cruise_v)) {
		p.last = p.commanded
		return false
	}
	p.commanded = target
	if queue_len != 0 {
		prev_hot := &p.queue[p.queue_head + queue_len - 1]
		tp_calc_junction(p, &p.prev, prev_hot, m, axes_r, e_r, p.junction_deviation, true)
	}
	p.prev.kinematic = true
	p.prev.axes_r = axes_r
	p.prev.e_r = e_r
	p.prev.junction_deviation = p.junction_deviation
	if slot {
		raw_q.len = qn + 1
	} else {
		append(&p.queue, m_stack)
	}
	p.enq_seq += 1
	if queue_len == 0 {return true}
	p.junction_flush -= min_move_t
	if p.junction_flush <= 0 {tp_flush(p, true)}
	if len(p.queue) - p.queue_head >= TP_QUEUE_MOVES_MAX {tp_flush(p, false)}
	return true
}

// Hotter variant of `tp_submit_move_planar_d` for an already-validated contour run: the caller
// evaluates the run-invariant limit checks ONCE per run and passes the resulting `velocity`
// (`min(speed, p.limits.max_velocity)`), guaranteeing `velocity >= 1e-100 && velocity <= 1e100`,
// `max_velocity > 0 && max_velocity <= f32_max`, `max_accel > 0 && max_accel <= f32_max`,
// `abs(z) <= f32_max`, `f32(velocity) > 0 && velocity <= f32_max * max_accel`, `z ==
// p.commanded[2]`, `dlen > 1e-6`, `e_inc >= 0`, `record_moves == false && record_deposits ==
// false`, and `next_barrier == false && next_dwell == 0`. Only the per-move guards are re-checked,
// `axes_de < 0` is unreachable, `m.max_cruise_v2` is exactly `velocity * velocity` (so the cruise
// sqrt and its f32 range test are dead), and the junction dot product is the 2D form because every
// planar move carries `axes_r[2] == 0.0`. Bit-identical (0-ULP) to `tp_submit_move_planar_d`.
tp_submit_move_planar_fast :: #force_inline proc(
	p: ^Tp_Path,
	x, y, z, e_inc, dlen, velocity: f64,
	offset: i64,
) -> bool {
	target := [4]f64{x, y, z, p.last[3] + e_inc}
	p.last = target
	f32_max := f64(max(f32))
	if !(abs(x) <= f32_max && abs(y) <= f32_max && abs(target[3]) <= f32_max) {
		p.last = p.commanded
		return false
	}
	raw_q := cast(^runtime.Raw_Dynamic_Array)&p.queue
	qn := raw_q.len
	queue_len := qn - p.queue_head
	if queue_len >= TP_QUEUE_MOVES_MAX {
		p.last = p.commanded
		return false
	}
	if !(dlen <= f32_max) {
		p.last = p.commanded
		return false
	}
	m_stack := Tp_Pending{}
	m := &m_stack
	slot := qn < raw_q.cap
	if slot {
		#no_bounds_check {m = &(cast([^]Tp_Pending)raw_q.data)[qn]}
	}
	max_accel := p.limits.max_accel
	jd := p.junction_deviation
	axes_dx := x - p.commanded[0]
	axes_dy := y - p.commanded[1]
	axes_de := target[3] - p.commanded[3]
	inv := 1 / dlen
	axes_rx := axes_dx * inv
	axes_ry := axes_dy * inv
	e_r := axes_de * inv
	// `min_move_t` is needed twice (the range guard below and the `junction_flush`
	// decrement at the tail), so the division cannot be traded for a product-form guard: the
	// product guard would only add a multiply on the common path.
	min_move_t := dlen / velocity
	m.offset = offset
	m.accel = max_accel
	m.max_start_v2 = 0
	m.max_mcr_start_v2 = 0
	m.move_d = dlen
	// Pinned in locals as well: the junction pass below reads them again, and a queued slot is only
	// store-forwarded, so the register copies save the reloads without touching a single bit.
	// `2 * max_accel` and `2 * p.mcr_pseudo_accel` are exact scalings (both operands are bounded by
	// `max_accel <= f32_max` on this path: the run invariant for `max_accel`, and
	// `mcr_pseudo_accel == max_accel * (1 - ratio)` with `0 <= ratio < 1`), so
	// `dlen * (2 * accel)` rounds the identical exact product as `(2 * dlen) * accel`.
	max_cruise_v2 := velocity * velocity
	m.max_cruise_v2 = max_cruise_v2
	delta_v2 := dlen * (2 * max_accel)
	m.delta_v2 = delta_v2
	m.mcr_delta_v2 = dlen * (2 * p.mcr_pseudo_accel)
	if !(min_move_t >= 0 && min_move_t <= f32_max) {
		p.last = p.commanded
		return false
	}
	p.commanded = target
	if queue_len != 0 {
		prev_hot := &p.queue[p.queue_head + queue_len - 1]
		// Inlined tp_calc_junction with `kinematic == true` and `axes_r[2] == 0.0`; the operation
		// order matches the shared helper exactly so every rounding step is unchanged.
		if p.prev.kinematic {
			junction_deviation := jd
			// Single loads: both are re-read by the `pmove_jd_v2` branch below when it fires.
			prev_jd := p.prev.junction_deviation
			prev_accel := prev_hot.accel
			extruder_v2 := max_cruise_v2
			if diff_r := e_r - p.prev.e_r; diff_r != 0 {
				v := p.limits.instantaneous_corner_velocity / abs(diff_r)
				extruder_v2 = v * v
			}
			max_start_v2 := min(
				max_cruise_v2,
				prev_hot.max_cruise_v2,
				TP_UNLIMITED_V2,
				prev_hot.max_start_v2 + prev_hot.delta_v2,
				extruder_v2,
			)
			cos_theta := -(axes_rx * p.prev.axes_r[0] + axes_ry * p.prev.axes_r[1])
			sin_theta_d2 := math.sqrt(max(0.5 * (1 - cos_theta), 0))
			cos_theta_d2 := math.sqrt(max(0.5 * (1 + cos_theta), 0))
			one_minus_sin := 1 - sin_theta_d2
			if one_minus_sin > 0 && cos_theta_d2 > 0 {
				r_jd := sin_theta_d2 / one_minus_sin
				// `m.accel` was just set to `max_accel` and is never touched again on this path,
				// so the register copy is bit-identical to the field reload.
				move_jd_v2 := r_jd * junction_deviation * max_accel
				pmove_jd_v2 := move_jd_v2
				if max_accel != prev_accel || junction_deviation != prev_jd {
					pmove_jd_v2 = r_jd * prev_jd * prev_accel
				}
				quarter_tan := 0.25 * sin_theta_d2 / cos_theta_d2
				max_start_v2 = min(
					max_start_v2,
					move_jd_v2,
					pmove_jd_v2,
					min(delta_v2, prev_hot.delta_v2) * quarter_tan,
				)
			}
			m.max_start_v2 = max_start_v2
			m.max_mcr_start_v2 = min(max_start_v2, prev_hot.max_mcr_start_v2 + prev_hot.mcr_delta_v2)
		}
	}
	axes_r := [3]f64{axes_rx, axes_ry, 0.0}
	p.prev.kinematic = true
	p.prev.axes_r = axes_r
	p.prev.e_r = e_r
	p.prev.junction_deviation = jd
	if slot {
		raw_q.len = qn + 1
	} else {
		append(&p.queue, m_stack)
	}
	p.enq_seq += 1
	if queue_len == 0 {return true}
	p.junction_flush -= min_move_t
	if p.junction_flush <= 0 {tp_flush(p, true)}
	if len(p.queue) - p.queue_head >= TP_QUEUE_MOVES_MAX {tp_flush(p, false)}
	return true
}

// Drops the committed prefix of the pending queue by advancing its head, so a flush never shifts
// the live Pending structs. The dead prefix is reclaimed only once it dominates the array.
@(private)
tp_queue_compact :: proc(p: ^Tp_Path) {
	head := p.queue_head
	if head <= 0 {return}
	n := len(p.queue)
	cold := p.record_moves || p.record_deposits
	if head >= n {
		clear(&p.queue)
		if cold {clear(&p.queue_cold)}
		p.queue_head = 0
		return
	}
	// Compact once the dead prefix reaches a quarter of the queue: the live window then stays inside
	// a small multiple of the working set instead of doubling before it is reclaimed.
	if head >= 1024 && head * 4 >= n {
		remaining := n - head
		// Forward in-place move: every write lands below every byte still unread.
		#no_bounds_check {
			for i in 0 ..< remaining {p.queue[i] = p.queue[head + i]}
		}
		resize(&p.queue, remaining)
		if cold {
			#no_bounds_check {
				for i in 0 ..< remaining {p.queue_cold[i] = p.queue_cold[head + i]}
			}
			resize(&p.queue_cold, remaining)
		}
		p.queue_head = 0
	}
}

// LookAheadQueue.flush: commits the moves whose junction speeds are final (lazy) or all moves.
tp_flush :: proc(p: ^Tp_Path, lazy: bool) {
	p.junction_flush = TP_LOOKAHEAD_FLUSH_TIME
	head := p.queue_head
	flush_count := len(p.queue) - head
	if flush_count == 0 {return}
	// Leave the queue intact for a retry if the scratch buffer cannot grow.
	if len(p.junctions) < flush_count {
		non_zero_resize(&p.junctions, flush_count)
	}
	if len(p.junctions) < flush_count {return}
	update_flush_count := lazy
	orig_count := flush_count
	next_start_v2, next_mcr_start_v2, peak_cruise_v2 := f64(0), f64(0), f64(0)
	pending_cv2_assign := 0
	q: []Tp_Pending
	jns: []Tp_Junction
	#no_bounds_check {
		q = p.queue[head:]
		jns = p.junctions[:]
		for i := flush_count - 1; i >= 0; i -= 1 {
			m := &q[i]
			reachable_start_v2 := next_start_v2 + m.delta_v2
			start_v2 := min(m.max_start_v2, reachable_start_v2)
			// Register-resident `-1.0` sentinel avoids a dead store when `mcr_start_v2 < reach_mcr_start_v2`
			// overwrites `cruise_v2` below (same bits, one store per junction).
			cv2 := f64(-1.0)
			pending_cv2_assign += 1
			// Pinned: read again by the peak-cruise test below.
			mcr_delta_v2 := m.mcr_delta_v2
			reach_mcr_start_v2 := next_mcr_start_v2 + mcr_delta_v2
			mcr_start_v2 := min(m.max_mcr_start_v2, reach_mcr_start_v2)
			if mcr_start_v2 < reach_mcr_start_v2 {
				if mcr_start_v2 + mcr_delta_v2 > next_mcr_start_v2 || pending_cv2_assign > 1 {
					if update_flush_count && peak_cruise_v2 != 0 {
						flush_count = i + pending_cv2_assign
						update_flush_count = false
					}
					peak_cruise_v2 = (mcr_start_v2 + reach_mcr_start_v2) * 0.5
				}
				cv2 = min((start_v2 + reachable_start_v2) * 0.5, m.max_cruise_v2, peak_cruise_v2)
				pending_cv2_assign = 0
			}
			jns[i].start_v2 = start_v2
			jns[i].cruise_v2 = cv2
			next_start_v2 = start_v2
			next_mcr_start_v2 = mcr_start_v2
		}
	}
	if update_flush_count || flush_count == 0 {return}
	prev_cruise_v2 := f64(0)
	has_cold := p.record_moves || p.record_deposits
	if has_cold {
		#no_bounds_check {
			for i in 0 ..< flush_count {
				j := &jns[i]
				cruise_v2 := j.cruise_v2 if j.cruise_v2 >= 0 else min(prev_cruise_v2, j.start_v2)
				next_s_v2 := jns[i + 1].start_v2 if i + 1 < orig_count else f64(0)
				tp_commit(
					p,
					&q[i],
					&p.queue_cold[head + i],
					min(j.start_v2, cruise_v2),
					cruise_v2,
					min(next_s_v2, cruise_v2),
				)
				// Every popped move owns one commit sequence, accepted or not, so the dwell lookup
				// and the enqueue sequence stay in step.
				p.commit_seq += 1
				prev_cruise_v2 = cruise_v2
			}
		}
		p.queue_head = head + flush_count
		tp_queue_compact(p)
		return
	}
	// Monomorphic fast path: with no cold tails the only state a commit touches is the dt log, the
	// timeline cursor and the committed count, all held in locals for the whole sweep.
	cursor_time := p.cursor_time
	count := p.count
	commit_seq := p.commit_seq
	dwell_seq := p.dwell_seq
	max_accel := p.limits.max_accel
	half_inv_max_accel := p.half_inv_max_accel
	limit := f64(max(f32))
	// The largest finite binary64: `!(abs(t) <= finite_max)` is exactly "NaN or +-inf", because an
	// infinity and a NaN both fail the comparison.
	finite_max := TP_F64_FINITE_MAX
	dl := p.dt_log
	raw_dl: ^runtime.Raw_Dynamic_Array
	dl_data: [^]f64
	dn, dcap := 0, 0
	// `dl` itself never changes across the sweep (only its length and data are touched), so the
	// nil test is settled once here instead of per committed move.
	log_dt := dl != nil
	if log_dt {
		raw_dl = cast(^runtime.Raw_Dynamic_Array)dl
		dl_data = cast([^]f64)raw_dl.data
		dn, dcap = raw_dl.len, raw_dl.cap
	}
	prev_end_v2: f64 = -1.0
	prev_end_v: f64 = 0.0
	#no_bounds_check {
		cur_s_v2 := jns[0].start_v2
		for i in 0 ..< flush_count {
			m := &q[i]
			j := &jns[i]
			cruise_v2 := j.cruise_v2 if j.cruise_v2 >= 0 else min(prev_cruise_v2, cur_s_v2)
			next_s_v2 := jns[i + 1].start_v2 if i + 1 < orig_count else f64(0)
			start_v2 := min(cur_s_v2, cruise_v2)
			end_v2 := min(next_s_v2, cruise_v2)
			cur_s_v2 = next_s_v2
			dt: f64
			if start_v2 == cruise_v2 && end_v2 == cruise_v2 {
				// Pure cruise: both ramps vanish, so one division replaces the whole trapezoid
				// solve (accel_t and decel_t are exact zeros).
				// `cruise_v2` is a `min(...)` of non-negative, non-NaN junction speeds, so the
				// `max(_, 0)` clamp the shared helper carries is dead here and dropped.
				cruise_v := math.sqrt(cruise_v2)
				prev_end_v2 = end_v2
				prev_end_v = cruise_v
				if f32(cruise_v) == 0 {cruise_v = min(0.001, math.sqrt(m.max_cruise_v2))}
				// `m.move_d >= +0.0` and `cruise_v > +0.0` after the fallback, so `cruise_t` is
				// non-negative: both `abs` and `max(_, 0)` are the identity here.
				cruise_t := m.move_d / cruise_v
				if !(cruise_t <= limit) {
					commit_seq += 1
					prev_cruise_v2 = cruise_v2
					continue
				}
				dt = f64(f32(cruise_t))
			} else {
				half_inv_accel := half_inv_max_accel if m.accel == max_accel else 0.5 / m.accel
				accel_d := (cruise_v2 - start_v2) * half_inv_accel if start_v2 != cruise_v2 else 0
				decel_d := (cruise_v2 - end_v2) * half_inv_accel if end_v2 != cruise_v2 else 0
				cruise_d := m.move_d - accel_d - decel_d
				// `start_v2` and `end_v2` are each the `min` of the carried junction speed with
				// `cruise_v2`, and `cruise_v2` is itself a `min` of non-negative, non-NaN junction
				// speeds, so all three radicands are non-negative and never NaN: the `max(_, 0)`
				// clamps are dead. A signed zero radicand yields a signed zero speed, which is
				// either replaced by the degenerate-cruise fallback below or only ever added to a
				// strictly positive `cruise_v`, so no rounding or comparison changes.
				cruise_v := math.sqrt(cruise_v2)
				start_v := cruise_v if start_v2 == cruise_v2 else (prev_end_v if start_v2 == prev_end_v2 else math.sqrt(start_v2))
				end_v := cruise_v if end_v2 == cruise_v2 else math.sqrt(end_v2)
				prev_end_v2 = end_v2
				prev_end_v = end_v
				if f32(cruise_v) == 0 {cruise_v = min(0.001, math.sqrt(m.max_cruise_v2))}
				accel_t := accel_d / ((start_v + cruise_v) * 0.5) if (accel_d != 0 && start_v + cruise_v > 0) else 0
				// `cruise_v > 0` here (the fallback above), so a zero cruise distance needs no
				// division at all: it is exactly the `0 / cruise_v == +0.0` result.
				cruise_t := cruise_d / cruise_v if cruise_d != 0 else 0
				decel_t := decel_d / ((end_v + cruise_v) * 0.5) if (decel_d != 0 && end_v + cruise_v > 0) else 0
				// `accel_d`/`decel_d` are `(cruise_v2 - ramp_v2) * half_inv_accel` with
				// `ramp_v2 == min(..., cruise_v2)` and a positive `half_inv_accel`, so both are
				// non-negative: `abs` and `max(_, 0)` are the identity on their times. `cruise_d`
				// is the *difference* `m.move_d - accel_d - decel_d`, which FP rounding can leave
				// slightly negative, so `abs`/`max` stay for `cruise_t`.
				if !(accel_t <= limit && abs(cruise_t) <= limit && decel_t <= limit) {
					commit_seq += 1
					prev_cruise_v2 = cruise_v2
					continue
				}
				dt = f64(f32(accel_t)) + f64(f32(max(cruise_t, 0))) + f64(f32(decel_t))
			}
			start_time := cursor_time
			// A dwell is consumed here, exactly once, by the move whose sequence it followed.
			if commit_seq == dwell_seq {
				dwell := p.dwell_val
				dwell_seq, p.dwell_val = max(u64), 0
				if !(dwell > 0) {
					dwell = 0
				} else if dwell > TP_DWELL_SECONDS_MAX {
					dwell = TP_DWELL_SECONDS_MAX
				}
				start_time += dwell
			}
			end_time := start_time + dt
			if !(abs(end_time) <= finite_max) {
				commit_seq += 1
				prev_cruise_v2 = cruise_v2
				continue
			}
			if log_dt && m.offset != 0 {
				if dn < dcap {
					dl_data[dn] = dt
					dn += 1
				} else {
					// The log is full: hand the true length back before growing it.
					raw_dl.len = dn
					append(dl, dt)
					dl_data = cast([^]f64)raw_dl.data
					dn, dcap = raw_dl.len, raw_dl.cap
				}
			}
			cursor_time = end_time
			count += 1
			commit_seq += 1
			prev_cruise_v2 = cruise_v2
		}
	}
	p.cursor_time = cursor_time
	p.count = count
	p.commit_seq = commit_seq
	p.dwell_seq = dwell_seq
	if log_dt {raw_dl.len = dn}
	p.queue_head = head + flush_count
	tp_queue_compact(p)
}

// Move.set_junction, then appends the timed move to the ring.
tp_commit :: proc(
	p: ^Tp_Path,
	m: ^Tp_Pending,
	cold: ^Tp_Pending_Cold,
	start_v2, cruise_v2, end_v2: f64,
) {
	ring := len(p.moves)
	if p.record_moves && ring == 0 {return}
	half_inv_accel := f64(0)
	if start_v2 != cruise_v2 || end_v2 != cruise_v2 {
		half_inv_accel = p.half_inv_max_accel if m.accel == p.limits.max_accel else 0.5 / m.accel
	}
	accel_d := (cruise_v2 - start_v2) * half_inv_accel if start_v2 != cruise_v2 else 0
	decel_d := (cruise_v2 - end_v2) * half_inv_accel if end_v2 != cruise_v2 else 0
	cruise_d := m.move_d - accel_d - decel_d
	cruise_v := math.sqrt(max(cruise_v2, 0))
	start_v := cruise_v if start_v2 == cruise_v2 else math.sqrt(max(start_v2, 0))
	end_v := cruise_v if end_v2 == cruise_v2 else math.sqrt(max(end_v2, 0))
	// A degenerate plan must still advance the timeline without exceeding the move's speed limit.
	if f32(cruise_v) == 0 {cruise_v = min(0.001, math.sqrt(m.max_cruise_v2))}
	accel_t := accel_d / ((start_v + cruise_v) * 0.5) if (accel_d != 0 && start_v + cruise_v > 0) else 0
	cruise_t := cruise_d / cruise_v
	decel_t := decel_d / ((end_v + cruise_v) * 0.5) if (decel_d != 0 && end_v + cruise_v > 0) else 0
	// Lookahead can lower cruise speed well below the submitted speed. Reject
	// unrepresentable phases before changing either the ring or the timeline.
	limit := f64(max(f32))
	if !(abs(accel_t) <= limit && abs(cruise_t) <= limit && abs(decel_t) <= limit) {return}
	// A dwell that accumulated past the finite range, or that is not a positive number, must not
	// make every following move time infinite. The dwell belongs to the move whose enqueue sequence it
	// followed, so it is consumed exactly once, here.
	start_time := p.cursor_time
	if p.commit_seq == p.dwell_seq {
		dwell := p.dwell_val
		p.dwell_seq, p.dwell_val = max(u64), 0
		if !(dwell > 0) {
			dwell = 0
		} else if dwell > TP_DWELL_SECONDS_MAX {
			dwell = TP_DWELL_SECONDS_MAX
		}
		start_time += dwell
	}
	accel_t32, cruise_t32, decel_t32 := f32(max(accel_t, 0)), f32(max(cruise_t, 0)), f32(max(decel_t, 0))
	dt := f64(accel_t32) + f64(cruise_t32) + f64(decel_t32)
	end_time := start_time + dt
	if !(abs(end_time) <= TP_F64_FINITE_MAX) {return}
	// Inline the growing fast path of `append` so the per-move dt log costs no call into
	// runtime::append_elem; the full append stays for the reallocation case.
	if dl := p.dt_log; dl != nil && m.offset != 0 {
		dn := len(dl^)
		if dn < cap(dl^) {
			(cast(^runtime.Raw_Dynamic_Array)dl).len = dn + 1
			#no_bounds_check {dl[dn] = dt}
		} else {
			append(dl, dt)
		}
	}
	if !p.record_moves && !p.record_deposits {
		p.cursor_time = end_time
		p.count += 1
		return
	}
	// Fill the ring slot in place instead of building a Move temporary and copying it over.
	start := [3]f32{f32(cold.start[0]), f32(cold.start[1]), f32(cold.start[2])}
	if p.record_moves {
		out := &p.moves[int(p.count % u64(ring))]
		out.time = start_time
		out.offset = m.offset
		out.start = start
		out.dir = {f32(cold.axes_r[0]), f32(cold.axes_r[1]), f32(cold.axes_r[2])}
		out.start_v = f32(start_v)
		out.cruise_v = f32(cruise_v)
		out.accel = f32(m.accel)
		out.accel_t = accel_t32
		out.cruise_t = cruise_t32
		out.decel_t = decel_t32
		out.barrier = cold.barrier
	}
	p.cursor_time = end_time
	if p.record_deposits && cold.width > 0 {
		end_pos := [3]f32 {
			f32(cold.start[0] + cold.axes_r[0] * m.move_d),
			f32(cold.start[1] + cold.axes_r[1] * m.move_d),
			f32(cold.start[2] + cold.axes_r[2] * m.move_d),
		}
		append(
			&p.deposits,
			Tp_Deposit {
				p0 = start,
				p1 = end_pos,
				t0 = start_time,
				t1 = p.cursor_time,
				width = cold.width,
				height = cold.height,
				tone = cold.tone,
			},
		)
	}
	p.count += 1
}

// Layer height from the step to this extrusion height, and the width that carries the extruded
// volume over that height.
tp_bead_shape :: proc(p: ^Tp_Path, e_r, z: f64) -> (width, height: f32) {
	if z > p.layer_z + 1e-3 {
		p.layer_height = z - p.layer_z if p.layer_z > 0 else z
		p.layer_z = z
	} else if z < p.layer_z - 1e-3 {
		p.layer_z = z
	}
	bead_h := clamp(p.layer_height, 0.04, 1.2)
	radius := 0.5 * p.limits.filament_diameter
	area := e_r * math.PI * radius * radius
	return f32(clamp(area / bead_h, 0.05, 3)), f32(bead_h)
}

@(private)
tp_param :: proc(ps: ^Tp_Params, letter: u8) -> (value: f64, ok: bool) {
	i := int(letter - 'A')
	if i in ps.present {return ps.values[i], true}
	return 0, false
}

// Trims whitespace in place: G-code words are ASCII, so this skips the rune decoding of
// strings.trim_space and never copies. Non-ASCII edges keep that call for identical semantics.
tp_trim_space :: proc(s: string) -> string {
	lo, hi := 0, len(s)
	#no_bounds_check {
		for lo < hi {
			c := s[lo]
			if c == ' ' || (c >= '\t' && c <= '\r') {
				lo += 1
				continue
			}
			if c >= 0x80 {return strings.trim_space(s)}
			break
		}
		for hi > lo {
			c := s[hi - 1]
			if c == ' ' || (c >= '\t' && c <= '\r') {
				hi -= 1
				continue
			}
			if c >= 0x80 {return strings.trim_space(s)}
			break
		}
	}
	return s[lo:hi]
}

// Powers of ten up to 10^22 are exactly representable as binary64, so dividing by one of them is a
// single correctly-rounded operation.
@(private)
tp_pow10_f64 := [23]f64 {
	1e0,
	1e1,
	1e2,
	1e3,
	1e4,
	1e5,
	1e6,
	1e7,
	1e8,
	1e9,
	1e10,
	1e11,
	1e12,
	1e13,
	1e14,
	1e15,
	1e16,
	1e17,
	1e18,
	1e19,
	1e20,
	1e21,
	1e22,
}

// Exact decimal-to-binary64 for the plain G-code word syntax: the digits are accumulated in a u64
// and divided exactly once by the matching power of ten, which rounds the exact decimal value
// exactly like strconv.parse_f64. Anything it cannot represent exactly (exponents, hex floats,
// sign-less oddities, more than 2^53 significant digits or 22 fraction digits) reports ok = false so
// the caller falls back to strconv.
@(private)
tp_parse_f64_fast :: proc(s: string) -> (value: f64, ok: bool) {
	n := len(s)
	if n == 0 || n > 24 {return 0, false}
	i := 0
	negative := false
	switch s[0] {
	case '-':
		negative = true
		i = 1
	case '+':
		i = 1
	}
	digits: u64 = 0
	seen_digit := false
	// -1 until the decimal point is seen, then the count of fraction digits.
	frac := -1
	#no_bounds_check {
		for i < n {
			c := s[i]
			if c >= '0' && c <= '9' {
				if digits > 1844674407370955161 {return 0, false}
				digits = digits * 10 + u64(c - '0')
				if frac >= 0 {frac += 1}
				seen_digit = true
			} else if c == '.' {
				if frac >= 0 {return 0, false}
				frac = 0
			} else {
				return 0, false
			}
			i += 1
		}
	}
	if !seen_digit {return 0, false}
	if frac < 0 {frac = 0}
	// Integers up to 2^53 convert to f64 without rounding, so the division below is the only rounding
	// step and matches the correctly-rounded parse of the same decimal digits.
	if digits > (u64(1) << 53) || frac > 22 {return 0, false}
	value = f64(digits)
	if frac > 0 {value = value / tp_pow10_f64[frac]}
	if negative {value = -value}
	return value, true
}

// Parses the letter-value words after a traditional command, as Klipper's argument split does.
tp_parse_words :: proc(rest: string) -> (ps: Tp_Params) {
	n := len(rest)
	i := 0
	#no_bounds_check {
		for i < n {
			c := rest[i]
			if c < 'A' || c > 'Z' {
				i += 1
				continue
			}
			j := i + 1
			for j < n && (rest[j] < 'A' || rest[j] > 'Z') {j += 1}
			word := tp_trim_space(rest[i + 1:j])
			value, ok := tp_parse_f64_fast(word)
			if !ok {value, ok = strconv.parse_f64(word)}
			if ok && !math.is_nan(value) && !math.is_inf(value) {
				slot := int(c - 'A')
				ps.values[slot] = value
				ps.present += {slot}
			}
			i = j
		}
	}
	return
}

// KEY=value parameter of an extended command.
@(private)
tp_extended_param :: proc(rest, key: string) -> (value: f64, ok: bool) {
	words := rest
	for word in strings.fields_iterator(&words) {
		eq := strings.index_byte(word, '=')
		if eq <= 0 || word[:eq] != key {continue}
		value, ok = strconv.parse_f64(word[eq + 1:])
		if ok && (math.is_nan(value) || math.is_inf(value)) {ok = false}
		return
	}
	return
}

tp_run_line :: proc(p: ^Tp_Path, raw: string, offset: i64) {
	// Fast path: no comment marker, no checksum marker and no lowercase byte means the uppercasing
	// pass would be an identity copy, so a plain `G0`/`G1` line is parsed straight from the caller's
	// bytes without touching the scratch buffer.
	simple := true
	#no_bounds_check {
		for i in 0 ..< len(raw) {
			c := raw[i]
			if (c >= 'a' && c <= 'z') || c == ';' || c == '*' {
				simple = false
				break
			}
		}
	}
	if simple {
		fast := tp_trim_space(raw)
		fast_n := len(fast)
		if fast_n >= 2 && fast[0] == 'G' && (fast[1] == '0' || fast[1] == '1') {
			// The traditional-command scan stops right after `G0`/`G1` unless the next byte could
			// still extend the command number.
			extends := false
			if fast_n > 2 {
				after := fast[2]
				extends = (after >= '0' && after <= '9') || after == '.'
			}
			if !extends {
				ps := tp_parse_words(fast[2:])
				tp_run_g1(p, &ps, offset)
				return
			}
		}
	}
	// Scratch copy of the uppercased line; only the first len(text) bytes are ever read, so the
	// zero initialisation of a full TP_LINE_BYTES_MAX buffer is skipped.
	buffer: [TP_LINE_BYTES_MAX]u8 = ---
	text := raw
	if semicolon := strings.index_byte(text, ';'); semicolon >= 0 {
		tp_feature_comment(p, text[semicolon + 1:])
		text = text[:semicolon]
	}
	if star := strings.index_byte(text, '*'); star >= 0 {text = text[:star]}
	text = tp_trim_space(text)
	n := len(text)
	if n == 0 {return}
	for i in 0 ..< n {
		c := text[i]
		buffer[i] = c - 32 if c >= 'a' && c <= 'z' else c
	}
	line := string(buffer[:n])
	if line[0] == 'N' && len(line) > 1 && line[1] >= '0' && line[1] <= '9' {
		end_idx := 2
		for end_idx < len(line) && line[end_idx] >= '0' && line[end_idx] <= '9' {end_idx += 1}
		line = tp_trim_space(line[end_idx:])
		if len(line) == 0 {return}
	}
	command, rest := line, ""
	if line[0] >= 'A' && line[0] <= 'Z' && len(line) > 1 && line[1] >= '0' && line[1] <= '9' {
		// Traditional command: a letter and a number, parameters may follow without spaces.
		end_idx := 1
		for end_idx < len(line) && ((line[end_idx] >= '0' && line[end_idx] <= '9') || line[end_idx] == '.') {
			end_idx += 1
		}
		command, rest = line[:end_idx], line[end_idx:]
	} else if space := strings.index_any(line, " \t\r\v\f"); space >= 0 {
		command, rest = line[:space], line[space + 1:]
	}
	switch command {
	case "G0", "G1":
		ps := tp_parse_words(rest)
		tp_run_g1(p, &ps, offset)
	case "G2", "G3":
		ps := tp_parse_words(rest)
		tp_run_arc(p, &ps, command == "G2", offset)
	case "G4":
		ps := tp_parse_words(rest)
		delay, _ := tp_param(&ps, 'P')
		tp_flush(p, false)
		tp_add_dwell(p, delay / 1000)
	case "G90":
		p.absolute = true
	case "G91":
		p.absolute = false
	case "M82":
		p.absolute_e = true
	case "M83":
		p.absolute_e = false
	case "G92":
		ps := tp_parse_words(rest)
		any_set := false
		for letter, i in ([4]u8{'X', 'Y', 'Z', 'E'}) {
			if value, ok := tp_param(&ps, letter); ok {
				if i == 3 {value *= p.extrude_factor}
				base := p.last[i] - value
				if abs(base) <= max(f64) {p.base[i] = base}
				any_set = true
			}
		}
		if !any_set {p.base = p.last}
	case "M220":
		ps := tp_parse_words(rest)
		value, ok := tp_param(&ps, 'S')
		if !ok {value = 100}
		factor := value / (60 * 100)
		speed := p.speed / p.speed_factor * factor
		if speed > 0 && speed <= max(f64) {p.speed, p.speed_factor = speed, factor}
	case "M221":
		ps := tp_parse_words(rest)
		value, ok := tp_param(&ps, 'S')
		if !ok {value = 100}
		factor := value / 100
		if factor > 0 {
			e_value := (p.last[3] - p.base[3]) / p.extrude_factor
			base := p.last[3] - e_value * factor
			if abs(base) <= max(f64) {p.base[3], p.extrude_factor = base, factor}
		}
	case "M204":
		ps := tp_parse_words(rest)
		accel, ok := tp_param(&ps, 'S')
		if !ok {
			pa, p_ok := tp_param(&ps, 'P')
			ta, t_ok := tp_param(&ps, 'T')
			if !p_ok || !t_ok {return}
			accel = min(pa, ta)
		}
		if accel > 0 {
			p.limits.max_accel = accel
			tp_limits_changed(p)
		}
	case "SET_VELOCITY_LIMIT":
		l := &p.limits
		if v, ok := tp_extended_param(rest, "VELOCITY"); ok && v > 0 {l.max_velocity = v}
		if v, ok := tp_extended_param(rest, "ACCEL"); ok && v > 0 {l.max_accel = v}
		if v, ok := tp_extended_param(rest, "SQUARE_CORNER_VELOCITY"); ok && v >= 0 {
			l.square_corner_velocity = v
		}
		if v, ok := tp_extended_param(rest, "MINIMUM_CRUISE_RATIO"); ok && v >= 0 && v < 1 {
			l.minimum_cruise_ratio = v
		}
		tp_limits_changed(p)
	case:
		for barrier in tp_hard_barriers {
			if command == barrier {
				tp_flush(p, false)
				p.next_barrier = true
				break
			}
		}
	}
}

@(private)
tp_set_feed :: proc(p: ^Tp_Path, feed_mm_min: f64) {
	speed := feed_mm_min * p.speed_factor
	if speed > 0 && speed <= max(f64) {p.speed = speed}
}

tp_run_g1 :: proc(p: ^Tp_Path, ps: ^Tp_Params, offset: i64) {
	previous := p.last
	absolute_mode, absolute_e := p.absolute, p.absolute_e
	extrude_factor := p.extrude_factor
	// The four axis indices and the word slots are proven in range by the letters below.
	#no_bounds_check {
		for letter, i in ([4]u8{'X', 'Y', 'Z', 'E'}) {
			slot := int(letter - 'A')
			if slot not_in ps.present {continue}
			value := ps.values[slot]
			absolute := absolute_mode
			if i == 3 {
				value *= extrude_factor
				if !absolute_e {absolute = false}
			}
			if absolute {
				p.last[i] = value + p.base[i]
			} else {
				p.last[i] += value
			}
		}
	}
	if feed, ok := tp_param(ps, 'F'); ok {tp_set_feed(p, feed)}
	if !tp_submit_move(p, p.last, p.speed, offset) {p.last = previous}
}

// Keeps arc subdivision finite and bounded even for a poisoned toolpath state.
@(private)
tp_arc_segment_count :: proc(p: ^Tp_Path, travel: f64) -> int {
	if math.is_nan(travel) {return 1}
	resolution := p.limits.arc_resolution
	if !(resolution > 0) || math.is_nan(resolution) {
		resolution = 0.01
	} else {
		resolution = max(resolution, 0.01)
	}
	segments := max(1, math.floor(travel / resolution))
	if math.is_nan(segments) {return 1}
	return int(min(segments, 100000))
}

// gcode_arcs.planArc in the XY plane: splits the arc into G1 segments of the configured length.
@(private)
tp_run_arc :: proc(p: ^Tp_Path, ps: ^Tp_Params, clockwise: bool, offset: i64) {
	if !p.absolute {return}
	current: [4]f64
	for i in 0 ..< 4 {current[i] = p.last[i] - p.base[i]}
	target := [3]f64{current[0], current[1], current[2]}
	if v, ok := tp_param(ps, 'X'); ok {target[0] = v}
	if v, ok := tp_param(ps, 'Y'); ok {target[1] = v}
	if v, ok := tp_param(ps, 'Z'); ok {target[2] = v}
	i_off, _ := tp_param(ps, 'I')
	j_off, _ := tp_param(ps, 'J')
	if i_off == 0 && j_off == 0 {return}
	r_p, r_q := -i_off, -j_off
	center_p, center_q := current[0] - r_p, current[1] - r_q
	rt_alpha, rt_beta := target[0] - center_p, target[1] - center_q
	angular := math.atan2(r_p * rt_beta - r_q * rt_alpha, r_p * rt_alpha + r_q * rt_beta)
	if angular < 0 {angular += 2 * math.PI}
	if clockwise {angular -= 2 * math.PI}
	if current[0] == target[0] && current[1] == target[1] {
		angular = -2 * math.PI if clockwise else 2 * math.PI
	}
	linear := target[2] - current[2]
	flat := math.hypot(r_p, r_q) * angular
	travel := math.hypot(flat, linear) if linear != 0 else abs(flat)
	if !(travel >= 0 && travel <= max(f64)) {return}
	count := tp_arc_segment_count(p, travel)
	segments := f64(count)
	theta_per, linear_per := angular / segments, linear / segments
	e_value, has_e := tp_param(ps, 'E')
	e_per, e_base := f64(0), f64(0)
	if has_e {
		if p.absolute_e {e_base = current[3] / p.extrude_factor}
		e_per = (e_value - e_base) / segments
	}
	feed, has_f := tp_param(ps, 'F')
	// Every segment carries the same words, so one Params spans the whole arc: the presence set
	// and the feed are loop invariants and only the interpolated positions change.
	seg: Tp_Params
	seg.present = {int('X' - 'A'), int('Y' - 'A'), int('Z' - 'A')}
	if e_per != 0 {seg.present += {int('E' - 'A')}}
	if has_f {
		seg.present += {int('F' - 'A')}
		seg.values[int('F' - 'A')] = feed
	}
	absolute_e := p.absolute_e
	for k in 1 ..= count {
		theta := f64(k) * theta_per
		cos_t, sin_t := math.cos(theta), math.sin(theta)
		x := center_p + (-i_off * cos_t + j_off * sin_t)
		y := center_q + (-i_off * sin_t - j_off * cos_t)
		z := current[2] + f64(k) * linear_per
		if k == count {x, y, z = target[0], target[1], target[2]}
		seg.values[int('X' - 'A')], seg.values[int('Y' - 'A')], seg.values[int('Z' - 'A')] = x, y, z
		if e_per != 0 {
			seg.values[int('E' - 'A')] = e_base + e_per
			if absolute_e {e_base += e_per}
		}
		tp_run_g1(p, &seg, offset)
	}
}

@(private)
tp_add_dwell :: proc(p: ^Tp_Path, seconds: f64) {
	if !(seconds > 0) || math.is_inf(seconds) {return}
	p.next_dwell = min(p.next_dwell + seconds, TP_DWELL_SECONDS_MAX)
}

// Case-insensitive ASCII substring test that keeps the comment in place: strings.to_lower would
// allocate a lowercased copy of every feature comment.
@(private)
tp_contains_ignore_case :: proc(s, sub: string) -> bool {
	n, m := len(s), len(sub)
	if m == 0 {return true}
	if m > n {return false}
	first := sub[0]
	if first >= 'A' && first <= 'Z' {first += 32}
	#no_bounds_check {
		for i in 0 ..= n - m {
			c := s[i]
			if c >= 'A' && c <= 'Z' {c += 32}
			if c == first {
				found := true
				for j in 1 ..< m {
					a, b := s[i + j], sub[j]
					if a >= 'A' && a <= 'Z' {a += 32}
					if b >= 'A' && b <= 'Z' {b += 32}
					if a != b {
						found = false
						break
					}
				}
				if found {return true}
			}
		}
	}
	return false
}

// Grey tone of the feature a slicer names in a `;TYPE:` comment (PrusaSlicer, SuperSlicer,
// OrcaSlicer and Cura): outer walls lightest, supports darkest.
tp_feature_comment :: proc(p: ^Tp_Path, comment: string) {
	text := tp_trim_space(comment)
	if !strings.has_prefix(text, "TYPE:") {return}
	name := text[5:]
	switch {
	case tp_contains_ignore_case(name, "support"):
		p.tone = 120
	case tp_contains_ignore_case(name, "outer") || tp_contains_ignore_case(name, "external"):
		p.tone = 235
	case tp_contains_ignore_case(name, "top") || tp_contains_ignore_case(name, "ironing"):
		p.tone = 225
	case tp_contains_ignore_case(name, "wall") || tp_contains_ignore_case(name, "perimeter"):
		p.tone = 205
	case tp_contains_ignore_case(name, "bridge") || tp_contains_ignore_case(name, "overhang"):
		p.tone = 190
	case tp_contains_ignore_case(name, "infill") ||
	     tp_contains_ignore_case(name, "fill") ||
	     tp_contains_ignore_case(name, "skin"):
		p.tone = 165
	case tp_contains_ignore_case(name, "skirt") || tp_contains_ignore_case(name, "brim"):
		p.tone = 180
	case:
		p.tone = TP_TONE_DEFAULT
	}
}

// Digest of the planner state: committed count, drained deposit count, the timeline cursor and
// every retained move's timing, so two implementations of the same planner can be compared
// bit-for-bit through the shared FNV helpers in types.odin.
tp_hash :: proc(p: ^Tp_Path) -> u64 {
	h := FNV_OFFSET
	h = fnv_u64_le(h, p.count)
	h = fnv_u64_le(h, u64(len(p.deposits)))
	h = fnv_u64_le(h, u64(i64(p.cursor_time * 1e6)))
	ring := u64(len(p.moves))
	if ring == 0 {return h}
	first := u64(0)
	if p.count > ring {first = p.count - ring}
	for i := first; i < p.count; i += 1 {
		m := &p.moves[int(i % ring)]
		h = fnv_u64_le(h, transmute(u64)m.time)
		for k in 0 ..< 3 {h = fnv_u32_le(h, transmute(u32)m.start[k])}
		for k in 0 ..< 3 {h = fnv_u32_le(h, transmute(u32)m.dir[k])}
		h = fnv_u32_le(h, transmute(u32)m.start_v)
		h = fnv_u32_le(h, transmute(u32)m.cruise_v)
		h = fnv_u32_le(h, transmute(u32)m.accel)
		h = fnv_u32_le(h, transmute(u32)m.accel_t)
		h = fnv_u32_le(h, transmute(u32)m.cruise_t)
		h = fnv_u32_le(h, transmute(u32)m.decel_t)
	}
	return h
}
