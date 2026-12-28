package main

// Role: Repeatable 13-fixture, 6-variant parity verifier and benchmark runner
//       for `asgard-odin`, `upstream Odin + LLVM`, and `Blood 0.0.19`.
// Wiring: Invokes pre-built `/tmp/odin_cmp_{llvm,llvm_nb,asg,asg_nb}` and
//         `/tmp/blood_{w19c,pgo_use}` binaries (configurable via flags) and
//         reports exact hashes, median timings, and `vm.loadavg`.

import "core:c/libc"
import "core:fmt"
import "core:os"
import "core:strconv"
import "core:strings"
import "core:time"

FIXTURES :: [13]string{
	"synthetic",
	"/Users/martin/projects/hw_printer/slicer/resources/models/spiral-vase.stl",
	"/Users/martin/projects/hw_printer/slicer/resources/models/all-in-one-test.stl",
	"/Users/martin/projects/hw_printer/slicer/resources/models/stanford-bunny.stl",
	"/Users/martin/projects/hw_printer/slicer/resources/models/benchy.stl",
	"/Users/martin/projects/hw_printer/references/Su_Laegildah_Low.stl",
	"/Users/martin/projects/hw_printer/slicer/.hw-slicer-runtime/ab-fixtures/c_frame.stl",
	"/Users/martin/projects/hw_printer/slicer/.hw-slicer-runtime/ab-fixtures/counterbore_block.stl",
	"/Users/martin/projects/hw_printer/slicer/.hw-slicer-runtime/ab-fixtures/flat_top_cube.stl",
	"/Users/martin/projects/hw_printer/slicer/.hw-slicer-runtime/ab-fixtures/non_manifold_box.stl",
	"/Users/martin/projects/hw_printer/slicer/.hw-slicer-runtime/ab-fixtures/overhang_arch.stl",
	"/Users/martin/projects/hw_printer/slicer/.hw-slicer-runtime/ab-fixtures/thin_fin.stl",
	"/Users/martin/projects/hw_printer/slicer/.hw-slicer-runtime/ab-fixtures/thin_wall_wedge.stl",
}

LARGE_MODELS :: [5]string{
	"/Users/martin/projects/hw_printer/slicer/resources/models/spiral-vase.stl",
	"/Users/martin/projects/hw_printer/slicer/resources/models/all-in-one-test.stl",
	"/Users/martin/projects/hw_printer/slicer/resources/models/stanford-bunny.stl",
	"/Users/martin/projects/hw_printer/slicer/resources/models/benchy.stl",
	"/Users/martin/projects/hw_printer/references/Su_Laegildah_Low.stl",
}

Variant :: struct {
	name:     string,
	bin:      string,
	is_blood: bool,
}

DEFAULT_VARIANTS :: [6]Variant{
	{"LLVM-safe", "/tmp/odin_cmp_llvm", false},
	{"ASG-safe", "/tmp/odin_cmp_asg", false},
	{"BLOOD-safe", "/tmp/blood_w19c", true},
	{"BLOOD-pgo", "/tmp/blood_pgo_use", true},
	{"LLVM-nobc", "/tmp/odin_cmp_llvm_nb", false},
	{"ASG-nobc", "/tmp/odin_cmp_asg_nb", false},
}

foreign libc {
	popen  :: proc(command: cstring, mode: cstring) -> ^libc.FILE ---
	pclose :: proc(stream: ^libc.FILE) -> libc.int ---
}

run_shell :: proc(cmd: string) -> (string, bool) {
	cstr := strings.clone_to_cstring(cmd, context.temp_allocator)
	f := popen(cstr, "r")
	if f == nil {
		return "", false
	}
	b := strings.builder_make(context.temp_allocator)
	buf: [4096]u8
	for {
		n := libc.fread(&buf[0], 1, len(buf), f)
		if n == 0 {
			break
		}
		strings.write_bytes(&b, buf[:n])
	}
	rc := pclose(f)
	return strings.to_string(b), rc == 0
}

kv_get :: proc(line, key: string) -> string {
	prefix := fmt.tprintf("%s=", key)
	idx := strings.index(line, prefix)
	if idx < 0 {
		return ""
	}
	rest := line[idx + len(prefix):]
	sp := strings.index_byte(rest, ' ')
	if sp >= 0 {
		return strings.trim_space(rest[:sp])
	}
	return strings.trim_space(rest)
}

base_name :: proc(path: string) -> string {
	idx := strings.last_index_byte(path, '/')
	if idx >= 0 {
		return path[idx + 1:]
	}
	return path
}

run_one :: proc(v: Variant, mode, fixture: string, threads, iters: int) -> (string, bool) {
	fix_arg := fixture == "synthetic" ? "--synthetic" : fmt.tprintf("--stl '%s'", fixture)
	env := v.is_blood ? fmt.tprintf("BLOOD_THREADS=%d ", threads) : ""
	cmd := fmt.tprintf("%s'%s' %s --threads %d --iters %d %s 2>/dev/null", env, v.bin, mode, threads, iters, fix_arg)
	out, ok := run_shell(cmd)
	if !ok {
		return "", false
	}
	line := strings.trim_space(out)
	if nl := strings.last_index_byte(line, '\n'); nl >= 0 {
		line = strings.trim_space(line[nl + 1:])
	}
	return line, len(line) > 0
}

check_parity :: proc(mode: string, threads: int, fused_par: bool) -> bool {
	fmt.printf("\n=== PARITY 13/13: %s threads=%d ===\n", mode, threads)
	for fix in FIXTURES {
		ref_hash := ""
		ref_snap := ""
		ref_err := ""
		for v in DEFAULT_VARIANTS {
			if mode == "--fused" && threads > 1 && !v.is_blood && !fused_par {
				continue
			}
			if !os.exists(v.bin) {
				fmt.eprintf("MISSING bin: %s\n", v.bin)
				return false
			}
			line, ok := run_one(v, mode, fix, threads, 1)
			if !ok {
				fmt.eprintf("FAIL %s %s %s (T=%d)\n", v.name, mode, base_name(fix), threads)
				return false
			}
			if mode == "--e32" {
				h := kv_get(line, "geom_hash")
				if len(h) == 0 {
					fmt.eprintf("NO geom_hash from %s on %s: %s\n", v.name, base_name(fix), line)
					return false
				}
				if ref_hash == "" {
					ref_hash = h
				} else if h != ref_hash {
					fmt.eprintf("MISMATCH %s %s: %s=%s vs ref=%s\n", mode, base_name(fix), v.name, h, ref_hash)
					return false
				}
			} else {
				th := kv_get(line, "topo_hash")
				sh := kv_get(line, "snap_hash")
				me := kv_get(line, "max_err_bits")
				if len(th) == 0 || len(sh) == 0 || len(me) == 0 {
					fmt.eprintf("NO fused hash from %s on %s: %s\n", v.name, base_name(fix), line)
					return false
				}
				if ref_hash == "" {
					ref_hash = th; ref_snap = sh; ref_err = me
				} else if th != ref_hash || sh != ref_snap || me != ref_err {
					fmt.eprintf("MISMATCH %s %s: %s=(%s,%s,%s) vs ref=(%s,%s,%s)\n", mode, base_name(fix), v.name, me, sh, th, ref_err, ref_snap, ref_hash)
					return false
				}
			}
		}
		if mode == "--e32" {
			fmt.printf("OK %-24s geom_hash=%s\n", base_name(fix), ref_hash)
		} else {
			fmt.printf("OK %-24s err=%s snap=%s topo=%s\n", base_name(fix), ref_err, ref_snap, ref_hash)
		}
	}
	return true
}

bench_models :: proc(mode: string, threads, iters: int, fused_par: bool) {
	load, _ := run_shell("sysctl -n vm.loadavg")
	fmt.printf("\n=== BENCH %s T=%d iters=%d load=%s ===\n", mode, threads, iters, strings.trim_space(load))
	fmt.printf("| Model | Variant | `p1_us` | `p2_us` | `topo_us` | `comb_us` |\n")
	fmt.printf("|---|---|---:|---:|---:|---:|\n")
	for fix in LARGE_MODELS {
		for v in DEFAULT_VARIANTS {
			if mode == "--fused" && threads > 1 && !v.is_blood && !fused_par {
				continue
			}
			line, ok := run_one(v, mode, fix, threads, iters)
			if !ok {
				fmt.printf("| %s | %s | FAIL | - | - | - |\n", base_name(fix), v.name)
				continue
			}
			p1 := kv_get(line, "p1_us")
			p2 := kv_get(line, "p2_us")
			tp := kv_get(line, "topo_us")
			cb := kv_get(line, "comb_us")
			fmt.printf("| %s | %s | %s | %s | %s | %s |\n", base_name(fix), v.name, p1, p2, tp, cb)
		}
	}
}

main :: proc() {
	do_verify := false
	do_bench := false
	fused_par := false
	iters := 5
	for i := 1; i < len(os.args); i += 1 {
		switch os.args[i] {
		case "--verify":
			do_verify = true
		case "--bench":
			do_bench = true
		case "--fused-par":
			fused_par = true
		case "--iters":
			i += 1
			if i >= len(os.args) {
				fmt.eprintln("Missing --iters value")
				os.exit(1)
			}
			v, ok := strconv.parse_int(os.args[i], 10)
			if !ok || v <= 0 {
				os.exit(1)
			}
			iters = v
		case:
			fmt.eprintln("Unknown flag:", os.args[i])
			os.exit(1)
		}
	}
	if !do_verify && !do_bench {
		do_verify = true
		do_bench = true
	}
	t0 := time.tick_now()
	if do_verify {
		if !check_parity("--e32", 1, fused_par) { os.exit(1) }
		if !check_parity("--e32", 8, fused_par) { os.exit(1) }
		if !check_parity("--fused", 1, fused_par) { os.exit(1) }
		if !check_parity("--fused", 8, fused_par) { os.exit(1) }
	}
	if do_bench {
		bench_models("--e32", 1, iters, fused_par)
		bench_models("--e32", 8, iters, fused_par)
		bench_models("--fused", 1, iters, fused_par)
		bench_models("--fused", 8, iters, fused_par)
	}
	elapsed := time.duration_seconds(time.tick_diff(t0, time.tick_now()))
	fmt.printf("\nDone in %.2fs\n", elapsed)
	free_all(context.temp_allocator)
}
