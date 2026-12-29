#!/usr/bin/env python3
"""Verify the one-worker NVS/Odin hybrid, then compare E32 and full G-code times."""
import argparse
import csv
from filecmp import cmp
import hashlib
import os
from pathlib import Path
import platform
import shutil
from statistics import median
import subprocess
import sys
import tempfile

if __package__:
    from .showdown import BE, SU, RE_CYC, RE_INS, RE_RSS, signature
else:
    from showdown import BE, SU, RE_CYC, RE_INS, RE_RSS, signature


VERSION = "0.3.1"
PACKAGE = f"nvs-{VERSION}-aarch64-apple-darwin"
E32 = ("LLVM", "nvs-layer")
GCODE = (*E32, "odin-fused", "nvs-fused")


def verify_digest(path, expected):
    actual = hashlib.sha256(path.read_bytes()).hexdigest()
    if actual != expected:
        raise ValueError(f"{path} failed SHA-256 verification")


def toolchains(root):
    if (platform.system(), platform.machine()) != ("Darwin", "arm64"):
        raise SystemExit("Run under native arm64 Python on Apple Silicon macOS.")
    # Follow the README's resolution for hosts where odin on PATH is a wrapper.
    odin = os.environ.get("ODIN_BIN") or shutil.which("odin")
    if not odin:
        raise SystemExit("Put upstream Odin on PATH or set ODIN_BIN.")
    if not os.environ.get("ODIN_ROOT"):
        os.environ["ODIN_ROOT"] = subprocess.check_output([odin, "root"], text=True).strip()
    upstream = Path(os.environ["ODIN_ROOT"]) / "odin"
    if not os.environ.get("ODIN_BIN") and upstream.is_file():
        odin = upstream
    version = subprocess.check_output([odin, "version"], text=True).strip()
    if "asgard" in version.lower():
        raise SystemExit("Set ODIN_BIN to upstream LLVM Odin for this comparison.")
    print(version, file=sys.stderr)

    archive = Path("bin") / (PACKAGE + ".tar.gz")
    digest, filename = Path(f"bin/nvs-{VERSION}.sha256").read_text().split()
    if filename != str(archive):
        raise ValueError("unexpected archive name in the checksum file")
    verify_digest(archive, digest)
    subprocess.run(["/usr/bin/tar", "-xzf", archive, "-C", root], check=True)
    nvs = root / PACKAGE / "bin/nvs"
    version = subprocess.check_output([nvs, "--version"], text=True).strip()
    if version != f"nvs {VERSION}":
        raise ValueError(f"unexpected compiler version {version}")
    print(version, "(archive SHA-256 verified)", file=sys.stderr)
    return odin, nvs


def exports(root, nvs):
    # The compiler writes locks beside the sources. Build copies and check
    # their locks so even an interrupted run leaves the checkout untouched.
    for name in ("layer", "motion"):
        src = Path("nvs") / name
        copy = root / name
        shutil.copytree(src, copy, ignore=shutil.ignore_patterns(".nvs"))
        subprocess.run([nvs, "test", copy, "--digest", "--no-cache"],
                       check=True, stdout=sys.stderr)
        subprocess.run([nvs, "build", copy, "--exports", "--a64", "--os", "macos",
                        "--out", root / "obj"], check=True, stdout=sys.stderr)
        if not cmp(src / "nvs.lock", copy / "nvs.lock", shallow=False):
            raise ValueError(f"stale lock for {src}")


def apply_patch(src, name):
    patch = Path("nvs/host") / (name + ".patch")
    subprocess.run(["git", "apply", "--no-index", "--whitespace=error", "-"],
                   input=patch.read_bytes(), cwd=src, check=True)


def build(root, odin, mode, verify):
    name = mode + ("-check" if verify else "")
    src = root / (name + "-src")
    shutil.copytree("odin_cmp", src)
    if mode in ("nvs-layer", "nvs-fused"):
        apply_patch(src, "layer")
        shutil.copy(root / "obj/layer/layer.o", src)
        shutil.copy("nvs/layer/bridge.odin", src / "layer.odin")
    if mode in ("odin-fused", "nvs-fused"):
        apply_patch(src, "fusion")
        shutil.copy("nvs/motion/submit.odin", src)
        if mode == "nvs-fused":
            shutil.copy(root / "obj/motion/motion.o", src)
            shutil.copy("nvs/motion/bridge.odin", src / "motion.odin")
        else:
            shutil.copy("nvs/motion/control.odin", src / "motion.odin")
    if verify:
        apply_patch(src, "verify")
    exe = root / name
    subprocess.run([odin, "build", src, f"-out:{exe}", "-o:speed", "-no-bounds-check",
                    "-lto:thin", "-microarch:native", "-linker:default"], check=True)
    return exe


def matching(result, args, expected):
    value = signature(result, args)
    if not value or (expected is not None and value != expected):
        raise ValueError(f"mismatched output for {args}: {value!r} vs {expected!r}")
    return value


def compare_outputs(ref, other):
    for left, right in [(ref, other), (ref.with_suffix(".plan"), other.with_suffix(".plan"))]:
        if not left.stat().st_size or not cmp(left, right, shallow=False):
            raise ValueError(f"{left} differs from {right}")


def arguments(model, mode, iters):
    return ["--stl", str(model), "--" + mode, "--threads", "1", "--iters", str(iters)]


def verify(root, checks, timed):
    models = sorted(Path("models").glob("*.stl"))
    if len(models) != 6 or not {Path(SU), Path(BE)}.issubset(models):
        raise ValueError("expected six fixtures including Su and Benchy")
    refs = {}
    for model in models:
        with tempfile.TemporaryDirectory(dir=root) as folder:
            for mode, builds in [("e32", E32), ("gcode", GCODE)]:
                args = arguments(model, mode, 1)
                ref = None
                for name in builds:
                    path = Path(folder) / name
                    extra = ["--gcode-out", path] if mode == "gcode" else []
                    result = subprocess.check_output([checks[name], *args, *extra], text=True)
                    ref = matching(result, args, ref)
                    if mode == "gcode":
                        fields = dict(p.split("=", 1) for p in ref.split())
                        size, moves = int(fields["gcode_bytes"]), int(fields["tp_moves"])
                        if (path.stat().st_size != size or
                                path.with_suffix(".plan").stat().st_size != 16 * moves):
                            raise ValueError(f"incomplete output for {name} on {model}")
                        if name != "LLVM":
                            compare_outputs(Path(folder) / "LLVM", path)
                    if timed:
                        matching(subprocess.check_output([timed[name], *args], text=True), args, ref)
                refs[model, mode] = ref
            print(f"PASS {model.name}  {size:,} bytes  {moves:,} planner records", file=sys.stderr)
    return refs


def benchmark(executables, refs, rounds):
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(["model", "mode", "round", "build", "iters", "ms", "cycles",
                     "instructions", "rss_bytes"])
    for mode, builds, iters, field in [("e32", E32, 5, "comb_us"), ("gcode", GCODE, 3, "total_us")]:
        for model in [Path(SU), Path(BE)]:
            times = {name: [] for name in builds}
            args = arguments(model, mode, iters)
            order = list(builds)
            for i in range(rounds):
                for name in order:
                    run = subprocess.run(["/usr/bin/time", "-l", executables[name], *args],
                                         capture_output=True, text=True, check=True)
                    matching(run.stdout, args, refs[model, mode])
                    fields = dict(p.split("=", 1) for p in run.stdout.split() if "=" in p)
                    ms = float(fields[field]) / 1000
                    counters = [pattern.search(run.stderr) for pattern in (RE_CYC, RE_INS, RE_RSS)]
                    if not all(counters) or ms <= 0:
                        raise ValueError(f"incomplete measurements for {name} on {model}")
                    writer.writerow([model.stem, mode, i+1, name, iters, f"{ms:.6f}",
                                     *(match.group(1) for match in counters)])
                    times[name].append(ms)
                order.append(order.pop(0))
            print(model.name, mode, *(f"{name} {median(v):.2f} ms" for name, v in times.items()),
                  file=sys.stderr)


def run(root, opts):
    odin, nvs = toolchains(root)
    exports(root, nvs)
    checks = {name: build(root, odin, name, True) for name in GCODE}
    timed = {} if opts.verify_only else {name: build(root, odin, name, False) for name in GCODE}
    refs = verify(root, checks, timed)
    if timed:
        benchmark(timed, refs, opts.rounds)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--verify-only", action="store_true", help="skip timed builds and benchmarks")
    parser.add_argument("--rounds", type=int, default=4, help="rotated measurement rounds (default 4)")
    parser.add_argument("--out-dir", type=Path, help="keep binaries and source copies in a new directory")
    opts = parser.parse_args()
    if opts.rounds < 1:
        parser.error("--rounds must be positive")
    if opts.out_dir:
        opts.out_dir.mkdir(parents=True)
        run(opts.out_dir.resolve(), opts)
    else:
        Path("build").mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir="build") as directory:
            run(Path(directory).resolve(), opts)
