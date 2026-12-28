"""Check six bundled models and both polygon modes across three builds."""
import subprocess, sys
from showdown import signature
from pathlib import Path

bins = {
    'LLVM': './build/f_llvm_nb_lto',
    'ASG':  './build/f_asg_nb_lto',
    'BLD':  './build/f_blood_opt3lto',
}
stls = sorted(str(p) for p in Path('models').glob('*.stl'))
modes = [
    ['--e32', '--threads', '8', '--iters', '1'],
    ['--tp-par', '--no-hash', '--threads', '8', '--iters', '1'],
    ['--tp-par', '--threads', '8', '--iters', '1'],
    ['--gcode', '--threads', '8', '--iters', '1'],
    ['--simplify', '--simp-algo', '0', '--tp-par', '--no-hash', '--threads', '8', '--iters', '1'],
    ['--simplify', '--simp-algo', '1', '--tp-par', '--no-hash', '--threads', '8', '--iters', '1'],
]
if len(stls) != 6:
    sys.exit("Expected six bundled STL fixtures")

cases = [(f'{Path(s).name}:{i}', ['--stl', s] + m) for s in stls for i, m in enumerate(modes)]
cases += [
    ('m3-bench', ['--m3-bench', '--iters', '20']),
    ('m3-real-benchy', ['--stl', 'models/benchy.stl', '--m3-real', '--iters', '5']),
]

total = fails = 0
for label, args in cases:
    ref = None
    for name, b in bins.items():
        total += 1
        p = subprocess.run([b] + args, capture_output=True, text=True)
        s = signature(p.stdout, args)
        if p.returncode != 0 or not s:
            print(f'FAIL {label} {name}: rc={p.returncode}')
            fails += 1
            continue
        if ref is None:
            ref = s
        elif s != ref:
            print(f'MISMATCH {label} {name}\n  REF: {ref}\n  GOT: {s}')
            fails += 1
print(f'MATRIX_SUMMARY total={total} fail={fails}')
sys.exit(1 if fails else 0)
