#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Exercise Muyu's display contract on a private copy of the working sources."""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile


ROOT = Path(__file__).resolve().parents[1]


def stage(destination, source, names):
    for name in names:
        original, copy = source / name, destination / name
        copy.parent.mkdir(parents=True, exist_ok=True)
        copy.write_bytes(original.read_bytes())
        if copy.read_bytes() != original.read_bytes():
            raise RuntimeError(f'Source changed while staging {original}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gop', type=Path, default=ROOT / 'drivers/GopFramebuffer')
    parser.add_argument('--kit', type=Path, default=ROOT / 'kits/Sm8550Dpu9')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='muyu-dpu9-') as tmp:
        work = Path(tmp)
        gop = work / 'drivers/GopFramebuffer'
        kit = work / 'kits/Sm8550Dpu9'
        checks = ['Test/check-layer-publication.py', 'Test/check-fence-wait.py', 'Test/check-scaled-swap.py']
        stage(gop, args.gop, ['NativeLegacyDisplay.cpp', 'Test/test_dpu_backend.cpp', *checks,
                              *(h.name for h in args.gop.glob('*.h'))])
        stage(kit, args.kit, [h.relative_to(args.kit) for h in (args.kit / 'dpu').glob('*.h')])
        stage(work, ROOT, ['drivers/Adreno740/NativeAdrenoScanoutSync.h', 'drivers/Adreno740/tests/XnuMemoryFixture.h',
                           'drivers/ShengUfs/NativeUfs.cpp', 'package/CpuFreqProbe.cpp', 'package/GpuPowerProbe.cpp',
                           'package/UkeDpu9Backend.cpp', 'package/uke_dpu9_backend_host.cpp',
                           'package/tests/sheng_dpu9_drag_host.cpp', 'package/tests/test_muyu_perf.py'])
        env = dict(os.environ, TMPDIR=tmp, UBSAN_OPTIONS='halt_on_error=1')
        for path in [*(gop / check for check in checks), work / 'package/tests/test_muyu_perf.py']:
            subprocess.run([sys.executable, '-B', path], cwd=work, env=env, check=True)
        for path in [gop / 'Test/test_dpu_backend.cpp', work / 'package/uke_dpu9_backend_host.cpp',
                     work / 'package/tests/sheng_dpu9_drag_host.cpp']:
            exe = work / path.stem
            subprocess.run([env.get('CXX', 'clang++'), '-std=c++17', '-O1', '-g', '-fsanitize=address,undefined',
                            '-fno-sanitize-recover=all', '-I', gop, '-I', kit, path, '-o', exe],
                           cwd=work, env=env, check=True)
            subprocess.run([exe], cwd=work, env=env, check=True)


if __name__ == '__main__':
    main()
