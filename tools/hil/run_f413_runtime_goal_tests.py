#!/usr/bin/env python3
"""Run actual search/shortest code with distinct profiles, without editing tunes."""
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
with tempfile.TemporaryDirectory(prefix='f413-runtime-params-') as directory:
    tmp = Path(directory)
    shutil.copyfile(ROOT / "params/f413_motion_policy.h", tmp / "f413_motion_policy.h")
    profiles = []
    for name, rev in [('f413_preorder', 2), ('mini_r3_0', 3)]:
        target = tmp / name
        shutil.copytree(ROOT / 'params' / name, target)
        header = target / 'params.h'
        text = header.read_text()
        values = dict(GOAL_X=1 if rev == 2 else 0, GOAL_Y=0 if rev == 2 else 8,
                      START_X=2 if rev == 2 else 0, START_Y=3 if rev == 2 else 0,
                      GOAL9_X=15, GOAL9_Y=15)
        # The fixture has exactly two goals even when the live tune uses a 2x2 goal.
        for axis in ('X', 'Y'):
            values[f'GOAL1_{axis}'] = f'GOAL_{axis}'
            for index in range(2, 9):
                values[f'GOAL{index}_{axis}'] = 0
        for key, value in values.items():
            text, count = re.subn(rf'(^#define\s+{key})\s+[^\n]*', rf'\g<1> {value}', text, flags=re.M)
            assert count == 1, key
        header.write_text(text)
        # Mutate only temporary unit files, never the motion profile or real tunes.
        for wall in target.glob('mini_*_unit*/wall.inc'):
            unit2 = wall.parent.name == 'mini_r3_0_unit002'
            gain = '1.25f' if rev == 2 else '2.0f'
            text = wall.read_text()
            for key, value in [('SENSOR_DIST_GAIN', gain), ('WALL_BASE_R', 401 if unit2 else 301)]:
                text, count = re.subn(rf'(\.v_{key} = )[^,]+', rf'\g<1>{value}', text)
                assert count == 1, key
            if unit2:
                for key, value in [('sensor_kx', '1.25f'), ('end', '{456, 123, 399, 99}'),
                                   ('kp_wall', '{0.456f')]:
                    # Only mode 2 changes in the shortest-run settings.
                    start = 0 if key == 'sensor_kx' else text.index('.modes =')
                    pattern = r'\{[^}]+\}' if key == 'end' else r'[^,]+'
                    suffix, count = re.subn(rf'(\.{key} = ){pattern}', rf'\g<1>{value}',
                                            text[start:], count=1)
                    assert count == 1, key
                    text = text[:start] + suffix
            wall.write_text(text)
            if rev == 3:
                lut = wall.with_name('side_distance_lut.c')
                # Distinct 45 mm knots on the same board and motion profile.
                data, count = re.subn(r'(s_r_ad\[\] = \{(?:\s*\d+,){4}\s*)\d+',
                                      rf'\g<1>{670 if unit2 else 640}', lut.read_text())
                assert count == 1
                lut.write_text(data)
        profiles.append(str(target / 'profile.c'))
    includes = ['board/f413/runtime', 'board/f413', 'tools/hil/nvm_stubs', 'tools/solver_host/include',
                'nvm', 'common/route', 'platform/trace',
                'platform/stm32f405/Core/Inc',
                'platform/stm32f413/HM_Nightfall_f413_preorder/Core/Inc']
    sources = ['tools/hil/f413_runtime_goal_tests.c', 'board/f413/f413_machine.c',
               'board/f413/f413_registry.c', 'nvm/nvm_identity.c', 'common/route/legacy_path_codec.c',
               *[f'platform/stm32f405/Core/Src/{s}.c' for s in
                 ['sensor_distance', 'solver', 'solver_params', 'path', 'maze_grid']]]
    binary = tmp / 'runtime_goal_tests'
    subprocess.run([os.environ.get('CC', 'cc'), '-std=c11', '-Wall', '-Wextra', '-Werror',
                    '-Wno-unused-function', '-Wno-array-bounds', '-Wno-sign-compare', '-O1', '-g',
                    '-DSTM32F413xx', '-DNIGHTFALL_F413_RUNTIME_CONFIG=1',
                    '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
                    '-ffunction-sections', '-fdata-sections',
                    *[f'-I{ROOT / d}' for d in includes], *[str(ROOT / s) for s in sources],
                    *profiles, '-Wl,-dead_strip' if sys.platform == 'darwin' else '-Wl,--gc-sections',
                    '-lm', '-o', str(binary)], check=True)
    env = dict(os.environ, ASAN_OPTIONS='detect_leaks=0:halt_on_error=1',
               UBSAN_OPTIONS='halt_on_error=1:print_stacktrace=1')
    for rev in ['2', '2.1', '3', '3-unit002']:
        result = subprocess.run([str(binary), str(rev)], env=env, text=True, capture_output=True)
        if result.returncode:
            print(result.stdout, result.stderr)
            result.check_returncode()
        print(result.stdout.splitlines()[-1])
