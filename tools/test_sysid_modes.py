"""Check that every documented sysid mode is accepted and changes the firmware (MCBV3 #190)."""
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import re
import runpy
import subprocess
import sys
import types
import unittest


ROOT = Path(__file__).resolve().parents[1]
PROJECT = ROOT / 'MCB-project'
ROBOTS = ['INFANTRY', 'HERO', 'SENTRY']
# The code that shakes each mode's motor. A new mode needs an entry.
SHAKEN = {
    'dt': '#include "subsystems/drivetrain/DrivetrainSubsystem.cpp"',
    'yaw': '#include "subsystems/gimbal/GimbalSubsystem.cpp"',
    'odo': '#include "subsystems/odometry/I2cOdometry.hpp"\n'
           'auto* make(src::Drivers* d, tap::motor::DjiMotor* m) '
           '{ return new subsystems::I2cOdometry(d, m); }',
}
INCLUDES = ['.', 'src', 'taproot/src', 'taproot/sim-modm/hosted-linux/modm/src', 'taproot/modm/src',
            'taproot/modm/ext/cmsis/dsp', 'taproot/modm/ext/cmsis/core']


class UserError(Exception):
    pass


def load_parse_args(arguments):
    """Run the real build_tools/parse_args.py without SCons installed."""
    script = types.ModuleType('SCons.Script')
    script.ARGUMENTS, script.COMMAND_LINE_TARGETS = arguments, ['build']
    errors = types.ModuleType('SCons.Errors')
    errors.UserError = UserError
    build_tools = types.ModuleType('build_tools')
    build_tools.__path__, build_tools.extract_robot_type = [], None
    stubs = {'SCons': types.ModuleType('SCons'), 'SCons.Script': script, 'SCons.Errors': errors,
             'build_tools': build_tools}
    saved = {name: sys.modules.get(name) for name in stubs}
    sys.modules.update(stubs)
    try:
        return runpy.run_path(str(PROJECT / 'build_tools/parse_args.py'), run_name='build_tools.parse_args')
    finally:
        for name, module in saved.items():
            if module is None:
                del sys.modules[name]
            else:
                sys.modules[name] = module


def define(robot, mode):
    return load_parse_args({'robot': robot, 'sysid': mode})['parse_args']()['SYS_ID']


def assembly(robot, mode, macro):
    """Hosted assembly of the mode's motor code, built with the given sysid macro."""
    result = subprocess.run(
        [os.environ.get('CXX', 'g++'), '-std=c++20', '-Wall', '-Wextra', '-Werror', '-funsigned-char',
         '-funsigned-bitfields', '-DPLATFORM_HOSTED', '-DMCB_HOSTED', f'-D{robot}', f'-D{macro}',
         *(f'-I{path}' for path in INCLUDES), '-x', 'c++', '-', '-S', '-o', '-'],
        input=SHAKEN[mode] + '\n', text=True, capture_output=True, check=False, cwd=PROJECT)
    if result.returncode:
        raise AssertionError(f'{robot} with {macro} does not compile:\n{result.stderr[:2000]}')
    return result.stdout


class SysidModes(unittest.TestCase):
    modes = load_parse_args({})['SYS_ID_DEFINES']
    limits = load_parse_args({})['SYS_ID_ROBOTS']

    def test_readme_lists_every_mode(self):
        section = (ROOT / 'README.md').read_text().split('### System identification\n')[1].split('\n#')[0]
        self.assertEqual(re.findall(r'^\| `(\w+)`', section, re.M), list(self.modes))

    def test_every_mode_changes_every_robot_it_supports(self):
        self.assertEqual(set(SHAKEN), set(self.modes) - {'none'})
        cases = [(robot, mode) for mode in SHAKEN for robot in self.limits.get(mode, ROBOTS)]
        with ThreadPoolExecutor(int(os.environ.get('JOBS', 2))) as pool:
            normal = [pool.submit(assembly, r, m, define(r, 'none')) for r, m in cases]
            shaken = [pool.submit(assembly, r, m, define(r, m)) for r, m in cases]
            for case, before, after in zip(cases, normal, shaken):
                with self.subTest(case=case):
                    self.assertTrue(before.result() != after.result(), 'the mode builds normal firmware')

    def test_unknown_mode_names_the_valid_ones(self):
        for mode in ('odom', 'true', 'ODO', ''):
            with self.subTest(mode=mode), self.assertRaisesRegex(UserError, 'none, dt, yaw, odo'):
                define('sentry', mode)

    def test_mode_without_its_motor_is_refused(self):
        for robot in ('infantry', 'hero', 'engineer'):
            with self.subTest(robot=robot), self.assertRaisesRegex(UserError, 'only to: SENTRY'):
                define(robot, 'odo')


if __name__ == '__main__':
    unittest.main()
