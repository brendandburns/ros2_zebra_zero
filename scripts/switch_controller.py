#!/usr/bin/env python3

import argparse
import re
import subprocess
import sys


MANAGED_CONTROLLERS = (
    'zebra_zero',
    'position_controller',
    'velocity_controller',
    'trajectory_controller',
    'zerog_controller',
    'cartesian_motion_controller',
    'motion_control_handle',
)
ANSI_ESCAPE = re.compile(r'\x1b\[[0-9;]*m')


def controller_states(output, relevant):
    states = {}
    for line in ANSI_ESCAPE.sub('', output).splitlines():
        fields = line.split()
        if len(fields) == 3 and fields[2] in (
                'active', 'inactive', 'unconfigured', 'finalized'):
            if fields[0] in states:
                raise ValueError(f'Duplicate controller state: {fields[0]}')
            states[fields[0]] = fields[2]
        elif fields and fields[0] in relevant:
            raise ValueError(f'Could not parse controller state: {line}')
    return states


def switch_controllers(targets):
    result = subprocess.run(
        ['ros2', 'control', 'list_controllers'],
        check=True, capture_output=True, text=True)
    states = controller_states(result.stdout, set(MANAGED_CONTROLLERS) | set(targets))
    if not states and 'No controllers are currently loaded!' not in result.stdout:
        raise ValueError('Could not parse controller states from ros2 output')

    unavailable = [name for name in targets if states.get(name) not in ('active', 'inactive')]
    if unavailable:
        raise ValueError('Controllers not loaded or not configured: ' + ', '.join(unavailable))

    deactivate = [
        name for name in MANAGED_CONTROLLERS
        if states.get(name) == 'active' and name not in targets
    ]
    activate = [name for name in targets if states[name] == 'inactive']
    if not deactivate and not activate:
        print('Controllers are already in the requested state.')
        return

    command = ['ros2', 'control', 'switch_controllers', '--strict']
    if deactivate:
        command.extend(['--deactivate', *deactivate])
    if activate:
        command.extend(['--activate', *activate])
    subprocess.run(command, check=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description='Switch the robot command controllers.')
    parser.add_argument('controllers', nargs='*', help='Controllers to activate')
    parser.add_argument(
        '--deactivate-only', action='store_true',
        help='Deactivate active robot command controllers without activating any')
    args = parser.parse_args(argv)
    if bool(args.controllers) == args.deactivate_only:
        parser.error('specify controllers or --deactivate-only')
    if len(args.controllers) != len(set(args.controllers)):
        parser.error('controller names must be unique')
    try:
        switch_controllers(args.controllers)
    except subprocess.CalledProcessError as error:
        if error.stderr:
            print(error.stderr.rstrip(), file=sys.stderr)
        print(f'Controller command failed (exit {error.returncode}).', file=sys.stderr)
        return error.returncode or 1
    except (OSError, ValueError) as error:
        print(f'Controller switching failed: {error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
