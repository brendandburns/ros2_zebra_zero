import importlib.util
from pathlib import Path
import subprocess
import unittest
from unittest.mock import patch


path = Path(__file__).resolve().parents[1] / 'scripts' / 'switch_controller.py'
spec = importlib.util.spec_from_file_location('switch_controller', path)
switch_controller = importlib.util.module_from_spec(spec)
spec.loader.exec_module(switch_controller)


class SwitchControllerTest(unittest.TestCase):

    def run_switch(self, output, targets):
        response = subprocess.CompletedProcess([], 0, stdout=output)
        with patch.object(switch_controller.subprocess, 'run', return_value=response) as run:
            switch_controller.switch_controllers(targets)
        return run.call_args_list

    def test_switch_only_deactivates_active_managed_controllers(self):
        calls = self.run_switch(
            '\x1b[92mposition_controller\x1b[0m type \x1b[92mactive\x1b[0m\n'
            'velocity_controller type inactive\n'
            'trajectory_controller type inactive\n'
            'joint_state_broadcaster type active\n',
            ['velocity_controller'])
        self.assertEqual(calls[1].args[0], [
            'ros2', 'control', 'switch_controllers', '--strict',
            '--deactivate', 'position_controller', '--activate', 'velocity_controller'])

    def test_switch_away_from_cartesian_deactivates_both(self):
        calls = self.run_switch(
            'cartesian_motion_controller type active\n'
            'motion_control_handle type active\n'
            'position_controller type inactive\n',
            ['position_controller'])
        self.assertEqual(calls[1].args[0], [
            'ros2', 'control', 'switch_controllers', '--strict',
            '--deactivate', 'cartesian_motion_controller', 'motion_control_handle',
            '--activate', 'position_controller'])

    def test_active_targets_are_left_running(self):
        calls = self.run_switch(
            'cartesian_motion_controller type active\n'
            'motion_control_handle type inactive\n',
            ['cartesian_motion_controller', 'motion_control_handle'])
        self.assertEqual(calls[1].args[0], [
            'ros2', 'control', 'switch_controllers', '--strict',
            '--activate', 'motion_control_handle'])

    def test_deactivate_only_and_noop(self):
        calls = self.run_switch('velocity_controller type active\n', [])
        self.assertEqual(calls[1].args[0], [
            'ros2', 'control', 'switch_controllers', '--strict',
            '--deactivate', 'velocity_controller'])
        self.assertEqual(len(self.run_switch('velocity_controller type inactive\n', [])), 1)
        self.assertEqual(len(self.run_switch('velocity_controller type active\n',
                                             ['velocity_controller'])), 1)

    def test_missing_target_does_not_stop_active_controller(self):
        response = subprocess.CompletedProcess(
            [], 0, stdout='position_controller type active\n')
        with patch.object(switch_controller.subprocess, 'run', return_value=response) as run:
            with self.assertRaises(ValueError):
                switch_controller.switch_controllers(['velocity_controller'])
        self.assertEqual(run.call_count, 1)

    def test_malformed_relevant_state_fails_closed(self):
        response = subprocess.CompletedProcess(
            [], 0, stdout='position_controller type ACTIVE\nvelocity_controller type inactive\n')
        with patch.object(switch_controller.subprocess, 'run', return_value=response) as run:
            with self.assertRaises(ValueError):
                switch_controller.switch_controllers(['velocity_controller'])
        self.assertEqual(run.call_count, 1)

    def test_failed_ros_command_is_reported(self):
        with patch.object(switch_controller.subprocess, 'run',
                          side_effect=subprocess.CalledProcessError(2, 'ros2',
                                                                    stderr='unavailable')):
            with patch('sys.stderr') as stderr:
                self.assertEqual(switch_controller.main(['position_controller']), 2)
        self.assertIn('unavailable', ''.join(call.args[0] for call in stderr.write.call_args_list))

    def test_failed_switch_is_reported(self):
        response = subprocess.CompletedProcess(
            [], 0, stdout='position_controller type inactive\n')
        with patch.object(switch_controller.subprocess, 'run', side_effect=[
                response, subprocess.CalledProcessError(1, 'ros2')]) as run:
            with patch('sys.stderr'):
                self.assertEqual(switch_controller.main(['position_controller']), 1)
        self.assertEqual(run.call_count, 2)

    def test_cli_rejects_missing_or_duplicate_targets(self):
        with patch('sys.stderr'):
            for args in ([], ['a', 'a'], ['--deactivate-only', 'a']):
                with self.subTest(args=args), self.assertRaises(SystemExit):
                    switch_controller.main(args)


if __name__ == '__main__':
    unittest.main()
