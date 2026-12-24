import importlib.util
from pathlib import Path
import unittest
from unittest.mock import patch


@unittest.skipUnless(importlib.util.find_spec('launch_ros'), 'ROS launch is not installed')
class RobotDescriptionParameterTest(unittest.TestCase):

    def test_launch_starts_resource_server(self):
        path = Path(__file__).resolve().parents[1] / 'launch' / 'zebra_zero.launch.py'
        spec = importlib.util.spec_from_file_location('zebra_zero_launch', path)
        launch_file = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(launch_file)

        real_node = launch_file.Node
        servers = []

        def capture_node(*args, **kwargs):
            action = real_node(*args, **kwargs)
            if (kwargs.get('package') == 'zebra_zero'
                    and kwargs.get('executable') == 'robot_resource_server'):
                servers.append(action)
            return action

        with patch.object(launch_file, 'Node', side_effect=capture_node):
            description = launch_file.generate_launch_description()
        self.assertEqual(len(servers), 1)
        self.assertIn(servers[0], description.entities)

    def test_description_is_evaluated_as_string(self):
        from launch import LaunchContext
        from launch_ros.utilities import evaluate_parameters, normalize_parameters

        path = Path(__file__).resolve().parents[1] / 'launch' / 'zebra_zero.launch.py'
        spec = importlib.util.spec_from_file_location('zebra_zero_launch', path)
        launch_file = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(launch_file)

        with patch.object(launch_file, 'Node', wraps=launch_file.Node) as node:
            launch_file.generate_launch_description()
        publisher = next(
            call for call in node.call_args_list
            if call.kwargs.get('package') == 'robot_state_publisher'
        )
        context = LaunchContext()
        xml = '<robot name="test"><!-- YAML-sensitive: value --></robot>'
        context.launch_configurations['robot_desc'] = xml
        parameters = normalize_parameters(publisher.kwargs['parameters'])

        self.assertEqual(evaluate_parameters(context, parameters)[0]['robot_description'], xml)

    def test_spawners_receive_controller_parameters(self):
        path = Path(__file__).resolve().parents[1] / 'launch' / 'zebra_zero.launch.py'
        spec = importlib.util.spec_from_file_location('zebra_zero_launch', path)
        launch_file = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(launch_file)

        with patch.object(launch_file, 'Node', wraps=launch_file.Node) as node:
            launch_file.generate_launch_description()
        manager = next(
            call for call in node.call_args_list
            if call.kwargs.get('package') == 'controller_manager'
            and call.kwargs.get('executable') == 'ros2_control_node'
        )
        controller_config = manager.kwargs['parameters'][1]
        spawners = [
            call for call in node.call_args_list
            if call.kwargs.get('package') == 'controller_manager'
            and call.kwargs.get('executable') == 'spawner'
        ]
        self.assertEqual(len(spawners), 2)
        for spawner in spawners:
            arguments = spawner.kwargs['arguments']
            self.assertIs(arguments[arguments.index('--param-file') + 1], controller_config)


if __name__ == '__main__':
    unittest.main()
