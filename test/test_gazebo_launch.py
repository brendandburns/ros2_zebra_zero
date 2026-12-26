import importlib.util
from pathlib import Path
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET


@unittest.skipUnless(
    importlib.util.find_spec('launch_ros') and importlib.util.find_spec('xacro'),
    'ROS launch and xacro are required',
)
class GazeboLaunchTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        root = Path(__file__).resolve().parents[1]
        spec = importlib.util.spec_from_file_location(
            'zebra_zero_gazebo_launch', root / 'launch' / 'zebra_zero_gazebo.launch.py'
        )
        cls.launch_file = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.launch_file)
        cls.root = root

    def test_description_uses_selected_config_and_gazebo_hardware(self):
        from launch import LaunchContext

        context = LaunchContext()
        context.launch_configurations['controller_config'] = 'zebra_zero.yaml'
        with patch.object(
            self.launch_file, 'get_package_share_directory', return_value=str(self.root)
        ):
            actions = self.launch_file.create_robot_description(context)
        for action in actions:
            action.execute(context)
        robot = ET.fromstring(context.launch_configurations['robot_desc'])
        self.assertEqual(
            robot.findtext('./ros2_control/hardware/plugin'), 'gz_ros2_control/GazeboSimSystem'
        )
        self.assertEqual(
            robot.findtext('./gazebo/plugin/parameters'),
            context.launch_configurations['controllers_path'],
        )

    def test_launch_uses_gazebo_controller_manager_and_clock(self):
        with patch.object(
            self.launch_file, 'get_package_share_directory', return_value=str(self.root)
        ), patch.object(self.launch_file, 'Node', wraps=self.launch_file.Node) as node:
            self.launch_file.generate_launch_description()
        nodes = [call.kwargs for call in node.call_args_list]
        self.assertFalse(any(item.get('executable') == 'ros2_control_node' for item in nodes))
        spawn = next(item for item in nodes if item.get('executable') == 'create')
        self.assertIn('robot_description', spawn['arguments'])
        bridge = next(item for item in nodes if item.get('executable') == 'parameter_bridge')
        self.assertIn('/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock', bridge['arguments'])
        spawners = [item for item in nodes if item.get('executable') == 'spawner']
        self.assertEqual(len(spawners), 2)
        self.assertTrue(all('--param-file' in item['arguments'] for item in spawners))
        self.assertTrue(any('--inactive' in item['arguments'] for item in spawners))


if __name__ == '__main__':
    unittest.main()
