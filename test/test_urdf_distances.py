import importlib.util
import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET


class UrdfDistanceTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        path = Path(__file__).resolve().parents[1] / 'urdf' / 'arm.urdf.xacro'
        cls.robot = ET.parse(path).getroot()

    def joint(self, name):
        joint = self.robot.find(f'./joint[@name="{name}"]')
        self.assertIsNotNone(joint, name)
        return joint

    def origin(self, joint):
        origin = joint.find('origin')
        self.assertIsNotNone(origin)
        self.assertEqual(origin.get('rpy'), '0 0 0')
        return tuple(float(value) for value in origin.get('xyz').split())

    def test_visual_meshes_use_service_and_collision_meshes_remain_local(self):
        visuals = {
            mesh.get('filename') for mesh in self.robot.findall('./link/visual/geometry/mesh')
        }
        collisions = {
            mesh.get('filename') for mesh in self.robot.findall('./link/collision/geometry/mesh')
        }
        service_prefix = '$(arg visual_mesh_prefix)'
        package_prefix = 'package://'
        self.assertEqual(
            self.robot.find('./{http://www.ros.org/wiki/xacro}arg'
                            '[@name="visual_mesh_prefix"]').get('default'),
            'service:///resource_provider:',
        )
        self.assertTrue(visuals)
        self.assertTrue(all(uri.startswith(service_prefix) for uri in visuals))
        self.assertTrue(all(uri.startswith(package_prefix) for uri in collisions))
        self.assertEqual(
            {uri.removeprefix(service_prefix) for uri in visuals},
            {uri.removeprefix(package_prefix) for uri in collisions},
        )

    def test_upper_arm_length(self):
        second = self.joint('second_joint')
        third = self.joint('third_joint')
        self.assertEqual(third.find('parent').get('link'), 'second_link')
        self.assertEqual(third.find('axis').get('xyz'), '0 -1 0')
        offset = self.origin(third)
        axis = tuple(float(value) for value in second.find('axis').get('xyz').split())
        self.assertAlmostEqual(sum(a * b for a, b in zip(offset, axis)), 0.0)
        self.assertAlmostEqual(math.dist((0, 0, 0), offset), 0.2794)

    def test_wrist_and_end_frame_distances(self):
        fourth = self.joint('fourth_joint')
        fifth = self.joint('fifth_joint')
        sixth = self.joint('sixth_joint')
        end = self.joint('dh_end_joint')
        self.assertEqual(fourth.find('parent').get('link'), 'third_link')
        self.assertEqual(fifth.find('parent').get('link'), 'fourth_link')
        self.assertEqual(sixth.find('parent').get('link'), 'fifth_link')
        self.assertEqual(end.find('parent').get('link'), 'sixth_link')
        self.assertEqual(end.find('child').get('link'), 'dh_end_link')
        self.assertEqual(end.get('type'), 'fixed')

        # These offsets lie along the rotating joint axes, so their sums are
        # invariant under joint 4 and joint 6 rotation respectively.
        self.assertEqual(fourth.find('axis').get('xyz'), '0 0 1')
        self.assertEqual(fifth.find('axis').get('xyz'), '0 1 0')
        self.assertEqual(sixth.find('axis').get('xyz'), '0 0 1')
        fourth_offset, fifth_offset = self.origin(fourth), self.origin(fifth)
        sixth_offset, end_offset = self.origin(sixth), self.origin(end)
        for offset in (fourth_offset, fifth_offset, sixth_offset, end_offset):
            self.assertEqual(offset[:2], (0.0, 0.0))
        self.assertAlmostEqual(fourth_offset[2] + fifth_offset[2], 0.2286)
        self.assertAlmostEqual(sixth_offset[2] + end_offset[2], 0.156)


@unittest.skipUnless(importlib.util.find_spec('xacro'), 'xacro is not installed')
class GazeboDescriptionTest(unittest.TestCase):

    def description(self, mappings):
        import xacro
        path = Path(__file__).resolve().parents[1] / 'urdf' / 'arm.urdf.xacro'
        return ET.fromstring(xacro.process_file(str(path), mappings=mappings).toxml())

    def test_simulation_uses_gazebo_hardware_plugin_and_local_meshes(self):
        robot = self.description({
            'ros2_control_hardware_type': 'gz',
            'gazebo_controllers': '/tmp/controllers.yaml',
            'visual_mesh_prefix': 'package://',
        })
        self.assertEqual(
            robot.findtext('./ros2_control/hardware/plugin'), 'gz_ros2_control/GazeboSimSystem'
        )
        plugin = robot.find('./gazebo/plugin')
        self.assertEqual(plugin.get('name'), 'gz_ros2_control::GazeboSimROS2ControlPlugin')
        self.assertEqual(plugin.findtext('parameters'), '/tmp/controllers.yaml')
        meshes = robot.findall('./link/visual/geometry/mesh')
        self.assertTrue(meshes)
        self.assertTrue(all(mesh.get('filename').startswith('package://') for mesh in meshes))
        self.assertEqual(len(robot.findall('./ros2_control/joint')), 6)

    def test_real_and_mock_descriptions_do_not_load_gazebo(self):
        for hardware, plugin in (
            ('zebra', 'zebra_zero/RobotSystem'),
            ('mock_components', 'mock_components/GenericSystem'),
        ):
            with self.subTest(hardware=hardware):
                robot = self.description({'ros2_control_hardware_type': hardware})
                self.assertEqual(robot.findtext('./ros2_control/hardware/plugin'), plugin)
                self.assertIsNone(robot.find('./gazebo/plugin'))
                self.assertTrue(all(
                    mesh.get('filename').startswith('service:///resource_provider:')
                    for mesh in robot.findall('./link/visual/geometry/mesh')
                ))


if __name__ == '__main__':
    unittest.main()
