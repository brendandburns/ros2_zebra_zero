import importlib.util
import math
from pathlib import Path
import struct
import tempfile
import unittest
from unittest import mock
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location(
    'estimate_inertias', ROOT / 'scripts' / 'estimate_inertias.py')
estimator = importlib.util.module_from_spec(spec)
spec.loader.exec_module(estimator)


class UrdfInertiaTest(unittest.TestCase):

    def test_closed_hollow_cylinder(self):
        radius, length = 0.0375, 0.025
        shape = ET.fromstring(f'<cylinder radius="{radius}" length="{length}"/>')
        mass, inertia = estimator.primitive_shell(shape)
        inner_radius = radius - estimator.THICKNESS
        inner_length = length - 2 * estimator.THICKNESS
        outer_mass = estimator.DENSITY * math.pi * radius ** 2 * length
        inner_mass = estimator.DENSITY * math.pi * inner_radius ** 2 * inner_length
        self.assertAlmostEqual(mass, outer_mass - inner_mass)
        self.assertAlmostEqual(
            inertia[2], (outer_mass * radius ** 2 - inner_mass * inner_radius ** 2) / 2)

    def test_triangle_shell_centroid_and_rotated_inertia(self):
        triangles = [
            ((0, 0, 0), (2, 0, 0), (2, 1, 0)),
            ((0, 0, 0), (2, 1, 0), (0, 1, 0)),
        ]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'rectangle.stl'
            with path.open('wb') as mesh:
                mesh.write(bytes(80) + struct.pack('<I', len(triangles)))
                for triangle in triangles:
                    vertices = [coordinate for vertex in triangle for coordinate in vertex]
                    mesh.write(struct.pack('<12fH', 0, 0, 1, *vertices, 0))
            mass, center, inertia = estimator.mesh_shell(
                path, (1, 1, 1), estimator.rotation((0, 0, math.pi / 2)), (3, 4, 5))

        self.assertAlmostEqual(mass, 2 * estimator.THICKNESS * estimator.DENSITY)
        for actual, expected in zip(center, (2.5, 5, 5)):
            self.assertAlmostEqual(actual, expected)
        for actual, expected in zip(
                (inertia[0][0], inertia[1][1], inertia[2][2]),
                (mass / 3, mass / 12, 5 * mass / 12)):
            self.assertAlmostEqual(actual, expected)
        self.assertAlmostEqual(inertia[0][1], 0)

    def test_motor_mass_is_assigned_to_the_specified_links(self):
        robot = ET.parse(ROOT / 'urdf' / 'arm.urdf.xacro').getroot()
        links = [link for link in robot.findall('link') if link.find('inertial') is not None]
        scale = estimator.structure_scale(links)
        for name, count in (('second_link', 4), ('third_link', 2)):
            with self.subTest(link=name):
                link = robot.find(f'./link[@name="{name}"]')
                with_motors = estimator.estimate(link, scale)
                with mock.patch.dict(estimator.MOTORS, {}, clear=True):
                    without_motors = estimator.estimate(link, scale)
                self.assertAlmostEqual(
                    with_motors[0] - without_motors[0], count * 42 * 0.028349523125)
                self.assertEqual(with_motors[1], without_motors[1])
                for i in range(3):
                    self.assertGreater(with_motors[2][i][i], without_motors[2][i][i])

    def test_total_urdf_mass_matches_25_pounds(self):
        robot = ET.parse(ROOT / 'urdf' / 'arm.urdf.xacro').getroot()
        mass = sum(float(link.find('inertial/mass').get('value'))
                   for link in robot.findall('link') if link.find('inertial') is not None)
        self.assertAlmostEqual(mass, 25 * 0.45359237, places=7)

    def test_urdf_matches_estimates_and_has_physical_inertias(self):
        robot = ET.parse(ROOT / 'urdf' / 'arm.urdf.xacro').getroot()
        links = [link for link in robot.findall('link') if link.find('inertial') is not None]
        self.assertEqual(len(links), 7)
        scale = estimator.structure_scale(links)
        for link in links:
            with self.subTest(link=link.get('name')):
                mass, center, tensor = estimator.estimate(link, scale)
                inertial = link.find('inertial')
                self.assertAlmostEqual(float(inertial.find('mass').get('value')), mass, places=7)
                origin = inertial.find('origin')
                self.assertEqual(origin.get('rpy'), '0 0 0')
                for actual, expected in zip(
                        map(float, origin.get('xyz').split()), center):
                    self.assertAlmostEqual(actual, expected, places=7)
                values = inertial.find('inertia')
                for i, j in ((0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2)):
                    key = f'i{"xyz"[i]}{"xyz"[j]}'
                    self.assertAlmostEqual(float(values.get(key)), tensor[i][j], places=7)

                # The covariance implied by a physical inertia must be positive definite.
                covariance = [[sum(tensor[k][k] for k in range(3)) / 2 *
                               (i == j) - tensor[i][j] for j in range(3)]
                              for i in range(3)]
                a, b, c = covariance[0]
                _, d, e = covariance[1]
                _, _, f = covariance[2]
                self.assertGreater(mass, 0)
                self.assertGreater(a, 0)
                self.assertGreater(a * d - b * b, 0)
                self.assertGreater(a * (d * f - e * e) - b * (b * f - c * e) +
                                   c * (b * e - c * d), 0)


if __name__ == '__main__':
    unittest.main()
