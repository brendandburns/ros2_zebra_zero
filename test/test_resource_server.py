import importlib.util
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET


@unittest.skipUnless(
    importlib.util.find_spec('rclpy')
    and importlib.util.find_spec('resource_retriever_interfaces'),
    'ROS resource service dependencies are not installed',
)
class ResourceServerTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        import rclpy
        from resource_retriever_interfaces.srv import GetResource

        cls.rclpy = rclpy
        cls.service_type = GetResource
        rclpy.init()
        cls.node = rclpy.create_node('resource_server_test_client')
        namespace = f'/resource_server_test_{os.getpid()}'
        cls.client = cls.node.create_client(GetResource, f'{namespace}/resource_provider')
        cls.server = subprocess.Popen(
            [
                'ros2', 'run', 'zebra_zero', 'robot_resource_server',
                '--ros-args', '-r', f'__ns:={namespace}',
            ],
        )
        if not cls.client.wait_for_service(timeout_sec=15):
            cls.tearDownClass()
            raise RuntimeError('resource server did not start')

    @classmethod
    def tearDownClass(cls):
        cls.server.terminate()
        try:
            cls.server.wait(timeout=10)
        except subprocess.TimeoutExpired:
            cls.server.kill()
            cls.server.wait()
        cls.node.destroy_node()
        cls.rclpy.shutdown()

    def request(self, path, etag=''):
        request = self.service_type.Request()
        request.path = path
        request.etag = etag
        future = self.client.call_async(request)
        self.rclpy.spin_until_future_complete(self.node, future, timeout_sec=10)
        self.assertTrue(future.done(), f'request timed out: {path}')
        self.assertIsNone(future.exception())
        return future.result()

    def test_arm_meshes_and_missing_resource(self):
        from ament_index_python.packages import get_package_share_directory
        import xacro

        share = Path(get_package_share_directory('zebra_zero'))
        document = xacro.process_file(str(share / 'urdf' / 'arm.urdf.xacro'))
        root = ET.fromstring(document.toxml())
        uris = {
            mesh.attrib['filename'] for mesh in root.findall('./link/visual/geometry/mesh')
        }
        self.assertTrue(uris)
        for uri in uris:
            with self.subTest(uri=uri):
                prefix = 'service:///resource_provider:'
                self.assertTrue(uri.startswith(prefix + 'zebra_zero/'))
                key = uri.removeprefix(prefix)
                expected = (share / key.removeprefix('zebra_zero/')).read_bytes()
                for path in ('package://' + key, key):
                    response = self.request(path)
                    self.assertEqual(response.status_code, self.service_type.Response.OK)
                    self.assertEqual(bytes(response.body), expected)
                    cached = self.request(path, response.etag)
                    self.assertEqual(cached.status_code, self.service_type.Response.NOT_MODIFIED)

        missing = self.request('zebra_zero/urdf/not-found.stl')
        self.assertEqual(missing.status_code, self.service_type.Response.ERROR)

    def test_missing_mesh_prevents_startup(self):
        from ament_index_python.packages import get_package_prefix

        executable = (
            Path(get_package_prefix('zebra_zero')) / 'lib' / 'zebra_zero' / 'robot_resource_server'
        )
        with tempfile.TemporaryDirectory() as directory:
            prefix = Path(directory)
            index = prefix / 'share' / 'ament_index' / 'resource_index' / 'packages'
            index.mkdir(parents=True)
            (index / 'zebra_zero').touch()
            (prefix / 'share' / 'zebra_zero').mkdir()
            environment = os.environ.copy()
            environment['AMENT_PREFIX_PATH'] = directory
            result = subprocess.run(
                [str(executable)], env=environment, capture_output=True, text=True, timeout=10,
            )
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('Failed to retrieve mesh', result.stderr)


if __name__ == '__main__':
    unittest.main()
