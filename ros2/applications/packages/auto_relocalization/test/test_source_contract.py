# Copyright 2026 LucSys Robotics
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy at http://www.apache.org/licenses/LICENSE-2.0
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Static install/interface checks; never import or run a ROS node."""

import ast
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]


def value(node):
    """Read only the literal/string-addition subset in setup metadata."""
    if isinstance(node, ast.Name) and node.id == 'package_name':
        return 'auto_relocalization'
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        return value(node.left) + value(node.right)
    if isinstance(node, (ast.List, ast.Tuple)):
        return [value(item) for item in node.elts]
    return ast.literal_eval(node)


class SourceContract(unittest.TestCase):
    """Check failures that would prevent the documented installed entry."""

    def setUp(self):
        """Parse the source without importing supplier code."""
        self.node = ast.parse(
            (ROOT / 'auto_relocalization/simple_relocalization.py').read_text())
        setup = ast.parse((ROOT / 'setup.py').read_text())
        self.setup = next(
            node for node in ast.walk(setup)
            if isinstance(node, ast.Call)
            and isinstance(node.func, ast.Name) and node.func.id == 'setup')
        self.metadata = {item.arg: item.value for item in self.setup.keywords}
        self.manifest = ET.parse(ROOT / 'package.xml').getroot()

    def test_installed_configuration_and_license(self):
        """Require launch/config/license files in the installed share tree."""
        data = dict(value(self.metadata['data_files']))
        prefix = 'share/auto_relocalization'
        self.assertIn('config/relocalization.yaml', data[prefix + '/config'])
        self.assertIn('LICENSE', data[prefix])
        self.assertIn('launch/auto_relocalization.launch.py', data[prefix + '/launch'])
        for files in data.values():
            for name in files:
                self.assertTrue((ROOT / name).is_file(), name)

    def test_launch_dependencies_declared(self):
        """Require actual launch imports, not just node runtime packages."""
        deps = {item.text for item in self.manifest
                if item.tag in ('depend', 'exec_depend', 'buildtool_depend')}
        self.assertTrue({'ament_python', 'launch', 'launch_ros',
                         'ament_index_python', 'rclpy', 'geometry_msgs',
                         'sensor_msgs', 'nav_msgs', 'python3-opencv',
                         'python3-yaml', 'python3-numpy'} <= deps)

    def test_entry_point_resolves_to_retained_module(self):
        """Prevent a pruned module from leaving a broken console script."""
        entries = value(self.metadata['entry_points'])['console_scripts']
        for entry in entries:
            target = entry.split('=', 1)[1].strip()
            module, function = target.split(':')
            tree = ast.parse((ROOT / (module.replace('.', '/') + '.py')).read_text())
            self.assertIn(function, {n.name for n in tree.body
                                     if isinstance(n, ast.FunctionDef)})

    def test_only_pose_publisher(self):
        """Assert the documented publisher contract without running ROS."""
        publishers = [n for n in ast.walk(self.node)
                      if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
                      and n.func.attr == 'create_publisher']
        self.assertEqual(len(publishers), 1)
        self.assertEqual(publishers[0].args[0].id, 'PoseWithCovarianceStamped')

    def test_launch_has_no_map_argument(self):
        """Keep the README override route honest for this launch file."""
        source = (ROOT / 'launch/auto_relocalization.launch.py').read_text()
        tree = ast.parse(source)
        self.assertNotIn('DeclareLaunchArgument', source)
        strings = {n.value for n in ast.walk(tree)
                   if isinstance(n, ast.Constant) and isinstance(n.value, str)}
        self.assertTrue({'config', 'relocalization.yaml',
                         'auto_relocalization', 'simple_relocalization'} <= strings)

    def test_all_python_parses(self):
        """Check source syntax without importing dependencies or writing pyc."""
        for path in ROOT.rglob('*.py'):
            ast.parse(path.read_text(), filename=str(path))


if __name__ == '__main__':
    unittest.main()
