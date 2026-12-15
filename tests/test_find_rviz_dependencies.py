import os
import shutil
import tempfile
import textwrap
import unittest
from unittest.mock import patch

from package_xml_validation.helpers.find_rviz_dependencies import scan_rviz_files
from package_xml_validation.package_xml_validator import PackageXmlValidator

RVIZ_CONFIG = textwrap.dedent(
    """\
    Panels:
      - Class: rviz_common/Displays
        Name: Displays
    Visualization Manager:
      Class: ""
      Displays:
        - Class: rviz_default_plugins/PointCloud2
          Transport: {transport}
        - Class: {plugin}
      Tools:
        - Class: rviz_default_plugins/Interact
    """
)


class RvizTestCase(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp(prefix="rviz_deps_")
        self.prefix = os.path.join(self.root, "install")

    def tearDown(self):
        shutil.rmtree(self.root)

    def write(self, path, text):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            f.write(text)

    def register(self, base, package, lookup_names):
        """Install ``package`` into the fake prefix as a pluginlib provider for ``base``."""
        classes = "".join(f'  <class name="{n}" type="X"/>\n' for n in lookup_names)
        relative = os.path.join("share", package, "plugins.xml")
        self.write(
            os.path.join(self.prefix, relative),
            f'<library path="{package}">\n{classes}</library>\n',
        )
        self.write(
            os.path.join(
                self.prefix,
                "share",
                "ament_index",
                "resource_index",
                f"{base}__pluginlib__plugin",
                package,
            ),
            relative,
        )

    def rviz_package(self, name, plugin, transport="raw"):
        pkg = os.path.join(self.root, "src", name)
        self.write(
            os.path.join(pkg, "rviz", "view.rviz"),
            RVIZ_CONFIG.format(plugin=plugin, transport=transport),
        )
        return pkg


class TestScanRvizFiles(RvizTestCase):
    def test_class_resolves_to_the_package_registering_it(self):
        self.register(
            "rviz_common",
            "moveit_ros_visualization",
            ["moveit_rviz_plugin/MotionPlanning"],
        )
        pkg = self.rviz_package("app", "moveit_rviz_plugin/MotionPlanning")

        scan = scan_rviz_files(pkg, self.prefix)

        self.assertEqual({"moveit_ros_visualization", "rviz2"}, scan.packages)
        self.assertEqual([], scan.warnings)

    def test_unindexed_class_falls_back_to_its_prefix_with_a_warning(self):
        pkg = self.rviz_package("app", "map_bag_rviz_plugin/MapBag")

        scan = scan_rviz_files(pkg, self.prefix)

        self.assertEqual({"map_bag_rviz_plugin", "rviz2"}, scan.packages)
        self.assertEqual(1, len(scan.warnings))
        self.assertIn("map_bag_rviz_plugin/MapBag", scan.warnings[0])

    def test_transport_resolves_through_the_point_cloud_transport_index(self):
        self.register(
            "point_cloud_transport",
            "cloudini_ros",
            [
                "point_cloud_transport/cloudini_pub",
                "point_cloud_transport/cloudini_sub",
            ],
        )
        pkg = self.rviz_package(
            "app", "rviz_default_plugins/Grid", transport="cloudini"
        )

        scan = scan_rviz_files(pkg, self.prefix)

        self.assertEqual({"cloudini_ros", "rviz2"}, scan.packages)
        self.assertEqual([], scan.warnings)

    def test_unindexed_transport_is_reported_not_guessed(self):
        pkg = self.rviz_package(
            "app", "rviz_default_plugins/Grid", transport="cloudini"
        )

        scan = scan_rviz_files(pkg, self.prefix)

        self.assertEqual({"rviz2"}, scan.packages)
        self.assertEqual(1, len(scan.warnings))
        self.assertIn("cloudini", scan.warnings[0])

    def test_nested_packages_and_hidden_folders_are_not_scanned(self):
        pkg = self.rviz_package("app", "rviz_default_plugins/Grid")
        self.write(os.path.join(pkg, "nested", "package.xml"), "<package/>")
        self.write(
            os.path.join(pkg, "nested", "view.rviz"),
            RVIZ_CONFIG.format(plugin="nested_plugin/X", transport="raw"),
        )
        self.write(
            os.path.join(pkg, ".git", "view.rviz"),
            RVIZ_CONFIG.format(plugin="hidden_plugin/X", transport="raw"),
        )

        self.assertEqual({"rviz2"}, scan_rviz_files(pkg, self.prefix).packages)


class TestValidatorChecksRvizDependencies(RvizTestCase):
    def manifest(self, name, exec_deps):
        deps = "".join(f"  <exec_depend>{d}</exec_depend>\n" for d in exec_deps)
        return (
            '<?xml version="1.0"?>\n'
            '<?xml-model href="http://download.ros.org/schema/package_format3.xsd" '
            'schematypens="http://www.w3.org/2001/XMLSchema"?>\n'
            '<package format="3">\n'
            f"  <name>{name}</name>\n"
            "  <version>0.0.0</version>\n"
            "  <description>Test package</description>\n"
            '  <maintainer email="test@example.com">Test</maintainer>\n'
            "  <license>MIT</license>\n"
            "  <buildtool_depend>ament_cmake</buildtool_depend>\n"
            f"{deps}"
            "  <export>\n"
            "    <build_type>ament_cmake</build_type>\n"
            "  </export>\n"
            "</package>\n"
        )

    def validate(self, exec_deps):
        self.register(
            "rviz_common", "map_bag_rviz_plugin", ["map_bag_rviz_plugin/MapBag"]
        )
        pkg = self.rviz_package("app", "map_bag_rviz_plugin/MapBag")
        self.write(os.path.join(pkg, "package.xml"), self.manifest("app", exec_deps))
        validator = PackageXmlValidator(check_only=True, check_rosdeps=False)
        with patch.dict(os.environ, {"AMENT_PREFIX_PATH": self.prefix}):
            with self.assertLogs(
                "package_xml_validation.package_xml_validator"
            ) as logs:
                valid = validator.check_and_format([pkg])
        missing = [one for one in logs.output if "Missing <exec_depend>" in one]
        return valid, missing

    def test_undeclared_rviz_plugin_package_is_missing(self):
        valid, missing = self.validate(["rviz2"])

        self.assertFalse(valid)
        self.assertEqual(1, len(missing))
        self.assertIn("map_bag_rviz_plugin", missing[0])

    def test_declared_rviz_plugin_package_and_rviz2_are_enough(self):
        valid, missing = self.validate(["map_bag_rviz_plugin", "rviz2"])

        self.assertTrue(valid)
        self.assertEqual([], missing)


if __name__ == "__main__":
    unittest.main()
