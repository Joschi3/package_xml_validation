"""Tests for the <buildtool_depend> rule of Python packages.

Per the ROS 2 rolling "Creating a package" tutorial, an ament_python
package.xml declares no <buildtool_depend>; only
<export><build_type>ament_python</build_type></export> is required.
ament_python is no rosdep key, so a declared one breaks ``rosdep install``.
"""

import tempfile
import unittest
from pathlib import Path
from unittest import mock

import lxml.etree as ET

from package_xml_validation.package_xml_validator import PackageXmlValidator
from package_xml_validation.helpers.validation_steps import (
    BuildToolDependStep,
    ValidationConfig,
)


def _config(**overrides):
    base = {
        "check_only": True,
        "auto_fill_missing_deps": False,
        "check_rosdeps": False,
        "compare_with_cmake": False,
        "strict_cmake_checking": False,
        "missing_deps_only": False,
        "ignore_formatting_errors": False,
    }
    base.update(overrides)
    return ValidationConfig(**base)


def _python_pkg_dir(xml: str) -> Path:
    """Build a directory whose layout pushes ``get_package_type`` to PYTHON_PKG."""
    tmp = Path(tempfile.mkdtemp(prefix="python_buildtool_"))
    (tmp / "setup.py").write_text("from setuptools import setup\nsetup()\n")
    (tmp / "package.xml").write_text(xml, encoding="utf-8")
    return tmp


def _cmake_pkg_dir(xml: str) -> Path:
    tmp = Path(tempfile.mkdtemp(prefix="cmake_buildtool_"))
    (tmp / "CMakeLists.txt").write_text("project(demo)\n")
    (tmp / "package.xml").write_text(xml, encoding="utf-8")
    return tmp


class TestPythonBuildtoolSoftFinding(unittest.TestCase):
    PYTHON_NO_BUILDTOOL = """<?xml version="1.0"?>
<package format="3">
  <name>python_pkg</name>
  <version>0.0.1</version>
  <description>demo</description>
  <maintainer email="a@example.com">Alex</maintainer>
  <license>Apache-2.0</license>
  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
"""

    PYTHON_WRONG_BUILDTOOL = """<?xml version="1.0"?>
<package format="3">
  <name>python_pkg</name>
  <version>0.0.1</version>
  <description>demo</description>
  <maintainer email="a@example.com">Alex</maintainer>
  <license>Apache-2.0</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
"""

    PYTHON_AMENT_PYTHON_BUILDTOOL = PYTHON_WRONG_BUILDTOOL.replace(
        "ament_cmake", "ament_python"
    )

    def test_python_pkg_without_buildtool_is_correct(self):
        pkg = _python_pkg_dir(self.PYTHON_NO_BUILDTOOL)
        root = ET.fromstring(self.PYTHON_NO_BUILDTOOL.encode("utf-8"))
        step = BuildToolDependStep(_config(), formatter=mock.Mock())
        result = step.perform_check(root, str(pkg / "package.xml"))
        self.assertTrue(result.valid)
        self.assertEqual(result.errors, [])
        self.assertEqual(result.critical_errors, [])
        self.assertEqual(result.warnings, [])

    def test_python_pkg_ament_python_buildtool_is_warning(self):
        pkg = _python_pkg_dir(self.PYTHON_AMENT_PYTHON_BUILDTOOL)
        root = ET.fromstring(self.PYTHON_AMENT_PYTHON_BUILDTOOL.encode("utf-8"))
        step = BuildToolDependStep(_config(), formatter=mock.Mock())
        result = step.perform_check(root, str(pkg / "package.xml"))
        self.assertTrue(result.valid)
        self.assertEqual(result.errors, [])
        self.assertEqual(len(result.warnings), 1)
        self.assertIn("ament_python", result.warnings[0])

    def test_python_pkg_wrong_buildtool_is_warning_not_error(self):
        pkg = _python_pkg_dir(self.PYTHON_WRONG_BUILDTOOL)
        root = ET.fromstring(self.PYTHON_WRONG_BUILDTOOL.encode("utf-8"))
        step = BuildToolDependStep(_config(), formatter=mock.Mock())
        result = step.perform_check(root, str(pkg / "package.xml"))
        self.assertTrue(result.valid)
        self.assertEqual(result.errors, [])
        self.assertEqual(len(result.warnings), 1)

    def test_python_pkg_auto_fill_inserts_nothing(self):
        pkg = _python_pkg_dir(self.PYTHON_NO_BUILDTOOL)
        root = ET.fromstring(self.PYTHON_NO_BUILDTOOL.encode("utf-8"))
        formatter = mock.Mock()
        step = BuildToolDependStep(
            _config(check_only=False, auto_fill_missing_deps=True), formatter=formatter
        )
        result = step.perform_check(root, str(pkg / "package.xml"))
        self.assertFalse(result.changed)
        formatter.add_buildtool_depends.assert_not_called()

    def test_python_pkg_auto_fill_removes_ament_python(self):
        pkg = _python_pkg_dir(self.PYTHON_AMENT_PYTHON_BUILDTOOL)
        root = ET.fromstring(self.PYTHON_AMENT_PYTHON_BUILDTOOL.encode("utf-8"))
        formatter = mock.Mock()
        step = BuildToolDependStep(
            _config(check_only=False, auto_fill_missing_deps=True), formatter=formatter
        )
        result = step.perform_check(root, str(pkg / "package.xml"))
        self.assertTrue(result.changed)
        self.assertEqual(root.findall("buildtool_depend"), [])
        formatter.add_buildtool_depends.assert_not_called()

    def test_python_pkg_auto_fill_keeps_other_and_inactive_buildtools(self):
        xml = self.PYTHON_AMENT_PYTHON_BUILDTOOL.replace(
            "  <export>",
            '  <buildtool_depend condition="$ROS_VERSION == 1">catkin</buildtool_depend>\n'
            '  <buildtool_depend condition="$ROS_VERSION == 2">ament_cmake_python</buildtool_depend>\n'
            "  <export>",
        )
        pkg = _python_pkg_dir(xml)
        root = ET.fromstring(xml.encode("utf-8"))
        step = BuildToolDependStep(
            _config(check_only=False, auto_fill_missing_deps=True),
            formatter=mock.Mock(),
        )
        with mock.patch.dict("os.environ", {"ROS_VERSION": "2"}):
            step.perform_check(root, str(pkg / "package.xml"))
        self.assertEqual(
            [(e.text, e.get("condition")) for e in root.findall("buildtool_depend")],
            [
                ("catkin", "$ROS_VERSION == 1"),
                ("ament_cmake_python", "$ROS_VERSION == 2"),
            ],
        )

    def test_full_run_leaves_a_python_pkg_resolvable_by_rosdep(self):
        """Regression: --compare-with-cmake --auto-fill-missing-deps used to
        add <buildtool_depend>ament_python</buildtool_depend>, which
        ``rosdep install`` cannot resolve."""
        pkg = _python_pkg_dir(self.PYTHON_NO_BUILDTOOL)
        validator = PackageXmlValidator(
            check_only=False,
            check_rosdeps=False,
            compare_with_cmake=True,
            auto_fill_missing_deps=True,
            skip_launch_dep_check=True,
        )
        self.assertTrue(validator.check_and_format_files([str(pkg / "package.xml")]))
        root = ET.parse(str(pkg / "package.xml")).getroot()
        self.assertEqual(root.findall("buildtool_depend"), [])

    def test_python_pkg_no_auto_fill_only_warns(self):
        """Without --auto-fill-missing-deps and not in check-only mode, an
        unneeded buildtool of a Python package is a warning, no critical_error."""
        pkg = _python_pkg_dir(self.PYTHON_WRONG_BUILDTOOL)
        root = ET.fromstring(self.PYTHON_WRONG_BUILDTOOL.encode("utf-8"))
        step = BuildToolDependStep(
            _config(check_only=False, auto_fill_missing_deps=False),
            formatter=mock.Mock(),
        )
        result = step.perform_check(root, str(pkg / "package.xml"))
        self.assertTrue(result.valid)
        self.assertEqual(result.critical_errors, [])
        self.assertEqual(len(result.warnings), 1)

    def test_cmake_pkg_missing_buildtool_still_errors(self):
        """Regression: CMake packages must still hard-fail without ament_cmake."""
        cmake_xml = """<?xml version="1.0"?>
<package format="3">
  <name>cmake_pkg</name>
  <version>0.0.1</version>
  <description>demo</description>
  <maintainer email="a@example.com">Alex</maintainer>
  <license>Apache-2.0</license>
  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
"""
        pkg = _cmake_pkg_dir(cmake_xml)
        root = ET.fromstring(cmake_xml.encode("utf-8"))
        step = BuildToolDependStep(_config(), formatter=mock.Mock())
        result = step.perform_check(root, str(pkg / "package.xml"))
        self.assertFalse(result.valid)
        self.assertTrue(any("ament_cmake" in e for e in result.errors))


if __name__ == "__main__":
    unittest.main()
