"""Buildtool dependency validation step."""

from __future__ import annotations

import os
from typing import TYPE_CHECKING

from ..condition_eval import evaluate_condition
from ..logger import get_logger
from ..package_types import PackageType, get_package_type
from ._base import ValidationConfig, ValidationResult, ValidationStep

if TYPE_CHECKING:
    from ..package_types import XmlElement
    from ..pkg_xml_formatter import PackageXmlFormatter


class BuildToolDependStep(ValidationStep):
    """Verify (and optionally insert) the package's ``<buildtool_depend>``.

    Rule: a CMake package needs ``<buildtool_depend>ament_cmake</buildtool_depend>``
    (hard requirement — the package will not build without it); message
    packages additionally need ``rosidl_default_generators``. A Python
    package needs no ``<buildtool_depend>``, as in the rolling "Creating a
    package" tutorial, because ``<export><build_type>`` selects the build.
    ``ament_python`` is no rosdep key, so declaring it breaks
    ``rosdep install``. A declared ``ament_python`` or ``ament_cmake`` is
    reported as a warning. Manifest-only packages (UNKNOWN type) are
    skipped with a warning rather than auto-filled.

    Reads: ``root``, plus ``CMakeLists.txt``/``setup.py`` siblings via
    ``get_package_type``. Mutates only when ``auto_fill_missing_deps=True``,
    adding the required tags or removing the unneeded Python ones;
    otherwise emits a critical error (CMake/msg) or a warning (Python).
    Skipped when ``missing_deps_only=True``.
    """

    name = "Build tool dependency"

    def __init__(
        self, config: ValidationConfig, formatter: PackageXmlFormatter
    ) -> None:
        """Initialize buildtool dependency validation step."""
        super().__init__(config)
        self.formatter = formatter
        self._logger = get_logger(__name__)

    def perform_check(self, root: XmlElement, xml_file: str) -> ValidationResult:
        """Validate and optionally fix buildtool dependency tags."""
        result = ValidationResult(root=root)
        if self.config.missing_deps_only:
            return result

        pkg_type, is_msg_pkg = get_package_type(xml_file)
        # Manifest-only package: no signal to pick a buildtool. Skip rather
        # than silently auto-filling ament_cmake.
        if pkg_type == PackageType.UNKNOWN:
            pkg_name = os.path.basename(os.path.dirname(xml_file))
            result.warnings.append(
                f"Skipping buildtool check for {pkg_name}/package.xml: "
                "neither CMakeLists.txt nor setup.py present."
            )
            return result

        # REP-149: a <buildtool_depend> with a condition that evaluates to
        # False is not active and therefore doesn't satisfy the rule.
        active = [
            tool
            for tool in root.findall("buildtool_depend")
            if not self.config.evaluate_conditions
            or evaluate_condition(tool.get("condition"), logger=self._logger)
        ]
        buildtool = [tool.text for tool in active]
        pkg_name = os.path.basename(os.path.dirname(xml_file))
        if pkg_type == PackageType.PYTHON_PKG:
            return self._check_python_buildtool(root, pkg_name, active, result)

        required = []
        if pkg_type == PackageType.CMAKE_PKG:
            required.append(PackageType.CMAKE_PKG.value)
        if is_msg_pkg:
            required.append(PackageType.MSG_PKG.value)
        if all(tool in buildtool for tool in required):
            return result

        corrected_buildtool_str = " ".join(
            f"<buildtool_depend>{tool}</buildtool_depend>" for tool in required
        )

        if self.config.check_only:
            if len(buildtool) == 0:
                msg = (
                    f"Missing <buildtool_depend> tag in {pkg_name}/package.xml. "
                    f"Please include {corrected_buildtool_str}."
                )
            else:
                msg = (
                    f"Incorrect <buildtool_depend> in {pkg_name}/package.xml. "
                    f"Expected {corrected_buildtool_str}, found {buildtool}."
                )
            result.errors.append(msg)
            result.valid = False
            return result

        if not self.config.auto_fill_missing_deps:
            result.critical_errors.append(
                f"Cannot auto-fill missing <buildtool_depend> in "
                f"{pkg_name}/package.xml. Please add it manually."
            )
            result.valid = False
            return result

        self.formatter.add_buildtool_depends(root, required)
        result.warnings.append(
            f"Auto-filling {corrected_buildtool_str} in {pkg_name}/package.xml."
        )
        result.changed = True
        result.valid = False
        return result

    def _check_python_buildtool(
        self,
        root: XmlElement,
        pkg_name: str,
        active: list[XmlElement],
        result: ValidationResult,
    ) -> ValidationResult:
        """A Python package builds from <export><build_type> and needs no
        <buildtool_depend>. ament_python is no rosdep key, so declaring it
        breaks ``rosdep install``, and ament_cmake is the wrong build tool.
        Both are warnings, removed with ``auto_fill_missing_deps``."""
        unneeded = [
            tool
            for tool in active
            if tool.text in (PackageType.PYTHON_PKG.value, PackageType.CMAKE_PKG.value)
        ]
        if not unneeded:
            return result
        names = [tool.text for tool in unneeded]
        if self.config.check_only or not self.config.auto_fill_missing_deps:
            result.warnings.append(
                f"Unneeded <buildtool_depend> {names} in {pkg_name}/package.xml. "
                "A Python package needs none, and ament_python is no rosdep key."
            )
            return result
        for tool in unneeded:
            root.remove(tool)
        result.warnings.append(
            f"Removing <buildtool_depend> {names} from {pkg_name}/package.xml."
        )
        result.changed = True
        result.valid = False
        return result
