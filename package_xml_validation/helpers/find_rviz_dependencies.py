"""Packages an RViz config needs at runtime.

An ``.rviz`` file names its plugins as ``Class: <lookup name>`` and the point cloud transport of a
PointCloud2 display as ``Transport: <name>``. RViz loads both through pluginlib, so the package
that provides them is read from the pluginlib resource index on ``AMENT_PREFIX_PATH``. A lookup
name is not always prefixed with its package, ``moveit_rviz_plugin/MotionPlanning`` ships in
``moveit_ros_visualization``.
"""

from __future__ import annotations

import os
from dataclasses import dataclass, field
from functools import lru_cache
from typing import Any

import lxml.etree as ET
import yaml

RVIZ_PLUGIN_BASE = "rviz_common"
POINT_CLOUD_TRANSPORT_BASE = "point_cloud_transport"

#: Packages every rviz2 install brings, so declaring ``rviz2`` covers them.
RVIZ2 = "rviz2"
RVIZ2_BUNDLED = frozenset(
    {"rviz_common", "rviz_default_plugins", "point_cloud_transport"}
)


@dataclass
class RvizScan:
    packages: set[str] = field(default_factory=set)
    warnings: list[str] = field(default_factory=list)


def _plugin_xml_paths(prefix: str, base_package: str) -> list[tuple[str, str]]:
    """``(package, plugin xml)`` for every package registering plugins of ``base_package``."""
    index = os.path.join(
        prefix,
        "share",
        "ament_index",
        "resource_index",
        f"{base_package}__pluginlib__plugin",
    )
    if not os.path.isdir(index):
        return []
    paths = []
    for package in sorted(os.listdir(index)):
        with open(os.path.join(index, package), encoding="utf-8") as f:
            for line in f.read().splitlines():
                if line.strip():
                    paths.append((package, os.path.join(prefix, line.strip())))
    return paths


@lru_cache(maxsize=None)
def plugin_providers(base_package: str, ament_prefix_path: str) -> dict[str, str]:
    """Map each pluginlib lookup name registered for ``base_package`` to its package.

    Earlier prefixes overlay later ones, as they do when pluginlib loads the class.
    """
    providers: dict[str, str] = {}
    for prefix in ament_prefix_path.split(os.pathsep):
        if not prefix:
            continue
        for package, xml_path in _plugin_xml_paths(prefix, base_package):
            if not os.path.isfile(xml_path):
                continue
            for cls in ET.parse(xml_path).getroot().iter("class"):
                name = cls.get("name") or cls.get("type")
                if name:
                    providers.setdefault(name, package)
    return providers


def _collect(node: Any, key: str, found: set[str]) -> None:
    if isinstance(node, dict):
        for k, v in node.items():
            if k == key and isinstance(v, str) and v:
                found.add(v)
            else:
                _collect(v, key, found)
    elif isinstance(node, list):
        for item in node:
            _collect(item, key, found)


def _rviz_files(package_dir: str) -> list[str]:
    files: list[str] = []
    for root, dirs, names in os.walk(package_dir):
        dirs[:] = [
            d
            for d in dirs
            if not d.startswith(".")
            and not os.path.isfile(os.path.join(root, d, "package.xml"))
        ]
        files.extend(os.path.join(root, n) for n in names if n.endswith(".rviz"))
    return files


def _bundled_as_rviz2(package: str) -> str:
    return RVIZ2 if package in RVIZ2_BUNDLED else package


def scan_rviz_files(package_dir: str, ament_prefix_path: str | None = None) -> RvizScan:
    """Packages the ``.rviz`` files of the package in ``package_dir`` load plugins from.

    A class missing from the index is assumed to come from the package its lookup name is
    prefixed with, and reported as a warning. A transport missing from the index is only
    reported, its name says nothing about its package.
    """
    if ament_prefix_path is None:
        ament_prefix_path = os.environ.get("AMENT_PREFIX_PATH", "")
    classes: set[str] = set()
    transports: set[str] = set()
    for path in _rviz_files(package_dir):
        with open(path, encoding="utf-8") as f:
            config = yaml.safe_load(f)
        _collect(config, "Class", classes)
        _collect(config, "Transport", transports)

    scan = RvizScan()
    if not classes and not transports:
        return scan
    rviz_plugins = plugin_providers(RVIZ_PLUGIN_BASE, ament_prefix_path)
    unindexed_classes = []
    for cls in sorted(classes):
        if "/" not in cls:
            continue
        prefix = cls.split("/", 1)[0]
        package = rviz_plugins.get(cls)
        if package is None and prefix not in RVIZ2_BUNDLED:
            unindexed_classes.append(cls)
        scan.packages.add(_bundled_as_rviz2(package or prefix))
    if unindexed_classes:
        scan.warnings.append(
            "RViz classes not in the pluginlib index, assuming their prefix is the package "
            f"(is the workspace sourced?): {', '.join(unindexed_classes)}"
        )

    transport_plugins = plugin_providers(POINT_CLOUD_TRANSPORT_BASE, ament_prefix_path)
    unindexed_transports = []
    for transport in sorted(transports):
        package = transport_plugins.get(f"{POINT_CLOUD_TRANSPORT_BASE}/{transport}_sub")
        if package is None and transport == "raw":
            package = POINT_CLOUD_TRANSPORT_BASE
        if package is None:
            unindexed_transports.append(transport)
        else:
            scan.packages.add(_bundled_as_rviz2(package))
    if unindexed_transports:
        scan.warnings.append(
            "Point cloud transports not in the pluginlib index, their package is not "
            f"checked: {', '.join(unindexed_transports)}"
        )
    return scan
