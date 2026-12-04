import os

import lxml.etree as ET

# Vendored because libxml2 2.14 and newer can no longer fetch http:// schemas
_SCHEMA = ET.XMLSchema(
    ET.parse(os.path.join(os.path.dirname(__file__), "data", "package_format3.xsd"))
)


def validate_package_xml_schema(xml_file):
    """Validate a package.xml against the ROS package_format3.xsd schema."""
    valid = _SCHEMA.validate(ET.parse(xml_file))
    if not valid:
        print(f"XML validation error in {xml_file}:\n{_SCHEMA.error_log}")
    return valid
