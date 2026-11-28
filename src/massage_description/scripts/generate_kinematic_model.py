"""Generate the project body from vendor URDF, replacing only joint origins."""
import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source")
    parser.add_argument("config")
    parser.add_argument("output")
    args = parser.parse_args()
    tree = ET.parse(args.source)
    config = yaml.safe_load(Path(args.config).read_text())
    if set(config) != {f"joint_{i}" for i in range(1, 7)}:
        raise ValueError("Expected origins for joint_1 through joint_6")
    for name, origin in config.items():
        joint = tree.getroot().find(f"joint[@name='{name}']")
        if joint is None or joint.find("origin") is None:
            raise ValueError(f"Missing joint origin: {name}")
        for key in ("xyz", "rpy"):
            values = origin[key]
            if len(values) != 3 or any(not math.isfinite(v) for v in values):
                raise ValueError(f"Invalid {name}/{key}")
            joint.find("origin").set(key, " ".join(str(v) for v in values))
    tree.write(args.output, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    main()
