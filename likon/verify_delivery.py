#!/usr/bin/env python3
"""Read-only checks of inputs/code/tests; write only likon/evidence/verification.json.

No Git, hardware, network, SDK loading, ROS initialization or subprocess execution.
"""

import hashlib
import json
from pathlib import Path
import re
from urllib.parse import unquote
import xml.etree.ElementTree as ET


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    directory = Path(__file__).resolve().parent
    workspace = directory.parent
    evidence = directory / "evidence"
    original = json.loads((evidence / "original_files.json").read_text())
    changed = [
        name
        for name, digest in original["sha256"].items()
        if not (workspace / name).is_file() or sha256(workspace / name) != digest
    ]
    sources = json.loads((evidence / "source_evidence.json").read_text())
    source_changes = [
        entry["path"]
        for entry in sources["files"]
        if not Path(entry["path"]).is_file()
        or sha256(Path(entry["path"])) != entry["sha256"]
    ]
    broken = []
    for document in directory.glob("*.md"):
        for target in re.findall(r"\]\((<[^>]*>|[^)]+)\)", document.read_text()):
            target = target.strip("<>")
            if target.startswith(("https://", "http://", "#")):
                continue
            target = re.sub(r":\d+$", "", unquote(target).split("#", 1)[0])
            path = Path(target)
            if not path.is_absolute():
                path = directory / path
            if not path.exists():
                broken.append({"document": str(document), "target": target})
    tests = {}
    for name in ("core-tests.xml", "bridge-tests.xml"):
        tree = ET.parse(evidence / name).getroot()
        tests[name] = {
            key: int(tree.attrib[key]) for key in ("tests", "failures", "errors", "disabled")
        }
    test_passed = all(
        value["tests"] > 0
        and value["failures"] == value["errors"] == value["disabled"] == 0
        for value in tests.values()
    )
    headers_match = {}
    for name in (
        "compliance_controller.hpp",
        "compliance_types.hpp",
        "compliance_operation_evidence.hpp",
    ):
        source = workspace / "src/massage_motion/include/massage_motion" / name
        installed = workspace / "install/massage_motion/include/massage_motion" / name
        headers_match[name] = installed.exists() and source.read_bytes() == installed.read_bytes()
    artifacts = {}
    for path in directory.rglob("*"):
        if not path.is_file():
            continue
        if any(
            part.startswith(("build-", "colcon-", "__pycache__"))
            for part in path.relative_to(directory).parts
        ):
            continue
        if path.name == "verification.json":
            continue
        artifacts[str(path.relative_to(directory))] = sha256(path)
    result = {
        "scope": "offline software only; no physical simulation or robot validation",
        "git_used": False,
        "existing_files_checked": len(original["sha256"]),
        "existing_files_changed": changed,
        "reference_files_changed": source_changes,
        "broken_document_links": broken,
        "installed_public_headers_match_current_source": headers_match,
        "tests": tests,
        "tests_passed": sum(value["tests"] for value in tests.values()) if test_passed else 0,
        "delivery_sha256": artifacts,
        "success": not changed and not source_changes and not broken and test_passed
        and all(headers_match.values()),
    }
    (evidence / "verification.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n"
    )
    print(json.dumps({key: value for key, value in result.items() if key != "delivery_sha256"},
                     ensure_ascii=False, indent=2))
    return 0 if result["success"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
