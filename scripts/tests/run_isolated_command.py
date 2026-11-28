"""Run a CLI test in a domain selected by the existing fail-closed preflight."""
import os
from pathlib import Path
import runpy
import subprocess
import sys


def main():
    root = Path(__file__).resolve().parents[2]
    isolation = runpy.run_path(str(
        root / "src/massage_mujoco/massage_mujoco/test_isolation.py"))
    domain = isolation["prepare_test_domain"]()
    os.environ["JAKA_TEST_DOMAIN_ID"] = str(domain)
    print(f"Isolated command: domain={domain}, localhost_only=1", flush=True)
    if len(sys.argv) < 2:
        raise ValueError("a test command is required")
    return subprocess.run(sys.argv[1:], check=False).returncode


if __name__ == "__main__":
    sys.exit(main())
