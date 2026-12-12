#!/usr/bin/env python3
"""Keep the simulator project file in sync with the Arduino sketch.

The simulator stores the sketch inside the project JSON ("code" field).
The source of truth is firmware/delivery_gripper/delivery_gripper.ino.

  python3 tools/sync_project.py          # copy the .ino into the project JSON
  python3 tools/sync_project.py --check  # exit 1 if they differ (used by CI)
"""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SKETCH = ROOT / "firmware" / "delivery_gripper" / "delivery_gripper.ino"
PROJECT = ROOT / "untitled-project.json"


def main() -> int:
    code = SKETCH.read_text(encoding="utf-8")
    project = json.loads(PROJECT.read_text(encoding="utf-8"))
    if "--check" in sys.argv:
        if project.get("code") != code:
            print(f"{PROJECT.name} is out of date: run python3 tools/sync_project.py")
            return 1
        print("project JSON matches the sketch")
        return 0
    project["code"] = code
    PROJECT.write_text(json.dumps(project, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"updated {PROJECT.name}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
