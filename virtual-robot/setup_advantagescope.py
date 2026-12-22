"""Does the first-time AdvantageScope setup: the assets folder, the tabs and the dark theme. Close AdvantageScope first.

Keeps the old settings next to the new ones as *.before-virtual-robot.
"""
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

here = Path(__file__).resolve().parent
folder = Path(os.environ["APPDATA"]) / "AdvantageScope"
if "AdvantageScope" in subprocess.run(["tasklist"], capture_output=True, text=True).stdout:
    sys.exit("AdvantageScope is open. Close it, then run this again.")
prefs_file, state_file = folder / "prefs.json", folder / "state-26_0_0.json"
if not prefs_file.exists():
    sys.exit("Open AdvantageScope once and close it, then run this again.")
for f in (prefs_file, state_file):
    backup = f.with_name(f.name + ".before-virtual-robot")
    if f.exists() and not backup.exists():
        shutil.copy2(f, backup)
prefs = json.loads(prefs_file.read_text(encoding="utf-8"))
prefs["userAssetsFolder"] = str(here / "assets")
prefs["theme"] = "dark"
prefs_file.write_text(json.dumps(prefs), encoding="utf-8")
layout = json.loads((here / "AdvantageScope Layout.json").read_text(encoding="utf-8"))
layout.pop("version", None)
state_file.write_text(json.dumps(layout), encoding="utf-8")
print("AdvantageScope is set up for the virtual robot.")
