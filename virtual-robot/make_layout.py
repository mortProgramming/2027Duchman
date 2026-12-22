"""Writes AdvantageScope Layout.json: the tabs for the virtual robot and for the real one.

Only needed again if a dashboard name in the code changes. Import the result in AdvantageScope with
File > Import Layout.
"""
import json
from pathlib import Path


def src(kind, key, log_type, visible=True, **options):
    return {"type": kind, "logKey": "NT:" + key, "logType": log_type, "visible": visible, "options": options}


PARTS = src("component", "/RobotModel/Parts", "Pose3d[]")
BELIEVED = "/DriveState/Pose"
TRUE = "/VirtualRobot/TruePose"
virtual_3d = [
    src("robot", TRUE, "Pose2d", model="Dutchman"),
    PARTS,
    src("vision", "/VirtualRobot/TagsSeen", "Pose3d[]", color="#00ff00", size="normal"),
    # Where the code thinks the robot is. Hidden until its eye button is clicked: when the code is
    # right it sits exactly on the robot and only tints it.
    src("ghost", BELIEVED, "Pose2d", visible=False, model="Dutchman", color="#ffff00"),
    src("gamePiece", "/VirtualRobot/HeldCoral", "Pose3d[]", variant="Coral"),
    src("gamePiece", "/VirtualRobot/HeldAlgae", "Pose3d[]", variant="Algae"),
]
virtual_2d = [
    src("robot", TRUE, "Pose2d", bumpers=""),
    src("ghost", BELIEVED, "Pose2d", color="#ffff00"),
]
real_3d = [src("robot", BELIEVED, "Pose2d", model="Dutchman"), PARTS]
real_2d = [src("robot", BELIEVED, "Pose2d", bumpers="")]


# Looking in over the long side by (0, 0): X runs left to right, as in BLine.
CAMERA = {"cameraIndex": -1, "orbitFov": 50, "cameraPosition": [0, 4.7, 5.4], "cameraTarget": [0, 0, 0.3]}


def tab(kind, title, controller, uuid, height=200):
    return {"type": kind, "title": title, "controller": controller, "controllerUUID": uuid * 4,
            "renderer": CAMERA if kind == 3 else None, "controlsHeight": height}


tabs = [
    {"type": 0, "title": "", "controller": None, "controllerUUID": "docs0000" * 4, "renderer": "",
     "controlsHeight": 0},
    tab(3, "Virtual 3D", {"sources": virtual_3d, "game": "FRC:Mill"}, "virtual3"),
    tab(2, "Virtual 2D", {"sources": virtual_2d, "field": "FRC:Mill", "orientation": 2,
                          "size": "large"}, "virtual2"),
    tab(3, "Real robot 3D", {"sources": real_3d, "game": "FRC:Mill"}, "realrob3"),
    tab(2, "Real robot 2D", {"sources": real_2d, "field": "FRC:Mill", "orientation": 2,
                             "size": "large"}, "realrob2"),
]
layout = {"hubs": [{"x": 60, "y": 60, "width": 1400, "height": 850,
                    "state": {"sidebar": {"width": 300, "expanded": []},
                              "tabs": {"selected": 1, "tabs": tabs}}}],
          "satellites": [], "version": "26.0.0"}
out = Path(__file__).parent / "AdvantageScope Layout.json"
out.write_text(json.dumps(layout, indent=2), encoding="utf-8")
print("Wrote", out)
