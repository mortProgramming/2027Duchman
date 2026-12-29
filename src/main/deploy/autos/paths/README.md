# BLine paths

Path files authored in the BLine Web editor go here as `<name>.json`.

Editor: https://bline-web.pages.dev/
Docs:   https://bline-docs.pages.dev/

Load one from robot code with the helper on RobotContainer:

    followPath("myPath")     // reads autos/paths/myPath.json

Draw paths driving toward +X. On the 2027 field that is away from the red wall, so
`buildPathFollower()` flips them for blue, around the center of the field. Draw each
path once.

Every follower gain in `Constants.BLineConstants` is a starting value from the
BLine docs, not tuned for this robot.
