# The virtual robot

Dutchman's real code, running on a laptop, driving a virtual Dutchman on the mill carpet. It never
touches the real robot, and none of `frc.robot.sim` runs on the roboRIO.

## First time on a laptop

1. Open AdvantageScope. **App > Use Custom Assets Folder**, pick `virtual-robot/assets`.
2. **File > Import Layout**, pick `virtual-robot/AdvantageScope Layout.json`.

Or close AdvantageScope and run `python setup_advantagescope.py`, which does both, turns on the dark
theme (gold and black, for MORT) and keeps a backup.

## Every time

1. Double-click `Start Virtual Robot.bat` (or VS Code: **WPILib: Simulate Robot Code**).
2. It connects AdvantageScope by itself. If the robot isn't on the carpet, click AdvantageScope and
   press Ctrl+Shift+K.
3. In the simulator window:
   - **Autos:** set Alliance Station to **Blue 1** first (it only shows while Robot State says
     Disconnected). Pick an auto in the **Auto Chooser** box and check it says GOOD, then click
     **Autonomous**. The robot is put on the start spot (3 ft, 3 ft) first. No Auto Chooser box? Open
     it from NetworkTables > SmartDashboard > Auto Chooser.
   - **Driving:** set Alliance Station to **Blue 1** (it goes back to Red 1 every start, and on Red
     forward is flipped). Drag the PS5 pad from System Joysticks to Joystick[0], leave **Map gamepad**
     empty, then click **Teleoperated**.

`SmartDashboard/VirtualRobot` has the true position in feet, inches from the start spot, odometry
error, a wall-contact light, and a button that puts the robot back on the start spot.

In **Virtual 3D**, the solid robot is where the robot really is. Click the eye next to **Ghost** to see
where its code *thinks* it is. The **Real robot** tabs show the real one when AdvantageScope is
connected to it, or when a log is open. They need code with `RobotModel` deployed for the arms and
elevator to move.

The simulator window is laid out from `simulator-window` on every start, so moving panels around only
lasts until you close it. To keep a change, copy `simgui.json` and `simgui-window.json` from the project
folder into `simulator-window`. Timing and Other Devices are hidden; get them back from the Hardware menu.

The simulator's clock stops while the robot is disabled, so AdvantageScope's time bar holds still until you enable (`SteadyTimeBar` takes out AdvantageScope's own 1/4 second wobble). It runs again when you enable, and for half a second when you pick an auto or press the start-spot button.

## What is real and what is a guess

| Real | Guessed |
|---|---|
| All robot code, autos, PID gains | Wall positions and tag spots (`mill_field.json`) |
| Robot shape, bumper size, arm pivots (Onshape) | Elevator and arm speeds |
| Gear ratios, wheel positions, current limits | Weight and grip (from 2025, not re-weighed) |
| Camera position and lens | Camera noise and range |

So use it to check that an auto goes the right way and fits, not to tune gains or time a cycle.

## Changing the mill

Edit `mill_field.json`, then:

    python -m pip install numpy pillow
    python make_assets.py

Restart the simulation and AdvantageScope.

## Colors

The team colors are at the top of `make_assets.py`. The simulator window only has WPILib's built-in
themes (View > Style); it uses Deep Dark, and its blue-grey background can't be changed.

## Auto tester

Double-click `Test Autos.bat`. It runs every auto in the Auto Chooser 10 times on the virtual robot,
each time set down up to 2 in and 2 degrees wrong, and opens a report. About 2 minutes. You can leave
the simulator open, but don't run anything heavy: it needs real time.

- **Right place:** how often it ended within 3 in and 5 degrees of its target.
- **Auto's own miss:** the part that isn't from the wrong start. If this is big, fix the auto. If it's
  small but the auto still misses, it needs a better start or vision, because path autos assume they
  begin exactly on their start point.

Run 0 always starts perfectly; the random starts are the same every time, so you can compare before and
after a change. Results still move by about an inch between runs. If the laptop stalls mid-run, that run
is repeated by itself.

Options go after the file name, in a terminal: `--runs 20`, `--only "mill"`, `--start-in 1`,
`--start-deg 1`, `--pass-in 3`, `--pass-deg 5`, `--at-once 4`.

A new path auto is picked up by itself if its name in the chooser matches its path file. Any other auto
needs its end position added to `target` in `AutoTester.java`; until then the report says NOT TESTED.

It checks driving only. It can't tell whether a game piece scores.

## Self-test

`VIRTUAL_ROBOT_TEST=1` then `gradlew test` drives Mill: Loop, hits a wall and works the arms, in
about a minute. A normal build skips it.
