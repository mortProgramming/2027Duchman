# 2027DutchmanBeta

Dutchman's robot code moved to the **WPILib 2027 beta** (2026-12-29), on branch `beta`. It started from `systemcore`
(`9ae1bbc`), which is on alpha-7 and is the code to deploy today.

**Not deployed yet, and the robot can't take it until its SystemCore and motor firmware are updated.** See "Moving the
robot to the beta" below. Until then, deploy from `2027DutchmanSystemCore`. The elevator limit switches are not trusted yet: one read
pressed all the time, so keep the elevator disabled until that is fixed.

## Versions (they must match each other)

The same official set MiniSwerve drives on, plus REVLib.

| | |
|---|---|
| SystemCore OS | 2027.1.0 beta |
| WPILib / GradleRIO | 2027.1-1.0-beta |
| Driver Station | FIRST Driver Station 2027.1.0-beta |
| Phoenix 6 | 27.0.0-beta-1, device firmware 27.0.0.0 |
| REVLib | 2027.0.0-beta-1 |
| BLine | 2027.0.0-beta.3, added in `build.gradle` (no beta vendordep yet) |
| Gradle / Java | 9.4.1 / 25 |

## What the beta changed

- **The field turned around.** The origin is the center and +X points at the **blue** wall. Forward is +X for red and -X for
  blue. The driver sees no difference.
- **Paths flip for blue, not red,** around the center. Draw them driving toward +X.
- **Vision:** the Limelight (OS 2026.1) still uses the old directions, so `Vision` turns its positions half way round, and the
  heading it is sent. If a newer Limelight OS changes this, vision will be exactly backwards: see `toField2027`.
- **Camera over USB:** WPILib's camera server is gone, so camera "12" in Elastic is now a plain port forward. Not tried on a robot.
- **Steering uses `RemoteCANcoder`.** `FusedCANcoder` needs Phoenix Pro, which isn't licensed, and was falling back to this anyway.
- `Init`/`Exit` methods are now `Start`/`End`.

## Mill autos

From the playground (2026-12-29). They pass in simulation. **None has run on the real robot.** Change them in BLine.

| Auto | Does | Set the robot down at (from the carpet's corner) |
|---|---|---|
| Mill: Forward | Drives 21 ft, leaves the path for one algae | 3 ft, 3 ft, facing along the path |
| Mill: Chase | A loop back to the start, one algae | 3 ft, 3 ft, facing along the path |
| Mill: Coral | Two corals from the square to L4, about 21 s. **Moves the elevator** | 5.5 ft, 3 ft, facing the square |

`EVE fuel run` is only for the playground's EVE.

- They use real spots on the mill carpet, so they never flip. The alliance doesn't matter. Position and heading come from the path's start.
- **Chasing algae needs a camera model** on Limelight pipeline 1. Without one the robot only drives the path.
- **Steering around robots is switched off on the robot.** Nothing on it can see other robots yet. A camera that can would go in through `setOtherRobots` in `RobotContainer`. With it off, the robot will not avoid anything, people included.
- **Coral uses AprilTags** 5 (behind the square) and 6 (on the reef). Print them, measure where they are, and put them in the
  Limelight's map. The robot measures the mill from the carpet's corner, and the camera's directions are half a turn round, so a tag
  at (x, y) facing a goes in the map at (-x, -y) facing a + 180. Check with one tag first.
- First runs: fix the elevator limit switch first, clear carpet, slow, someone on the disable key.

Test one at a time, about 30 s each, in real time. Use `chase`, `loop`, `between`, `coral` or `avoid`:

```powershell
$env:MILL_AUTO = 'coral'; .\gradlew.bat test --rerun --offline --tests '*MillAutoTest' -i
```

## The playground uses this code

`2027Playground`, next to this folder, compiles this code as it is and runs it on a virtual mill. The compiled robot classes are
identical. What only the simulator does: `SimHooks`, `setSimulation`, `getMotorForSim` and `setOtherRobots`. On the robot these are unused.

## Moving the robot to the beta

Robot on blocks and disabled until the last step. `2027MiniSwerveSystemCore/HANDOFF.md` has each step in detail.

1. Update the SystemCore to OS 2027.1.0 beta. Set the team number to 11 again.
2. Update all 13 CTRE devices to firmware 27.0.0.0.
3. Check SPARKs 11-15 in REV Hardware Client 2. REV's [2027 testing page](https://github.com/wpilibsuite/SystemcoreTesting/blob/main/REV.md)
   lists SPARK Flex 26.1.6 and SPARK MAX 26.1.5, but it was written for the alpha. Nothing found names the firmware for beta-1.
4. Deploy this code, then do "First power-up" below.
5. Press L1 facing away from the driver, then check an AprilTag: the robot has to show up in the right place **and** facing the
   right way in AdvantageScope.
6. Forward 2 ft auto on the floor before anything longer.

Going back means putting the alpha OS and the 26.70 firmware back too, so do it when there is time.

## Build

```powershell
$env:JAVA_HOME = "$HOME\.jdks\jdk-25.0.5.1+2"; .\gradlew.bat build
```

## Wiring this code expects

| Device | roboRIO | SystemCore |
|---|---|---|
| Swerve (8 TalonFX, 4 CANcoder, Pigeon 2) | CANivore `drivetrain` | `CAN_S1` (CANivore removed 2026-12-22) |
| SPARKs 11-15, PCM 32 | rio CAN | `CAN_S0` |
| Elevator encoder | DIO 0 | SmartIO 0 |
| Elevator upper / lower switch | DIO 2 / 3 | SmartIO 2 / 3 |
| Blinkin lights | PWM 0 | **SmartIO 1 (moved)** |

SystemCore has six SmartIO ports shared by DIO, PWM and analog, so the lights could not stay on 0.
Bus names are in `Constants.CanConstants`.

## What changed in behaviour

- Dashboard: SmartDashboard is gone from WPILib. Readouts are under `/Telemetry/...`; the auto chooser,
  BLine gains and the "Seed heading from tag" button are under `/Tunables/...`. The Elastic layout needs
  re-pointing, and the chooser needs an Elastic version that supports 2027 `Selectable`.
- Driver pad is read as a PS5 (DualSense) pad, operator as Xbox. Same buttons as before (Back = View,
  Start = Menu). A diagonal D-pad press now counts as both directions; on the rio it counted as neither.
- NetworkTables time is in nanoseconds now. `LimelightHelpers` has a marked Team 11 edit for this.
- Logging: with a USB stick in at boot, every dashboard value is saved to a `.wpilog` file in `/u/logs`
  for AdvantageScope. Loop time and Java memory cleanup are under `/Telemetry/Robot/...`.
- "Test" mode is called "Utility".
- USB address is 172.26.0.1 (was 172.22.11.2).

## First power-up, robot on blocks

1. SystemCore on the beta OS, radio in SystemCore Mode, Phoenix and
   REV firmware updated to match these libraries.
2. Disabled: all 13 CTRE devices on `CAN_S1`, SPARKs 11-15 and PCM 32 on `CAN_S0`.
3. Disabled: move the elevator and arms by hand. Height, both limit switches and both arm angles must
   read as they do on the roboRIO. Do not enable until they do.
4. Check the sensors and lights are happy with SmartIO voltage before plugging them in.
5. Enable in slow. Swerve first, then one mechanism at a time.
