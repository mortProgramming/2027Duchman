# 2027DutchmanSystemCore

Dutchman's robot code ported to **SystemCore** (WPILib 2027.0.0-alpha-7, Java 25). Ported 2026-12-21
from the working copy of `2027Duchman`, including its uncommitted changes (Mill loop, Spin 360,
Pigeon mount config).

**This is the code to deploy to Dutchman.** SystemCore replaced the roboRIO for good on 2026-12-22, and
the robot drove on this code that day. `2027Duchman` is the old roboRIO code; the virtual robot and auto
tester still live there. The elevator limit switches are not trusted yet: one read pressed all the time,
so keep the elevator disabled until that is fixed.

## Versions (they must match each other)

| | |
|---|---|
| WPILib / GradleRIO | 2027.0.0-alpha-7 |
| Phoenix 6 | 26.70.0-alpha-2 |
| REVLib | 2027.0.0-alpha-9 |
| BLine | 2027.0.0-beta.3 |
| Gradle / Java | 9.4.1 / 25 |

WPILib 2027.1-1.0-beta came out 2026-12-19, but CTRE, REV and BLine had nothing for it on 2026-12-21.
Move everything together once they do. **The beta moves the field origin to the centre of the field with
+X toward blue**, so vision, path files and red/blue flipping all need rechecking then.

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

1. SystemCore image for alpha-7 (the beta image is not compatible), radio in SystemCore Mode, Phoenix and
   REV firmware updated to match these libraries.
2. Disabled: all 13 CTRE devices on `CAN_S1`, SPARKs 11-15 and PCM 32 on `CAN_S0`.
3. Disabled: move the elevator and arms by hand. Height, both limit switches and both arm angles must
   read as they do on the roboRIO. Do not enable until they do.
4. Check the sensors and lights are happy with SmartIO voltage before plugging them in.
5. Enable in slow. Swerve first, then one mechanism at a time.
