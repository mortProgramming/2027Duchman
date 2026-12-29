package frc.robot;

import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.CANBus;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.trajectory.TrapezoidProfile.Constraints;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.UnitConversions;

import frc.robot.generated.TunerConstants;

/**
 * FIRST Team 11 M.O.R.T. — Dutchman, kept running as the 2027 test and driver-tryout robot.
 * Platform: SystemCore on the WPILib 2027.1 beta. Not deployed yet. SystemCore
 * replaced the roboRIO for good on 2026-12-22. The old roboRIO code is in 2027Duchman.
 * Drivetrain: 4x SDS MK4i, Kraken X60 drive + steer, CANcoder azimuth, Pigeon 2, all on
 * their own SystemCore CAN port (see CanConstants).
 *
 * <p>Layout follows EVE (the 2027 skeleton): constants live here in nested {@code *Constants}
 * classes and are pulled in at the use site with static imports. The one deliberate difference is
 * that per-module hardware constants are NOT duplicated here — CAN IDs, encoder offsets, gear
 * ratios, inversions and gains live in {@link TunerConstants}, which Phoenix Tuner X generates and
 * will overwrite. Copying those values into this file would create a second source of truth that
 * silently goes stale the next time anyone re-runs the swerve generator.
 */
public final class Constants {
  private Constants() {}

  /**
   * Which CAN bus everything is on. SystemCore has five (CAN_S0 to CAN_S4) and every device must name
   * its bus. The CANivore was taken out on 2026-12-22. Confirmed on the robot that day:
   * swerve on S1, end effector on S0. The CAN plugs are 2-pin; 3-pin plugs only fit SmartIO.
   */
  public static final class CanConstants {
    private CanConstants() {}

    /** Swerve: 8 TalonFX, 4 CANcoders, Pigeon 2. */
    public static final CANBus DRIVETRAIN_CAN_BUS = new CANBus(CANPort.CAN_S1);

    /** SPARKs 11-15 and the PCM (32). */
    public static final CANPort MECHANISM_CAN_BUS = CANPort.CAN_S0;
  }

  public static final class OperatorConstants {
    private OperatorConstants() {}

    public static final int DRIVER_CONTROLLER_PORT = 0;
    public static final int OPERATOR_CONTROLLER_PORT = 1;

    /** Fraction of stick travel treated as zero, applied once in TeleopSwerve. */
    public static final double DRIVE_DEADBAND = 0.1;
  }

  public static final class DrivetrainConstants {
    private DrivetrainConstants() {}

    /**
     * Full translational speed, in m/s. Derived from {@code kSpeedAt12Volts} in TunerConstants
     * (5.47 m/s, calculated from the corrected gearing) rather than typed in again here. The driver
     * never gets more than this times the current speed level.
     */
    public static final double MAX_SPEED_MPS = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);

    // ---- Driver speed levels: fraction of full speed, applied to driving AND turning ----
    // Chosen on the driver pad: Square = slow, Triangle = medium, Circle = fast. The robot starts in
    // slow every boot. Same idea as the 2025 Worlds code, which had 0.15 / 0.3 / 0.5 / 1.0 on
    // Cross / Circle / Square / Triangle and also scaled turning. Fast is genuinely fast: this
    // robot's full speed is quick enough to hurt someone or a wall, so keep tryouts in slow.
    public static final double SLOW_SPEED_SCALE = 0.15;
    public static final double MEDIUM_SPEED_SCALE = 0.5;
    public static final double FAST_SPEED_SCALE = 1.0;

    // ---- Tipping guard: drive speed cap while the elevator is up ----
    // Any speed level is capped at RAISED_ELEVATOR_SPEED_SCALE while the carriage is at or above
    // RAISED_ELEVATOR_HEIGHT_INCHES. Asked for as "50% at L4" (Nov 2026). L4 is 68 in and barge
    // 71.5 in; 60 in catches the last of the trip up to them, and leaves L3 (43.6 in) uncapped.
    public static final double RAISED_ELEVATOR_HEIGHT_INCHES = 60;
    public static final double RAISED_ELEVATOR_SPEED_SCALE = 0.5;

    /** Top rotational speed, in rad/s. 0.75 rotations/sec is the CTRE generator's default. */
    public static final double MAX_ANGULAR_RAD_PER_SEC =
        RotationsPerSecond.of(0.75).in(RadiansPerSecond);

    /** Creep speed for the drive-forward auto, in m/s. Deliberately slow — this is a test robot. */
    public static final double AUTO_CREEP_SPEED_MPS = 0.5;

    /** How long the drive-forward auto creeps, in seconds. */
    public static final double AUTO_DRIVE_SECONDS = 5.0;

    // Drivetrain geometry lives in TunerConstants (Phoenix Tuner X): modules at +/-13.5 in
    // front-back and +/-11.25 in left-right (Jaden's measurements), steer 21.43. Drive gearing was
    // corrected by hand on 2026-12-03 to SDS MK4i L3+ with a 16-tooth pinion (5.357:1), 3.8 in
    // wheels, free speed 5.47 m/s; Tuner X had it as MK4i L1 (8.143:1, 1.8 in radius, 3.41 m/s),
    // which made odometry read 1.6x short.
    //
    // These supersede the 2025 project's numbers (ratio 5.357, wheel 3.99 in, 23.75 x 27.75 in),
    // which disagreed and are used nowhere in this project. Resolved 2026-10-19 in favour of the
    // measured set.
    //
    // Change these in Tuner X and re-export. Editing TunerConstants by hand works until the next
    // swerve-generator run silently reverts it.
  }

  /** Battery-voltage reference. Percent outputs are scaled by this and sent as setVoltage(). */
  public static final double ROBOT_VOLTAGE = 12.0;

  /**
   * Elevator: Vortex on CAN 11, REV through-bore absolute encoder on SmartIO 0, two limit
   * switches on 2 and 3. Same numbers as the roboRIO's DIO ports.
   *
   * <p>Ported verbatim from the Worlds code. Two things here look wrong and are deliberately NOT
   * corrected, because the mechanism was tuned around them and the robot is mechanically unchanged:
   * POS_KG is applied as a raw percent-output bias rather than through a feedforward, and
   * UPPER_LIMIT_SWITCH_HEIGHT is negative while every setpoint is positive. Changing either would
   * change how the elevator behaves on a robot that currently works.
   */
  public static final class ElevatorConstants {
    private ElevatorConstants() {}

    public static final int MOTOR_ID = 11;
    public static final int ENCODER_DIO = 0;
    public static final int UPPER_LIMIT_SWITCH_DIO = 2;
    public static final int LOWER_LIMIT_SWITCH_DIO = 3;

    public static final double POS_KP = 0.08;
    public static final double POS_KI = 0.0;
    public static final double POS_KD = 0.003;

    /** Percent-output bias added to every elevator command. NOT a feedforward kG. */
    public static final double POS_KG = -0.05;

    public static final Constraints POS_CONSTRAINTS = new Constraints(80, 300);
    public static final Constraints POS_TELEOP_CONSTRAINTS = new Constraints(87, 360);

    /** Inches of carriage travel per encoder rotation. The 3 is the elevator stage count. */
    public static final double ROTATIONS_TO_INCHES = 5.642 * 3;

    /** Per-cycle jump that means the absolute encoder wrapped. Must stay below half a rotation. */
    public static final double MAXIMUM_INCH_CHANGE = 5;

    /** Seeds rotationsCompleted at boot. Bring-up value, re-derive if the mechanism is rebuilt. */
    public static final double ELEVATOR_OFFSET = -23.11;

    public static final double LOWER_LIMIT_SWITCH_HEIGHT = 0;
    public static final double UPPER_LIMIT_SWITCH_HEIGHT = -69.4;

    /**
     * At or below this height (or on the lower switch) with a target this low, the carriage is
     * resting on the bottom stop, so the motor is turned fully off instead of holding: no PID, no
     * POS_KG bias. Without this it stalled against the stop and hummed from the moment of enable.
     */
    public static final double BOTTOM_REST_ZONE_INCHES = 1.0;

    /**
     * Two-stage descent to the bottom stop. L1 (0 in) is the hard stop itself, and the elevator PID
     * has no velocity feedforward, so on a full-speed descent gravity pulls the carriage ahead of
     * the profile and it reaches the stop still moving. A move to the bottom from above this height
     * first comes to rest here at the normal speed, then finishes at BOTTOM_APPROACH_SPEED.
     * Starting values, not tuned.
     */
    public static final double BOTTOM_APPROACH_INCHES = 4.0;
    /** Inches per second for the last BOTTOM_APPROACH_INCHES onto the bottom stop. */
    public static final double BOTTOM_APPROACH_SPEED = 10.0;

    public static final double REST_HEIGHT = 5.6;
    public static final double L1_HEIGHT = 0;
    /** Floor pickup and "pop" were both literally 0 in the Worlds code. Kept as-is. */
    public static final double FLOOR_HEIGHT = 0;
    public static final double POP_HEIGHT = 0;
    public static final double L2_HEIGHT = 27.6;
    public static final double L3_HEIGHT = 43.6;
    public static final double L4_HEIGHT = 68;
    public static final double INTAKE_HEIGHT = 17.25;
    public static final double LOW_ALGAE_HEIGHT = 4.4;
    public static final double HIGH_ALGAE_HEIGHT = 22.3;
    /** 71.5 is above L4 (68) and above the upper limit switch magnitude (69.4). As at Worlds. */
    public static final double BARGE_HEIGHT = 71.5;

    /** Open-loop speed for manual elevator jogging. The Worlds testing controller used 0.2. */
    public static final double JOG_SPEED = 0.2;
  }

  /**
   * Algae arm: NEO 550 on CAN 13, absolute encoder on the SparkMax data port, geared 1:1 to the
   * pivot. WRAP_UPPER and WRAP_LOWER are NOT soft limits — they bound the dead band used to unwrap
   * the absolute encoder. This arm has no travel protection in software, exactly as at Worlds.
   */
  public static final class AlgaeArmConstants {
    private AlgaeArmConstants() {}

    public static final int MOTOR_ID = 13;

    public static final double ROT_KP = 0.0065;
    public static final double ROT_KI = 0.0;
    public static final double ROT_KD = 0.0;
    /** All four feedforward gains are zero, so the ArmFeedforward contributes nothing today. */
    public static final double ROT_KS = 0.0;
    public static final double ROT_KG = 0.0;
    public static final double ROT_KV = 0.0;
    public static final double ROT_KA = 0.0;
    public static final Constraints ARM_ROT_CONSTRAINTS = new Constraints(200, 750);

    /** SPARK smart current limit — same reasoning as the coral arm's. A guess, not tuned. */
    public static final int CURRENT_LIMIT_AMPS = 25;

    public static final double OFFSET = -257;
    public static final double WRAP_UPPER = -120;
    public static final double WRAP_LOWER = -300;

    public static final double REST = 95;
    public static final double REEF_INTAKE = 45;
    public static final double FLOOR_INTAKE = -27;
    public static final double POP_INTAKE = 18;
    public static final double BARGE_SCORE = 45;

    // Software travel limits, set by the team on 2026-12-02 (top 92, bottom -75). They clamp every
    // pose target AND stop the motor pushing further past either one (jogs, holds) — see
    // AlgaeArm.periodic. Note REST (95) is above the top limit, so poses now park this arm at 92.
    public static final double MIN_DEGREES = -75;
    public static final double MAX_DEGREES = 92;

    /**
     * Manual jog cap: full operator stick = this fraction of full power. Was uncapped (full stick =
     * 100%, no travel limits), which could slam the arm into a hard stop. Nov 2026 review.
     */
    public static final double JOG_SCALE = 0.5;

  }

  /** Algae roller: NEO 550 on CAN 12. Percent output. REST_SPEED is a light hold, not zero. */
  public static final class AlgaeRollerConstants {
    private AlgaeRollerConstants() {}

    public static final int MOTOR_ID = 12;

    public static final double INTAKE_SPEED = -1;
    public static final double OUTTAKE_SPEED = 0.8;
    public static final double REST_SPEED = -0.05;

    /**
     * SPARK smart current limit for this NEO 550. It intakes at 100% and holds at 5% whenever idle;
     * without a limit a stalled roller ran at the factory default (~80 A) and could burn out. Same
     * 25 A as the arms. A starting value: raise toward 30 A only if intake grip is too weak.
     */
    public static final int CURRENT_LIMIT_AMPS = 25;
  }

  /**
   * Tiki torch arm (coral end effector): NEO 550 on CAN 15, absolute encoder on the data port.
   * Unlike the algae arm this one drives the motor with set(percent) rather than setVoltage(),
   * preserved from Worlds. ROT_KG is the only non-zero arm feedforward gain in the project.
   */
  public static final class TikiTorchArmConstants {
    private TikiTorchArmConstants() {}

    public static final int MOTOR_ID = 15;

    public static final double ROT_KP = 0.006;
    public static final double ROT_KI = 0.001;
    public static final double ROT_KD = 0.0;

    /**
     * Anti-windup. The integral only accumulates within ROT_IZONE_DEGREES of the target (farther
     * out, the accumulated value is cleared), and its output contribution is capped at
     * ROT_MAX_INTEGRAL. WPILib's default lets the I term climb to 100% output, which made the arm
     * spin faster and faster whenever it could not reach its target. Starting values, not tuned.
     */
    public static final double ROT_IZONE_DEGREES = 10.0;
    public static final double ROT_MAX_INTEGRAL = 0.15;

    /**
     * SPARK smart current limit. Without one the controller falls back to its factory default
     * (about 80 A), far above what a NEO 550 survives when stalled against a hard stop. A guess at a
     * safe value — raise it only if the arm lacks the power to move.
     */
    public static final int CURRENT_LIMIT_AMPS = 25;
    public static final double ROT_KS = 0.0;
    public static final double ROT_KG = -0.03;
    public static final double ROT_KV = 0.0;
    public static final double ROT_KA = 0.0;
    public static final Constraints ARM_ROT_CONSTRAINTS = new Constraints(300, 1000);

    public static final double OFFSET = 224;
    public static final double WRAP_UPPER = 45;
    public static final double WRAP_LOWER = 0;

    public static final double REST = 59.3;
    public static final double L4_SCORE = -65;
    public static final double L3_SCORE = -60;
    public static final double L2_SCORE = -60;
    public static final double L1_SCORE = 35;
    public static final double INTAKE = 35;
    /** Clearance pose. Every composite endeffector move starts by going here. */
    public static final double ALGAE_CLEAR = -89;

    // Software travel limits, set by the team on 2026-12-02 (top 40, bottom -85). They clamp every
    // pose target AND stop the motor pushing further past either one (jogs, holds) — see
    // TikiTorchArm.periodic. Note ALGAE_CLEAR (-89) is below the bottom limit, so every pose's
    // clearance step now stops this arm at -85; REST (59.3, unused by any button) stops at 40.
    public static final double MIN_DEGREES = -85;
    public static final double MAX_DEGREES = 40;

    /** Manual jog cap: full operator stick = this fraction of full power. See the algae arm's. */
    public static final double JOG_SCALE = 0.5;

  }

  /** Tiki torch roller: NEO 550 on CAN 14. Percent output. */
  public static final class TikiTorchRollerConstants {
    private TikiTorchRollerConstants() {}

    public static final int MOTOR_ID = 14;

    public static final double INTAKE_SPEED = -1;
    public static final double OUTTAKE_SPEED = 1;
    public static final double REST_SPEED = -0.1;
    /** Slower score used for L1 so the coral does not launch. */
    public static final double L1_SPEED = 0.65;

    /** SPARK smart current limit for this NEO 550. See the algae roller's. */
    public static final int CURRENT_LIMIT_AMPS = 25;
  }

  /**
   * Climber: pneumatic, not a motor. A double solenoid latches onto the cage for the Reefscape
   * deep climb. CTRE PCM on CAN 32 — the Worlds source carries a "module type might be wrong"
   * note, so this is the first thing to check if the pistons do not fire.
   */
  public static final class ClimberConstants {
    private ClimberConstants() {}

    public static final int PCM_CAN_ID = 32;
    // Swapped from Worlds (7 up / 6 down) on 2026-11-30: tested on the robot, D-pad right
    // lowered the climber with the Worlds values, so the plumbing is the other way round.
    public static final int SOLENOID_UP = 6;
    public static final int SOLENOID_DOWN = 7;
  }

  /** Lights: REV Blinkin. Values are Blinkin pattern codes, not brightness. */
  public static final class LightsConstants {
    private LightsConstants() {}

    /**
     * MOVED: PWM 0 on the roboRIO. SystemCore has six SmartIO ports (0-5) shared by DIO, PWM and
     * analog, and port 0 is the elevator encoder, so the lights need their own. 1 is free.
     */
    public static final int SMART_IO_PORT = 1;

    public static final double PINK = 0.57;
    public static final double RED = 0.61;
    public static final double ORANGE = 0.65;
    public static final double GOLD = 0.67;
    public static final double YELLOW = 0.69;
    public static final double GREEN = 0.77;
    public static final double DARK_BLUE = 0.85;
    public static final double BLUE = 0.87;
    public static final double PURPLE = 0.91;
    public static final double WHITE = 0.93;
    public static final double BLACK = 0.99;

    /** Elevator heights that drive the idle colour. Were magic numbers inside TeleopLights. */
    public static final double HEIGHT_YELLOW = 60;
    public static final double HEIGHT_DARK_BLUE = 35;
    public static final double HEIGHT_WHITE = 10;
  }

  /**
   * Limelight 4 at http://limelight-front.local:5801, static 10.0.11.11. Its NetworkTables name
   * is "limelight-front". The UI builds that from a fixed "limelight-" prefix, which supplies the
   * dash, plus the lowercase suffix "front" typed into the hostname field.
   *
   * <p>This camera came from team 222 and was still on their 10.2.22.x subnet, which is why it
   * never appeared on the robot network. Reconfigured to team 11.
   *
   * <p>This string is the NetworkTables table name and must match the device EXACTLY. A mismatch
   * is silent: every read returns a default, with no error anywhere, so vision simply looks dead.
   *
   * <p>Pose estimation uses MegaTag2, which needs the robot yaw fed to the camera every loop —
   * see Vision.periodic(). MegaTag2 is far more stable than MegaTag1 when only one tag is in
   * view, which is the common case on this field.
   */
  public static final class VisionConstants {
    private VisionConstants() {}

    public static final String CAMERA_NAME = "limelight-front";

    /**
     * The Limelight's MJPEG video stream. The Limelight publishes its own Elastic camera entry
     * with only this address, which works only when the laptop is on the radio; {@code Vision}
     * also publishes it as camera "11", and the SystemCore relay as camera "12" (see
     * {@link #CAMERA_DIRECT_ELASTIC_NAME}).
     *
     * <p>Static IP rather than {@code limelight-front.local}: mDNS is unreliable on Windows driver
     * station laptops. A laptop on the radio opens this URL directly; a laptop on the robot's
     * USB cable cannot reach it and uses the relay ({@link #CAMERA_RELAY_PORT}) instead.
     */
    public static final String CAMERA_IP = "10.0.11.11";

    public static final int CAMERA_STREAM_PORT = 5800;
    public static final String CAMERA_STREAM_URL = "http://" + CAMERA_IP + ":" + CAMERA_STREAM_PORT;

    /**
     * Port SystemCore relays the Limelight stream on, so Elastic can show it over the USB cable
     * (http://172.26.0.1:1181). 1181 is the first port WPILib's own camera
     * servers use, and the range the FRC field network allows for camera streams.
     */
    public static final int CAMERA_RELAY_PORT = 1181;

    /** SystemCore's address over USB from a Windows laptop, per GradleRIO 2027 (Mac/Linux: 172.27.0.1). */
    public static final String ROBOT_USB_ADDRESS = "172.26.0.1";

    /**
     * Elastic camera entries the robot publishes (under /CameraPublisher), one per route:
     *
     * <ul>
     *   <li><b>11</b> = normal: straight from the Limelight at 10.0.11.11:5800. Works when the
     *       laptop is on the robot network (radio Wi-Fi, or Ethernet to the radio).
     *   <li><b>12</b> = relayed through SystemCore at ROBOT_USB_ADDRESS:1181. Works when the laptop
     *       is only on the USB cable.
     * </ul>
     *
     * Neither may be {@link #CAMERA_NAME}: the Limelight publishes its own entry under that name
     * (direct address only) and overwrites anything the robot puts there.
     */
    public static final String CAMERA_DIRECT_ELASTIC_NAME = "11";

    public static final String CAMERA_RELAY_ELASTIC_NAME = "12";

    /**
     * Whether vision corrections are fed into the drivetrain pose estimator.
     *
     * <p>Turned on 2026-11-16 after the camera was verified on the robot: distance correct to about
     * 1 cm, tilt measured by the camera's IMU (8 deg) and confirmed level by MegaTag1, and MegaTag2
     * agreeing with MegaTag1 to about 9 cm on a bench tag that was 11 in higher than the map.
     *
     * <p>Nothing is applied until the heading has been set since boot (L1 on a field, or the bench
     * "Seed heading from tag" button): see {@code Vision.headingSet}. If the robot starts fighting
     * itself, set this back to false first and debug with the Vision/ dashboard values.
     */
    public static final boolean USE_VISION_ODOMETRY = true;

    /**
     * Whether vision may correct the robot's position during autonomous. False while BLine paths
     * are being brought up (Dec 2026): FollowPath resets odometry to the path's start point, and on
     * a bench that is not where the robot really is, so a tag in view would snap the position
     * mid-path and the follower would chase it. Turn on once paths run from real field positions.
     */
    public static final boolean VISION_IN_AUTO = false;

    /** Reject estimates further than this from the current odometry pose, in meters. */
    public static final double MAX_POSE_JUMP_METERS = 1.0;

    /** Ignore tags further away than this, in meters. Distant single tags are noisy. */
    public static final double MAX_TAG_DISTANCE_METERS = 4.0;

    /**
     * Ignore vision while turning faster than this, in degrees per second. Motion blur plus the
     * heading lag MegaTag2 depends on make fast-spin estimates unreliable. 360 is the value in
     * Limelight's own MegaTag2 example.
     */
    public static final double MAX_YAW_RATE_DEG_PER_SEC = 360;

    /**
     * How much the pose estimator trusts a vision X/Y measurement, in meters (bigger = trusts it
     * less). 0.7 is Limelight's MegaTag2 example value; tune after the pose checks pass.
     */
    public static final double VISION_XY_STD_DEV_METERS = 0.7;

    /**
     * Effectively "never correct heading from vision". MegaTag2's heading is just the gyro yaw we
     * sent it, echoed back a frame late, so fusing it would only add lag. Limelight's value.
     */
    public static final double VISION_HEADING_STD_DEV_RAD = 9999999;

    // ---- Camera pose relative to robot center, pushed to the Limelight on every boot ----
    // Code is the source of truth, not the web UI: this camera has already come back from a loan
    // with its settings changed once, and anything stored only on the camera is lost on a reset.
    // Change these here. A value typed into the MegaTag fields in the web UI will be overwritten
    // the next time the robot code starts.
    //
    // Measured 2026-11-03. Forward and right taken from the CAD low mount and confirmed by tape;
    // height and pitch measured directly. The CAD also contains a stale "Limelight Ear" at 29 in
    // that is not on the robot — do not use it.
    // Note the CAD does not model the tilt; every rotation in the assembly is axis-aligned.
    public static final double CAMERA_FORWARD_METERS = 0.31; // 12.2 in ahead of center
    public static final double CAMERA_RIGHT_METERS = 0.062; // 2.4 in right of center
    public static final double CAMERA_UP_METERS = 0.229; // 9 in, floor to lens
    public static final double CAMERA_ROLL_DEG = 0;
    /**
     * Tilted 8 degrees up from facing forward. Measured 2026-11-16 by the Limelight 4's own IMU
     * (web UI 3D view: pitch -8.04, roll -1.03, accelerometer -0.14 g / 1.01 g, which is the same
     * 8 degrees), with the robot sitting level. The IMU reports "tilted up" as negative; this
     * setting is positive for up. Replaces a by-eye 10 degrees. Roll (about 1 degree) is left at 0:
     * too small to matter, and its sign mapping from the IMU is unconfirmed.
     *
     * <p>A wrong pitch shows up as field-pose error that grows with distance from the tag — not in
     * the camera-to-tag distance, which ignores mounting.
     */
    public static final double CAMERA_PITCH_DEG = 8;
    public static final double CAMERA_YAW_DEG = 0;
  }

  /**
   * BLine-Lib autonomous path following. Point-to-point polyline planner, paths authored in the
   * BLine Web editor and exported to src/main/deploy/autos/paths/<name>.json.
   *
   * <p>Chosen over PathPlanner for this robot and for EVE. BLine has a wpilib-2027 branch with
   * Commands v2/v3 adapters, so the same library carries over to SystemCore rather than needing a
   * second migration.
   *
   * <p>Every gain below is a STARTING VALUE from the BLine docs, not tuned for Dutchman. Tune on
   * the robot before trusting an auto routine.
   */
  public static final class BLineConstants {
    private BLineConstants() {}

    // READ BEFORE CHANGING THESE (found in BLine-Lib v0.9.2 source, Dec 2026): loading any path
    // re-reads src/main/deploy/autos/config.json and REPLACES these defaults with its values, and a
    // path file's own constraints (e.g. max_velocity_meters_per_sec) override both. So these only
    // matter if config.json is missing. Keep config.json matching them, and check each path file's
    // own limits — the BLine editor fills those in from its defaults (it wrote 4.5 m/s, faster than
    // this robot's top speed at the time, into the first test path before it was corrected).

    /** Auto speed cap, m/s. Well under the 5.47 m/s free speed, leaving control headroom. */
    public static final double MAX_VELOCITY_MPS = 3.0;

    public static final double MAX_ACCELERATION_MPS2 = 3.0;
    public static final double MAX_ANGULAR_VELOCITY_DEG_PER_SEC = 360.0;
    public static final double MAX_ANGULAR_ACCELERATION_DEG_PER_SEC2 = 720.0;

    /** How close counts as arrived. */
    public static final double END_TRANSLATION_TOLERANCE_METERS = 0.05;
    public static final double END_ROTATION_TOLERANCE_DEG = 2.0;

    /** Radius at which the follower hands off to the next waypoint instead of stopping on it. */
    public static final double INTERMEDIATE_HANDOFF_RADIUS_METERS = 0.3;

    // ---- Follower gains. Starting values; tune on the robot. ----
    public static final double TRANSLATION_KP = 5.0;
    public static final double ROTATION_KP = 3.0;
    public static final double CROSS_TRACK_KP = 2.0;
  }

  /** Chasing a game piece in autonomous: see ChasePiece and PieceCamera. Only tried in simulation. */
  public static final class ChaseConstants {
    private ChaseConstants() {}

    // ---- Camera. The Limelight runs one pipeline at a time, so tags aren't seen while chasing. ----
    public static final int TAG_PIPELINE = 0;
    /** Needs an object detection model. The real camera has none yet. */
    public static final int PIECE_PIPELINE = 1;
    /** The piece's number in the model's label list. */
    public static final int PIECE_CLASS = 0;

    // The Limelight 4's own numbers for its lens (limelight-backup hwreport.json), at 1280 x 800.
    public static final double IMAGE_WIDTH_PIXELS = 1280;
    public static final double IMAGE_HEIGHT_PIXELS = 800;
    public static final double IMAGE_CENTER_X_PIXELS = 633.4;
    public static final double IMAGE_CENTER_Y_PIXELS = 416.3;
    public static final double IMAGE_FOCAL_PIXELS = 734.0;

    /** Algae is a 16.25 in ball. */
    public static final double PIECE_RADIUS_METERS = 0.206;

    // ---- Driving ----
    /**
     * Event trigger names that mark where on a BLine path the robot may leave it for a piece. Place
     * both on the path in the BLine editor. "Chase On 3" means pieces up to 3 ft from the path.
     */
    public static final String CHASE_ON = "Chase On";
    public static final String CHASE_OFF = "Chase Off";
    /** How far from the marked stretch a piece may be when the trigger doesn't say. */
    public static final double DEFAULT_REACH_FEET = 5;
    /** Pieces outside this box are ignored, so the robot stays on the 27.5 x 15 ft mill carpet. */
    public static final Translation2d SAFE_MIN =
        new Translation2d(UnitConversions.feetToMeters(1.5), UnitConversions.feetToMeters(1.5));
    public static final Translation2d SAFE_MAX =
        new Translation2d(UnitConversions.feetToMeters(26), UnitConversions.feetToMeters(13.5));
    /** Robot centre to piece centre when the arm is over it. Bumper to centre is 0.49 m. */
    public static final double GRAB_DISTANCE_METERS = 0.65;
    /** The algae arm is low enough to drive up to a piece. Its floor pose is -27. */
    public static final double ARM_DOWN_DEG = -20;
    /** Pictures in a row before it believes there is a piece. */
    public static final int SIGHTINGS_NEEDED = 5;
    /** Bend the path again once the piece turns out to be this far from where it was aiming. */
    public static final double REPLAN_DISTANCE_METERS = 0.08;
    /** Give up and go back to the path if a piece it was driving to hasn't been seen for this long. */
    public static final double LOST_SECONDS = 1.0;
    /** Give up on a piece after chasing it this long, for one that keeps rolling away. */
    public static final double GIVE_UP_SECONDS = 6.0;
    /** How far past the piece to get back on the path. */
    public static final double REJOIN_METERS = 0.6;
    /** Stop updating the piece's position once the robot's centre is this close. */
    public static final double LOCK_DISTANCE_METERS = 1.1;
  }
}
