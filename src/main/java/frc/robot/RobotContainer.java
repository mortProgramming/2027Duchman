package frc.robot;

import static frc.robot.Constants.BLineConstants.CROSS_TRACK_KP;
import static frc.robot.Constants.BLineConstants.END_ROTATION_TOLERANCE_DEG;
import static frc.robot.Constants.BLineConstants.END_TRANSLATION_TOLERANCE_METERS;
import static frc.robot.Constants.BLineConstants.INTERMEDIATE_HANDOFF_RADIUS_METERS;
import static frc.robot.Constants.BLineConstants.MAX_ACCELERATION_MPS2;
import static frc.robot.Constants.BLineConstants.MAX_ANGULAR_ACCELERATION_DEG_PER_SEC2;
import static frc.robot.Constants.BLineConstants.MAX_ANGULAR_VELOCITY_DEG_PER_SEC;
import static frc.robot.Constants.BLineConstants.MAX_VELOCITY_MPS;
import static frc.robot.Constants.BLineConstants.ROTATION_KP;
import static frc.robot.Constants.BLineConstants.TRANSLATION_KP;
import static frc.robot.Constants.DrivetrainConstants.AUTO_CREEP_SPEED_MPS;
import static frc.robot.Constants.DrivetrainConstants.AUTO_DRIVE_SECONDS;
import static frc.robot.Constants.DrivetrainConstants.MAX_SPEED_MPS;
import static frc.robot.Constants.DrivetrainConstants.RAISED_ELEVATOR_HEIGHT_INCHES;
import static frc.robot.Constants.ElevatorConstants.INTAKE_HEIGHT;
import static frc.robot.Constants.ElevatorConstants.JOG_SPEED;
import static frc.robot.Constants.ElevatorConstants.L1_HEIGHT;
import static frc.robot.Constants.ElevatorConstants.L2_HEIGHT;
import static frc.robot.Constants.ElevatorConstants.L3_HEIGHT;
import static frc.robot.Constants.ElevatorConstants.L4_HEIGHT;
import static frc.robot.Constants.ElevatorConstants.REST_HEIGHT;
import static frc.robot.Constants.OperatorConstants.DRIVER_CONTROLLER_PORT;
import static frc.robot.Constants.OperatorConstants.DRIVE_DEADBAND;
import static frc.robot.Constants.OperatorConstants.OPERATOR_CONTROLLER_PORT;
import static frc.robot.Constants.TikiTorchArmConstants.ALGAE_CLEAR;
import static frc.robot.Constants.TikiTorchArmConstants.INTAKE;
import static frc.robot.Constants.TikiTorchArmConstants.L1_SCORE;
import static frc.robot.Constants.TikiTorchArmConstants.L2_SCORE;
import static frc.robot.Constants.TikiTorchArmConstants.L3_SCORE;
import static frc.robot.Constants.TikiTorchArmConstants.L4_SCORE;

import com.ctre.phoenix6.swerve.SwerveRequest;

import bline.commands.FollowPathV2;
import bline.following.DriveType;
import bline.field.FlippingUtil;
import bline.path.Path;

import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.function.Supplier;
import java.util.function.UnaryOperator;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchState;
import org.wpilib.tunable.Selectable;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.command2.button.CommandDualSenseController;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.command2.button.Trigger;

import frc.robot.commands.MoveTikiTorchArm;
import frc.robot.Constants.ChaseConstants;
import frc.robot.commands.ChasePiece;
import frc.robot.commands.Climb;
import frc.robot.commands.Elevate;
import frc.robot.commands.MoveAlgaeArm;
import frc.robot.commands.MoveElevator;
import frc.robot.commands.PathSeries;
import frc.robot.commands.SetAlgaeArm;
import frc.robot.commands.SetEndeffector;
import frc.robot.commands.SetTikiTorchArm;
import frc.robot.commands.TeleopLights;
import frc.robot.commands.TeleopSwerve;
import frc.robot.commands.TeleopSwerve.SpeedLevel;
import frc.robot.commands.VelocityAlgaeRoller;
import frc.robot.commands.VelocityTikiTorchRoller;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.AlgaeArm;
import frc.robot.subsystems.AlgaeRoller;
import frc.robot.subsystems.Climber;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.Lights;
import frc.robot.subsystems.TikiTorchArm;
import frc.robot.subsystems.TikiTorchRoller;
import frc.robot.subsystems.Vision;
import frc.robot.util.PieceCamera;
import frc.robot.util.RobotAvoider;

/**
 * Binds hardware to commands.
 *
 * <p>Two controllers, two different classes, because they are two different physical pads. The
 * driver uses a PS5 (DualSense) controller on port 0, the operator an Xbox pad on port 1. The 2027
 * Driver Station gives every pad the same axis and button numbers, so a wrong class no longer drives
 * the robot by itself the way it did on the roboRIO, but keep them matched to the hardware anyway.
 *
 * <p>Subsystems are constructed here and passed into commands, rather than reached through
 * singletons the way the 2025 code did.
 */
public class RobotContainer {
  // Not private, because the playground simulator (2027Playground, same package) uses them.
  final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

  final Elevator elevator = new Elevator();
  final AlgaeArm algaeArm = new AlgaeArm();
  final AlgaeRoller algaeRoller = new AlgaeRoller();
  final TikiTorchArm tikiTorchArm = new TikiTorchArm();
  final TikiTorchRoller tikiTorchRoller = new TikiTorchRoller();
  private final Climber climber = new Climber();
  private final Lights lights = new Lights();
  private final Vision vision = new Vision(drivetrain);

  final CommandDualSenseController driverController =
      new CommandDualSenseController(DRIVER_CONTROLLER_PORT);
  final CommandXboxController operatorController =
      new CommandXboxController(OPERATOR_CONTROLLER_PORT);

  private final SwerveTelemetry logger = new SwerveTelemetry(MAX_SPEED_MPS);
  final Selectable<Command> autoChooser = new Selectable<>();

  /** BLine follower gains, editable from the dashboard. Read each time a path auto starts. */
  private final TunableDouble translationKp = Tunables.addDouble("BLine/TranslationKP", TRANSLATION_KP);
  private final TunableDouble rotationKp = Tunables.addDouble("BLine/RotationKP", ROTATION_KP);
  private final TunableDouble crossTrackKp = Tunables.addDouble("BLine/CrossTrackKP", CROSS_TRACK_KP);

  /* Diagnostic requests, held rather than latched. */
  private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
  private final SwerveRequest.Idle idle = new SwerveRequest.Idle();

  /** Held so the speed-level buttons can change its speed without interrupting it. */
  final TeleopSwerve teleopSwerve;

  /** Null on the real robot. */
  private final SimHooks sim;

  public RobotContainer() {
    this(null);
  }

  /** @param sim only for a simulator; null on the real robot */
  RobotContainer(SimHooks sim) {
    this.sim = sim;
    // BLine flips paths around a corner origin. The 2027 origin is the center of the field, so size 0.
    FlippingUtil.fieldSizeX = 0;
    FlippingUtil.fieldSizeY = 0;

    // WPILib 2027 pads apply their own 0.1 deadband. TeleopSwerve and the jog bindings already do, so
    // turn the built-in one off or it is applied twice and the sticks feel dead near the centre.
    driverController.getController().setLeftXDeadband(0);
    driverController.getController().setLeftYDeadband(0);
    driverController.getController().setRightXDeadband(0);
    operatorController.getController().setLeftYDeadband(0);
    operatorController.getController().setRightYDeadband(0);

    // R1 held = robot-relative driving; released = field-relative.
    teleopSwerve =
        new TeleopSwerve(
            drivetrain,
            () -> stick(-driverController.getLeftY(), "forward", "back"),
            () -> stick(-driverController.getLeftX(), "left", "right"),
            () -> stick(-driverController.getRightX(), "turnLeft", "turnRight"),
            drivingButton(driverController.R1()),
            () -> elevator.getElevatorPositionInches() >= RAISED_ELEVATOR_HEIGHT_INCHES);
    drivetrain.setDefaultCommand(teleopSwerve);

    // Hold-in-place defaults: whenever nothing else is driving the elevator or an arm (after a jog,
    // or when a jog cancels a pose — a pose owns all three, so touching one cancels the lot), it
    // holds wherever it is instead of going unpowered. Without these the elevator dropped and the
    // arms drooped. New in Nov 2026; the Worlds code had no defaults here.
    elevator.setDefaultCommand(Elevate.holdCurrentHeight(elevator));
    algaeArm.setDefaultCommand(SetAlgaeArm.holdCurrentAngle(algaeArm));
    tikiTorchArm.setDefaultCommand(SetTikiTorchArm.holdCurrentAngle(tikiTorchArm));

    // Rollers idle to a light hold rather than zero, so a held game piece does not slip. The 2025
    // code did this with whileFalse(rest()) on every binding; a default command is the same
    // behaviour with one place to change it.
    algaeRoller.setDefaultCommand(VelocityAlgaeRoller.rest(algaeRoller));
    tikiTorchRoller.setDefaultCommand(VelocityTikiTorchRoller.rest(tikiTorchRoller));
    lights.setDefaultCommand(new TeleopLights(lights, elevator));

    configureDriverBindings();
    configureOperatorBindings();

    // EVERY option here must hold the drivetrain for the WHOLE autonomous period. An auto command
    // that finishes early releases the drivetrain while the robot is still enabled, and
    // CommandScheduler immediately re-schedules the default command, TeleopSwerve, which reads the
    // live sticks.
    autoChooser.addDefault("Do Nothing", drivetrain.applyRequest(() -> idle));
    autoChooser.add("Drive Forward 5s", driveForwardAuto());
    // BLine floor tests, straight ahead, named by distance. Speeds are limited in each path file
    // (path limits override config.json). BLine files are in metres; the distances are exact feet.
    // Forward 2 ft: 0.6096 m at 0.5 m/s (1.6 ft/s), 1.0 m/s^2. Needs about 3 ft clear.
    autoChooser.add("BLine test: Forward 2 ft", blineTestAuto("Forward 2 ft"));
    // Forward 7 ft: 2.1336 m at 1.0 m/s (3.3 ft/s), 1.5 m/s^2. Needs about 9 ft clear.
    autoChooser.add("BLine test: Forward 7 ft", blineTestAuto("Forward 7 ft"));
    // Spin 360: one full counter-clockwise turn, 90 deg per quarter, while driving 5 ft forward at
    // 0.2 m/s (about 14 s in simulation). Needs about 7 ft clear.
    // BLine spreads the turn over path progress, so the turn has to keep up
    // with the drive: capped at the driver's medium-mode rate (135 deg/s). Don't drive much slower:
    // with drive kS = 0 the wheels never broke free at 0.06 m/s, so neither move started.
    autoChooser.add("BLine test: Spin 360", blineTestAuto("Spin 360"));
    // Mill loop: a 14 ft x 6 ft rectangle on the mill carpet (27.5 x 15 ft), drawn on the "Mill
    // carpet" field in BLine Web. Starts and ends at (3 ft, 3 ft) facing +X: forward 14 ft, strafe
    // left 6 ft turning to 90 deg, back 14 ft sideways, home turning to 0. 1.0 m/s, 90 deg/s, about
    // 13 s. Tape the start spot and measure how far from it the robot stops. Either alliance: test
    // autos run from wherever the robot is.
    autoChooser.add("Mill: Loop", blineTestAuto("Mill loop"));
    // The mill autos below use real spots on the mill carpet (corner origin, as drawn in BLine), so they
    // are never flipped, and they set the robot's position and heading from the path. Put the robot on
    // the path's start, facing the way it is drawn. NOT tried on the real robot yet: see README.
    //
    // These two leave the path for an algae on the stretch marked "Chase On" to "Chase Off" in BLine.
    // The camera needs an object detection model on PIECE_PIPELINE; without one they just drive the path.
    autoChooser.add("Mill: Forward", chaseAuto("Mill forward"));
    autoChooser.add("Mill: Chase", chaseAuto("Mill chase"));
    // Two corals from the square to L4, driving the "Coral 1" to "Coral 7" paths. Moves the elevator.
    PathSeries.registerArm(
        Map.of(
            "station", () -> moveArm(INTAKE_HEIGHT, INTAKE, SetEndeffector::intake),
            "L1", () -> moveArm(L1_HEIGHT, L1_SCORE, SetEndeffector::l1),
            "L2", () -> moveArm(L2_HEIGHT, L2_SCORE, SetEndeffector::l2),
            "L3", () -> moveArm(L3_HEIGHT, L3_SCORE, SetEndeffector::l3),
            "L4", () -> moveArm(L4_HEIGHT, L4_SCORE, SetEndeffector::teleopL4),
            "rest", () -> moveArm(REST_HEIGHT, ALGAE_CLEAR, SetEndeffector::rest)));
    autoChooser.add("Mill: Coral", coralAuto());
    Tunables.publish("Auto Chooser", autoChooser);

    // BLine tuning. The gains (translationKp and friends above) start at the Constants values every
    // boot and can be edited on the dashboard between runs; the next path auto picks them up. Copy
    // the tuned numbers back into BLineConstants, or they are lost on the next reboot.
    // BLine's own readouts while following (FollowPath/crossTrackError, rotationErrorDeg,
    // remainingPathDistanceMeters, translationControllerOutput, finished...).
    FollowPathV2.setDoubleLoggingConsumer(
        entry -> Telemetry.log(entry.getFirst(), entry.getSecond()));
    FollowPathV2.setBooleanLoggingConsumer(
        entry -> Telemetry.log(entry.getFirst(), entry.getSecond()));
  }

  /** A driver stick. On the real robot it is just the stick. */
  private double stick(double value, String more, String less) {
    return sim == null ? value : sim.stick(value, more, less);
  }

  /** A driver button. On the real robot it is just the button. */
  private Trigger drivingButton(Trigger button) {
    return sim == null ? button : button.and(() -> !sim.areDriverButtonsOff());
  }

  Command setSpeedLevel(SpeedLevel level) {
    return Commands.runOnce(() -> teleopSwerve.setSpeedLevel(level))
        .ignoringDisable(true)
        .withName("Speed " + level.name().toLowerCase());
  }

  private void configureDriverBindings() {
    // L1 re-zeroes the field-centric heading, as on EVE and MiniSwerve. Press it only with the robot facing straight away
    // from your own driver station: vision (MegaTag2) takes this heading as the field heading.
    // Vision re-seeds its position afterwards, because every MegaTag2 position depends on heading.
    drivingButton(driverController.L1())
        .onTrue(
            drivetrain.runOnce(
                () -> {
                  drivetrain.seedFieldCentric();
                  vision.requestReseed();
                }));

    drivingButton(driverController.cross()).whileTrue(drivetrain.applyRequest(() -> brake));

    // Speed levels: Square = slow, Triangle = medium, Circle = fast. Starts slow every boot.
    // Percentages are in DrivetrainConstants; the current level shows in Elastic as
    // Drive/SpeedLevel. These require nothing, so pressing one changes speed mid-drive without
    // interrupting driving. (Circle used to point the wheels, a CTRE template bring-up tool.)
    drivingButton(driverController.square()).onTrue(setSpeedLevel(SpeedLevel.SLOW));
    drivingButton(driverController.triangle()).onTrue(setSpeedLevel(SpeedLevel.MEDIUM));
    drivingButton(driverController.circle()).onTrue(setSpeedLevel(SpeedLevel.FAST));

    // Deep climb stays on the driver pad, as at Worlds. The person watching the cage runs it.
    drivingButton(driverController.dpadRight()).onTrue(Climb.up(climber));
    drivingButton(driverController.dpadLeft()).onTrue(Climb.down(climber));

    // Hold the configured neutral mode while disabled instead of coasting freely.
    RobotModeTriggers.disabled()
        .whileTrue(drivetrain.applyRequest(() -> idle).ignoringDisable(true));

    drivetrain.registerTelemetry(logger::telemeterize);
  }

  /**
   * COMPETITION LAYOUT. The Worlds operator layout, except that L1 and Rest are swapped (D-pad
   * right = L1, X = Rest; team's call, Dec 2026), so all four coral levels sit on the D-pad. The
   * manual jogs are kept on controls the competition layout leaves free.
   *
   * <p>Bring-up note: the per-subsystem closed-loop test bindings that used to sit on the face
   * buttons are gone, because the face buttons are scoring poses again. Every mechanism was
   * verified individually before this layout went back on. To test one subsystem in isolation
   * again, jog it from the sticks or the stick-press buttons rather than un-binding the poses.
   */
  private void configureOperatorBindings() {
    // ---- Scoring poses. Each moves elevator + both arms through the staged clearance sequence ----
    operatorController.dpadUp().onTrue(SetEndeffector.teleopL4(elevator, tikiTorchArm, algaeArm));
    operatorController.dpadDown().onTrue(SetEndeffector.l3(elevator, tikiTorchArm, algaeArm));
    operatorController.dpadLeft().onTrue(SetEndeffector.l2(elevator, tikiTorchArm, algaeArm));
    operatorController.dpadRight().onTrue(SetEndeffector.l1(elevator, tikiTorchArm, algaeArm));

    operatorController.x().onTrue(SetEndeffector.rest(elevator, tikiTorchArm, algaeArm));
    operatorController.a().onTrue(SetEndeffector.floor(elevator, tikiTorchArm, algaeArm));
    operatorController.b().onTrue(SetEndeffector.intake(elevator, tikiTorchArm, algaeArm));
    operatorController.y().onTrue(SetEndeffector.barge(elevator, tikiTorchArm, algaeArm));
    operatorController.view().onTrue(SetEndeffector.lowAlgae(elevator, tikiTorchArm, algaeArm));
    operatorController.menu().onTrue(SetEndeffector.highAlgae(elevator, tikiTorchArm, algaeArm));

    // ---- Rollers. Triggers and bumpers, held ----
    operatorController.rightTrigger(0.25).whileTrue(VelocityTikiTorchRoller.intake(tikiTorchRoller));
    operatorController.rightBumper().whileTrue(VelocityTikiTorchRoller.outtake(tikiTorchRoller));
    operatorController.leftTrigger(0.25).whileTrue(VelocityAlgaeRoller.outtake(algaeRoller));
    operatorController.leftBumper().whileTrue(VelocityAlgaeRoller.intake(algaeRoller));

    // ---- Manual jogs, kept for recovery ----
    // These are what gets a mispositioned mechanism back without a redeploy, so they stay bound in
    // competition. They sit on controls the Worlds layout never used, so nothing is displaced.
    // All three interrupt whatever pose is holding, which is the point.
    // Algae stick is NOT negated: negative output raises this arm, and stick up reads negative, so
    // up = up. The coral arm is the other way round. Found on the robot 2026-12-22.
    new Trigger(() -> Math.abs(operatorController.getLeftY()) > DRIVE_DEADBAND)
        .whileTrue(new MoveAlgaeArm(algaeArm, () -> operatorController.getLeftY()));
    new Trigger(() -> Math.abs(operatorController.getRightY()) > DRIVE_DEADBAND)
        .whileTrue(new MoveTikiTorchArm(tikiTorchArm, () -> -operatorController.getRightY()));

    // Elevator jog on the stick-press buttons, since the D-pad is scoring poses again. Negative
    // raises the carriage, confirmed on the robot.
    operatorController.rightStick().whileTrue(new MoveElevator(elevator, -JOG_SPEED));
    operatorController.leftStick().whileTrue(new MoveElevator(elevator, JOG_SPEED));
  }

  /**
   * Builds the BLine path follower, wired to the CTRE drivetrain.
   *
   * <p>BLine wants four plain accessors — pose, measured speeds, a speeds consumer, and a pose
   * reset. CTRE exposes the first two on {@code getState()} and the last directly; the consumer
   * is an {@code ApplyRobotVelocity} request, which is the robot-relative entry point the follower
   * expects.
   *
   * <p>Paths are drawn driving toward +X. On the 2027 field that is away from the red wall, so blue
   * flips them. BLine's own default flips red, from before the field directions changed.
   */
  private FollowPathV2.Builder buildPathFollower() {
    return buildPathFollower(UnaryOperator.identity());
  }

  /** @param limit has the last word on the driving speeds, so a command can hold the robot back */
  private FollowPathV2.Builder buildPathFollower(UnaryOperator<ChassisVelocities> limit) {
    Path.setDefaultGlobalConstraints(
        new Path.DefaultGlobalConstraints(
            MAX_VELOCITY_MPS,
            MAX_ACCELERATION_MPS2,
            MAX_ANGULAR_VELOCITY_DEG_PER_SEC,
            MAX_ANGULAR_ACCELERATION_DEG_PER_SEC2,
            END_TRANSLATION_TOLERANCE_METERS,
            END_ROTATION_TOLERANCE_DEG,
            INTERMEDIATE_HANDOFF_RADIUS_METERS));

    SwerveRequest.ApplyRobotVelocity autoDrive = new SwerveRequest.ApplyRobotVelocity();

    return new FollowPathV2.Builder(
            DriveType.SWERVE,
            drivetrain,
            () -> drivetrain.getState().Pose,
            drivetrain::resetPose,
            () -> drivetrain.getState().Velocity,
            velocity -> drivetrain.setControl(autoDrive.withVelocity(limit.apply(velocity))),
            new PIDController(translationKp.get(), 0, 0),
            new PIDController(rotationKp.get(), 0, 0),
            new PIDController(crossTrackKp.get(), 0, 0))
        .withShouldFlip(() -> MatchState.getAlliance().orElse(Alliance.RED) == Alliance.BLUE);
  }

  /**
   * Follows a path authored in the BLine Web editor.
   *
   * @param pathName file name without extension, from src/main/deploy/autos/paths/
   */
  public Command followPath(String pathName) {
    // Built fresh per run so gains edited in Elastic take effect without a redeploy.
    return buildPathFollower().build(new Path(pathName)).withPoseReset();
  }

  /**
   * Follows one BLine path, then holds the drivetrain for the rest of auto (see the rule in the
   * constructor). The path file is loaded when auto starts, not at boot: a missing or broken file
   * reports an error to the Driver Station and the robot sits still, instead of crashing the code.
   *
   * <p>FollowPath resets odometry to the path's start point, keeping the current heading, so the
   * path runs relative to wherever the robot is. Vision corrections are paused in autonomous
   * (VisionConstants.VISION_IN_AUTO) so a tag coming into view cannot move that start mid-path.
   */
  private Command blinePathAuto(String pathName) {
    return Commands.sequence(
        Commands.defer(
            () -> {
              try {
                return followPath(pathName);
              } catch (RuntimeException e) {
                DriverStationErrors.reportError(
                    "BLine path '" + pathName + "' failed to load: " + e.getMessage(), false);
                return Commands.none();
              }
            },
            Set.of(drivetrain)),
        drivetrain.applyRequest(() -> idle));
  }

  /**
   * A BLine path for shop testing: first sets the heading exactly as L1 does, so the path's
   * "forward" is wherever the robot is facing when auto starts. Without this a robot that wasn't
   * lined up with L1 first turns to the path's start heading and drives off its line (Spin 360
   * went 360 + 90 that way). Field paths must not use this: they need the real field heading.
   */
  Command blineTestAuto(String pathName) {
    return Commands.sequence(
        drivetrain.runOnce(
            () -> {
              drivetrain.seedFieldCentric();
              vision.requestReseed();
            }),
        blinePathAuto(pathName));
  }

  // ---- Mill autos ----

  /**
   * Slowest turn while it still has turning to do. Without it the last few degrees are too slow to beat
   * wheel friction, and the robot sits at the end of a path until it times out. MiniSwerve needed it too.
   */
  private static final double MIN_TURN_DEG_PER_SEC = 40;

  /** Dutchman's middle to its bumper corner, from the CAD outline (978 x 877 mm). */
  private static final double OWN_RADIUS_METERS = 0.657;

  /**
   * Tells the mill autos where other robots are, so they can steer around them. Nothing on the robot
   * can see other robots yet, so this is switched off.
   */
  private RobotAvoider.View otherRobots =
      new RobotAvoider.View() {
        @Override
        public boolean isOn() {
          return false;
        }

        @Override
        public List<Translation2d> robots(Pose2d here) {
          return List.of();
        }

        @Override
        public List<double[]> boxes() {
          return List.of();
        }
      };

  /** For the simulator now, and a camera that can spot robots later. */
  void setOtherRobots(RobotAvoider.View view) {
    otherRobots = view;
  }

  final PathSeries coralPaths =
      new PathSeries(
          "Coral",
          this::followMillPath,
          () -> VelocityTikiTorchRoller.intake(tikiTorchRoller),
          () -> VelocityTikiTorchRoller.outtake(tikiTorchRoller),
          this::isArmThere,
          () -> this.chasing != null && this.chasing.isWaiting());

  /** Where the last "Arm" trigger sent the elevator (inches) and the coral arm (degrees). */
  private double armHeight = Double.NaN;

  private double armAngle = Double.NaN;

  /** The mill path running now. Its speed limit has the last word on every follower after the first. */
  private ChasePiece chasing;

  /** The line the running mill auto means to drive, for drawing. */
  List<Translation2d> getPlanned() {
    return chasing == null ? List.of() : chasing.getPlanned();
  }

  private interface ArmPose {
    Command to(Elevator elevator, TikiTorchArm tikiTorchArm, AlgaeArm algaeArm);
  }

  /** Runs beside the auto, not inside it, so the arm keeps holding while the robot drives on. */
  private void moveArm(double height, double angle, ArmPose pose) {
    armHeight = height;
    armAngle = angle;
    CommandScheduler.getInstance().schedule(pose.to(elevator, tikiTorchArm, algaeArm));
  }

  private boolean isArmThere() {
    return Math.abs(elevator.getElevatorPositionInches() - armHeight) < 1.5
        && Math.abs(tikiTorchArm.getDegrees() - armAngle) < 5;
  }

  /**
   * Follows one mill path, picking up to {@code maxPieces} algae off it on the way.
   *
   * @param first whether to set the robot's position and heading from the path's start
   */
  private ChasePiece millPath(Path path, boolean first, int maxPieces) {
    path.setPathConstraints(path.getPathConstraints().setMinVelocityDegPerSec(MIN_TURN_DEG_PER_SEC));
    return new ChasePiece(
        "Dutchman",
        drivetrain,
        path,
        () -> drivetrain.getState().Pose,
        new PieceCamera(),
        p -> {
          FollowPathV2 follow =
              buildPathFollower(v -> chasing.limitFirst(v)).withShouldFlip(() -> false).build(p);
          return first ? follow.withPoseReset() : follow;
        },
        p -> buildPathFollower(v -> chasing.limit(v)).withShouldFlip(() -> false).build(p),
        ChaseConstants.GRAB_DISTANCE_METERS,
        maxPieces,
        () -> maxPieces == 0 || algaeArm.getDegrees() < ChaseConstants.ARM_DOWN_DEG,
        new RobotAvoider(otherRobots, OWN_RADIUS_METERS));
  }

  private Command followMillPath(Path path, boolean first) {
    ChasePiece follow = millPath(path, first, 0);
    return follow.beforeStarting(() -> chasing = follow);
  }

  /** Follows a path, picking up one algae if the camera sees it, then holds the drivetrain. */
  Command chaseAuto(String pathName) {
    return millAuto(
            () -> {
              ChasePiece chase = millPath(new Path(pathName), true, 1);
              chasing = chase;
              // Arm down and roller in as soon as it goes for a piece; up again half a second after it.
              return chase.deadlineFor(
                  Commands.sequence(
                      Commands.waitUntil(chase::isIntaking),
                      Commands.deadline(
                          Commands.waitUntil(() -> !chase.isIntaking()),
                          SetEndeffector.floor(elevator, tikiTorchArm, algaeArm),
                          VelocityAlgaeRoller.intake(algaeRoller)),
                      SetEndeffector.rest(elevator, tikiTorchArm, algaeArm)));
            },
            Set.of(drivetrain, elevator, tikiTorchArm, algaeArm, algaeRoller))
        // Positions from before this auto mean nothing on the mill carpet.
        .beforeStarting(vision::requestReseed)
        .withName("Chase " + pathName);
  }

  Command coralAuto() {
    return millAuto(coralPaths::build, Set.of(drivetrain, tikiTorchRoller))
        // Without tags, being set down 1 degree wrong misses the reef by 4 in.
        .beforeStarting(() -> vision.setAllowedInAuto(true))
        .finallyDo(() -> vision.setAllowedInAuto(false))
        .withName("Mill: Coral"); // last, because every step above makes a new command without it
  }

  /** Builds the auto when it starts, so a bad path reports an error instead of crashing the code. */
  private Command millAuto(Supplier<Command> auto, Set<Subsystem> uses) {
    return Commands.sequence(
            Commands.defer(
                () -> {
                  try {
                    return auto.get();
                  } catch (RuntimeException e) {
                    DriverStationErrors.reportError("Mill auto: " + e.getMessage(), false);
                    return Commands.none();
                  }
                },
                uses),
            drivetrain.applyRequest(() -> idle));
  }

  /** Faces away from the wall, creeps forward, then holds the drivetrain for the rest of auto. */
  private Command driveForwardAuto() {
    SwerveRequest.RobotCentric forward = new SwerveRequest.RobotCentric();
    return Commands.sequence(
        // Re-zeroing the heading changes every MegaTag2 position, so vision must re-seed too.
        // Without this, vision rejected every reading for the rest of the match as a jump.
        drivetrain.runOnce(
            () -> {
              drivetrain.seedFieldCentric(Rotation2d.ZERO);
              vision.requestReseed();
            }),
        drivetrain
            .applyRequest(
                () ->
                    forward
                        .withVelocityX(AUTO_CREEP_SPEED_MPS)
                        .withVelocityY(0)
                        .withRotationalRate(0))
            .withTimeout(AUTO_DRIVE_SECONDS),
        drivetrain.applyRequest(() -> idle));
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }
}
