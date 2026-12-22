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
import static frc.robot.Constants.ElevatorConstants.JOG_SPEED;
import static frc.robot.Constants.OperatorConstants.DRIVER_CONTROLLER_PORT;
import static frc.robot.Constants.OperatorConstants.DRIVE_DEADBAND;
import static frc.robot.Constants.OperatorConstants.OPERATOR_CONTROLLER_PORT;

import com.ctre.phoenix6.swerve.SwerveRequest;

import frc.robot.lib.BLine.FollowPath;
import frc.robot.lib.BLine.Path;

import java.util.Set;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandPS4Controller;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import frc.robot.commands.MoveTikiTorchArm;
import frc.robot.commands.Climb;
import frc.robot.commands.Elevate;
import frc.robot.commands.MoveAlgaeArm;
import frc.robot.commands.MoveElevator;
import frc.robot.commands.SetAlgaeArm;
import frc.robot.commands.SetEndeffector;
import frc.robot.commands.SetTikiTorchArm;
import frc.robot.commands.TeleopLights;
import frc.robot.commands.TeleopSwerve;
import frc.robot.commands.TeleopSwerve.SpeedLevel;
import frc.robot.commands.VelocityAlgaeRoller;
import frc.robot.commands.VelocityTikiTorchRoller;
import frc.robot.generated.TunerConstants;
import frc.robot.sim.VirtualRobot;
import frc.robot.subsystems.AlgaeArm;
import frc.robot.subsystems.AlgaeRoller;
import frc.robot.subsystems.Climber;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.Lights;
import frc.robot.subsystems.TikiTorchArm;
import frc.robot.subsystems.TikiTorchRoller;
import frc.robot.subsystems.Vision;

/**
 * Binds hardware to commands.
 *
 * <p>Two controllers, two different classes, because they are two different physical pads. The
 * driver uses a PlayStation controller on port 0, so it needs CommandPS4Controller: read through
 * CommandXboxController, a PlayStation pad reports axis 4 as the R2 trigger, which rests at -1 and
 * drove the robot with nobody touching it. The operator uses an Xbox pad on port 1. Do not unify
 * these classes without swapping the hardware to match.
 *
 * <p>Subsystems are constructed here and passed into commands, rather than reached through
 * singletons the way the 2025 code did.
 */
public class RobotContainer {
  private final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

  private final Elevator elevator = new Elevator();
  private final AlgaeArm algaeArm = new AlgaeArm();
  private final AlgaeRoller algaeRoller = new AlgaeRoller();
  private final TikiTorchArm tikiTorchArm = new TikiTorchArm();
  private final TikiTorchRoller tikiTorchRoller = new TikiTorchRoller();
  private final Climber climber = new Climber();
  private final Lights lights = new Lights();
  private final Vision vision = new Vision(drivetrain);

  /** Moving parts for AdvantageScope's 3D view. */
  private final RobotModel robotModel = new RobotModel(elevator, algaeArm, tikiTorchArm);
  /** The simulated robot and mill carpet. Null on the real robot. */
  private final VirtualRobot virtualRobot =
      RobotBase.isSimulation()
          ? new VirtualRobot(drivetrain, tikiTorchRoller, algaeRoller, robotModel)
          : null;

  private final CommandPS4Controller driverController =
      new CommandPS4Controller(DRIVER_CONTROLLER_PORT);
  private final CommandXboxController operatorController =
      new CommandXboxController(OPERATOR_CONTROLLER_PORT);

  private final Telemetry logger = new Telemetry(MAX_SPEED_MPS);
  private final SendableChooser<Command> autoChooser = new SendableChooser<>();

  /** Elastic keys for the BLine follower gains. Read each time a path auto starts. */
  private static final String TRANSLATION_KP_KEY = "BLine/TranslationKP";
  private static final String ROTATION_KP_KEY = "BLine/RotationKP";
  private static final String CROSS_TRACK_KP_KEY = "BLine/CrossTrackKP";

  /* Diagnostic requests, held rather than latched. */
  private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
  private final SwerveRequest.Idle idle = new SwerveRequest.Idle();

  /** Held so the speed-level buttons can change its speed without interrupting it. */
  private final TeleopSwerve teleopSwerve;

  public RobotContainer() {
    // L1 held = robot-relative driving; released = field-relative.
    teleopSwerve =
        new TeleopSwerve(
            drivetrain,
            () -> -driverController.getLeftY(),
            () -> -driverController.getLeftX(),
            () -> -driverController.getRightX(),
            driverController.L1(),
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
    autoChooser.setDefaultOption("Do Nothing", drivetrain.applyRequest(() -> idle));
    autoChooser.addOption("Drive Forward 5s", driveForwardAuto());
    // BLine floor tests, straight ahead, named by distance. Speeds are limited in each path file
    // (path limits override config.json). BLine files are in metres; the distances are exact feet.
    // Forward 2 ft: 0.6096 m at 0.5 m/s (1.6 ft/s), 1.0 m/s^2. Needs about 3 ft clear.
    autoChooser.addOption("BLine test: Forward 2 ft", blineTestAuto("Forward 2 ft"));
    // Forward 7 ft: 2.1336 m at 1.0 m/s (3.3 ft/s), 1.5 m/s^2. Needs about 9 ft clear.
    autoChooser.addOption("BLine test: Forward 7 ft", blineTestAuto("Forward 7 ft"));
    // Spin 360: one full counter-clockwise turn, 90 deg per quarter, while driving 5 ft forward at
    // 0.2 m/s (about 14 s in simulation). Needs about 7 ft clear.
    // BLine spreads the turn over path progress, so the turn has to keep up
    // with the drive: capped at the driver's medium-mode rate (135 deg/s). Don't drive much slower:
    // with drive kS = 0 the wheels never broke free at 0.06 m/s, so neither move started.
    autoChooser.addOption("BLine test: Spin 360", blineTestAuto("Spin 360"));
    // Mill loop: a 14 ft x 6 ft rectangle on the mill carpet (27.5 x 15 ft), drawn on the "Mill
    // carpet" field in BLine Web. Starts and ends at (3 ft, 3 ft) facing +X: forward 14 ft, strafe
    // left 6 ft turning to 90 deg, back 14 ft sideways, home turning to 0. 1.0 m/s, 90 deg/s, about
    // 13 s. Tape the start spot and measure how far from it the robot stops. BLUE alliance only:
    // the follower flips red paths with the full field size, which is off the carpet.
    autoChooser.addOption("Mill: Loop", blineTestAuto("Mill loop"));
    SmartDashboard.putData("Auto Chooser", autoChooser);

    // BLine tuning. The gains start at the Constants values every boot and can be edited in
    // Elastic between runs; the next path auto picks them up. Copy the tuned numbers back into
    // BLineConstants, or they are lost on the next reboot.
    SmartDashboard.putNumber(TRANSLATION_KP_KEY, TRANSLATION_KP);
    SmartDashboard.putNumber(ROTATION_KP_KEY, ROTATION_KP);
    SmartDashboard.putNumber(CROSS_TRACK_KP_KEY, CROSS_TRACK_KP);
    // BLine's own readouts while following (FollowPath/crossTrackError, rotationErrorDeg,
    // remainingPathDistanceMeters, translationControllerOutput, finished...).
    FollowPath.setDoubleLoggingConsumer(
        entry -> SmartDashboard.putNumber(entry.getFirst(), entry.getSecond()));
    FollowPath.setBooleanLoggingConsumer(
        entry -> SmartDashboard.putBoolean(entry.getFirst(), entry.getSecond()));
  }

  private Command setSpeedLevel(SpeedLevel level) {
    return Commands.runOnce(() -> teleopSwerve.setSpeedLevel(level))
        .ignoringDisable(true)
        .withName("Speed " + level.name().toLowerCase());
  }

  private void configureDriverBindings() {
    // R1 re-zeroes the field-centric heading. Press it only with the robot facing straight away
    // from your own driver station: vision (MegaTag2) takes this heading as the field heading.
    // Vision re-seeds its position afterwards, because every MegaTag2 position depends on heading.
    driverController
        .R1()
        .onTrue(
            drivetrain.runOnce(
                () -> {
                  drivetrain.seedFieldCentric();
                  vision.requestReseed();
                }));

    driverController.cross().whileTrue(drivetrain.applyRequest(() -> brake));

    // Speed levels: Square = slow, Triangle = medium, Circle = fast. Starts slow every boot.
    // Percentages are in DrivetrainConstants; the current level shows in Elastic as
    // Drive/SpeedLevel. These require nothing, so pressing one changes speed mid-drive without
    // interrupting driving. (Circle used to point the wheels, a CTRE template bring-up tool.)
    driverController.square().onTrue(setSpeedLevel(SpeedLevel.SLOW));
    driverController.triangle().onTrue(setSpeedLevel(SpeedLevel.MEDIUM));
    driverController.circle().onTrue(setSpeedLevel(SpeedLevel.FAST));

    // Deep climb stays on the driver pad, as at Worlds. The person watching the cage runs it.
    driverController.povRight().onTrue(Climb.up(climber));
    driverController.povLeft().onTrue(Climb.down(climber));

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
    operatorController.povUp().onTrue(SetEndeffector.teleopL4(elevator, tikiTorchArm, algaeArm));
    operatorController.povDown().onTrue(SetEndeffector.l3(elevator, tikiTorchArm, algaeArm));
    operatorController.povLeft().onTrue(SetEndeffector.l2(elevator, tikiTorchArm, algaeArm));
    operatorController.povRight().onTrue(SetEndeffector.l1(elevator, tikiTorchArm, algaeArm));

    operatorController.x().onTrue(SetEndeffector.rest(elevator, tikiTorchArm, algaeArm));
    operatorController.a().onTrue(SetEndeffector.floor(elevator, tikiTorchArm, algaeArm));
    operatorController.b().onTrue(SetEndeffector.intake(elevator, tikiTorchArm, algaeArm));
    operatorController.y().onTrue(SetEndeffector.barge(elevator, tikiTorchArm, algaeArm));
    operatorController.back().onTrue(SetEndeffector.lowAlgae(elevator, tikiTorchArm, algaeArm));
    operatorController.start().onTrue(SetEndeffector.highAlgae(elevator, tikiTorchArm, algaeArm));

    // ---- Rollers. Triggers and bumpers, held ----
    operatorController.rightTrigger(0.25).whileTrue(VelocityTikiTorchRoller.intake(tikiTorchRoller));
    operatorController.rightBumper().whileTrue(VelocityTikiTorchRoller.outtake(tikiTorchRoller));
    operatorController.leftTrigger(0.25).whileTrue(VelocityAlgaeRoller.outtake(algaeRoller));
    operatorController.leftBumper().whileTrue(VelocityAlgaeRoller.intake(algaeRoller));

    // ---- Manual jogs, kept for recovery ----
    // These are what gets a mispositioned mechanism back without a redeploy, so they stay bound in
    // competition. They sit on controls the Worlds layout never used, so nothing is displaced.
    // All three interrupt whatever pose is holding, which is the point.
    new Trigger(() -> Math.abs(operatorController.getLeftY()) > DRIVE_DEADBAND)
        .whileTrue(new MoveAlgaeArm(algaeArm, () -> -operatorController.getLeftY()));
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
   * is an {@code ApplyRobotSpeeds} request, which is the robot-relative entry point the follower
   * expects.
   *
   * <p>{@code withDefaultShouldFlip()} mirrors paths for the red alliance using the Driver
   * Station, so one authored path serves both sides.
   */
  private FollowPath.Builder buildPathFollower() {
    Path.setDefaultGlobalConstraints(
        new Path.DefaultGlobalConstraints(
            MAX_VELOCITY_MPS,
            MAX_ACCELERATION_MPS2,
            MAX_ANGULAR_VELOCITY_DEG_PER_SEC,
            MAX_ANGULAR_ACCELERATION_DEG_PER_SEC2,
            END_TRANSLATION_TOLERANCE_METERS,
            END_ROTATION_TOLERANCE_DEG,
            INTERMEDIATE_HANDOFF_RADIUS_METERS));

    SwerveRequest.ApplyRobotSpeeds autoDrive = new SwerveRequest.ApplyRobotSpeeds();

    return new FollowPath.Builder(
            drivetrain,
            () -> drivetrain.getState().Pose,
            () -> drivetrain.getState().Speeds,
            speeds -> drivetrain.setControl(autoDrive.withSpeeds(speeds)),
            new PIDController(SmartDashboard.getNumber(TRANSLATION_KP_KEY, TRANSLATION_KP), 0, 0),
            new PIDController(SmartDashboard.getNumber(ROTATION_KP_KEY, ROTATION_KP), 0, 0),
            new PIDController(SmartDashboard.getNumber(CROSS_TRACK_KP_KEY, CROSS_TRACK_KP), 0, 0))
        .withDefaultShouldFlip()
        .withPoseReset(drivetrain::resetPose);
  }

  /**
   * Follows a path authored in the BLine Web editor.
   *
   * @param pathName file name without extension, from src/main/deploy/autos/paths/
   */
  public Command followPath(String pathName) {
    // Built fresh per run so gains edited in Elastic take effect without a redeploy.
    return buildPathFollower().build(new Path(pathName));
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
                DriverStation.reportError(
                    "BLine path '" + pathName + "' failed to load: " + e.getMessage(), false);
                return Commands.none();
              }
            },
            Set.of(drivetrain)),
        drivetrain.applyRequest(() -> idle));
  }

  /**
   * A BLine path for shop testing: first sets the heading exactly as R1 does, so the path's
   * "forward" is wherever the robot is facing when auto starts. Without this a robot that wasn't
   * lined up with R1 first turns to the path's start heading and drives off its line (Spin 360
   * went 360 + 90 that way). Field paths must not use this: they need the real field heading.
   */
  private Command blineTestAuto(String pathName) {
    return Commands.sequence(
        drivetrain.runOnce(
            () -> {
              drivetrain.seedFieldCentric();
              vision.requestReseed();
            }),
        blinePathAuto(pathName));
  }

  /** Faces away from the wall, creeps forward, then holds the drivetrain for the rest of auto. */
  private Command driveForwardAuto() {
    SwerveRequest.RobotCentric forward = new SwerveRequest.RobotCentric();
    return Commands.sequence(
        // Re-zeroing the heading changes every MegaTag2 position, so vision must re-seed too.
        // Without this, vision rejected every reading for the rest of the match as a jump.
        drivetrain.runOnce(
            () -> {
              drivetrain.seedFieldCentric(Rotation2d.kZero);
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
    Command auto = autoChooser.getSelected();
    return virtualRobot == null ? auto : virtualRobot.startingOnSpot(auto);
  }

  /** Runs every loop after the subsystems have read their sensors. */
  public void periodic() {
    robotModel.update();
  }

  /** Runs every loop in simulation only. */
  public void simulationPeriodic() {
    virtualRobot.update();
  }
}
