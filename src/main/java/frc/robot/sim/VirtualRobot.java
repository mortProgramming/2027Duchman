package frc.robot.sim;

import java.nio.file.Path;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.simulation.BatterySim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

import frc.robot.RobotModel;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.AlgaeRoller;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.TikiTorchRoller;

/**
 * The virtual Dutchman on the virtual mill carpet. Only ever created in simulation.
 *
 * <p>The robot code above this package doesn't know it is being simulated: this class stands in for
 * the motors, sensors, camera and carpet. How to run it: virtual-robot/README.md.
 *
 * <p>Two positions, on purpose. {@code /VirtualRobot/TruePose} is where the robot really is;
 * {@code /DriveState/Pose} is where its code thinks it is. The gap between them is odometry error.
 */
public class VirtualRobot {
  private static final String AUTO_START_KEY = "VirtualRobot/Autos begin on the start spot";
  /**
   * How far off the start spot autos really begin: inches along +X, inches along +Y, degrees. The
   * robot code isn't told, like a robot that was set down slightly wrong. The auto tester sets it.
   */
  static final String START_ERROR_KEY = "VirtualRobot/Start error (in, in, deg)";
  /** Long enough for the gyro to report the new heading before the auto reads it. */
  private static final double SETTLE_SECONDS = 0.2;

  private final CommandSwerveDrivetrain drivetrain;
  private final TikiTorchRoller coralRoller;
  private final AlgaeRoller algaeRoller;
  private final RobotModel model;

  private final MillField field =
      MillField.load(
          Path.of(Filesystem.getLaunchDirectory().getPath(), "virtual-robot", "mill_field.json"));
  private final SwervePhysics driving;
  private final MechanismPhysics mechanisms = new MechanismPhysics();
  private final LimelightSim camera = new LimelightSim(field);
  private final HeldPieces pieces = new HeldPieces();

  private final StructPublisher<Pose2d> truePose =
      NetworkTableInstance.getDefault()
          .getStructTopic("/VirtualRobot/TruePose", Pose2d.struct)
          .publish();

  public VirtualRobot(
      CommandSwerveDrivetrain drivetrain,
      TikiTorchRoller coralRoller,
      AlgaeRoller algaeRoller,
      RobotModel model) {
    this.drivetrain = drivetrain;
    this.coralRoller = coralRoller;
    this.algaeRoller = algaeRoller;
    this.model = model;

    driving =
        new SwervePhysics(
            drivetrain,
            field,
            TunerConstants.FrontLeft,
            TunerConstants.FrontRight,
            TunerConstants.BackLeft,
            TunerConstants.BackRight);
    drivetrain.setSimulation(driving::update);
    drivetrain.resetPose(field.start);

    SmartDashboard.putBoolean(AUTO_START_KEY, true);
    SmartDashboard.putNumberArray(START_ERROR_KEY, new double[3]);
    SmartDashboard.putData(
        "VirtualRobot/Put robot on start spot",
        Commands.runOnce(this::putOnStartSpot).ignoringDisable(true).withName("Put on start spot"));

    if (System.getenv("VIRTUAL_ROBOT_TEST") == null) { // The self-test runs on real time.
      new PauseWhileDisabled().start();
      new SteadyTimeBar().start();
    }
  }

  /** Like carrying the robot back to the tape. Its odometry is corrected too. */
  private void putOnStartSpot() {
    driving.place(field.start);
    drivetrain.resetPose(field.start);
  }

  /** Sets the robot on the start spot first, the way a person would before running an auto. */
  public Command startingOnSpot(Command auto) {
    if (auto == null || !SmartDashboard.getBoolean(AUTO_START_KEY, true)) {
      return auto;
    }
    // asProxy: the same auto command has to be reusable for the next run.
    return Commands.sequence(
        Commands.runOnce(() -> driving.place(startWithError())),
        // The gyro has to report the new heading before the odometry is told where it is.
        Commands.waitSeconds(SETTLE_SECONDS),
        Commands.runOnce(() -> drivetrain.resetPose(field.start)),
        auto.asProxy());
  }

  private Pose2d startWithError() {
    double[] error = SmartDashboard.getNumberArray(START_ERROR_KEY, new double[3]);
    if (error.length != 3) {
      return field.start;
    }
    return new Pose2d(
        field.start.getX() + Units.inchesToMeters(error[0]),
        field.start.getY() + Units.inchesToMeters(error[1]),
        field.start.getRotation().plus(Rotation2d.fromDegrees(error[2])));
  }

  /** Call from simulationPeriodic. */
  public void update() {
    mechanisms.update(TimedRobot.kDefaultPeriod);
    RoboRioSim.setVInVoltage(
        BatterySim.calculateDefaultBatteryLoadedVoltage(driving.getSupplyCurrent()));

    Pose2d pose = driving.getPose();
    truePose.set(pose);
    camera.update(pose);
    pieces.update(pose, model, coralRoller, algaeRoller);

    Pose2d believed = drivetrain.getState().Pose;
    putInches("InchesFromStartSpot", pose, field.start);
    putInches("OdometryErrorInches", pose, believed);
    SmartDashboard.putNumber("VirtualRobot/X ft", Units.metersToFeet(pose.getX()));
    SmartDashboard.putNumber("VirtualRobot/Y ft", Units.metersToFeet(pose.getY()));
    SmartDashboard.putNumber("VirtualRobot/Heading deg", pose.getRotation().getDegrees());
    SmartDashboard.putBoolean("VirtualRobot/TouchingWall", driving.isTouchingWall());
  }

  private static void putInches(String name, Pose2d a, Pose2d b) {
    SmartDashboard.putNumber(
        "VirtualRobot/" + name,
        Units.metersToInches(a.getTranslation().getDistance(b.getTranslation())));
  }
}
