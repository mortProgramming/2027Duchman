package frc.robot;

import static frc.robot.Constants.ChaseConstants.IMAGE_CENTER_X_PIXELS;
import static frc.robot.Constants.ChaseConstants.IMAGE_FOCAL_PIXELS;
import static frc.robot.Constants.ChaseConstants.IMAGE_WIDTH_PIXELS;
import static frc.robot.Constants.ChaseConstants.PIECE_CLASS;
import static frc.robot.Constants.ChaseConstants.PIECE_PIPELINE;
import static frc.robot.Constants.ChaseConstants.PIECE_RADIUS_METERS;
import static frc.robot.Constants.VisionConstants.CAMERA_NAME;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.Utils;
import frc.robot.Constants.ChaseConstants;
import frc.robot.sim.MechanismPhysics;
import frc.robot.util.PieceCamera;
import frc.robot.util.RobotAvoider;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfEnvironmentVariable;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.backend.NetworkTablesTelemetryBackend;

/**
 * Runs one mill auto with moving arms, a pretend camera and a pretend parked robot. In real time, so run
 * one at a time. Set MILL_AUTO to chase, loop, between, coral or avoid; a normal build skips it. See README.
 */
@EnabledIfEnvironmentVariable(named = "MILL_AUTO", matches = "chase|loop|between|coral|avoid")
class MillAutoTest {
  private final NetworkTableInstance nt = NetworkTableInstance.getDefault();
  private final NetworkTable limelight = nt.getTable(CAMERA_NAME);
  private RobotContainer container;
  private MechanismPhysics arms;
  private Translation2d algae;
  private double last;
  private double worstLoop;
  private double printed;

  @Test
  void millAuto() throws Exception {
    assertTrue(HAL.initialize());
    TelemetryRegistry.registerBackend("", new NetworkTablesTelemetryBackend(nt, "/Telemetry"));
    container = new RobotContainer();
    CommandScheduler.getInstance().run(); // REVLib makes the simulated encoders on first use.
    arms = new MechanismPhysics(container.algaeArm, container.tikiTorchArm);
    last = Utils.getCurrentTimeSeconds();
    RobotState.observeUserProgramStarting();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
    // The mill is the same whichever alliance the Driver Station says.
    DriverStationSim.setAllianceStationId(
        "RED".equals(System.getenv("ALLIANCE")) ? AllianceStationID.RED_1 : AllianceStationID.BLUE_1);
    for (int i = 0; i < 25; i++) loop();
    DriverStationSim.setEnabled(true);
    for (int i = 0; i < 5; i++) loop();
    switch (System.getenv("MILL_AUTO")) {
      // 3 ft to the side of a path that runs along y = 0.91 m.
      case "chase" -> chase("Mill forward", new Translation2d(4.2, 1.8), 14, new Translation2d(7.3152, 0.9144));
      // The same on the loop, which has corners after it and ends where it began.
      case "loop" -> chase("Mill chase", new Translation2d(3.4, 1.8), 24, new Translation2d(0.9144, 0.9144));
      // An algae nearer to the loop's other long side than to the one it is chased from.
      case "between" -> chase("Mill chase", new Translation2d(3.5, 2.1), 24, new Translation2d(0.9144, 0.9144));
      case "coral" -> coral(null);
      default -> coral(new Translation2d(3.96, 2.74)); // on the way from the square to the reef
    }
    System.out.printf("slowest loop %.0f ms%n", worstLoop * 1000);
  }

  private void chase(String path, Translation2d ball, double seconds, Translation2d finish) throws Exception {
    algae = ball;
    Command auto = container.chaseAuto(path);
    CommandScheduler.getInstance().schedule(auto);
    double closest = 99;
    double farthest = 0;
    double facingError = 99;
    double armThen = 99;
    double rollerThen = 0;
    double end = Utils.getCurrentTimeSeconds() + seconds;
    while (Utils.getCurrentTimeSeconds() < end) {
      loop();
      Pose2d at = pose();
      if (System.getenv("VERBOSE") != null && Utils.getCurrentTimeSeconds() - printed > 0.5) {
        printed = Utils.getCurrentTimeSeconds();
        System.out.printf("  %.1f s left, x %.2f y %.2f %.0f deg, to go %.2f m, pos ok %.0f, turn ok %.0f, %s%n",
            end - printed, at.getX(), at.getY(), at.getRotation().getDegrees(), telemetry("FollowPath/remainingPathDistanceMeters"),
            flag("FollowPath/finishedTranslationAtSetpoint"), flag("FollowPath/finishedRotationAtSetpoint"),
            nt.getEntry("/Telemetry/Chase/Dutchman").getString(""));
      }
      farthest = Math.max(farthest, at.getX());
      if (algae == null) continue;
      double distance = at.getTranslation().getDistance(algae);
      if (distance < closest) {
        closest = distance;
        facingError = Math.toDegrees(algae.minus(at.getTranslation()).getAngle().orElseThrow()
            .minus(at.getRotation()).getRadians());
        armThen = telemetry("AlgaeArm/Degrees");
        rollerThen = telemetry("AlgaeRoller/Speed");
      }
      // From here the rollers would have it, so it isn't on the carpet any more.
      if (distance < ChaseConstants.GRAB_DISTANCE_METERS + 0.07) algae = null;
    }
    System.out.printf("chase: came within %.2f m, facing it to %.0f deg, arm %.0f deg, roller %.2f; ended %s%n",
        closest, facingError, armThen, rollerThen, pose());
    System.out.println("arm after: " + telemetry("AlgaeArm/Degrees"));
    assertEquals(ChaseConstants.TAG_PIPELINE, limelight.getEntry("pipeline").getDouble(-1), "camera not back on tags");
    assertTrue(closest < 0.75, "never got to the algae");
    assertTrue(farthest > 4.8, "skipped the far end of the path, got to " + farthest);
    assertTrue(Math.abs(facingError) < 20, "not facing the algae");
    assertTrue(armThen < -15, "arm wasn't down");
    assertTrue(Math.abs(rollerThen) > 0.1, "roller wasn't running");
    assertEquals(finish.getX(), pose().getX(), 0.10, "didn't finish the path");
    assertEquals(finish.getY(), pose().getY(), 0.10, "didn't get back on the path");
  }

  private void coral(Translation2d parked) throws Exception {
    if (parked != null) {
      container.setOtherRobots(
          new RobotAvoider.View() {
            @Override public boolean isOn() { return true; }
            @Override public List<Translation2d> robots(Pose2d here) { return List.of(parked); }
            @Override public List<double[]> boxes() { return List.of(new double[] {7.498, 1.806, 7.854, 2.766}); }
          });
    }
    Command auto = container.coralAuto();
    CommandScheduler.getInstance().schedule(auto);
    List<String> scored = new ArrayList<>();
    double nearest = 99;
    boolean wasOut = false;
    double started = Utils.getCurrentTimeSeconds();
    double end = started + (parked == null ? 32 : 42);
    while (Utils.getCurrentTimeSeconds() < end && scored.size() < 2) {
      loop();
      Pose2d at = pose();
      if (parked != null) nearest = Math.min(nearest, at.getTranslation().getDistance(parked));
      if (System.getenv("VERBOSE") != null && Utils.getCurrentTimeSeconds() - printed > 0.5) {
        printed = Utils.getCurrentTimeSeconds();
        System.out.printf("  %.1f s x %.3f y %.3f %.1f deg, left %.3f m, pos ok %.0f, turn ok %.0f, elevator %.1f, arm %.0f%n",
            printed - started, at.getX(), at.getY(), at.getRotation().getDegrees(), telemetry("FollowPath/remainingPathDistanceMeters"),
            flag("FollowPath/finishedTranslationAtSetpoint"), flag("FollowPath/finishedRotationAtSetpoint"),
            telemetry("Elevator/Height"), telemetry("TikiTorchArm/Degrees"));
      }
      boolean out = telemetry("TikiTorchRoller/Speed") == Constants.TikiTorchRollerConstants.OUTTAKE_SPEED;
      if (out && !wasOut) {
        double height = telemetry("Elevator/Height");
        double angle = telemetry("TikiTorchArm/Degrees");
        scored.add(at.toString());
        System.out.printf("%.1f s scored at x %.3f y %.3f, %.1f deg, elevator %.1f in, arm %.0f deg%n",
            Utils.getCurrentTimeSeconds() - started, at.getX(), at.getY(), at.getRotation().getDegrees(), height, angle);
        assertEquals(6.98, at.getX(), 0.08, "distance from the reef");
        assertEquals(Constants.ElevatorConstants.L4_HEIGHT, height, 2, "elevator at L4");
        assertEquals(Constants.TikiTorchArmConstants.L4_SCORE, angle, 6, "arm at L4");
      }
      wasOut = out;
    }
    if (parked != null) System.out.printf("closest to the parked robot, middle to middle: %.2f m%n", nearest);
    assertEquals(2, scored.size(), "corals scored");
    System.out.println("tag corrections used: " + telemetry("Vision/Accepted"));
    assertTrue(telemetry("Vision/Accepted") > 100, "tags didn't correct the position");
    assertTrue(nearest > 1.0, "bumped the parked robot");
    auto.cancel();
  }

  private void loop() throws Exception {
    double now = Utils.getCurrentTimeSeconds();
    worstLoop = Math.max(worstLoop, now - last);
    arms.update(now - last);
    last = now;
    see();
    DriverStationSim.notifyNewData();
    HAL.simPeriodicBefore(); // REV\'s simulated motors only run on this
    CommandScheduler.getInstance().run();
    HAL.simPeriodicAfter();
    Thread.sleep(15);
  }

  /** What the Limelight would send for the algae, if its model could see it. */
  private void see() {
    double[] box = new double[0];
    if (algae != null && limelight.getEntry("pipeline").getDouble(0) == PIECE_PIPELINE) {
      Translation3d t = new Pose3d(algae.getX(), algae.getY(), PIECE_RADIUS_METERS, Rotation3d.ZERO)
          .relativeTo(new Pose3d(pose()).plus(PieceCamera.ROBOT_TO_CAMERA)).getTranslation();
      double across = Math.atan2(-t.getY(), t.getX());
      double half = Math.asin(Math.min(1, PIECE_RADIUS_METERS / Math.hypot(t.getX(), t.getY())));
      double left = pixel(across - half);
      double right = pixel(across + half);
      if (t.getX() > PIECE_RADIUS_METERS && right - left > 5) {
        box = new double[] {PIECE_CLASS, Math.toDegrees(across), Math.toDegrees(Math.atan2(t.getZ(), t.getX())), 1,
            left, 0, right, 0, right, 9, left, 9};
      }
    }
    limelight.getEntry("rawdetections").setDoubleArray(box);
    // A tag 2 m away that agrees with where the robot is, in the camera's half-turned directions.
    Pose2d at = pose();
    limelight.getEntry("botpose_orb").setDoubleArray(
        new double[] {-at.getX(), -at.getY(), 0, 0, 0, at.getRotation().getDegrees() + 180, 20, 1, 0, 2, 1});
  }

  private static double pixel(double angle) {
    return Math.clamp(IMAGE_CENTER_X_PIXELS + IMAGE_FOCAL_PIXELS * Math.tan(angle), 0, IMAGE_WIDTH_PIXELS);
  }

  private Pose2d pose() {
    double[] p = nt.getTable("Pose").getEntry("robotPose").getDoubleArray(new double[3]);
    return new Pose2d(p[0], p[1], org.wpilib.math.geometry.Rotation2d.fromDegrees(p[2]));
  }

  private double telemetry(String key) {
    return nt.getEntry("/Telemetry/" + key).getDouble(Double.NaN);
  }

  private double flag(String key) {
    return nt.getEntry("/Telemetry/" + key).getBoolean(false) ? 1 : 0;
  }
}
