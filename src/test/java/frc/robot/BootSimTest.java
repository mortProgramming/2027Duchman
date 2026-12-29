package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import bline.path.Path;
import com.ctre.phoenix6.Utils;
import frc.robot.util.LimelightHelpers;
import frc.robot.util.RobotLog;
import java.io.File;
import java.util.Arrays;
import org.junit.jupiter.api.Test;
import org.wpilib.backend.NetworkTablesTelemetryBackend;
import org.wpilib.backend.NetworkTablesTunableBackend;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.DualSenseControllerSim;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.tunable.TunableRegistry;

/**
 * Boots the whole robot in simulation. Catches what compiling can't: two devices on one SmartIO
 * port, a missing library, a broken path file, a wrong clock unit. It says nothing about real wiring.
 */
class BootSimTest {
  private DualSenseControllerSim pad;
  private RobotContainer container;

  @Test
  void bootsLoadsPathsAndDrives() throws Exception {
    assertTrue(HAL.initialize());
    // RobotBase does this on the robot. Without it nothing reaches the dashboard.
    NetworkTableInstance nt = NetworkTableInstance.getDefault();
    TelemetryRegistry.registerBackend("", new NetworkTablesTelemetryBackend(nt, "/Telemetry"));
    TunableRegistry.registerBackend("", new NetworkTablesTunableBackend(nt, "/Tunables"));
    // Every subsystem is built here; a double-booked SmartIO port or CAN ID throws.
    RobotLog.start();
    container = new RobotContainer();
    assertNotNull(container.getAutonomousCommand(), "chooser has no default auto");

    var topics = Arrays.stream(nt.getTopics()).map(t -> t.getName()).toList();
    for (String prefix : new String[] {
      "/Tunables/Auto Chooser/", "/Tunables/BLine/TranslationKP", "/Tunables/Vision/Seed heading from tag/"
    }) {
      assertTrue(topics.stream().anyMatch(t -> t.startsWith(prefix)), prefix + " not in " + topics);
    }

    File[] paths = new File("src/main/deploy/autos/paths").listFiles((d, n) -> n.endsWith(".json"));
    assertTrue(paths.length > 0);
    for (File f : paths) {
      assertTrue(new Path(f.getName().replace(".json", "")).isValid(), f.getName());
    }

    // Limelight timestamps must be on the same clock, in seconds, as the pose estimator.
    var camera = nt.getTable("limelight-front").getDoubleArrayTopic("botpose_orb").publish();
    camera.set(new double[] {1, 2, 0, 0, 0, 0, 20, 0, 0, 0, 0});
    var estimate = LimelightHelpers.getBotPoseEstimate_centered("limelight-front", true);
    assertEquals(Utils.getCurrentTimeSeconds() - 0.020, estimate.timestampSeconds, 0.5);

    // The robot does this after its constructor. Until then the beta reports no mode, not even auto.
    RobotState.observeUserProgramStarting();
    DriverStationSim.setDsAttached(true);
    pad = new DualSenseControllerSim(0);
    // 2027 field: +X points at the blue wall. Red drives toward it, blue drives away from it.
    for (var station : new AllianceStationID[] {AllianceStationID.RED_1, AllianceStationID.BLUE_1}) {
      double away = station == AllianceStationID.RED_1 ? 1 : -1;
      checkSticks(station, away);
      checkCamera(station, away, camera);
      checkAuto(station, "Forward 2 ft", 6, 0.6096);
      checkAuto(station, "Mill loop", 18, 0);
    }
    assertTrue(nt.getEntry("/Telemetry/Elevator/Height").exists());
    for (String key : new String[] {
      "Logs/WpilogOn", "Robot/LoopPeriodMs", "Robot/GcTotalMs", "Elevator/TargetHeight",
      "AlgaeArm/CurrentAmps", "TikiTorchArm/Command", "AlgaeRoller/Speed", "Vision/EstimatedPose"
    }) {
      assertTrue(nt.getEntry("/Telemetry/" + key).exists(), key + " not published");
    }
  }

  /** L1 with the front facing away from the driver, then stick forward and stick left. */
  private void checkSticks(AllianceStationID station, double away) throws InterruptedException {
    start(station, RobotMode.TELEOPERATED);
    pad.setL1Button(true);
    run(0.2);
    pad.setL1Button(false);
    run(0.2);
    double[] from = pose();
    assertEquals(away, Math.cos(Math.toRadians(from[2])), 0.01, station + " heading after L1");
    pad.setLeftY(-1);
    run(1.5);
    pad.setLeftY(0);
    run(0.5);
    double[] forward = pose();
    pad.setLeftX(-1);
    run(1.5);
    pad.setLeftX(0);
    run(0.5);
    double[] left = pose();
    System.out.printf("%s stick forward moved x %.2f, stick left moved y %.2f%n",
        station, forward[0] - from[0], left[1] - forward[1]);
    assertTrue((forward[0] - from[0]) * away > 0.5, station + " stick forward");
    assertTrue((left[1] - forward[1]) * away > 0.5, station + " stick left");
  }

  /** The camera's field is turned half way round from WPILib's: poses in, heading out. */
  private void checkCamera(AllianceStationID station, double away, DoubleArrayPublisher camera)
      throws InterruptedException {
    start(station, RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(false); // Disabled, the robot jumps straight to what the camera says.
    run(0.3);
    // 3 m toward red and 1 m to that side, in the camera's directions, seeing one tag 2 m away.
    camera.set(new double[] {3, 1, 0, 0, 0, 0, 20, 1, 0, 2, 1});
    run(0.3);
    double[] at = pose();
    double sent = NetworkTableInstance.getDefault().getTable("limelight-front")
        .getEntry("robot_orientation_set").getDoubleArray(new double[6])[0];
    System.out.printf("%s camera put the robot at %.2f, %.2f; heading %.1f sent as %.1f%n",
        station, at[0], at[1], at[2], sent);
    assertEquals(-3, at[0], 0.05);
    assertEquals(-1, at[1], 0.05);
    // Facing away from red is facing blue: 180 to the camera.
    assertEquals(-away, Math.cos(Math.toRadians(sent)), 0.01, station + " heading sent to the camera");
    camera.set(new double[] {0, 0, 0, 0, 0, 0, 20, 1, 0, 2, 1}); // No solution. Must not move the robot.
    run(0.3);
    assertEquals(-3, pose()[0], 0.05);
    camera.set(new double[] {0, 0, 0, 0, 0, 0, 20, 0, 0, 0, 0});
    run(0.1);
  }

  /** Runs a floor test auto and checks where it ends, measured from where it began. */
  private void checkAuto(AllianceStationID station, String name, double seconds, double forward)
      throws InterruptedException {
    start(station, RobotMode.AUTONOMOUS);
    assertTrue(RobotState.isAutonomousEnabled());
    Command auto = container.blineTestAuto(name);
    CommandScheduler.getInstance().schedule(auto);
    run(0.1);
    double[] from = pose();
    double farthest = 0;
    for (double t = 0; t < seconds; t += 0.1) {
      run(0.1);
      farthest = Math.max(farthest, Math.hypot(pose()[0] - from[0], pose()[1] - from[1]));
    }
    double[] end = pose();
    double heading = Math.toRadians(from[2]);
    double dx = end[0] - from[0];
    double dy = end[1] - from[1];
    double ahead = dx * Math.cos(heading) + dy * Math.sin(heading);
    double side = -dx * Math.sin(heading) + dy * Math.cos(heading);
    System.out.printf("%s %s ended %.3f m ahead, %.3f m left, farthest %.2f m%n",
        station, name, ahead, side, farthest);
    assertEquals(forward, ahead, 0.10, station + " " + name);
    assertEquals(0, side, 0.10, station + " " + name);
    if (forward == 0) assertEquals(4.65, farthest, 0.3, name + " far corner"); // 14 ft by 6 ft
    auto.cancel();
    run(0.1);
  }

  /** Disabled first, because the driver's direction only follows the alliance while disabled. */
  private void start(AllianceStationID station, RobotMode mode) throws InterruptedException {
    DriverStationSim.setEnabled(false);
    DriverStationSim.setAllianceStationId(station);
    DriverStationSim.setRobotMode(mode);
    run(0.3);
    DriverStationSim.setEnabled(true);
    run(0.1);
  }

  private void run(double seconds) throws InterruptedException {
    double end = Utils.getCurrentTimeSeconds() + seconds;
    do {
      DriverStationSim.notifyNewData();
      HAL.simPeriodicBefore(); // REV\'s simulated motors only run on this
      double loopStart = RobotLog.loopStart();
      CommandScheduler.getInstance().run();
      HAL.simPeriodicAfter();
      RobotLog.loopEnd(loopStart);
      Thread.sleep(20);
    } while (Utils.getCurrentTimeSeconds() < end);
  }

  private static double[] pose() {
    return NetworkTableInstance.getDefault().getTable("Pose").getEntry("robotPose")
        .getDoubleArray(new double[3]);
  }
}
