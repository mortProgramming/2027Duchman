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
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.tunable.TunableRegistry;

/**
 * Boots the whole robot in simulation. Catches what compiling can't: two devices on one SmartIO
 * port, a missing library, a broken path file, a wrong clock unit. It says nothing about real wiring.
 */
class BootSimTest {
  @Test
  void bootsLoadsPathsAndDrives() throws Exception {
    assertTrue(HAL.initialize());
    // RobotBase does this on the robot. Without it nothing reaches the dashboard.
    NetworkTableInstance nt = NetworkTableInstance.getDefault();
    TelemetryRegistry.registerBackend("", new NetworkTablesTelemetryBackend(nt, "/Telemetry"));
    TunableRegistry.registerBackend("", new NetworkTablesTunableBackend(nt, "/Tunables"));
    // Every subsystem is built here; a double-booked SmartIO port or CAN ID throws.
    RobotLog.start();
    RobotContainer container = new RobotContainer();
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
    var pose = NetworkTableInstance.getDefault().getTable("limelight-front")
        .getDoubleArrayTopic("botpose_orb_wpiblue").publish();
    pose.set(new double[] {1, 2, 0, 0, 0, 0, 20, 0, 0, 0, 0});
    var estimate = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2("limelight-front");
    assertEquals(Utils.getCurrentTimeSeconds() - 0.020, estimate.timestampSeconds, 0.5);

    // Drive "Forward 2 ft" (0.61 m) and see that the simulated robot gets there.
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    assertTrue(RobotState.isAutonomousEnabled());
    Command path = container.followPath("Forward 2 ft");
    CommandScheduler.getInstance().schedule(path);
    double end = Utils.getCurrentTimeSeconds() + 10;
    do {
      DriverStationSim.notifyNewData();
      double loopStart = RobotLog.loopStart();
      CommandScheduler.getInstance().run();
      RobotLog.loopEnd(loopStart);
      Thread.sleep(20);
    } while (path.isScheduled() && Utils.getCurrentTimeSeconds() < end);
    var pos = NetworkTableInstance.getDefault().getTable("Pose").getEntry("robotPose")
        .getDoubleArray(new double[3]);
    System.out.printf("Forward 2 ft ended at x=%.3f y=%.3f heading=%.1f%n", pos[0], pos[1], pos[2]);
    assertTrue(!path.isScheduled(), "path never finished");
    Path source = new Path("Forward 2 ft");
    var goal = source.getTranslations().get(source.getTranslations().size() - 1);
    assertEquals(goal.getX(), pos[0], 0.10);
    assertEquals(goal.getY(), pos[1], 0.10);
    assertTrue(nt.getEntry("/Telemetry/Elevator/Height").exists());
    for (String key : new String[] {
      "Logs/WpilogOn", "Robot/LoopPeriodMs", "Robot/GcTotalMs", "Elevator/TargetHeight",
      "AlgaeArm/CurrentAmps", "TikiTorchArm/Command", "AlgaeRoller/Speed", "Vision/EstimatedPose"
    }) {
      assertTrue(nt.getEntry("/Telemetry/" + key).exists(), key + " not published");
    }
  }
}
