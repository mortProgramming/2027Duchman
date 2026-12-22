package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.PrintWriter;
import java.nio.file.Files;
import java.nio.file.Path;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfEnvironmentVariable;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArraySubscriber;
import edu.wpi.first.networktables.StructSubscriber;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;

import frc.robot.Robot;

/**
 * Drives the virtual robot with the real robot code and checks where it ends up. Takes about a
 * minute because CTRE's simulated motors only run in real time, so a normal build skips it. To run
 * it: set the environment variable VIRTUAL_ROBOT_TEST=1, then gradlew test. VIRTUAL_ROBOT_TEST=arms
 * skips the driving.
 *
 * <p>Writes the driven path to build/virtual-robot-test.csv.
 */
@EnabledIfEnvironmentVariable(named = "VIRTUAL_ROBOT_TEST", matches = "1|arms")
class VirtualRobotTest {
  private static final double IN = 0.0254;

  private final NetworkTableInstance nt = NetworkTableInstance.getDefault();
  private final StructSubscriber<Pose2d> truePose =
      nt.getStructTopic("/VirtualRobot/TruePose", Pose2d.struct).subscribe(Pose2d.kZero);
  private final StructSubscriber<Pose2d> odometry =
      nt.getStructTopic("/DriveState/Pose", Pose2d.struct).subscribe(Pose2d.kZero);
  private final StructArraySubscriber<Pose3d> parts =
      nt.getStructArrayTopic("/RobotModel/Parts", Pose3d.struct).subscribe(new Pose3d[0]);
  private final StructArraySubscriber<Pose3d> tags =
      nt.getStructArrayTopic("/VirtualRobot/TagsSeen", Pose3d.struct).subscribe(new Pose3d[0]);
  private final StructArraySubscriber<Pose3d> coral =
      nt.getStructArrayTopic("/VirtualRobot/HeldCoral", Pose3d.struct).subscribe(new Pose3d[0]);

  private final StructArraySubscriber<Pose3d> algae =
      nt.getStructArrayTopic("/VirtualRobot/HeldAlgae", Pose3d.struct).subscribe(new Pose3d[0]);

  private final long startNanos = System.nanoTime();
  private String phase = "boot";
  private PrintWriter csv;
  private double worstOdometry = 0;

  @Test
  void drivesTheMill() throws Exception {
    assertTrue(HAL.initialize(500, 0));
    Files.createDirectories(Path.of("build"));
    csv = new PrintWriter("build/virtual-robot-test.csv");
    csv.println("phase,t,x_ft,y_ft,deg,odo_x_ft,odo_y_ft,odo_deg,height_in,algae_deg,coral_deg,tags,odo_err_in");

    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    for (int port = 0; port < 2; port++) {
      DriverStationSim.setJoystickAxisCount(port, 6);
      DriverStationSim.setJoystickPOVCount(port, 1);
      DriverStationSim.setJoystickButtonCount(port, 14);
      DriverStationSim.setJoystickPOV(port, 0, -1);
    }
    for (int trigger : new int[] {3, 4}) { // PS5 triggers rest at -1
      DriverStationSim.setJoystickAxis(0, trigger, -1);
    }
    DriverStationSim.setDsAttached(true);
    DriverStationSim.notifyNewData();

    Robot robot = new Robot();
    Thread loop = new Thread(robot::startCompetition, "robot");
    loop.setDaemon(true);
    loop.start();
    try {
      run(3);
      Pose2d start = truePose.get();
      report("start", start);
      assertEquals(3, start.getX() / 0.3048, 0.1);
      assertEquals(3, start.getY() / 0.3048, 0.1);

      if ("arms".equals(System.getenv("VIRTUAL_ROBOT_TEST"))) {
        operator();
        return;
      }

      auto("Mill: Loop", 18);
      Pose2d end = truePose.get();
      report("Mill: Loop end", end);
      double miss = end.getTranslation().getDistance(start.getTranslation()) / IN;
      System.out.printf("Mill: Loop missed the start by %.1f in%n", miss);
      double loopOdometry = worstOdometry;
      System.out.printf("Worst odometry error during loop %.1f in%n", loopOdometry);

      worstOdometry = 0;
      auto("BLine test: Spin 360", 5);
      report("Spin 360 end", truePose.get());
      System.out.printf("Worst odometry error during spin %.1f in%n", worstOdometry);

      worstOdometry = 0;
      teleop("into the near wall", 4, 1, 1); // left stick back
      report("after wall", truePose.get());
      double x = truePose.get().getX();
      assertTrue(x > 0.4, "drove through the wall: x = " + x);

      operator();
      assertTrue(miss < 6, "Mill: Loop ended " + miss + " in from its start");
    } finally {
      csv.close();
      robot.endCompetition();
      loop.join(2000);
      robot.close();
    }
  }

  private void auto(String name, double seconds) throws Exception {
    phase = name;
    nt.getEntry("/SmartDashboard/Auto Chooser/selected").setString(name);
    run(0.3);
    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    run(seconds);
    disable();
  }

  private void teleop(String name, double seconds, int axis, double value) throws Exception {
    phase = name;
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setJoystickAxis(0, axis, value);
    DriverStationSim.notifyNewData();
    run(seconds);
    DriverStationSim.setJoystickAxis(0, axis, 0);
    disable();
  }

  private void operator() throws Exception {
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setEnabled(true);
    press("X rest", 3, 1);
    // Right trigger runs the coral intake, right bumper scores; the left bumper takes algae.
    DriverStationSim.setJoystickAxis(1, 3, 1);
    step("coral intake", 1.2);
    DriverStationSim.setJoystickAxis(1, 3, 0);
    assertEquals(1, coral.get().length, "coral after running the intake");
    DriverStationSim.setJoystickPOV(1, 0, 0);
    step("L4", 3);
    DriverStationSim.setJoystickPOV(1, 0, -1);
    assertTrue(height(parts.get()) > 20, "elevator did not go up for L4");
    press("score", 6, 0.8);
    assertEquals(0, coral.get().length, "coral after scoring");
    press("algae intake", 5, 1.2);
    assertEquals(1, algae.get().length, "algae after running the intake");
    press("X rest", 3, 3);
    assertTrue(height(parts.get()) < 8, "elevator did not come back down"); // rest pose is 5.6 in
    disable();
  }

  private void press(String name, int button, double seconds) throws Exception {
    DriverStationSim.setJoystickButton(1, button, true);
    step(name, seconds);
    DriverStationSim.setJoystickButton(1, button, false);
  }

  private void step(String name, double seconds) throws Exception {
    phase = name;
    DriverStationSim.notifyNewData();
    run(seconds);
    Pose3d[] p = parts.get();
    System.out.printf(
        "%s: elevator %.1f in, algae arm %.0f deg, coral arm %.0f deg, holding %d coral %d algae%n",
        name, height(p), up(p, 3), up(p, 4), coral.get().length, algae.get().length);
  }

  private void disable() throws Exception {
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    run(0.5);
  }

  private double now() {
    return (System.nanoTime() - startNanos) / 1e9;
  }

  private void run(double seconds) throws Exception {
    double end = now() + seconds;
    while (now() < end) {
      DriverStationSim.notifyNewData();
      Thread.sleep(20);
      Pose2d t = truePose.get();
      Pose2d o = odometry.get();
      double error = t.getTranslation().getDistance(o.getTranslation()) / IN;
      worstOdometry = Math.max(worstOdometry, error);
      Pose3d[] p = parts.get();
      csv.printf(
          "%s,%.3f,%.3f,%.3f,%.1f,%.3f,%.3f,%.1f,%.1f,%.0f,%.0f,%d,%.2f%n",
          phase, now(), t.getX() / 0.3048, t.getY() / 0.3048, t.getRotation().getDegrees(),
          o.getX() / 0.3048, o.getY() / 0.3048, o.getRotation().getDegrees(),
          height(p), up(p, 3), up(p, 4), tags.get().length, error);
    }
  }

  private static double height(Pose3d[] p) {
    return p.length < 5 ? Double.NaN : p[2].getZ() / IN;
  }

  private static double up(Pose3d[] p, int i) {
    return p.length < 5 ? Double.NaN : -Math.toDegrees(p[i].getRotation().getY());
  }

  private static void report(String label, Pose2d p) {
    System.out.printf(
        "%s: %.2f ft, %.2f ft, %.1f deg%n",
        label, p.getX() / 0.3048, p.getY() / 0.3048, p.getRotation().getDegrees());
  }
}
