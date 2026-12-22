package frc.robot.util;

import java.lang.management.GarbageCollectorMXBean;
import java.lang.management.ManagementFactory;
import java.util.List;

import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * WPILib data logging: saves every dashboard value, plus enable state and joysticks, to a .wpilog
 * file that AdvantageScope can open.
 *
 * <p>Follows the same rule as {@link LogStorage}: USB stick or nothing, because logs filled the
 * roboRIO's flash twice in Nov 2026. In simulation the file lands in the project's logs folder.
 */
public final class RobotLog {
  private RobotLog() {}

  private static final double MEMORY_LOG_PERIOD_SECONDS = 1.0;

  private static final List<GarbageCollectorMXBean> GC_BEANS =
      ManagementFactory.getGarbageCollectorMXBeans();

  private static double lastLoopStart = Double.NaN;
  private static double lastMemoryLog = Double.NEGATIVE_INFINITY;

  /** Call right after {@link LogStorage#configure()}, which decides whether logging is allowed. */
  public static void start() {
    boolean logging = LogStorage.canLog();
    if (logging) {
      if (RobotBase.isSimulation()) {
        DataLogManager.start();
      } else {
        DataLogManager.start(LogStorage.usbLogFolder());
      }
      DriverStation.startDataLog(DataLogManager.getLog());
      System.out.println("RobotLog: .wpilog -> " + DataLogManager.getLogDir());
    } else {
      System.out.println("RobotLog: no usable USB stick, .wpilog logging off");
    }
    SmartDashboard.putBoolean("Logs/WpilogOn", logging);
  }

  /** Call first in robotPeriodic. Returns the start time to hand to {@link #loopEnd}. */
  public static double loopStart() {
    double now = Timer.getFPGATimestamp();
    if (!Double.isNaN(lastLoopStart)) {
      // Normally 20. A jump here is a loop overrun.
      SmartDashboard.putNumber("Robot/LoopPeriodMs", (now - lastLoopStart) * 1000);
    }
    lastLoopStart = now;
    return now;
  }

  /** Call last in robotPeriodic. */
  public static void loopEnd(double startSeconds) {
    double now = Timer.getFPGATimestamp();
    SmartDashboard.putNumber("Robot/PeriodicMs", (now - startSeconds) * 1000);

    // Total time Java has spent on memory cleanup since boot. If it steps up at the same moment as
    // LoopPeriodMs, cleanup caused the pause.
    long gcMillis = 0;
    for (GarbageCollectorMXBean bean : GC_BEANS) {
      gcMillis += Math.max(0, bean.getCollectionTime());
    }
    SmartDashboard.putNumber("Robot/GcTotalMs", gcMillis);

    if (now - lastMemoryLog >= MEMORY_LOG_PERIOD_SECONDS) {
      lastMemoryLog = now;
      Runtime runtime = Runtime.getRuntime();
      SmartDashboard.putNumber(
          "Robot/JavaHeapUsedMB", (runtime.totalMemory() - runtime.freeMemory()) / 1e6);
    }
  }

  /** Name of the command using a subsystem now, or "none". A pose shows as its whole group. */
  public static String commandName(SubsystemBase subsystem) {
    Command command = subsystem.getCurrentCommand();
    return command == null ? "none" : command.getName();
  }
}
