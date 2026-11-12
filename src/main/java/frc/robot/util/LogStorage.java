package frc.robot.util;

import java.io.File;

import com.ctre.phoenix6.SignalLogger;
import com.revrobotics.util.StatusLogger;

import edu.wpi.first.wpilibj.RobotBase;

/**
 * Keeps vendor logs off the roboRIO's internal flash.
 *
 * <p>Both vendor libraries log every session to /home/lvuser/logs on the rio's 386 MB internal
 * flash by default, and neither deletes old logs:
 *
 * <ul>
 *   <li><b>CTRE Phoenix 6</b> (.hoot) — 166 MB of these filled the disk to 12 KB free in Nov 2026
 *       and every deploy failed with "SFTP error (SSH_FX_FAILURE)". Two things start it: Phoenix's
 *       auto-logging, and the {@code SignalLogger.start()} in the Tuner X generated
 *       {@code Telemetry} constructor. Both have to be gated; disabling auto-logging alone did
 *       nothing because of the second one.
 *   <li><b>REVLib</b> (.revlog) — starts on the first call to any REVLib function and writes about
 *       45 MB per hour of robot on-time with this robot's seven SPARKs. Found the same night, 81
 *       MB in.
 * </ul>
 *
 * <p>With a USB stick plugged in, CTRE writes to it by default. Where REVLib writes with a stick
 * present has not been checked: look in /home/lvuser/logs after a session with a stick, and if
 * new .revlog files appear there, REV logging needs turning off entirely.
 *
 * <p>Simulation is unaffected: logs land in the project folder on the laptop, which is fine.
 */
public final class LogStorage {
  private LogStorage() {}

  /**
   * Whether it is safe to write vendor logs. On this rio, /u only exists while a USB stick is
   * plugged in. Checked once per call; a stick plugged in after boot takes effect next boot.
   */
  public static boolean canLog() {
    return RobotBase.isSimulation() || new File("/u").isDirectory();
  }

  /**
   * Call as the very first thing in the Robot constructor: REVLib only honours
   * {@code disableAutoLogging()} before any other REVLib call, and Phoenix starts its auto-log one
   * second after startup.
   */
  public static void configure() {
    if (!canLog()) {
      StatusLogger.disableAutoLogging();
      SignalLogger.enableAutoLogging(false);
    }
  }
}
