package frc.robot.util;

import java.io.File;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusCode;
import com.revrobotics.util.StatusLogger;

import org.wpilib.framework.RobotBase;
import org.wpilib.telemetry.Telemetry;

/**
 * Keeps vendor logs off the robot controller's internal storage.
 *
 * <p>Written for the roboRIO, whose 386 MB flash filled up. SystemCore has far more room, but nothing
 * here deletes old logs either, so the same rule is kept: USB stick or nothing. WPILib 2027's own
 * DataLogManager also uses /u for a USB stick on SystemCore. Not yet tried on real hardware.
 *
 * <p>Both vendor libraries log every session to /home/lvuser/logs on the rio's 386 MB internal
 * flash by default, and neither deletes old logs:
 *
 * <ul>
 *   <li><b>CTRE Phoenix 6</b> (.hoot) — 166 MB of these filled the disk to 12 KB free in Nov 2026
 *       and every deploy failed with "SFTP error (SSH_FX_FAILURE)". Two things start it: Phoenix's
 *       auto-logging, and the {@code SignalLogger.start()} in the Tuner X generated
 *       {@code Telemetry} constructor. Both are gated on {@link #canLog()}.
 *   <li><b>REVLib</b> (.revlog) — starts on the first call to any REVLib function and writes about
 *       45 MB per hour of robot on-time with this robot's SPARKs. Found the same night, 81 MB in.
 * </ul>
 *
 * <p><b>CTRE logs go to the USB stick by explicit path, or nowhere.</b> The first version of this
 * only checked that a stick was present and trusted CTRE's default ("a logs folder on the first
 * USB flash drive found, or /home/lvuser/logs if none is available"). On Nov 21 2026 a session still
 * wrote 116 MB of .hoot logs to the rio's flash — most likely with a stick plugged in that CTRE did
 * not pick up. Now /u/logs is created and handed to {@code SignalLogger.setPath} (whose folder must
 * already exist), and logging is only allowed if that call succeeds.
 *
 * <p><b>REV logs are always off on the robot.</b> REVLib 2027 added {@code StatusLogger.setLogDirectory},
 * so they could go to the stick later if anyone wants them. Nobody on the team uses .revlog files.
 *
 * <p>Simulation is unaffected: logs land in the project folder on the laptop, which is fine.
 */
public final class LogStorage {
  private LogStorage() {}

  /** /u only exists while a USB stick is plugged in. */
  private static final File USB_ROOT = new File("/u");

  private static final File USB_LOG_FOLDER = new File("/u/logs");

  /** True once CTRE has accepted the USB log folder. Decided once, at boot, by configure(). */
  private static boolean usbLogging = false;

  /**
   * Whether CTRE may write .hoot logs: in simulation, or on the robot only once {@link
   * #configure()} has pointed CTRE at the USB stick successfully. A stick plugged in after boot
   * takes effect next boot.
   */
  public static boolean canLog() {
    return RobotBase.isSimulation() || usbLogging;
  }

  /** The USB log folder. Only use it when {@link #canLog()} is true. */
  static String usbLogFolder() {
    return USB_LOG_FOLDER.getPath();
  }

  /**
   * Call as the very first thing in the Robot constructor: REVLib only honours
   * {@code disableAutoLogging()} before any other REVLib call, and Phoenix starts its auto-log one
   * second after startup.
   */
  public static void configure() {
    if (RobotBase.isSimulation()) {
      return;
    }

    StatusLogger.disableAutoLogging();

    if (USB_ROOT.isDirectory() && (USB_LOG_FOLDER.isDirectory() || USB_LOG_FOLDER.mkdirs())) {
      StatusCode status = SignalLogger.setPath(USB_LOG_FOLDER.getPath());
      usbLogging = status.isOK();
      System.out.println(
          "LogStorage: CTRE .hoot logs -> " + USB_LOG_FOLDER + " (setPath: " + status + ")");
    }

    if (!usbLogging) {
      SignalLogger.enableAutoLogging(false);
      System.out.println("LogStorage: no usable USB stick, CTRE .hoot logging off");
    }

    Telemetry.log("Logs/HootToUSB", usbLogging);
  }
}
