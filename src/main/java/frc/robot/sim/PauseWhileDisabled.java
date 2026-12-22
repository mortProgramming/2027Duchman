package frc.robot.sim;

import java.util.EnumSet;

import edu.wpi.first.networktables.NetworkTableEvent;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;

/**
 * Stops the simulator's clock while the robot is disabled, so AdvantageScope's time bar only moves
 * during autos and driving. Simulation only.
 *
 * <p>A stopped clock also stops the robot code. So picking an auto or pressing a dashboard button
 * starts it again for a moment, or the code would never hear about it.
 *
 * <p>Everything here is timed with System.nanoTime, because the robot's own clock is the one being
 * stopped.
 */
final class PauseWhileDisabled {
  /** Lets the code finish starting up before the first pause. */
  private static final double BOOT_SECONDS = 3.0;
  /** Lets the robot roll to a stop after it is disabled. */
  private static final double SETTLE_SECONDS = 1.0;
  /** Long enough for the code to act on a dashboard click and publish the result. */
  private static final double CLICK_SECONDS = 0.5;

  private volatile long awakeUntil;

  void start() {
    stayAwake(BOOT_SECONDS);
    NetworkTableInstance nt = NetworkTableInstance.getDefault();
    nt.addListener(
        new String[] {"/SmartDashboard/"},
        EnumSet.of(NetworkTableEvent.Kind.kValueAll),
        event -> {
          String name = event.valueData.getTopic().getName();
          // The two topics a person writes: a chooser's choice and a button's press.
          if (name.endsWith("/selected") || name.endsWith("/running")) {
            stayAwake(CLICK_SECONDS);
          }
        });
    Thread thread = new Thread(this::run, "PauseWhileDisabled");
    thread.setDaemon(true);
    thread.start();
  }

  private synchronized void stayAwake(double seconds) {
    awakeUntil = Math.max(awakeUntil, System.nanoTime() + (long) (seconds * 1e9));
  }

  private void run() {
    boolean pausedByUs = false;
    try {
      while (true) {
        boolean enabled = DriverStationSim.getEnabled();
        if (enabled) {
          stayAwake(SETTLE_SECONDS);
        }
        boolean awake = enabled || System.nanoTime() < awakeUntil;
        if (awake && pausedByUs) {
          SimHooks.resumeTiming();
          pausedByUs = false;
        } else if (!awake && !SimHooks.isTimingPaused()) {
          SimHooks.pauseTiming();
          pausedByUs = true;
        }
        Thread.sleep(10);
      }
    } catch (InterruptedException e) {
      Thread.currentThread().interrupt();
    }
  }
}
