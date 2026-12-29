package frc.robot;

/**
 * Where a simulator can step in between the driver's controller and the robot. The playground
 * (2027Playground) fills this in. On the real robot there is none.
 */
public interface SimHooks {
  /** A driver stick from -1 to 1. The names are the panel keys that push it up and down. */
  double stick(double value, String more, String less);

  /** True while the driver's buttons are being used for something else. */
  boolean areDriverButtonsOff();
}
