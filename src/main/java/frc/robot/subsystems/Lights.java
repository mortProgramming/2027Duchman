package frc.robot.subsystems;

import static frc.robot.Constants.LightsConstants.SMART_IO_PORT;

import org.wpilib.drivers.motor.Spark;
import org.wpilib.command2.SubsystemBase;

/**
 * REV Blinkin LED controller on SmartIO port 1 (it was PWM 0 on the roboRIO).
 *
 * <p>The Blinkin takes a PWM value that selects a pattern, so "colour" here is a pattern code from
 * {@link frc.robot.Constants.LightsConstants}, not a brightness. One setter is enough — the named
 * colour helpers in the Worlds code were just wrappers around this call.
 */
public class Lights extends SubsystemBase {
  private final Spark leds = new Spark(SMART_IO_PORT);

  public void setColor(double blinkinPatternCode) {
    leds.setThrottle(blinkinPatternCode);
  }
}
