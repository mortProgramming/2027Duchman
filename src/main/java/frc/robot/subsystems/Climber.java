package frc.robot.subsystems;

import static frc.robot.Constants.CanConstants.MECHANISM_CAN_BUS;
import static frc.robot.Constants.ClimberConstants.PCM_CAN_ID;
import static frc.robot.Constants.ClimberConstants.SOLENOID_DOWN;
import static frc.robot.Constants.ClimberConstants.SOLENOID_UP;

import org.wpilib.hardware.pneumatic.Compressor;
import org.wpilib.hardware.pneumatic.DoubleSolenoid;
import org.wpilib.hardware.pneumatic.PneumaticsModuleType;
import org.wpilib.command2.SubsystemBase;

/**
 * Deep-climb latch: a double solenoid that grabs the cage, plus the compressor.
 *
 * <p>Pneumatic, not a motor — which is why it has no CAN motor ID. The piston state is held in a
 * field and re-applied every cycle, as at Worlds.
 *
 * <p><b>Nothing is commanded until a climb button is pressed</b> (Nov 2026). Worlds set the valve
 * to "down" (REVERSE) at boot and every loop, so the instant the robot enabled the valve shifted —
 * and on this robot that fired the climber by itself every time it was turned on. Now the valve
 * stays off (it holds its last position) until D-pad right or left. The channels were swapped
 * from the Worlds values the same day, after D-pad right was found to lower the climber.
 *
 * <p>The Worlds source carries a "module type might be wrong?" note against CTREPCM. It climbed on
 * CTREPCM, so that is what this uses — but if the pistons never fire, the module type and the PCM
 * CAN ID (32, whose comment in the old code contradicted its value) are the first things to check.
 */
public class Climber extends SubsystemBase {
  private final DoubleSolenoid piston =
      new DoubleSolenoid(
          MECHANISM_CAN_BUS, PCM_CAN_ID, PneumaticsModuleType.CTRE_PCM, SOLENOID_UP, SOLENOID_DOWN);
  private final Compressor compressor = 
      new Compressor(MECHANISM_CAN_BUS, PCM_CAN_ID, PneumaticsModuleType.CTRE_PCM);

  /** OFF until a climb button is pressed; then FORWARD = up/latched, REVERSE = down. */
  private DoubleSolenoid.Value commanded = DoubleSolenoid.Value.OFF;

  public Climber() {
    piston.set(DoubleSolenoid.Value.OFF);
  }

  @Override
  public void periodic() {
    piston.set(commanded);
  }

  public void setClimberPosition(boolean climberUp) {
    commanded = climberUp ? DoubleSolenoid.Value.FORWARD : DoubleSolenoid.Value.REVERSE;
  }

  /** True only after the climber has been commanded up. */
  public boolean getPosition() {
    return commanded == DoubleSolenoid.Value.FORWARD;
  }

  public double getPressure() {
    return compressor.getPressure();
  }
}
