package frc.robot.subsystems;

import static frc.robot.Constants.CanConstants.MECHANISM_CAN_BUS;
import static frc.robot.Constants.AlgaeRollerConstants.CURRENT_LIMIT_AMPS;
import static frc.robot.Constants.AlgaeRollerConstants.MOTOR_ID;
import static frc.robot.Constants.ROBOT_VOLTAGE;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

import org.wpilib.telemetry.Telemetry;
import org.wpilib.command2.SubsystemBase;

/**
 * Algae intake roller: a single NEO 550. Open loop.
 *
 * <p>Speed is held in a field and applied every cycle rather than set directly, matching the Worlds
 * behaviour: commands set a speed and the subsystem keeps applying it until told otherwise. Note
 * that "rest" is a light negative hold, not zero — it keeps a game piece gripped.
 */
public class AlgaeRoller extends SubsystemBase {
  private final SparkMax motor = new SparkMax(MECHANISM_CAN_BUS, MOTOR_ID, MotorType.kBrushless);

  private double rollerSpeed = 0;

  public AlgaeRoller() {
    // The 2025 code reset every SPARK to safe defaults on each boot, inside its motor wrapper.
    // Without it the controller keeps whatever is burned in flash, including the absolute encoder
    // inverted flag and conversion factor, so readings differ from what the Worlds code saw.
    SparkMaxConfig config = new SparkMaxConfig();
    config.closedLoop.pid(0, 0, 0);
    config.smartCurrentLimit(CURRENT_LIMIT_AMPS);
    motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  @Override
  public void periodic() {
    motor.setVoltage(rollerSpeed * ROBOT_VOLTAGE);

    Telemetry.log("AlgaeRoller/Speed", rollerSpeed);
    Telemetry.log("AlgaeRoller/CurrentAmps", motor.getOutputCurrent().get());
  }

  public void setRollerSpeed(double rollerSpeed) {
    this.rollerSpeed = rollerSpeed;
  }

  public double getRollerSpeed() {
    return rollerSpeed;
  }
}
