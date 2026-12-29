package frc.robot.subsystems;

import static frc.robot.Constants.CanConstants.MECHANISM_CAN_BUS;
import static frc.robot.Constants.TikiTorchArmConstants.ARM_ROT_CONSTRAINTS;
import static frc.robot.Constants.TikiTorchArmConstants.CURRENT_LIMIT_AMPS;
import static frc.robot.Constants.TikiTorchArmConstants.MAX_DEGREES;
import static frc.robot.Constants.TikiTorchArmConstants.MIN_DEGREES;
import static frc.robot.Constants.TikiTorchArmConstants.MOTOR_ID;
import static frc.robot.Constants.TikiTorchArmConstants.OFFSET;
import static frc.robot.Constants.TikiTorchArmConstants.ROT_KA;
import static frc.robot.Constants.TikiTorchArmConstants.ROT_KD;
import static frc.robot.Constants.TikiTorchArmConstants.ROT_IZONE_DEGREES;
import static frc.robot.Constants.TikiTorchArmConstants.ROT_KG;
import static frc.robot.Constants.TikiTorchArmConstants.ROT_KI;
import static frc.robot.Constants.TikiTorchArmConstants.ROT_KP;
import static frc.robot.Constants.TikiTorchArmConstants.ROT_MAX_INTEGRAL;
import static frc.robot.Constants.TikiTorchArmConstants.ROT_KS;
import static frc.robot.Constants.TikiTorchArmConstants.ROT_KV;
import static frc.robot.Constants.TikiTorchArmConstants.WRAP_LOWER;
import static frc.robot.Constants.TikiTorchArmConstants.WRAP_UPPER;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

import org.wpilib.math.controller.ArmFeedforward;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.command2.SubsystemBase;

import frc.robot.util.RobotLog;

/**
 * Tiki torch arm, the coral end effector: one NEO 550 with an absolute encoder on the data port.
 *
 * <p>Same RIO-side closed loop as the algae arm, with two differences preserved from Worlds. It
 * drives the motor with {@code set()} (raw duty cycle) rather than {@code setVoltage()}, so its
 * output is NOT battery-compensated. And its angle formula negates before adding the offset, which
 * is why its setpoints run the opposite direction from the algae arm's.
 *
 * <p>ROT_KG is the only non-zero arm feedforward gain in the project — negative, so gravity is
 * assisting rather than opposing over the working range.
 */
public class TikiTorchArm extends SubsystemBase {
  private final SparkMax motor = new SparkMax(MECHANISM_CAN_BUS, MOTOR_ID, MotorType.kBrushless);

  private final ProfiledPIDController controller =
      new ProfiledPIDController(ROT_KP, ROT_KI, ROT_KD, ARM_ROT_CONSTRAINTS);

  private final ArmFeedforward feedforward = new ArmFeedforward(ROT_KS, ROT_KG, ROT_KV, ROT_KA);

  private double armSpeed = 0;

  public TikiTorchArm() {
    // The 2025 code reset every SPARK to safe defaults on each boot, inside its motor wrapper.
    // Without it the controller keeps whatever is burned in flash, including the absolute encoder
    // inverted flag and conversion factor, so readings differ from what the Worlds code saw.
    SparkMaxConfig config = new SparkMaxConfig();
    config.closedLoop.pid(0, 0, 0);
    config.smartCurrentLimit(CURRENT_LIMIT_AMPS);
    motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

    // Anti-windup: without these a blocked arm lets the integral term ramp to full power.
    controller.setIZone(ROT_IZONE_DEGREES);
    controller.setIntegratorRange(-ROT_MAX_INTEGRAL, ROT_MAX_INTEGRAL);
  }

  @Override
  public void periodic() {
    // Soft travel limits: never push further past MIN/MAX_DEGREES, whatever is commanding the arm
    // (poses, jogs, the hold default). On this arm POSITIVE output raises the angle — that is the
    // direction the working pose loop drives (SetTikiTorchArm negates, setArmPercent negates back).
    double output = armSpeed;
    double degrees = getDegrees();
    if (degrees >= MAX_DEGREES && output > 0) {
      output = 0;
    }
    if (degrees <= MIN_DEGREES && output < 0) {
      output = 0;
    }
    // setThrottle() (was set()), not setVoltage() — matches Worlds. Not battery-compensated.
    motor.setThrottle(output);

    Telemetry.log("TikiTorchArm/Degrees", getDegrees());
    Telemetry.log("TikiTorchArm/VelocityDegPerSec", getVelocityDegrees());
    // Target is the last one a pose or hold asked for; it is stale while a jog runs (see Command).
    Telemetry.log("TikiTorchArm/TargetDegrees", controller.getGoal().position);
    Telemetry.log("TikiTorchArm/SetpointDegrees", controller.getSetpoint().position);
    Telemetry.log("TikiTorchArm/CurrentAmps", motor.getOutputCurrent().get());
    Telemetry.log("TikiTorchArm/AppliedOutput", motor.getAppliedOutput().get());
    Telemetry.log("TikiTorchArm/Command", RobotLog.commandName(this));
  }
  public void setArmSpeed(double speed) {
    this.armSpeed = speed;
  }

  public void setArmPercent(double percent) {
    this.armSpeed =
        -percent
            - feedforward.calculate(
                Math.toRadians(getDegrees()), Math.toRadians(getVelocityDegrees()));
  }

  /** Arm angle in degrees. Note the negation before the offset — opposite sense to the algae arm. */
  public double getDegrees() {
    double degrees = getEncoderRotations() * 360;

    if (degrees < WRAP_UPPER && degrees > WRAP_LOWER) {
      degrees += 360;
    }

    return -degrees + OFFSET;
  }

  public double getEncoderRotations() {
    return 1 - motor.getAbsoluteEncoder().getPosition().get();
  }

  public double getVelocityDegrees() {
    return motor.getAbsoluteEncoder().getVelocity().get() * 360;
  }

  /** For the simulator only: it sets the arm angle through this. */
  public SparkMax getMotorForSim() {
    return motor;
  }

  public ProfiledPIDController getController() {
    return controller;
  }
}
