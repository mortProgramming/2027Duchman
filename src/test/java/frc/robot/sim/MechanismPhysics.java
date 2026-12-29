package frc.robot.sim;

import frc.robot.Constants.AlgaeArmConstants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.TikiTorchArmConstants;
import frc.robot.subsystems.AlgaeArm;
import frc.robot.subsystems.TikiTorchArm;

import com.revrobotics.sim.SparkAbsoluteEncoderSim;
import com.revrobotics.spark.SparkMax;

import org.wpilib.hardware.hal.SimDouble;
import org.wpilib.driverstation.RobotState;
import org.wpilib.simulation.DIOSim;
import org.wpilib.simulation.DutyCycleEncoderSim;
import org.wpilib.simulation.SimDeviceSim;

/**
 * Moves the virtual elevator and both arms, and feeds their encoders and limit switches, so the
 * real subsystem code runs unchanged. Simulation only.
 *
 * <p>Each mechanism is modelled as "output sets a speed, reached quickly". The top speeds are
 * GUESSES picked so the code's own motion profiles are achievable (elevator 87 in/s, algae arm 200
 * deg/s, coral arm 300 deg/s). Nobody has timed the real ones, so don't use this to judge how long
 * a scoring move takes, or to tune gains.
 */
public final class MechanismPhysics {
  private static final double ELEVATOR_FULL_SPEED = 130; // in/s at 100% output
  private static final double ALGAE_FULL_SPEED = 400; // deg/s at 100% output
  private static final double CORAL_FULL_SPEED = 600; // deg/s at 100% output
  /** How quickly each one gets up to speed, in seconds. */
  private static final double ELEVATOR_LAG = 0.08;
  private static final double ARM_LAG = 0.05;

  /** The upper limit switch height, which is also the most the elevator can travel here. */
  private static final double ELEVATOR_TOP = -ElevatorConstants.UPPER_LIMIT_SWITCH_HEIGHT;
  /** Any value works: the lower limit switch re-zeroes the count, as on the robot. */
  private static final double ELEVATOR_ENCODER_AT_BOTTOM = 0.3;
  /** Real hard stops are a little outside the software limits. How far is a guess. */
  private static final double ARM_STOP_MARGIN = 5;

  private final Spark elevatorMotor =
      new Spark("SPARK Flex", ElevatorConstants.MOTOR_ID, null);
  private final Spark algaeMotor;
  private final Spark coralMotor;

  private final DutyCycleEncoderSim elevatorEncoder =
      new DutyCycleEncoderSim(ElevatorConstants.ENCODER_DIO);
  private final DIOSim lowerSwitch = new DIOSim(ElevatorConstants.LOWER_LIMIT_SWITCH_DIO);
  private final DIOSim upperSwitch = new DIOSim(ElevatorConstants.UPPER_LIMIT_SWITCH_DIO);

  private double height = 0; // in
  private double heightRate = 0;
  private double algae = AlgaeArmConstants.MAX_DEGREES;
  private double algaeRate = 0;
  private double coral = TikiTorchArmConstants.MAX_DEGREES;
  private double coralRate = 0;

  public MechanismPhysics(AlgaeArm algaeArm, TikiTorchArm coralArm) {
    algaeMotor =
        new Spark("SPARK MAX", AlgaeArmConstants.MOTOR_ID, algaeArm.getMotorForSim());
    coralMotor =
        new Spark("SPARK MAX", TikiTorchArmConstants.MOTOR_ID, coralArm.getMotorForSim());
    writeSensors();
  }

  public void update(double dt) {
    boolean enabled = RobotState.isEnabled();

    // Negative output raises the carriage. POS_KG is what holds it against gravity.
    double lift = enabled ? -(elevatorMotor.output() - ElevatorConstants.POS_KG) : -0.1;
    heightRate += (lift * ELEVATOR_FULL_SPEED - heightRate) * blend(dt, ELEVATOR_LAG);
    height += heightRate * dt;
    if (height <= 0 || height >= ELEVATOR_TOP) {
      height = Math.clamp(height, 0, ELEVATOR_TOP);
      heightRate = 0;
    }

    // Disabled SPARKs brake, so the arms stay put. Negative output raises the algae arm.
    double algaeOut = enabled ? -algaeMotor.output() : 0;
    algaeRate += (algaeOut * ALGAE_FULL_SPEED - algaeRate) * blend(dt, ARM_LAG);
    algae += algaeRate * dt;
    double algaeMin = AlgaeArmConstants.MIN_DEGREES - ARM_STOP_MARGIN;
    double algaeMax = AlgaeArmConstants.MAX_DEGREES + ARM_STOP_MARGIN;
    if (algae <= algaeMin || algae >= algaeMax) {
      algae = Math.clamp(algae, algaeMin, algaeMax);
      algaeRate = 0;
    }

    // Positive output raises the coral arm. Its ROT_KG is the push that balances gravity.
    double coralHold = -TikiTorchArmConstants.ROT_KG * Math.cos(Math.toRadians(coral));
    double coralOut = enabled ? coralMotor.output() - coralHold : 0;
    coralRate += (coralOut * CORAL_FULL_SPEED - coralRate) * blend(dt, ARM_LAG);
    coral += coralRate * dt;
    double coralMin = TikiTorchArmConstants.MIN_DEGREES - ARM_STOP_MARGIN;
    double coralMax = TikiTorchArmConstants.MAX_DEGREES + ARM_STOP_MARGIN;
    if (coral <= coralMin || coral >= coralMax) {
      coral = Math.clamp(coral, coralMin, coralMax);
      coralRate = 0;
    }

    writeSensors();
  }

  /** Each line is the matching subsystem's angle or height formula, run backwards. */
  private void writeSensors() {
    double turns = ELEVATOR_ENCODER_AT_BOTTOM + height / ElevatorConstants.ROTATIONS_TO_INCHES;
    elevatorEncoder.set(1 - (turns - Math.floor(turns)));
    lowerSwitch.setValue(height > 0.05); // both switches read false when pressed
    upperSwitch.setValue(height < ELEVATOR_TOP - 0.05);

    algaeMotor.setAbsoluteEncoder(1 - (algae - AlgaeArmConstants.OFFSET) / 360, -algaeRate);
    coralMotor.setAbsoluteEncoder(1 - (TikiTorchArmConstants.OFFSET - coral) / 360, coralRate);
  }

  private static double blend(double dt, double lag) {
    return 1 - Math.exp(-dt / lag);
  }

  /** The simulated side of a REV motor controller. It only runs if HAL.simPeriodicBefore() is called every loop. */
  private static final class Spark {
    private final SimDouble appliedOutput;
    private final SparkAbsoluteEncoderSim encoder;

    Spark(String type, int canId, SparkMax withEncoder) {
      String name = type + " [0," + canId + "]"; // CAN S0
      appliedOutput = new SimDeviceSim(name).getDouble("Applied Output");
      if (appliedOutput == null) {
        throw new IllegalStateException("No simulated " + name + ". Did REVLib rename it?");
      }
      encoder = withEncoder == null ? null : new SparkAbsoluteEncoderSim(withEncoder);
    }

    /** What the motor is getting, as a fraction of full power. */
    double output() {
      return Math.clamp(appliedOutput.get(), -1, 1);
    }

    void setAbsoluteEncoder(double rotations, double degreesPerSecond) {
      encoder.setPosition(rotations - Math.floor(rotations));
      encoder.setVelocity(degreesPerSecond / 360 * 60); // rpm, REV's default unit
    }
  }
}
