package frc.robot.sim;

import frc.robot.Constants.AlgaeArmConstants;
import frc.robot.Constants.ElevatorConstants;
import static frc.robot.Constants.ROBOT_VOLTAGE;
import frc.robot.Constants.TikiTorchArmConstants;

import edu.wpi.first.hal.SimDouble;
import edu.wpi.first.hal.SimInt;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import edu.wpi.first.wpilibj.simulation.DutyCycleEncoderSim;
import edu.wpi.first.wpilibj.simulation.SimDeviceSim;

/**
 * Moves the virtual elevator and both arms, and feeds their encoders and limit switches, so the
 * real subsystem code runs unchanged. Simulation only.
 *
 * <p>Each mechanism is modelled as "output sets a speed, reached quickly". The top speeds are
 * GUESSES picked so the code's own motion profiles are achievable (elevator 87 in/s, algae arm 200
 * deg/s, coral arm 300 deg/s). Nobody has timed the real ones, so don't use this to judge how long
 * a scoring move takes, or to tune gains.
 */
final class MechanismPhysics {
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

  private final Spark elevatorMotor = new Spark("SPARK Flex", ElevatorConstants.MOTOR_ID);
  private final Spark algaeMotor = new Spark("SPARK MAX", AlgaeArmConstants.MOTOR_ID);
  private final Spark coralMotor = new Spark("SPARK MAX", TikiTorchArmConstants.MOTOR_ID);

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

  MechanismPhysics() {
    writeSensors();
  }

  void update(double dt) {
    boolean enabled = DriverStation.isEnabled();

    // Negative output raises the carriage. POS_KG is what holds it against gravity.
    double lift = enabled ? -(elevatorMotor.output() - ElevatorConstants.POS_KG) : -0.1;
    heightRate += (lift * ELEVATOR_FULL_SPEED - heightRate) * blend(dt, ELEVATOR_LAG);
    height += heightRate * dt;
    if (height <= 0 || height >= ELEVATOR_TOP) {
      height = MathUtil.clamp(height, 0, ELEVATOR_TOP);
      heightRate = 0;
    }

    // Disabled SPARKs brake, so the arms stay put. Negative output raises the algae arm.
    double algaeOut = enabled ? -algaeMotor.output() : 0;
    algaeRate += (algaeOut * ALGAE_FULL_SPEED - algaeRate) * blend(dt, ARM_LAG);
    algae += algaeRate * dt;
    double algaeMin = AlgaeArmConstants.MIN_DEGREES - ARM_STOP_MARGIN;
    double algaeMax = AlgaeArmConstants.MAX_DEGREES + ARM_STOP_MARGIN;
    if (algae <= algaeMin || algae >= algaeMax) {
      algae = MathUtil.clamp(algae, algaeMin, algaeMax);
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
      coral = MathUtil.clamp(coral, coralMin, coralMax);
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

  /** The simulated side of a REV motor controller, reached by its CAN ID. */
  private static final class Spark {
    private static final int CONTROL_VOLTAGE = 2; // SparkBase.ControlType.kVoltage

    private final SimDouble setpoint;
    private final SimInt controlMode;
    private final SimDouble appliedOutput;
    private final SimDouble encoderPosition;
    private final SimDouble encoderVelocity;

    Spark(String type, int canId) {
      String name = type + " [" + canId + "]";
      SimDeviceSim motor = new SimDeviceSim(name);
      setpoint = require(motor.getDouble("Setpoint"), name);
      controlMode = require(motor.getInt("Control Mode"), name);
      appliedOutput = require(motor.getDouble("Applied Output"), name);
      SimDeviceSim encoder = new SimDeviceSim(name + " ABSOLUTE ENCODER");
      encoderPosition = encoder.getDouble("Position");
      encoderVelocity = encoder.getDouble("Velocity");
    }

    private static <T> T require(T value, String name) {
      if (value == null) {
        throw new IllegalStateException("No simulated " + name + ". Did REVLib rename it?");
      }
      return value;
    }

    /** What the code is asking for, as a fraction of full power. */
    double output() {
      double value = setpoint.get();
      if (controlMode.get() == CONTROL_VOLTAGE) {
        value /= ROBOT_VOLTAGE;
      }
      value = MathUtil.clamp(value, -1, 1);
      appliedOutput.set(value);
      return value;
    }

    void setAbsoluteEncoder(double rotations, double degreesPerSecond) {
      encoderPosition.set(rotations - Math.floor(rotations));
      encoderVelocity.set(degreesPerSecond / 360 * 60); // rpm, REV's default unit
    }
  }
}
