package frc.robot.commands;

import static frc.robot.Constants.ElevatorConstants.BARGE_HEIGHT;
import static frc.robot.Constants.ElevatorConstants.BOTTOM_APPROACH_INCHES;
import static frc.robot.Constants.ElevatorConstants.BOTTOM_APPROACH_SPEED;
import static frc.robot.Constants.ElevatorConstants.BOTTOM_REST_ZONE_INCHES;
import static frc.robot.Constants.ElevatorConstants.HIGH_ALGAE_HEIGHT;
import static frc.robot.Constants.ElevatorConstants.INTAKE_HEIGHT;
import static frc.robot.Constants.ElevatorConstants.L1_HEIGHT;
import static frc.robot.Constants.ElevatorConstants.L2_HEIGHT;
import static frc.robot.Constants.ElevatorConstants.L3_HEIGHT;
import static frc.robot.Constants.ElevatorConstants.L4_HEIGHT;
import static frc.robot.Constants.ElevatorConstants.LOWER_LIMIT_SWITCH_HEIGHT;
import static frc.robot.Constants.ElevatorConstants.LOW_ALGAE_HEIGHT;
import static frc.robot.Constants.ElevatorConstants.POS_CONSTRAINTS;
import static frc.robot.Constants.ElevatorConstants.POS_TELEOP_CONSTRAINTS;
import static frc.robot.Constants.ElevatorConstants.REST_HEIGHT;

import java.util.Set;

import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

import frc.robot.subsystems.Elevator;

/**
 * Drives the elevator to a height in inches and holds it there.
 *
 * <p>Never finishes on its own, so it keeps holding the carriage up while scoring until something
 * interrupts it. The PID output is negated on the way in. That sign is load-bearing and matches
 * the Worlds code.
 */
public class Elevate extends Command {
  private final Elevator elevator;
  private final double targetPosition;
  private final double maxVelocity;
  private final double maxAcceleration;

  /** True once a move to the bottom is on its slow last stretch. See BOTTOM_APPROACH_INCHES. */
  private boolean finalApproach;

  public Elevate(Elevator elevator, double targetPosition) {
    this(elevator, targetPosition, POS_CONSTRAINTS.maxVelocity, POS_CONSTRAINTS.maxAcceleration);
  }

  public Elevate(Elevator elevator, double targetPosition, double maxVelocity) {
    this(elevator, targetPosition, maxVelocity, POS_CONSTRAINTS.maxAcceleration);
  }

  public Elevate(
      Elevator elevator, double targetPosition, double maxVelocity, double maxAcceleration) {
    this.elevator = elevator;
    this.targetPosition = targetPosition;
    this.maxVelocity = maxVelocity;
    this.maxAcceleration = maxAcceleration;
    addRequirements(elevator);
  }

  @Override
  public void initialize() {
    elevator.getController().reset(elevator.getElevatorPositionInches());

    // Already low with a bottom target: the whole move is the slow final stretch.
    finalApproach =
        targetPosition <= BOTTOM_REST_ZONE_INCHES
            && elevator.getElevatorPositionInches() <= BOTTOM_APPROACH_INCHES;
    double velocity = finalApproach ? Math.min(maxVelocity, BOTTOM_APPROACH_SPEED) : maxVelocity;
    elevator.getController().setConstraints(new Constraints(velocity, maxAcceleration));
  }

  @Override
  public void execute() {
    // A move to the bottom stops at BOTTOM_APPROACH_INCHES first, then finishes slowly.
    double goal = targetPosition;
    if (targetPosition <= BOTTOM_REST_ZONE_INCHES && !finalApproach) {
      goal = BOTTOM_APPROACH_INCHES;
      TrapezoidProfile.State approach = elevator.getController().getSetpoint();
      if (Math.abs(approach.position - goal) < 0.01 && Math.abs(approach.velocity) < 0.01) {
        finalApproach = true;
        elevator
            .getController()
            .setConstraints(
                new Constraints(Math.min(maxVelocity, BOTTOM_APPROACH_SPEED), maxAcceleration));
        goal = targetPosition;
      }
    }

    double output =
        -elevator.getController().calculate(elevator.getElevatorPositionInches(), goal);

    // Resting on the bottom stop with a bottom target: nothing to hold, so the motor is off.
    // Holding here meant the gravity bias stalled the motor against the stop from enable on.
    // Only once the profile has finished its descent: cutting power while it was still coming
    // down (about 25 in/s at 1 in) dropped the carriage onto the stop and slammed it.
    boolean atBottom =
        elevator.getAtLowerLimitSwitch()
            || elevator.getElevatorPositionInches() <= BOTTOM_REST_ZONE_INCHES;
    TrapezoidProfile.State setpoint = elevator.getController().getSetpoint();
    boolean profileDone =
        Math.abs(setpoint.position - targetPosition) < 0.01 && Math.abs(setpoint.velocity) < 0.01;
    if (targetPosition <= BOTTOM_REST_ZONE_INCHES && atBottom && profileDone) {
      elevator.stopMotor();
      return;
    }
    elevator.setElevatorMotorPercent(output);
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  @Override
  public void end(boolean interrupted) {
    elevator.setElevatorMotorPercent(0);
  }

  /**
   * Holds the carriage at whatever height it is at when this starts. Used while the arms clear
   * before a pose: without it the elevator is unpowered (just the POS_KG bias) and drops.
   */
  public static Command holdCurrentHeight(Elevator elevator) {
    return Commands.defer(
        () -> new Elevate(elevator, elevator.getElevatorPositionInches()), Set.of(elevator));
  }

  public static Command rest(Elevator elevator) {
    return new Elevate(elevator, REST_HEIGHT);
  }

  public static Command l1(Elevator elevator) {
    return new Elevate(elevator, L1_HEIGHT);
  }

  public static Command l2(Elevator elevator) {
    return new Elevate(elevator, L2_HEIGHT);
  }

  public static Command l3(Elevator elevator) {
    return new Elevate(elevator, L3_HEIGHT);
  }

  public static Command l4(Elevator elevator) {
    return new Elevate(elevator, L4_HEIGHT);
  }

  public static Command teleopL4(Elevator elevator) {
    return new Elevate(
        elevator,
        L4_HEIGHT,
        POS_TELEOP_CONSTRAINTS.maxVelocity,
        POS_TELEOP_CONSTRAINTS.maxAcceleration);
  }

  public static Command intake(Elevator elevator) {
    return new Elevate(elevator, INTAKE_HEIGHT);
  }

  public static Command lowAlgae(Elevator elevator) {
    return new Elevate(elevator, LOW_ALGAE_HEIGHT);
  }

  public static Command highAlgae(Elevator elevator) {
    return new Elevate(elevator, HIGH_ALGAE_HEIGHT);
  }

  public static Command barge(Elevator elevator) {
    return new Elevate(elevator, BARGE_HEIGHT);
  }

  public static Command zero(Elevator elevator) {
    return new Elevate(elevator, LOWER_LIMIT_SWITCH_HEIGHT);
  }
}
