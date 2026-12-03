package frc.robot.commands;

import static frc.robot.Constants.DrivetrainConstants.FAST_SPEED_SCALE;
import static frc.robot.Constants.DrivetrainConstants.MAX_ANGULAR_RAD_PER_SEC;
import static frc.robot.Constants.DrivetrainConstants.MAX_SPEED_MPS;
import static frc.robot.Constants.DrivetrainConstants.MEDIUM_SPEED_SCALE;
import static frc.robot.Constants.DrivetrainConstants.RAISED_ELEVATOR_SPEED_SCALE;
import static frc.robot.Constants.DrivetrainConstants.SLOW_SPEED_SCALE;
import static frc.robot.Constants.OperatorConstants.DRIVE_DEADBAND;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.subsystems.CommandSwerveDrivetrain;

/**
 * Default teleop driving command: joystick input -> field-relative (or robot-relative) swerve.
 *
 * <p>Same shape as EVE's TeleopSwerve — suppliers in, deadband and scaling applied here — but the
 * output goes to a CTRE {@link SwerveRequest} instead of a hand-rolled kinematics call, because
 * this robot's drivetrain is the Tuner X generated one.
 *
 * <p>Deadband is applied here and nowhere else. {@code SwerveRequest} can apply its own deadband
 * via {@code withDeadband()}; these requests deliberately do not, so there is one place to change
 * the feel of the controls.
 *
 * <p>Drive output is {@code OpenLoopVoltage}: the driver commands voltage directly rather than a
 * closed-loop velocity. An open-loop stick command does not depend on the gear ratio being right,
 * whereas a velocity setpoint does — which is why driving felt fine even while the ratio in
 * TunerConstants was wrong (corrected Dec 2026).
 */
public class TeleopSwerve extends Command {
  /** Driver-selectable speed, a fraction of full speed applied to driving and turning. */
  public enum SpeedLevel {
    SLOW(SLOW_SPEED_SCALE),
    MEDIUM(MEDIUM_SPEED_SCALE),
    FAST(FAST_SPEED_SCALE);

    public final double scale;

    SpeedLevel(double scale) {
      this.scale = scale;
    }
  }

  private final CommandSwerveDrivetrain drivetrain;
  private final DoubleSupplier translationX;
  private final DoubleSupplier translationY;
  private final DoubleSupplier rotation;
  private final BooleanSupplier robotRelative;
  private final BooleanSupplier elevatorRaised;

  private final SwerveRequest.FieldCentric fieldCentric =
      new SwerveRequest.FieldCentric().withDriveRequestType(DriveRequestType.OpenLoopVoltage);
  private final SwerveRequest.RobotCentric robotCentric =
      new SwerveRequest.RobotCentric().withDriveRequestType(DriveRequestType.OpenLoopVoltage);
  private final SwerveRequest.Idle idle = new SwerveRequest.Idle();

  // Starts slow every boot, so a fresh robot never comes up at full speed.
  private SpeedLevel speedLevel = SpeedLevel.SLOW;

  public TeleopSwerve(
      CommandSwerveDrivetrain drivetrain,
      DoubleSupplier translationX,
      DoubleSupplier translationY,
      DoubleSupplier rotation,
      BooleanSupplier robotRelative,
      BooleanSupplier elevatorRaised) {
    this.drivetrain = drivetrain;
    this.translationX = translationX;
    this.translationY = translationY;
    this.rotation = rotation;
    this.robotRelative = robotRelative;
    this.elevatorRaised = elevatorRaised;
    addRequirements(drivetrain);
    publishSpeedLevel();
  }

  /**
   * Change the driver speed level. Safe to call from a button binding that requires nothing: it
   * only changes a field, so it does not interrupt this command or the drivetrain.
   */
  public void setSpeedLevel(SpeedLevel level) {
    speedLevel = level;
    publishSpeedLevel();
  }

  public SpeedLevel getSpeedLevel() {
    return speedLevel;
  }

  private void publishSpeedLevel() {
    SmartDashboard.putString("Drive/SpeedLevel", speedLevel.name());
    SmartDashboard.putNumber("Drive/SpeedPercent", speedLevel.scale * 100);
  }

  @Override
  public void execute() {
    double scale = speedLevel.scale;
    // Tipping guard: with the elevator up near L4 / barge, never more than the raised-elevator cap,
    // whatever level the driver picked. Only ever lowers speed.
    boolean capped = elevatorRaised.getAsBoolean() && scale > RAISED_ELEVATOR_SPEED_SCALE;
    if (capped) {
      scale = RAISED_ELEVATOR_SPEED_SCALE;
    }
    SmartDashboard.putBoolean("Drive/ElevatorSpeedCap", capped);
    // WPILib convention: X is forward, Y is to the left.
    double vx =
        MathUtil.applyDeadband(translationX.getAsDouble(), DRIVE_DEADBAND) * MAX_SPEED_MPS * scale;
    double vy =
        MathUtil.applyDeadband(translationY.getAsDouble(), DRIVE_DEADBAND) * MAX_SPEED_MPS * scale;
    double omega =
        MathUtil.applyDeadband(rotation.getAsDouble(), DRIVE_DEADBAND)
            * MAX_ANGULAR_RAD_PER_SEC
            * scale;

    if (robotRelative.getAsBoolean()) {
      drivetrain.setControl(
          robotCentric.withVelocityX(vx).withVelocityY(vy).withRotationalRate(omega));
    } else {
      drivetrain.setControl(
          fieldCentric.withVelocityX(vx).withVelocityY(vy).withRotationalRate(omega));
    }
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.setControl(idle);
  }
}
