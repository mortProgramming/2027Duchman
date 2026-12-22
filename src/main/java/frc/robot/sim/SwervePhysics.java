package frc.robot.sim;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.Pigeon2SimState;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;

import frc.robot.subsystems.CommandSwerveDrivetrain;

/**
 * Moves the virtual Dutchman: motor voltages in, real motion out. Simulation only.
 *
 * <p>Replaces CTRE's built-in {@code updateSimState}, which has no robot weight, no wheel slip and
 * no walls, so the robot always goes exactly where odometry says. Here the motors turn the wheels,
 * the wheels push on the carpet with limited grip, and the push moves a robot with real weight. The
 * robot's TRUE position is therefore separate from the position its odometry believes, as on the
 * real robot: spin the wheels against a wall and the two drift apart.
 *
 * <p>Runs on the drivetrain's 4 ms simulation thread; {@link #place} and the getters are called
 * from the main loop, hence the synchronized methods.
 */
final class SwervePhysics {
  // From Dutchman's 2025 PathPlanner settings. Not re-weighed since.
  private static final double MASS_KG = 62.1;
  private static final double MOI_KG_M2 = 6.883;
  /** Grip of the wheels on carpet, sideways or forwards. PathPlanner's value for this robot. */
  private static final double WHEEL_GRIP = 1.2;

  // Bumper outline from the Onshape CAD: 978 mm front to back, 877 mm side to side.
  private static final double HALF_LENGTH = 0.978 / 2;
  private static final double HALF_WIDTH = 0.877 / 2;

  /** Sliding speed at which a wheel has used most of its grip. Smaller = stiffer tyre. */
  private static final double SLIP_SPEED = 0.10;
  /** Wheel, gears and motor rotor together, felt at the wheel. An estimate. */
  private static final double WHEEL_INERTIA = 0.006;
  /**
   * Voltage lost to gearbox friction. An estimate: on the real robot the wheels broke free at a
   * 0.2 m/s command but not at 0.06 m/s, which puts it somewhere between 0.2 and 0.7 V.
   */
  private static final double DRIVE_FRICTION_VOLTS = 0.25;
  private static final double STEER_FRICTION_VOLTS = 0.2;
  /** Matches kSlipCurrent, which CTRE applies as the drive stator limit. */
  private static final double DRIVE_CURRENT_LIMIT = 120;
  private static final double STEER_CURRENT_LIMIT = 60;

  // A bumper is a stiff spring with damping. Tuned so a full-speed hit squashes it by inches.
  private static final double WALL_STIFFNESS = 60_000;
  private static final double WALL_DAMPING = 2_500;
  private static final double WALL_FRICTION = 0.3;

  /** The tyre model is stiff, so each 4 ms step is split into short ones. */
  private static final double MAX_STEP = 0.00025;
  /** A laptop hiccup longer than this is skipped rather than simulated in one jump. */
  private static final double MAX_UPDATE = 0.05;

  private static final DCMotor MOTOR = DCMotor.getKrakenX60(1);

  private static final class Wheel {
    final SwerveModuleConstants<?, ?, ?> constants;
    final TalonFXSimState drive;
    final TalonFXSimState steer;
    final CANcoderSimState encoder;
    double driveVolts;
    double steerVolts;
    double spin; // rad/s, positive drives the module forward
    double rolled; // rad
    double angle; // rad, robot-relative, continuous
    double angleRate; // rad/s

    Wheel(SwerveModule<TalonFX, TalonFX, CANcoder> module, SwerveModuleConstants<?, ?, ?> constants) {
      this.constants = constants;
      drive = module.getDriveMotor().getSimState();
      steer = module.getSteerMotor().getSimState();
      encoder = module.getEncoder().getSimState();
      drive.Orientation = orientation(constants.DriveMotorInverted);
      steer.Orientation = orientation(constants.SteerMotorInverted);
      encoder.Orientation = orientation(constants.EncoderInverted);
      encoder.SensorOffset = constants.EncoderOffset;
    }

    private static ChassisReference orientation(boolean inverted) {
      return inverted
          ? ChassisReference.Clockwise_Positive
          : ChassisReference.CounterClockwise_Positive;
    }
  }

  private final MillField field;
  private final Wheel[] wheels;
  private final Pigeon2SimState gyro;

  // Field frame, metres and radians. Heading is continuous so the gyro never jumps.
  private double x;
  private double y;
  private double heading;
  private double vx;
  private double vy;
  private double spin;

  private double driveCurrent = 0;
  private double lastWallHit = Double.NEGATIVE_INFINITY;
  private double time = 0;

  SwervePhysics(
      CommandSwerveDrivetrain drivetrain, MillField field, SwerveModuleConstants<?, ?, ?>... modules) {
    this.field = field;
    gyro = drivetrain.getPigeon2().getSimState();
    wheels = new Wheel[modules.length];
    for (int i = 0; i < wheels.length; i++) {
      wheels[i] = new Wheel(drivetrain.getModule(i), modules[i]);
    }
    place(field.start);
  }

  /** Picks the robot up and sets it down somewhere else, standing still. The gyro feels the turn. */
  synchronized void place(Pose2d pose) {
    x = pose.getX();
    y = pose.getY();
    heading += MathUtil.angleModulus(pose.getRotation().getRadians() - heading);
    vx = 0;
    vy = 0;
    spin = 0;
    for (Wheel w : wheels) {
      w.spin = 0;
    }
  }

  synchronized Pose2d getPose() {
    return new Pose2d(x, y, new Rotation2d(heading));
  }

  /** True for a moment after the bumpers touch a wall or obstacle. */
  synchronized boolean isTouchingWall() {
    return time - lastWallHit < 0.1;
  }

  /** Current the drivetrain is pulling from the battery, in amps. */
  synchronized double getSupplyCurrent() {
    return driveCurrent;
  }

  synchronized void update(double dt, double batteryVolts) {
    dt = Math.min(dt, MAX_UPDATE);
    if (dt <= 0) {
      return;
    }

    for (Wheel w : wheels) {
      w.drive.setSupplyVoltage(batteryVolts);
      w.steer.setSupplyVoltage(batteryVolts);
      w.encoder.setSupplyVoltage(batteryVolts);
      w.driveVolts = w.drive.getMotorVoltage();
      w.steerVolts = w.steer.getMotorVoltage();
    }

    int steps = (int) Math.ceil(dt / MAX_STEP);
    double amps = 0;
    for (int i = 0; i < steps; i++) {
      amps += step(dt / steps, batteryVolts);
    }
    driveCurrent = amps / steps;

    for (Wheel w : wheels) {
      double driveRatio = w.constants.DriveMotorGearRatio;
      double steerRatio = w.constants.SteerMotorGearRatio;
      double couple = w.constants.CouplingGearRatio;
      // Turning a module also turns its drive motor a little; CTRE's odometry subtracts that.
      w.drive.setRawRotorPosition(rotations(w.rolled * driveRatio + w.angle * couple));
      w.drive.setRotorVelocity(rotations(w.spin * driveRatio + w.angleRate * couple));
      w.steer.setRawRotorPosition(rotations(w.angle * steerRatio));
      w.steer.setRotorVelocity(rotations(w.angleRate * steerRatio));
      w.encoder.setRawPosition(rotations(w.angle));
      w.encoder.setVelocity(rotations(w.angleRate));
    }
    gyro.setSupplyVoltage(batteryVolts);
    gyro.setRawYaw(Math.toDegrees(heading));
    gyro.setAngularVelocityZ(Math.toDegrees(spin));
  }

  /** One short physics step. Returns the battery current drawn during it. */
  private double step(double dt, double batteryVolts) {
    time += dt;
    double cos = Math.cos(heading);
    double sin = Math.sin(heading);
    double forceX = 0;
    double forceY = 0;
    double torque = 0;
    double supplyAmps = 0;
    double grip = WHEEL_GRIP * MASS_KG * 9.81 / wheels.length;

    for (Wheel w : wheels) {
      // Steering: a motor turning the module.
      double steerRatio = w.constants.SteerMotorGearRatio;
      double steerAmps =
          motorAmps(w.steerVolts, w.angleRate * steerRatio, STEER_FRICTION_VOLTS, STEER_CURRENT_LIMIT);
      w.angleRate += steerAmps * MOTOR.KtNMPerAmp * steerRatio / w.constants.SteerInertia * dt;
      w.angle += w.angleRate * dt;

      // Where this wheel is on the field, and how fast the carpet passes under it.
      double rx = cos * w.constants.LocationX - sin * w.constants.LocationY;
      double ry = sin * w.constants.LocationX + cos * w.constants.LocationY;
      double groundX = vx - spin * ry;
      double groundY = vy + spin * rx;
      double dirX = Math.cos(heading + w.angle);
      double dirY = Math.sin(heading + w.angle);

      // Sliding between tyre and carpet, along the wheel and across it.
      double radius = w.constants.WheelRadius;
      double slideAlong = w.spin * radius - (groundX * dirX + groundY * dirY);
      double slideAcross = -(-groundX * dirY + groundY * dirX);
      double slide = Math.hypot(slideAlong, slideAcross);
      // Total push is limited to the grip, shared between the two directions.
      double push = slide < 1e-9 ? 0 : grip * Math.tanh(slide / SLIP_SPEED) / slide;
      double along = push * slideAlong;
      double across = push * slideAcross;

      double driveRatio = w.constants.DriveMotorGearRatio;
      double rotor = w.spin * driveRatio + w.angleRate * w.constants.CouplingGearRatio;
      double driveAmps = motorAmps(w.driveVolts, rotor, DRIVE_FRICTION_VOLTS, DRIVE_CURRENT_LIMIT);
      w.spin += (driveAmps * MOTOR.KtNMPerAmp * driveRatio - along * radius) / WHEEL_INERTIA * dt;
      w.rolled += w.spin * dt;
      supplyAmps +=
          Math.max(0, driveAmps * w.driveVolts / batteryVolts)
              + Math.max(0, steerAmps * w.steerVolts / batteryVolts);

      double fx = along * dirX - across * dirY;
      double fy = along * dirY + across * dirX;
      forceX += fx;
      forceY += fy;
      torque += rx * fy - ry * fx;
    }

    // Bumper corners against the walls and obstacles.
    for (int i = 0; i < 4; i++) {
      double bx = (i & 1) == 0 ? HALF_LENGTH : -HALF_LENGTH;
      double by = (i & 2) == 0 ? HALF_WIDTH : -HALF_WIDTH;
      double rx = cos * bx - sin * by;
      double ry = sin * bx + cos * by;
      double px = x + rx;
      double py = y + ry;
      double cvx = vx - spin * ry;
      double cvy = vy + spin * rx;

      double fx = squash(field.wallMinX - px, -cvx) - squash(px - field.wallMaxX, cvx);
      double fy = squash(field.wallMinY - py, -cvy) - squash(py - field.wallMaxY, cvy);
      for (MillField.Box box : field.obstacles) {
        if (px > box.minX() && px < box.maxX() && py > box.minY() && py < box.maxY()) {
          // Pushed out through the nearest face.
          double left = px - box.minX();
          double right = box.maxX() - px;
          double below = py - box.minY();
          double above = box.maxY() - py;
          double nearest = Math.min(Math.min(left, right), Math.min(below, above));
          if (nearest == left) {
            fx -= squash(left, cvx);
          } else if (nearest == right) {
            fx += squash(right, -cvx);
          } else if (nearest == below) {
            fy -= squash(below, cvy);
          } else {
            fy += squash(above, -cvy);
          }
        }
      }
      if (fx != 0 || fy != 0) {
        lastWallHit = time;
        // Bumper fabric dragging along the wall.
        double dragX = -WALL_FRICTION * Math.abs(fy) * Math.tanh(cvx / 0.05);
        double dragY = -WALL_FRICTION * Math.abs(fx) * Math.tanh(cvy / 0.05);
        fx += dragX;
        fy += dragY;
        forceX += fx;
        forceY += fy;
        torque += rx * fy - ry * fx;
      }
    }
    // Obstacle corners poking into the flat of a bumper, which the loop above cannot see.
    for (MillField.Box box : field.obstacles) {
      for (int i = 0; i < 4; i++) {
        double rx = ((i & 1) == 0 ? box.minX() : box.maxX()) - x;
        double ry = ((i & 2) == 0 ? box.minY() : box.maxY()) - y;
        double bx = cos * rx + sin * ry;
        double by = -sin * rx + cos * ry;
        double depthX = HALF_LENGTH - Math.abs(bx);
        double depthY = HALF_WIDTH - Math.abs(by);
        if (depthX <= 0 || depthY <= 0) {
          continue;
        }
        // Direction from the obstacle corner into the robot, in the robot's frame.
        double nx = depthX < depthY ? -Math.signum(bx) : 0;
        double ny = depthX < depthY ? 0 : -Math.signum(by);
        double fieldNx = cos * nx - sin * ny;
        double fieldNy = sin * nx + cos * ny;
        double cvx = vx - spin * ry;
        double cvy = vy + spin * rx;
        double force = squash(Math.min(depthX, depthY), -(cvx * fieldNx + cvy * fieldNy));
        lastWallHit = time;
        forceX += force * fieldNx;
        forceY += force * fieldNy;
        torque += rx * force * fieldNy - ry * force * fieldNx;
      }
    }

    vx += forceX / MASS_KG * dt;
    vy += forceY / MASS_KG * dt;
    spin += torque / MOI_KG_M2 * dt;
    x += vx * dt;
    y += vy * dt;
    heading += spin * dt;
    return supplyAmps;
  }

  /** Force from a bumper pressed {@code depth} metres into something, never pulling. */
  private static double squash(double depth, double closingSpeed) {
    return depth <= 0 ? 0 : Math.max(0, WALL_STIFFNESS * depth + WALL_DAMPING * closingSpeed);
  }

  /** Motor current for a voltage and rotor speed, after friction and the current limit. */
  private static double motorAmps(double volts, double rotorRadPerSec, double friction, double limit) {
    // Friction opposes motion, and holds a stopped motor still until the voltage beats it.
    double moving = Math.tanh(rotorRadPerSec / 2.0);
    double effective =
        Math.abs(rotorRadPerSec) < 0.5 && Math.abs(volts) < friction
            ? 0
            : volts - friction * (Math.abs(rotorRadPerSec) < 0.5 ? Math.signum(volts) : moving);
    double amps = (effective - rotorRadPerSec / MOTOR.KvRadPerSecPerVolt) / MOTOR.rOhms;
    return MathUtil.clamp(amps, -limit, limit);
  }

  private static double rotations(double radians) {
    return radians / (2 * Math.PI);
  }
}
