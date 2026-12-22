package frc.robot;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;

import frc.robot.subsystems.AlgaeArm;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.TikiTorchArm;

/**
 * Tells AdvantageScope where Dutchman's moving parts are, so the 3D model's elevator and arms move.
 *
 * <p>Runs on the real robot too, for live viewing and log replay. It only reads sensors.
 *
 * <p>The order and pivots must match the model files made by virtual-robot/make_assets.py. Positions
 * are relative to the robot: X forward, Z up, zero on the floor under the robot's centre.
 */
public class RobotModel {
  // Arm pivots with the elevator all the way down, from the Onshape CAD.
  private static final double ALGAE_PIVOT_X = 0.335;
  private static final double ALGAE_PIVOT_Z = 0.577;
  private static final double CORAL_PIVOT_X = 0.341;
  private static final double CORAL_PIVOT_Z = 0.498;

  private final Elevator elevator;
  private final AlgaeArm algaeArm;
  private final TikiTorchArm coralArm;

  private final Pose3d[] parts = new Pose3d[5];
  private final StructArrayPublisher<Pose3d> publisher =
      NetworkTableInstance.getDefault()
          .getStructArrayTopic("/RobotModel/Parts", Pose3d.struct)
          .publish();

  public RobotModel(Elevator elevator, AlgaeArm algaeArm, TikiTorchArm coralArm) {
    this.elevator = elevator;
    this.algaeArm = algaeArm;
    this.coralArm = coralArm;
    update();
  }

  /** Call once per loop. */
  public void update() {
    double height = Units.inchesToMeters(elevator.getElevatorPositionInches());
    // Cascade elevator: every stage rises the same amount on top of the one below it.
    parts[0] = new Pose3d(0, 0, height / 3, Rotation3d.kZero);
    parts[1] = new Pose3d(0, 0, height * 2 / 3, Rotation3d.kZero);
    parts[2] = new Pose3d(0, 0, height, Rotation3d.kZero);
    parts[3] = arm(ALGAE_PIVOT_X, ALGAE_PIVOT_Z + height, algaeArm.getDegrees());
    parts[4] = arm(CORAL_PIVOT_X, CORAL_PIVOT_Z + height, coralArm.getDegrees());
    publisher.set(parts);
  }

  private static Pose3d arm(double x, double z, double degreesUp) {
    // WPILib pitch is positive nose-down.
    return new Pose3d(x, 0, z, new Rotation3d(0, Math.toRadians(-degreesUp), 0));
  }

  /** The algae arm's pivot, robot-relative, turned with the arm. */
  public Pose3d getAlgaeArm() {
    return parts[3];
  }

  /** The coral arm's pivot, robot-relative, turned with the arm. */
  public Pose3d getCoralArm() {
    return parts[4];
  }
}
