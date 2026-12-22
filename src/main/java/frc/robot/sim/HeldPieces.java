package frc.robot.sim;



import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj.TimedRobot;

import frc.robot.RobotModel;
import frc.robot.subsystems.AlgaeRoller;
import frc.robot.subsystems.TikiTorchRoller;

/**
 * Shows a coral or an algae in the virtual robot. Simulation only.
 *
 * <p>There are no pieces on the floor: running an intake for a moment gives the robot one, and
 * scoring makes it disappear.
 */
final class HeldPieces {
  private static final double SECONDS_TO_PICK_UP = 0.5;
  private static final double SECONDS_TO_SCORE = 0.25;

  // Where each piece sits on its arm (arm pivot, X along the arm). Judged from the CAD.
  private static final Transform3d CORAL_ON_ARM =
      new Transform3d(0.24, 0.035, -0.003, Rotation3d.kZero);
  private static final Transform3d ALGAE_ON_ARM =
      new Transform3d(0.20, -0.02, -0.13, Rotation3d.kZero);

  private final Holder coral = new Holder("/VirtualRobot/HeldCoral");
  private final Holder algae = new Holder("/VirtualRobot/HeldAlgae");

  void update(Pose2d robot, RobotModel model, TikiTorchRoller coralRoller, AlgaeRoller algaeRoller) {
    Pose3d robot3d = new Pose3d(robot);
    coral.update(
        coralRoller.getRollerSpeed(), place(robot3d, model.getCoralArm()).plus(CORAL_ON_ARM));
    algae.update(
        algaeRoller.getRollerSpeed(), place(robot3d, model.getAlgaeArm()).plus(ALGAE_ON_ARM));
  }

  private static Pose3d place(Pose3d robot, Pose3d part) {
    return robot.plus(new Transform3d(part.getTranslation(), part.getRotation()));
  }

  /** On both rollers, strongly negative is intake and positive is score. Rest is a light hold. */
  private static final class Holder {
    private final StructArrayPublisher<Pose3d> publisher;
    private boolean held = false;
    private double seconds = 0;

    Holder(String topic) {
      publisher =
          NetworkTableInstance.getDefault().getStructArrayTopic(topic, Pose3d.struct).publish();
    }

    void update(double rollerSpeed, Pose3d pose) {
      boolean changing = held ? rollerSpeed > 0.3 : rollerSpeed < -0.5;
      seconds = changing ? seconds + TimedRobot.kDefaultPeriod : 0;
      if (seconds >= (held ? SECONDS_TO_SCORE : SECONDS_TO_PICK_UP)) {
        held = !held;
        seconds = 0;
      }
      publisher.set(held ? new Pose3d[] {pose} : new Pose3d[0]);
    }
  }
}
