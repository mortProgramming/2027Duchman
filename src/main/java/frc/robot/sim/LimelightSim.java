package frc.robot.sim;

import static frc.robot.Constants.VisionConstants.CAMERA_FORWARD_METERS;
import static frc.robot.Constants.VisionConstants.CAMERA_NAME;
import static frc.robot.Constants.VisionConstants.CAMERA_PITCH_DEG;
import static frc.robot.Constants.VisionConstants.CAMERA_RIGHT_METERS;
import static frc.robot.Constants.VisionConstants.CAMERA_ROLL_DEG;
import static frc.robot.Constants.VisionConstants.CAMERA_UP_METERS;
import static frc.robot.Constants.VisionConstants.CAMERA_YAW_DEG;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;

/**
 * Pretends to be Dutchman's Limelight 4 looking at the mill's AprilTags. Simulation only.
 *
 * <p>Works out which tags the camera could see from the robot's true position, then publishes the
 * same NetworkTables values the real camera does, so {@code Vision} runs unchanged. Like the real
 * MegaTag2, the position it reports leans on the heading the robot code sends it: a wrong heading
 * gives a wrong position.
 *
 * <p>Nothing blocks the view (no posts or people), and the noise is a guess.
 */
final class LimelightSim {
  // Limelight 4 lens, from Limelight's spec sheet.
  private static final double HALF_FOV_X_DEG = 82.0 / 2;
  private static final double HALF_FOV_Y_DEG = 56.2 / 2;
  private static final double TAG_SIZE = Units.inchesToMeters(6.5);
  /** Farthest a 6.5 in tag is picked up, and how edge-on it may be. Guesses. */
  private static final double MAX_RANGE = 7.0;
  private static final double MAX_TAG_ANGLE_DEG = 65;
  /** Position noise one metre from a tag. Grows with the square of the distance. */
  private static final double NOISE_AT_1M = 0.003;
  private static final double LATENCY_MS = 25;

  static final Transform3d ROBOT_TO_CAMERA =
      new Transform3d(
          new Translation3d(CAMERA_FORWARD_METERS, -CAMERA_RIGHT_METERS, CAMERA_UP_METERS),
          new Rotation3d(
              Math.toRadians(CAMERA_ROLL_DEG),
              Math.toRadians(-CAMERA_PITCH_DEG), // WPILib pitch is positive nose-down
              Math.toRadians(CAMERA_YAW_DEG)));

  private record Sighting(
      MillField.Tag tag, double tx, double ty, double distance, double robotDistance) {}

  private final MillField field;
  private final NetworkTable table = NetworkTableInstance.getDefault().getTable(CAMERA_NAME);
  private final StructArrayPublisher<Pose3d> tagsSeen =
      NetworkTableInstance.getDefault()
          .getStructArrayTopic("/VirtualRobot/TagsSeen", Pose3d.struct)
          .publish();
  private final Random random = new Random(11);
  private int heartbeat = 0;

  LimelightSim(MillField field) {
    this.field = field;
  }

  void update(Pose2d truePose) {
    List<Sighting> seen = look(truePose);
    tagsSeen.set(seen.stream().map(s -> s.tag().pose()).toArray(Pose3d[]::new));

    double[] orientation = table.getEntry("robot_orientation_set").getDoubleArray(new double[6]);
    double sentYaw = orientation.length > 0 ? orientation[0] : 0;
    double trueYaw = truePose.getRotation().getDegrees();

    table.getEntry("hb").setDouble(heartbeat++);
    table.getEntry("imu").setDoubleArray(new double[] {sentYaw, 0, 0, 0, 0, 0, 0, 0, 0, 0});
    table.getEntry("tv").setDouble(seen.isEmpty() ? 0 : 1);
    Sighting closest =
        seen.stream().min((a, b) -> Double.compare(a.distance(), b.distance())).orElse(null);
    table.getEntry("tid").setDouble(closest == null ? -1 : closest.tag().id());
    table.getEntry("tx").setDouble(closest == null ? 0 : closest.tx());
    table.getEntry("ty").setDouble(closest == null ? 0 : closest.ty());

    // MegaTag2 trusts the heading it is sent. MegaTag1 measures its own.
    double measuredYaw = trueYaw + random.nextGaussian() * 0.5;
    table
        .getEntry("botpose_orb_wpiblue")
        .setDoubleArray(botpose(seen, truePose, Rotation2d.fromDegrees(sentYaw)));
    table
        .getEntry("botpose_wpiblue")
        .setDoubleArray(botpose(seen, truePose, Rotation2d.fromDegrees(measuredYaw)));
  }

  private List<Sighting> look(Pose2d truePose) {
    Pose3d camera = new Pose3d(truePose).plus(ROBOT_TO_CAMERA);
    List<Sighting> seen = new ArrayList<>();
    for (MillField.Tag tag : field.tags) {
      Translation3d t = tag.pose().relativeTo(camera).getTranslation(); // x out of the lens
      double distance = t.getNorm();
      if (t.getX() <= 0.05 || distance > MAX_RANGE) {
        continue;
      }
      double tx = Math.toDegrees(Math.atan2(-t.getY(), t.getX())); // Limelight: right is positive
      double ty = Math.toDegrees(Math.atan2(t.getZ(), Math.hypot(t.getX(), t.getY())));
      // The whole tag has to be in the picture, not just its centre.
      double halfTag = Math.toDegrees(Math.atan2(TAG_SIZE / 2, distance));
      if (Math.abs(tx) + halfTag > HALF_FOV_X_DEG || Math.abs(ty) + halfTag > HALF_FOV_Y_DEG) {
        continue;
      }
      Translation3d back = camera.relativeTo(tag.pose()).getTranslation(); // x out of the tag face
      if (Math.toDegrees(Math.acos(back.getX() / distance)) > MAX_TAG_ANGLE_DEG) {
        continue;
      }
      double robotDistance =
          tag.pose().getTranslation().getDistance(new Pose3d(truePose).getTranslation());
      seen.add(new Sighting(tag, tx, ty, distance, robotDistance));
    }
    return seen;
  }

  /** The Limelight botpose array; see LimelightHelpers.getBotPoseEstimate for the layout. */
  private double[] botpose(List<Sighting> seen, Pose2d truePose, Rotation2d yaw) {
    double[] out = new double[11 + 7 * seen.size()];
    out[6] = LATENCY_MS;
    out[7] = seen.size();
    if (seen.isEmpty()) {
      return out;
    }

    double x = 0;
    double y = 0;
    double weights = 0;
    double distances = 0;
    double areas = 0;
    double span = 0;
    for (int i = 0; i < seen.size(); i++) {
      Sighting s = seen.get(i);
      Translation2d tag = s.tag().pose().getTranslation().toTranslation2d();
      // Where the tag is as seen from the robot, then turned back out using the reported heading.
      Translation2d fromRobot =
          tag.minus(truePose.getTranslation()).rotateBy(truePose.getRotation().unaryMinus());
      Translation2d robot = tag.minus(fromRobot.rotateBy(yaw));
      double noise = NOISE_AT_1M * s.distance() * s.distance();
      double weight = 1 / (s.distance() * s.distance());
      x += (robot.getX() + random.nextGaussian() * noise) * weight;
      y += (robot.getY() + random.nextGaussian() * noise) * weight;
      weights += weight;

      double angularSize = Math.toDegrees(2 * Math.atan2(TAG_SIZE / 2, s.distance()));
      double area = 100 * angularSize * angularSize / (4 * HALF_FOV_X_DEG * HALF_FOV_Y_DEG);
      distances += s.distance();
      areas += area;
      for (Sighting other : seen) {
        span =
            Math.max(
                span,
                other.tag().pose().getTranslation().getDistance(s.tag().pose().getTranslation()));
      }
      int base = 11 + 7 * i;
      out[base] = s.tag().id();
      out[base + 1] = s.tx();
      out[base + 2] = s.ty();
      out[base + 3] = area;
      out[base + 4] = s.distance();
      out[base + 5] = s.robotDistance();
      out[base + 6] = 0.1;
    }
    out[0] = x / weights;
    out[1] = y / weights;
    out[5] = yaw.getDegrees();
    out[8] = span;
    out[9] = distances / seen.size();
    out[10] = areas / seen.size();
    return out;
  }
}
