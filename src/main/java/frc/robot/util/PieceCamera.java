package frc.robot.util;

import static frc.robot.Constants.ChaseConstants.IMAGE_CENTER_X_PIXELS;
import static frc.robot.Constants.ChaseConstants.IMAGE_FOCAL_PIXELS;
import static frc.robot.Constants.ChaseConstants.IMAGE_WIDTH_PIXELS;
import static frc.robot.Constants.ChaseConstants.PIECE_CLASS;
import static frc.robot.Constants.ChaseConstants.PIECE_PIPELINE;
import static frc.robot.Constants.ChaseConstants.PIECE_RADIUS_METERS;
import static frc.robot.Constants.ChaseConstants.TAG_PIPELINE;
import static frc.robot.Constants.VisionConstants.CAMERA_FORWARD_METERS;
import static frc.robot.Constants.VisionConstants.CAMERA_NAME;
import static frc.robot.Constants.VisionConstants.CAMERA_PITCH_DEG;
import static frc.robot.Constants.VisionConstants.CAMERA_RIGHT_METERS;
import static frc.robot.Constants.VisionConstants.CAMERA_ROLL_DEG;
import static frc.robot.Constants.VisionConstants.CAMERA_UP_METERS;
import static frc.robot.Constants.VisionConstants.CAMERA_YAW_DEG;

import java.util.ArrayList;
import java.util.List;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

import frc.robot.util.LimelightHelpers.RawDetection;

/**
 * Finds balls on the floor with the front Limelight's object detection pipeline.
 *
 * <p>The camera says which way the ball is and how wide it looks. Its real size is known, so how
 * wide it looks gives the distance. Looking down at it wouldn't work: the lens is 9 in up and the
 * middle of the ball is 8 in up, so the camera looks straight at it from any distance.
 */
public final class PieceCamera implements PieceFinder {
  public static final Transform3d ROBOT_TO_CAMERA =
      new Transform3d(
          new Translation3d(CAMERA_FORWARD_METERS, -CAMERA_RIGHT_METERS, CAMERA_UP_METERS),
          new Rotation3d(
              Math.toRadians(CAMERA_ROLL_DEG),
              Math.toRadians(-CAMERA_PITCH_DEG), // WPILib pitch is positive nose-down
              Math.toRadians(CAMERA_YAW_DEG)));

  /** A ball further than this off its resting height isn't on the floor. */
  private static final double MAX_HEIGHT_ERROR_METERS = 0.3;
  private static final double EDGE_PIXELS = 2;

  /** Swaps the Limelight to object detection and back. It can't see AprilTags in between. */
  @Override
  public void setLooking(boolean looking) {
    LimelightHelpers.setPipelineIndex(CAMERA_NAME, looking ? PIECE_PIPELINE : TAG_PIPELINE);
  }

  @Override
  public List<Translation2d> find(Pose2d robot) {
    Pose3d camera = new Pose3d(robot).plus(ROBOT_TO_CAMERA);
    List<Translation2d> pieces = new ArrayList<>();
    for (RawDetection seen : LimelightHelpers.getRawDetections(CAMERA_NAME)) {
      if (seen.classId != PIECE_CLASS) {
        continue;
      }
      double left = min(seen.corner0_X, seen.corner1_X, seen.corner2_X, seen.corner3_X);
      double right = -min(-seen.corner0_X, -seen.corner1_X, -seen.corner2_X, -seen.corner3_X);
      if (left < EDGE_PIXELS || right > IMAGE_WIDTH_PIXELS - EDGE_PIXELS) {
        continue; // Partly out of the picture, so it looks narrower than it is.
      }
      double halfWidth = (angle(right) - angle(left)) / 2;
      if (halfWidth <= 0) {
        continue;
      }
      double distance = PIECE_RADIUS_METERS / Math.sin(halfWidth);
      Translation3d ray =
          new Translation3d(
              1, -Math.tan(Math.toRadians(seen.txnc)), Math.tan(Math.toRadians(seen.tync)));
      Translation3d spot =
          camera
              .plus(new Transform3d(ray.times(distance / ray.getNorm()), Rotation3d.ZERO))
              .getTranslation();
      if (Math.abs(spot.getZ() - PIECE_RADIUS_METERS) < MAX_HEIGHT_ERROR_METERS) {
        pieces.add(spot.toTranslation2d());
      }
    }
    return pieces;
  }

  private static double angle(double pixelX) {
    return Math.atan2(pixelX - IMAGE_CENTER_X_PIXELS, IMAGE_FOCAL_PIXELS);
  }

  private static double min(double a, double b, double c, double d) {
    return Math.min(Math.min(a, b), Math.min(c, d));
  }
}
