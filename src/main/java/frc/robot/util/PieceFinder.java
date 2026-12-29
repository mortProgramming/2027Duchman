package frc.robot.util;

import java.util.List;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

/** Something that can see game pieces: the real Limelight ({@link PieceCamera}) or a pretend one. */
public interface PieceFinder {
  /** Field positions of every piece in view right now, given where the robot is. */
  List<Translation2d> find(Pose2d robot);

  /** Called when a path that may chase pieces starts and ends. */
  default void setLooking(boolean looking) {}
}
