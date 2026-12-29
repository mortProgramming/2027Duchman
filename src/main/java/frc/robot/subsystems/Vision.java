package frc.robot.subsystems;

import static frc.robot.Constants.VisionConstants.CAMERA_DIRECT_ELASTIC_NAME;
import static frc.robot.Constants.VisionConstants.CAMERA_RELAY_ELASTIC_NAME;
import static frc.robot.Constants.VisionConstants.CAMERA_FORWARD_METERS;
import static frc.robot.Constants.VisionConstants.CAMERA_IP;
import static frc.robot.Constants.VisionConstants.CAMERA_NAME;
import static frc.robot.Constants.VisionConstants.CAMERA_PITCH_DEG;
import static frc.robot.Constants.VisionConstants.CAMERA_RELAY_PORT;
import static frc.robot.Constants.VisionConstants.CAMERA_RIGHT_METERS;
import static frc.robot.Constants.VisionConstants.CAMERA_ROLL_DEG;
import static frc.robot.Constants.VisionConstants.CAMERA_STREAM_PORT;
import static frc.robot.Constants.VisionConstants.CAMERA_STREAM_URL;
import static frc.robot.Constants.VisionConstants.CAMERA_UP_METERS;
import static frc.robot.Constants.VisionConstants.CAMERA_YAW_DEG;
import static frc.robot.Constants.VisionConstants.MAX_POSE_JUMP_METERS;
import static frc.robot.Constants.VisionConstants.MAX_TAG_DISTANCE_METERS;
import static frc.robot.Constants.VisionConstants.MAX_YAW_RATE_DEG_PER_SEC;
import static frc.robot.Constants.VisionConstants.ROBOT_USB_ADDRESS;
import static frc.robot.Constants.VisionConstants.USE_VISION_ODOMETRY;
import static frc.robot.Constants.VisionConstants.VISION_IN_AUTO;
import static frc.robot.Constants.VisionConstants.VISION_HEADING_STD_DEV_RAD;
import static frc.robot.Constants.VisionConstants.VISION_XY_STD_DEV_METERS;

import java.util.ArrayList;
import java.util.List;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;

import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.net.PortForwarder;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.Publisher;
import org.wpilib.networktables.StringArrayPublisher;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Tunables;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;

import frc.robot.util.LimelightHelpers;

/**
 * Limelight 4 AprilTag vision.
 *
 * <p>Uses MegaTag2, which needs the robot yaw pushed to the camera every loop — that happens in
 * {@link #periodic()}. MegaTag2 uses the gyro to resolve the tag ambiguity that makes MegaTag1
 * jittery with a single tag in view, which is most of the time on this field. The cost is that
 * the yaw has to be correct <i>in field terms</i>: 0 degrees = facing the blue alliance wall. The
 * gyro reads 0 at boot whichever way the robot faces, so the driver must press L1 with the robot
 * facing away from their own driver station before vision positions mean anything. If the
 * heading is wrong, the pose is wrong, and it will look like a camera problem.
 *
 * <p><b>Seeding.</b> Odometry starts at (0, 0) — the middle of the field — at boot. The jump guard below
 * would reject every real estimate against that, so vision would silently never correct anything.
 * Instead, the first trustworthy estimate after boot (or after L1 re-zeroes the heading) snaps the
 * robot's position straight to it, and while disabled it keeps snapping, since the robot is not
 * moving. Only once seeded and enabled does the jump guard apply, with estimates blended in
 * through the pose estimator.
 *
 * <p><b>Field directions.</b> WPILib 2027 measures from the center of the field with +X toward the
 * blue wall. The Limelight (OS 2026.1) still has +X toward red, so its poses are turned half way
 * round when they come in ({@link #toField2027}) and the heading is turned back before it goes out.
 * If a newer Limelight OS changes its directions, vision will be exactly backwards: change it here.
 *
 * <p>Feeding the drivetrain is gated behind {@code USE_VISION_ODOMETRY}. Everything is published
 * regardless — including {@code Vision/WouldAccept} and {@code Vision/RejectReason} — so the
 * camera can be verified before it is trusted.
 *
 * <p>Depends on the camera being named exactly {@code limelight-front} in its web UI. That string
 * is the NetworkTables table name; get it wrong and every read returns a default with no error.
 */
public class Vision extends SubsystemBase {
  private final CommandSwerveDrivetrain drivetrain;

  private static final Matrix<N3, N1> VISION_STD_DEVS =
      VecBuilder.fill(VISION_XY_STD_DEV_METERS, VISION_XY_STD_DEV_METERS, VISION_HEADING_STD_DEV_RAD);

  /** Vision estimate as a second robot on the existing "Pose" Field2d that Telemetry publishes. */
  private final DoubleArrayPublisher fieldVisionPose =
      NetworkTableInstance.getDefault().getTable("Pose").getDoubleArrayTopic("Vision").publish();

  /** Robot heading for MegaTag2: [yaw, yawRate, pitch, pitchRate, roll, rollRate], degrees. */
  private final DoubleArrayPublisher robotOrientation =
      NetworkTableInstance.getDefault()
          .getTable(CAMERA_NAME)
          .getDoubleArrayTopic("robot_orientation_set")
          .publish();

  // Elastic camera entries. Held as fields so they live as long as the robot code.
  private final List<Publisher> cameraEntryPublishers = new ArrayList<>();

  private boolean seeded = false;

  /**
   * False from boot until someone sets the heading (L1, or the bench "Seed heading from tag"
   * button). The gyro reads 0 at boot whichever way the robot faces, and MegaTag2 believes the
   * heading it is given, so until then every vision position is wrong and must not move the robot.
   */
  private boolean headingSet = false;
  private boolean allowedInAuto = false;
  private int acceptedCount = 0;
  private int rejectedCount = 0;

  public Vision(CommandSwerveDrivetrain drivetrain) {
    this.drivetrain = drivetrain;

    // Push the measured camera pose every boot, so git rather than the camera holds it.
    // NetworkTables retains the value, so a Limelight that finishes booting after the robot code
    // still receives it when it connects.
    LimelightHelpers.setCameraPose_RobotSpace(
        CAMERA_NAME,
        CAMERA_FORWARD_METERS,
        CAMERA_RIGHT_METERS,
        CAMERA_UP_METERS,
        CAMERA_ROLL_DEG,
        CAMERA_PITCH_DEG,
        CAMERA_YAW_DEG);

    // IMU mode 0 = EXTERNAL_ONLY: MegaTag2 uses the robot heading we send every loop. Set
    // explicitly rather than trusting the camera's default — it has come back from a loan with its
    // settings changed once already. (Nov 2026: the camera was using its own internal IMU yaw,
    // drifting, while MegaTag2 returned all zeros.)
    LimelightHelpers.SetIMUMode(CAMERA_NAME, 0);

    publishCameraStream();

    // Shows as a button in Elastic (drag in Tunables/Vision/Seed heading from tag).
    Tunables.publish("Vision/Seed heading from tag", seedHeadingFromTagCommand());
  }

  /**
   * Makes the Limelight's video show in Elastic whether the laptop is on the radio or only on the
   * robot's USB cable.
   *
   * <p>SystemCore relays the stream on port 1181. Two Elastic camera entries, one per route, so it is
   * obvious which one is in use: <b>11</b> = normal (straight from the Limelight, 10.0.11.11,
   * needs the laptop on the radio) and <b>12</b> = relayed ({@code ROBOT_USB_ADDRESS}, works
   * over the USB cable). An earlier version put both addresses in one entry and let Elastic fall back,
   * which worked but made it unclear which feed was showing.
   *
   * <p><b>Why not "limelight-front":</b> the Limelight publishes its own
   * /CameraPublisher/limelight-front entry (confirmed via NetworkTables' publisher list, Nov 2026),
   * with only its direct address, and re-sends it every time it reconnects. Anything the robot
   * publishes under that same name gets overwritten — which is why WPILib's own relay address
   * never reached Elastic either. That entry still appears in Elastic; it is the same feed as 11.
   *
   * <p>Elastic treats an entry as a camera only if it has mode, modes, source and streams AND
   * either description or connected (elastic_dashboard networktables_tree_row.dart). Without the
   * last one it drops in as a box of plain text fields instead of a video widget, so description
   * is published too.
   *
   * <p>The relay is a plain port forward: SystemCore passes the Limelight's own stream along. WPILib
   * 2027.1 no longer has the camera server the roboRIO code used. Not yet tried on SystemCore.
   */
  private void publishCameraStream() {
    if (RobotBase.isReal()) {
      PortForwarder.add(CAMERA_RELAY_PORT, CAMERA_IP, CAMERA_STREAM_PORT);
    }

    publishCameraEntry(
        CAMERA_DIRECT_ELASTIC_NAME,
        CAMERA_STREAM_URL,
        "Limelight direct (10.0.11.11) - laptop must be on the radio");
    publishCameraEntry(
        CAMERA_RELAY_ELASTIC_NAME,
        "http://" + ROBOT_USB_ADDRESS + ":" + CAMERA_RELAY_PORT,
        "Limelight relayed through SystemCore (" + ROBOT_USB_ADDRESS + ") - works over USB");
  }

  /** One Elastic camera entry with a single stream address. */
  private void publishCameraEntry(String name, String streamUrl, String description) {
    NetworkTable table =
        NetworkTableInstance.getDefault().getTable("CameraPublisher").getSubTable(name);
    StringPublisher source = table.getStringTopic("source").publish();
    StringArrayPublisher streams = table.getStringArrayTopic("streams").publish();
    StringPublisher mode = table.getStringTopic("mode").publish();
    StringArrayPublisher modes = table.getStringArrayTopic("modes").publish();
    StringPublisher desc = table.getStringTopic("description").publish();

    source.set("ip:" + streamUrl);
    streams.set(new String[] {"mjpg:" + streamUrl});
    mode.set("");
    modes.set(new String[0]);
    desc.set(description);

    cameraEntryPublishers.addAll(List.of(source, streams, mode, modes, desc));
  }

  /**
   * Lets tags correct the position during one auto, whatever VISION_IN_AUTO says. Only for autos drawn
   * in real field positions that start with the robot's heading known, because this trusts the heading.
   */
  public void setAllowedInAuto(boolean allowed) {
    allowedInAuto = allowed;
    headingSet |= allowed;
    // Such an auto sets its position from where it starts. That is better than one far-away tag reading, so
    // blend the tags in instead of jumping to the first one.
    seeded |= allowed;
  }

  /**
   * Forget the current seed, so the next trustworthy estimate snaps the position again. Call when
   * the heading is re-zeroed: every MegaTag2 position depends on the heading, so a heading change
   * makes the old position disagree with new estimates by more than the jump guard allows.
   */
  public void requestReseed() {
    seeded = false;
    // Every caller (L1, the bench seed button) has just set a deliberate heading.
    headingSet = true;
  }

  /**
   * Bench-test only: set the robot heading to what MegaTag1 says it is, from the tag in view.
   *
   * <p>MegaTag2 needs a heading consistent with the field map: the camera has to be facing the
   * front of the tag as the map places it. On a real field, L1 with the robot facing away from your
   * driver station does that. On the bench, with a tag taped up somewhere that is not its field
   * position, no real heading matches the map, so MegaTag2 returns nothing (all zeros, field
   * centre in Elastic). MegaTag1 does not use the heading, so its yaw is consistent with the map
   * by construction; copying it into the gyro lets MegaTag2 run.
   *
   * <p>Do not use on a real field: a single-tag MegaTag1 yaw can be ambiguous by a lot. Press L1
   * there instead.
   */
  public Command seedHeadingFromTagCommand() {
    return Commands.runOnce(
            () -> {
              LimelightHelpers.PoseEstimate mt1 =
                  readEstimate(false);
              if (mt1 != null && mt1.tagCount > 0) {
                drivetrain.resetRotation(mt1.pose.getRotation());
                requestReseed();
              }
            })
        .ignoringDisable(true)
        .withName("Seed heading from tag (bench only)");
  }

  @Override
  public void periodic() {
    SwerveDriveState state = drivetrain.getState();

    // MegaTag2 needs the current heading before the estimate is read, every loop. Same array as
    // LimelightHelpers.SetRobotOrientation (yaw, yaw rate, pitch, pitch rate, roll, roll rate),
    // but through our own typed publisher, then flushed so it goes out this loop.
    double yawDegrees = toCameraHeading(state.Pose.getRotation()).getDegrees();
    robotOrientation.set(new double[] {yawDegrees, 0, 0, 0, 0, 0});
    NetworkTableInstance.getDefault().flush();
    Telemetry.log("Vision/SentYawDeg", yawDegrees);
    // The Limelight reports the yaw it is actually using as imu[0]. With IMU mode 0 this must match
    // SentYawDeg; if it doesn't, the heading is not reaching the camera and MegaTag2 returns nothing.
    double[] limelightImu = LimelightHelpers.getLimelightNTDoubleArray(CAMERA_NAME, "imu");
    Telemetry.log(
        "Vision/LimelightYawDeg", limelightImu.length > 0 ? limelightImu[0] : Double.NaN);

    LimelightHelpers.PoseEstimate estimate =
        readEstimate(true);

    String rejectReason = rejectReason(estimate, state);
    boolean wouldAccept = rejectReason.isEmpty();

    if (wouldAccept && USE_VISION_ODOMETRY) {
      if (!seeded || RobotState.isDisabled()) {
        // Heading is untouched: it comes from the gyro, and MegaTag2's heading is that same gyro.
        drivetrain.resetTranslation(estimate.pose.getTranslation());
        seeded = true;
      } else {
        drivetrain.addVisionMeasurement(
            estimate.pose, toDrivetrainTime(estimate.timestampSeconds), VISION_STD_DEVS);
      }
      acceptedCount++;
    } else if (!wouldAccept && estimate != null && estimate.tagCount > 0) {
      rejectedCount++;
    }

    publishDiagnostics(estimate, wouldAccept, rejectReason);
  }

  /**
   * Why an estimate should not be believed, or an empty string if it should.
   *
   * <p>No tags, tags too far to be precise, spinning too fast, or — once seeded and driving — a
   * pose that disagrees with odometry by more than the robot could plausibly have moved. That last
   * one catches a tag misidentified across the field, the failure that throws a robot into a wall.
   */
  /** The pose MegaTag2 reports when it could not solve: the exact field centre, or its corner. */
  private static boolean isNoSolution(LimelightHelpers.PoseEstimate estimate) {
    double x = Math.abs(estimate.pose.getX());
    double y = Math.abs(estimate.pose.getY());
    boolean fieldCentre = x < 1e-6 && y < 1e-6;
    boolean corner = Math.abs(x - 8.7741252) < 1e-6 && Math.abs(y - 4.0259508) < 1e-6;
    return fieldCentre || corner;
  }

  /** The Limelight's latest estimate, turned to the 2027 field directions. Null if it never sent one. */
  private static LimelightHelpers.PoseEstimate readEstimate(boolean megaTag2) {
    LimelightHelpers.PoseEstimate estimate =
        LimelightHelpers.getBotPoseEstimate_centered(CAMERA_NAME, megaTag2);
    if (estimate != null) {
      estimate.pose = toField2027(estimate.pose);
    }
    return estimate;
  }

  /** From the Limelight's field (center origin, +X toward red) to WPILib 2027's (+X toward blue). */
  static Pose2d toField2027(Pose2d camera) {
    return new Pose2d(
        camera.getTranslation().unaryMinus(), camera.getRotation().plus(Rotation2d.k180deg));
  }

  /** The other way, for the heading MegaTag2 needs. Half a turn either way is the same thing. */
  static Rotation2d toCameraHeading(Rotation2d heading) {
    return heading.plus(Rotation2d.k180deg);
  }

  private String rejectReason(LimelightHelpers.PoseEstimate estimate, SwerveDriveState state) {
    if (estimate == null || estimate.tagCount == 0) {
      return "No tags";
    }
    if (RobotState.isAutonomous() && !VISION_IN_AUTO && !allowedInAuto) {
      return "Vision paused in autonomous (VISION_IN_AUTO)";
    }
    if (!headingSet) {
      return "Heading not set - press L1 (field) or Seed heading from tag (bench)";
    }
    // MegaTag2 can see a tag and still fail to solve, while reporting tagCount 1. Limelight OS
    // 2025.x reports that as the exact field centre; 2026.1+ reports (0, 0, 0). Accepting either
    // would snap the robot to the middle or the corner of the field.
    if (isNoSolution(estimate)) {
      return "MegaTag2 found no solution";
    }
    if (estimate.avgTagDist > MAX_TAG_DISTANCE_METERS) {
      return "Tag too far";
    }
    if (Math.abs(Math.toDegrees(state.Velocity.omega)) > MAX_YAW_RATE_DEG_PER_SEC) {
      return "Spinning too fast";
    }
    if (seeded && RobotState.isEnabled()) {
      double jump = estimate.pose.getTranslation().getDistance(state.Pose.getTranslation());
      if (jump > MAX_POSE_JUMP_METERS) {
        return "Jump from odometry too big";
      }
    }
    return "";
  }

  private void publishDiagnostics(
      LimelightHelpers.PoseEstimate estimate, boolean wouldAccept, String rejectReason) {
    Telemetry.log("Vision/HasTarget", hasTarget());
    Telemetry.log("Vision/TagID", getTagId());
    Telemetry.log("Vision/TX", LimelightHelpers.getTX(CAMERA_NAME));
    Telemetry.log("Vision/TY", LimelightHelpers.getTY(CAMERA_NAME));

    boolean hasEstimate = estimate != null && estimate.tagCount > 0;
    Telemetry.log("Vision/TagCount", estimate != null ? estimate.tagCount : 0);
    if (hasEstimate) {
      Telemetry.log("Vision/AvgTagDistance", estimate.avgTagDist);
      Telemetry.log("Vision/EstimatedX", estimate.pose.getX());
      Telemetry.log("Vision/EstimatedY", estimate.pose.getY());
      Telemetry.log("Vision/EstimatedHeadingDeg", estimate.pose.getRotation().getDegrees());
      fieldVisionPose.set(
          new double[] {
            estimate.pose.getX(), estimate.pose.getY(), estimate.pose.getRotation().getDegrees()
          });
      // The same estimate as a real Pose2d: AdvantageScope 2027 no longer draws number arrays.
      // An array so it can be emptied, which hides the vision robot when there is no estimate.
      Telemetry.log("Vision/EstimatedPose", new Pose2d[] {estimate.pose}, Pose2d.struct);
    } else {
      fieldVisionPose.set(new double[0]); // hides the vision robot on the Field widget
      Telemetry.log("Vision/EstimatedPose", new Pose2d[0], Pose2d.struct);
    }

    // WouldAccept/RejectReason work with odometry feeding off, so the guards can be checked first.
    Telemetry.log("Vision/WouldAccept", wouldAccept);
    Telemetry.log("Vision/RejectReason", rejectReason);
    Telemetry.log("Vision/Seeded", seeded);
    Telemetry.log("Vision/HeadingSet", headingSet);
    Telemetry.log("Vision/FeedingOdometry", USE_VISION_ODOMETRY);
    Telemetry.log("Vision/Accepted", acceptedCount);
    Telemetry.log("Vision/Rejected", rejectedCount);
  }

  public boolean hasTarget() {
    return LimelightHelpers.getTV(CAMERA_NAME);
  }

  /**
   * On the robot WPILib and Phoenix share one clock. In simulation only WPILib's stops when the playground
   * pauses, and a measurement with the wrong time is ignored.
   */
  private static double toDrivetrainTime(double seconds) {
    return Utils.isSimulation()
        ? seconds + Utils.getCurrentTimeSeconds() - Timer.getTimestamp()
        : seconds;
  }

  /** Primary tag id, or -1 when nothing is in view. */
  public int getTagId() {
    return hasTarget() ? (int) LimelightHelpers.getFiducialID(CAMERA_NAME) : -1;
  }

  /** Horizontal offset to the target in degrees. Zero when centred. */
  public double getTx() {
    return LimelightHelpers.getTX(CAMERA_NAME);
  }

  /** Vertical offset to the target in degrees. */
  public double getTy() {
    return LimelightHelpers.getTY(CAMERA_NAME);
  }
}
