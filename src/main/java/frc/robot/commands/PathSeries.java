package frc.robot.commands;

import java.io.File;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;
import java.util.Map;
import java.util.function.BiFunction;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.Filesystem;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;

import bline.commands.FollowPathV2;
import bline.path.Path;
import bline.path.Path.EventTrigger;

/**
 * An auto made of numbered BLine paths, such as "Coral 1 to square" and "Coral 2 to reef left". It
 * drives them in order, so the whole auto can be changed in the BLine editor.
 *
 * <p>Event triggers on the paths do the rest:
 *
 * <ul>
 *   <li>"Arm station", "Arm L1" to "Arm L4" and "Arm rest" start the arm moving there, on the move.
 *   <li>"Wait for arm", "Get coral" and "Score coral" happen once the robot has stopped at the end of
 *       that path, wherever on it they are placed.
 * </ul>
 */
public final class PathSeries {
  /** A path that takes longer than this is stuck, so the auto goes on. Waiting for another robot doesn't count. */
  private static final double PATH_TIMEOUT = 12;
  private static final double ARM_TIMEOUT = 5;
  /** Dutchman can't feel a coral, so it waits this long for a person to hand one over. */
  private static final double GET_SECONDS = 1.5;
  private static final double SCORE_SECONDS = 0.6;

  private final String name;
  private final BiFunction<Path, Boolean, Command> follower;
  private final Supplier<Command> getCoral;
  private final Supplier<Command> scoreCoral;
  private final BooleanSupplier armReady;
  private final BooleanSupplier waiting;

  /**
   * @param name what the path files begin with, before the number
   * @param follower builds a follower; true means it is the first path and should set the position
   * @param armReady whether the arm has got to where the last "Arm" trigger sent it
   * @param waiting whether it is standing still for another robot right now
   */
  public PathSeries(
      String name,
      BiFunction<Path, Boolean, Command> follower,
      Supplier<Command> getCoral,
      Supplier<Command> scoreCoral,
      BooleanSupplier armReady,
      BooleanSupplier waiting) {
    this.name = name;
    this.follower = follower;
    this.getCoral = getCoral;
    this.scoreCoral = scoreCoral;
    this.armReady = armReady;
    this.waiting = waiting;
  }

  /** Tells BLine what the arm triggers do. Call once. */
  public static void registerArm(Map<String, Runnable> poses) {
    poses.forEach((pose, move) -> ChasePiece.registerEvent("Arm " + pose, move));
    for (String atEnd : new String[] {"Wait for arm", "Get coral", "Score coral"}) {
      FollowPathV2.registerEventTrigger(atEnd, () -> {}); // or BLine warns it is unknown
    }
  }

  /** The path files, in number order. */
  private List<String> files() {
    String[] all = new File(Filesystem.getDeployDirectory(), "autos/paths").list();
    return Arrays.stream(all == null ? new String[0] : all)
        .filter(f -> f.matches(java.util.regex.Pattern.quote(name) + " \\d+\\b.*\\.json"))
        .map(f -> f.substring(0, f.length() - 5))
        .sorted(Comparator.comparingInt(this::number))
        .toList();
  }

  private int number(String file) {
    return Integer.parseInt(file.substring(name.length() + 1).split("\\D", 2)[0]);
  }

  public Pose2d getStartPose() {
    return new Path(files().get(0)).getStartPose();
  }

  /** Ends once a path has been driving for too long. */
  private Command stuck() {
    double[] times = new double[2]; // driving so far, and when that was last added to
    return Commands.startRun(
            () -> {
              times[0] = 0;
              times[1] = Timer.getMonotonicTimestamp();
            },
            () -> {
              double now = Timer.getMonotonicTimestamp();
              times[0] += waiting.getAsBoolean() ? 0 : now - times[1];
              times[1] = now;
            })
        .until(() -> times[0] > PATH_TIMEOUT);
  }

  /** Reads the files and builds the auto. Build a new one for every run. */
  public Command build() {
    List<Command> steps = new ArrayList<>();
    for (String file : files()) {
      Path path = new Path(file);
      List<String> events =
          path.getPathElements().stream()
              .filter(EventTrigger.class::isInstance)
              .map(e -> ((EventTrigger) e).libKey())
              .toList();
      boolean[] arrived = new boolean[1];
      steps.add(
          follower
              .apply(path, steps.isEmpty())
              .beforeStarting(() -> arrived[0] = false)
              .andThen(Commands.runOnce(() -> arrived[0] = true))
              .raceWith(stuck()));
      if (events.contains("Wait for arm")) {
        steps.add(Commands.waitUntil(armReady).withTimeout(ARM_TIMEOUT));
      }
      if (events.contains("Get coral")) {
        steps.add(getCoral.get().withTimeout(GET_SECONDS));
      }
      if (events.contains("Score coral")) {
        // Not if another robot kept it away: hold on to the coral for the next branch.
        steps.add(scoreCoral.get().withTimeout(SCORE_SECONDS).onlyIf(() -> arrived[0]));
      }
    }
    if (steps.isEmpty()) {
      throw new IllegalStateException("no path files named \"" + name + " 1 ...\"");
    }
    return Commands.sequence(steps.toArray(Command[]::new));
  }
}
