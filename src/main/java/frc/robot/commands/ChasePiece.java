package frc.robot.commands;

import static frc.robot.Constants.ChaseConstants.CHASE_OFF;
import static frc.robot.Constants.ChaseConstants.CHASE_ON;
import static frc.robot.Constants.ChaseConstants.DEFAULT_REACH_FEET;
import static frc.robot.Constants.ChaseConstants.GIVE_UP_SECONDS;
import static frc.robot.Constants.ChaseConstants.LOCK_DISTANCE_METERS;
import static frc.robot.Constants.ChaseConstants.LOST_SECONDS;
import static frc.robot.Constants.ChaseConstants.REJOIN_METERS;
import static frc.robot.Constants.ChaseConstants.REPLAN_DISTANCE_METERS;
import static frc.robot.Constants.ChaseConstants.SAFE_MAX;
import static frc.robot.Constants.ChaseConstants.SAFE_MIN;
import static frc.robot.Constants.ChaseConstants.SIGHTINGS_NEEDED;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.Function;
import java.util.function.Supplier;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructArrayPublisher;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;

import bline.commands.FollowPathV2;
import bline.path.Path;
import bline.path.Path.EventTrigger;
import bline.path.Path.PathElement;
import bline.path.Path.RotationTarget;
import bline.path.Path.TranslationTarget;
import bline.path.Path.Waypoint;
import frc.robot.util.PieceFinder;
import frc.robot.util.RobotAvoider;

/**
 * Follows a BLine path, and on the stretches marked for it, leaves the path to pick up a game piece
 * the camera sees, then gets back on. The robot doesn't stop.
 *
 * <p>It also steers around other robots, anywhere on the path, and waits if one is parked on the end.
 *
 * <p>Mark a stretch in the BLine editor with two event triggers named "Chase On" and "Chase Off". A
 * path without them is followed like any other.
 *
 * <p>BLine can't change a path while following it, so each bend is a new BLine path that starts from
 * the robot's position and speed at that moment: to the piece, back onto the original line a little
 * further along, then the rest of the original.
 *
 * <p>The idea is from Mercurial by Team 1089 (chiefdelphi.com/t/527484). None of its code is here.
 */
public class ChasePiece extends Command {
  /** A marked stretch: distances along the path, and how far from it a piece may be. */
  public record Stretch(double from, double to, double reach) {}

  /** What to do at each event trigger that has to happen even if a detour cuts out its spot. */
  private static final Map<String, Runnable> events = new HashMap<>();

  /**
   * Like BLine's registerEventTrigger, for things an auto can't do without, such as raising the arm. It
   * happens once the robot is that far along, on the path or beside it.
   */
  public static void registerEvent(String name, Runnable action) {
    events.put(name, action);
    FollowPathV2.registerEventTrigger(name, () -> {}); // so BLine doesn't do it too, or warn
  }

  private enum Step {
    ON_PATH,
    CHASING,
    AVOIDING,
    WAITING
  }

  /** How far ahead on the path another robot matters. */
  private static final double LOOK_AHEAD_METERS = 4;
  private static final double CHECK_SECONDS = 0.1;
  /** On a detour, slow enough to change direction within this distance, or it swings wide. */
  private static final double CORNER_METERS = 0.35;

  private Path original;
  private final Supplier<Pose2d> robot;
  private final PieceFinder camera;
  private final Function<Path, FollowPathV2> firstFollower;
  private final Function<Path, FollowPathV2> nextFollower;
  private final double grabDistance;
  private final int maxPieces;
  private final BooleanSupplier intakeReady;
  private final RobotAvoider avoider;

  private final String name;
  private final StructArrayPublisher<Pose2d> plannedPath;
  private final StructArrayPublisher<Pose2d> marked;
  private final StructArrayPublisher<Pose3d> pieceSeen;

  // The original path: its corners, and how far along it each one is.
  private List<Translation2d> corners;
  private double[] along;
  private List<Stretch> stretches;

  private Step step = Step.ON_PATH;
  private Path path;
  private FollowPathV2 follower;
  /** How far along the original path its events have been done. */
  private double eventsDone;
  /** How far along the original path the robot is. Never goes backwards. */
  private double progress;
  private Translation2d piece;
  private Translation2d plannedFor;
  /** The marked stretch it left the path from, and when. */
  private Stretch leftFrom;
  private double leftAt;
  private int sightings;
  private int reached;
  private double lastSeen;
  private double lastReached;
  private double lastCheck;
  private double topSpeed = 1.5;
  /** How far it can drive before it has to stop for a robot on the end of the path. */
  private double room = Double.POSITIVE_INFINITY;
  private List<Translation2d> planned = List.of();

  /**
   * @param name where it shows in AdvantageScope, under /Chase
   * @param original already the right way round: the followers must not flip it
   * @param firstFollower builds the follower for the original path
   * @param nextFollower builds one that must NOT reset odometry, because it starts mid-drive
   * @param grabDistance robot centre to piece centre when the intake has it, in metres
   * @param maxPieces how many to go for in one run
   * @param intakeReady whether the intake is down yet; it waits short of the piece until then
   * @param avoider finds the way around other robots
   */
  public ChasePiece(
      String name,
      Subsystem drivetrain,
      Path original,
      Supplier<Pose2d> robot,
      PieceFinder camera,
      Function<Path, FollowPathV2> firstFollower,
      Function<Path, FollowPathV2> nextFollower,
      double grabDistance,
      int maxPieces,
      BooleanSupplier intakeReady,
      RobotAvoider avoider) {
    this.name = name;
    this.original = original;
    this.robot = robot;
    this.camera = camera;
    this.firstFollower = firstFollower;
    this.nextFollower = nextFollower;
    this.grabDistance = grabDistance;
    this.maxPieces = maxPieces;
    this.intakeReady = intakeReady;
    this.avoider = avoider;
    NetworkTableInstance nt = NetworkTableInstance.getDefault();
    plannedPath = nt.getStructArrayTopic("/Chase/" + name + "/PlannedPath", Pose2d.struct).publish();
    marked = nt.getStructArrayTopic("/Chase/" + name + "/MarkedStretch", Pose2d.struct).publish();
    pieceSeen = nt.getStructArrayTopic("/Chase/" + name + "/PieceSeen", Pose3d.struct).publish();
    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {
    piece = null;
    sightings = 0;
    reached = 0;
    progress = 0;
    eventsDone = -1;
    room = Double.POSITIVE_INFINITY;
    topSpeed =
        original.getPathConstraints().getMaxVelocityMetersPerSec().map(v -> v.get(0).value()).orElse(1.5);
    lastReached = Double.NEGATIVE_INFINITY;
    lastCheck = Double.NEGATIVE_INFINITY;
    path = original;
    follower = firstFollower.apply(path);
    follower.initialize();
    // After that, because the first path of an auto sets the position.
    if (robot.get().getTranslation().getDistance(original.getTranslations().get(0)) > 0.3) {
      original = withDriveToStart(original, robot.get().getTranslation());
      path = original;
      follower = nextFollower.apply(path);
      follower.initialize();
    }
    corners = original.getTranslations();
    along = distances(corners);
    stretches = stretches(original);
    for (PathElement element : original.getPathElements()) {
      if (element instanceof EventTrigger e && isChaseMark(e)) {
        FollowPathV2.registerEventTrigger(e.libKey(), () -> {}); // or BLine warns it is unknown
      }
    }
    camera.setLooking(!stretches.isEmpty());
    setStep(Step.ON_PATH);
    marked.set(
        stretches.isEmpty()
            ? new Pose2d[0]
            : toPoses(line(corners, along, stretches.get(0).from(), stretches.get(0).to())));
  }

  @Override
  public void execute() {
    Pose2d here = robot.get();
    avoider.update(here, topSpeed);
    if (step != Step.CHASING) {
      progress = nearest(here.getTranslation(), progress, progress + 1.0);
      Stretch stretch = step == Step.ON_PATH ? currentStretch() : null;
      if (stretch != null && reached < maxPieces && look(here, stretch)) {
        leftFrom = stretch;
        leftAt = Timer.getMonotonicTimestamp();
        chase(here);
        setStep(Step.CHASING);
      } else {
        avoid(here);
      }
    } else {
      look(here, null);
      if (targetsLeft() < countTargets(path)) {
        reached++; // It has handed off from the piece to the way back.
        lastReached = Timer.getMonotonicTimestamp();
        backOnPath();
      } else if (Timer.getMonotonicTimestamp() - lastSeen > LOST_SECONDS
              && piece.getDistance(here.getTranslation()) > LOCK_DISTANCE_METERS
          || Timer.getMonotonicTimestamp() - leftAt > GIVE_UP_SECONDS
          || !isNear(piece, leftFrom, 0.3)
          || isAvoiding() && !avoider.isClearNow(here.getTranslation(), piece)) {
        // Someone else took it, it rolled away, or another robot is in front of it.
        reached += Timer.getMonotonicTimestamp() - leftAt > GIVE_UP_SECONDS ? 1 : 0;
        follow(rest(rejoinAt(piece)));
        backOnPath();
      } else if (piece.getDistance(plannedFor) > REPLAN_DISTANCE_METERS) {
        chase(here);
      }
    }
    for (String event : eventsBetween(eventsDone, progress)) {
      if (events.containsKey(event)) {
        events.get(event).run();
      }
    }
    eventsDone = progress;
    if (step == Step.WAITING) {
      follower.end(true); // stands still
    } else {
      follower.execute();
    }
    draw(here);
  }

  /** The same path with the way to its start in front, so that is checked for robots too. */
  private static Path withDriveToStart(Path path, Translation2d from) {
    List<PathElement> elements = new ArrayList<>();
    elements.add(new TranslationTarget(from, Optional.of(0.3)));
    elements.addAll(path.getPathElements());
    // Speed limits are numbered by place, and every place is now one later.
    Path.PathConstraints limits = path.getPathConstraints();
    limits.getMaxVelocityMetersPerSec().ifPresent(v -> limits.setMaxVelocityMetersPerSec(later(v)));
    limits.getMaxAccelerationMetersPerSec2().ifPresent(v -> limits.setMaxAccelerationMetersPerSec2(later(v)));
    limits.getMinVelocityMetersPerSec().ifPresent(v -> limits.setMinVelocityMetersPerSec(later(v)));
    return new Path(elements, limits);
  }

  private static Path.RangedConstraint[] later(List<Path.RangedConstraint> limits) {
    return limits.stream()
        .map(
            l ->
                new Path.RangedConstraint(
                    l.value(), l.startOrdinal() == 0 ? 0 : l.startOrdinal() + 1, l.endOrdinal() + 1))
        .toArray(Path.RangedConstraint[]::new);
  }

  /** True while it stands still because another robot is in the way. */
  public boolean isWaiting() {
    return step == Step.WAITING;
  }

  private boolean isAvoiding() {
    return avoider.isOn();
  }

  /** Bends the path around any robot on it, or straightens it again once the way is clear. */
  private void avoid(Pose2d here) {
    double now = Timer.getMonotonicTimestamp();
    if (now - lastCheck < CHECK_SECONDS) {
      return;
    }
    lastCheck = now;
    room = Double.POSITIVE_INFINITY;
    Translation2d from = here.getTranslation();
    double end = along[along.length - 1];
    if (!isAvoiding()) {
      if (step != Step.ON_PATH) {
        follow(rest(Math.min(progress + REJOIN_METERS, end)));
        setStep(Step.ON_PATH);
      }
      return;
    }

    // Where the original path is blocked first, and where it is clear again after that.
    double horizon = Math.min(end, progress + LOOK_AHEAD_METERS);
    double blocked = Double.NaN;
    double clear = Double.NaN;
    for (double at = progress; at <= end; at += 0.05) {
      boolean free = isFree(at);
      if (Double.isNaN(blocked)) {
        if (at > horizon) {
          break;
        }
        if (!free) {
          blocked = at;
        }
      } else if (free) {
        clear = Double.isNaN(clear) ? at : clear;
        if (at - clear > 0.4) {
          break;
        }
      } else {
        clear = Double.NaN;
      }
    }

    if (Double.isNaN(blocked)) {
      double rejoin = Math.min(progress + REJOIN_METERS, end);
      if (step == Step.WAITING
          || step == Step.AVOIDING && avoider.isClear(from, pointAt(corners, along, rejoin), 0)) {
        follow(rest(rejoin), 2);
        setStep(Step.ON_PATH);
      } else if (step == Step.AVOIDING && !isPlannedClear(from)) {
        detour(from, rejoin);
      }
      return;
    }
    if (step == Step.AVOIDING && isPlannedClear(from)) {
      return; // Already going around it.
    }
    if (Double.isNaN(clear)) {
      if (!isFree(end)) {
        // It is on the very end. Drive up to it, then wait for it to go.
        room = blocked - progress - 0.15;
        if (room < 0.15) {
          setStep(Step.WAITING);
        }
        return;
      }
      clear = end;
    }
    detour(from, clear);
  }

  /** Whether it can be at a distance along the original path by the time it gets there. */
  private boolean isFree(double at) {
    Translation2d p = pointAt(corners, along, at);
    // It stops at the end, so a robot there has to be gone, not just look like it is leaving.
    boolean stopsHere = at > along[along.length - 1] - 0.3;
    return avoider.isClear(p, at - progress) && (!stopsHere || avoider.isEmptyNow(p));
  }

  private void detour(Translation2d from, double rejoin) {
    List<Translation2d> around = avoider.route(from, pointAt(corners, along, rejoin));
    if (around == null) {
      setStep(Step.WAITING); // No way through right now.
      return;
    }
    List<PathElement> elements = new ArrayList<>();
    elements.add(new TranslationTarget(from));
    for (Translation2d corner : around.subList(0, around.size() - 1)) {
      elements.add(new TranslationTarget(corner, Optional.of(0.25)));
    }
    // Events on the part it cuts out, such as raising the arm, still have to happen.
    for (String event : eventsBetween(progress, rejoin)) {
      if (!events.containsKey(event)) {
        elements.add(new EventTrigger(0.05, event));
      }
    }
    int corners = elements.size() + 2; // and the place it rejoins, and the next one
    elements.addAll(rest(rejoin));
    follow(elements, corners);
    setStep(Step.AVOIDING);
  }

  /** Whether the line it is driving now still misses every robot, as far as it matters. */
  private boolean isPlannedClear(Translation2d from) {
    List<Translation2d> all = path.getTranslations();
    double far = 0;
    Translation2d last = from;
    for (Translation2d next : all.subList(all.size() - targetsLeft(), all.size())) {
      if (!avoider.isClear(last, next, far)) {
        return false;
      }
      far += last.getDistance(next);
      if (far > LOOK_AHEAD_METERS) {
        break;
      }
      last = next;
    }
    return true;
  }

  private List<String> eventsBetween(double from, double to) {
    List<String> found = new ArrayList<>();
    int corner = -1;
    for (PathElement element : original.getPathElements()) {
      if (isTarget(element)) {
        corner++;
      } else if (element instanceof EventTrigger e && !isChaseMark(e) && corner >= 0) {
        double next = along[Math.min(corner + 1, along.length - 1)];
        double at = along[corner] + e.t_ratio() * (next - along[corner]);
        if (at > from && at <= to) {
          found.add(e.libKey());
        }
      }
    }
    return found;
  }

  private void backOnPath() {
    progress = Math.min(rejoinAt(piece), along[along.length - 1]);
    piece = null;
    sightings = 0;
    setStep(Step.ON_PATH);
  }

  @Override
  public boolean isFinished() {
    return (step == Step.ON_PATH || step == Step.AVOIDING) && follower.isFinished();
  }

  @Override
  public void end(boolean interrupted) {
    follower.end(interrupted);
    camera.setLooking(false);
    planned = List.of();
    plannedPath.set(new Pose2d[0]);
    pieceSeen.set(new Pose3d[0]);
    marked.set(new Pose2d[0]);
  }

  /** True while the intake should run: driving to a piece, and for half a second after. */
  public boolean isIntaking() {
    return step == Step.CHASING || Timer.getMonotonicTimestamp() - lastReached < 0.5;
  }

  /**
   * What the followers after the first should really drive at. BLine starts braking late, which matters
   * when a detour ends close to the end of a path, and see {@link #getSpeedScale}.
   */
  public ChassisVelocities limit(ChassisVelocities speeds) {
    double top = speedToStopIn(follower.getRemainingPathDistanceMeters()) + 0.1;
    return limitFirst(slowTo(speeds, top)).times(getSpeedScale());
  }

  /** The same for the first follower, which only has to stop for a robot parked on the end of the path. */
  public ChassisVelocities limitFirst(ChassisVelocities speeds) {
    return slowTo(speeds, speedToStopIn(Math.max(0, room)));
  }

  private double speedToStopIn(double metres) {
    double braking =
        original.getPathConstraints().getMaxAccelerationMetersPerSec2().map(v -> v.get(0).value()).orElse(3.0);
    return Math.sqrt(2 * 0.7 * braking * metres);
  }

  private static ChassisVelocities slowTo(ChassisVelocities speeds, double top) {
    double speed = Math.hypot(speeds.vx, speeds.vy);
    return speed > top
        ? new ChassisVelocities(speeds.vx * top / speed, speeds.vy * top / speed, speeds.omega)
        : speeds;
  }

  /**
   * What to multiply the followers' speeds by, from 0 to 1. It eases off short of the piece while the
   * intake is still coming down, or the bumper would knock the piece away.
   */
  private double getSpeedScale() {
    if (step != Step.CHASING || intakeReady.getAsBoolean()) {
      return 1;
    }
    double room = piece.getDistance(robot.get().getTranslation()) - grabDistance - 0.3;
    return Math.clamp(room / 0.8, 0, 1);
  }

  /** The line it means to drive from here, for drawing. */
  public List<Translation2d> getPlanned() {
    return planned;
  }

  // ---- Seeing ----

  /** Updates {@link #piece}. True once it is sure there is one. A null stretch means keep chasing. */
  private boolean look(Pose2d here, Stretch stretch) {
    Translation2d from = here.getTranslation();
    // Close up, the piece fills the picture and the intake covers it. Trust the last look.
    if (stretch == null && piece.getDistance(from) < LOCK_DISTANCE_METERS) {
      return true;
    }
    Translation2d best =
        camera.find(here).stream()
            .filter(ChasePiece::isSafe)
            .filter(
                p ->
                    stretch == null
                        ? p.getDistance(piece) < LOCK_DISTANCE_METERS // stay with the same one
                        : isNear(p, stretch, 0))
            .min(
                Comparator.comparingDouble(
                    p -> p.getDistance(piece == null ? from : piece)))
            .orElse(null);
    if (best == null) {
      if (stretch != null) {
        sightings = 0; // One odd picture shouldn't send the robot off.
        piece = null;
      }
      return false;
    }
    lastSeen = Timer.getMonotonicTimestamp();
    if (stretch != null && piece != null && best.getDistance(piece) > 0.5) {
      piece = null; // a different one: start counting again
      sightings = 0;
    }
    piece = piece == null ? best : piece.interpolate(best, 0.2);
    return ++sightings >= SIGHTINGS_NEEDED;
  }

  private static boolean isSafe(Translation2d p) {
    return p.getX() > SAFE_MIN.getX()
        && p.getX() < SAFE_MAX.getX()
        && p.getY() > SAFE_MIN.getY()
        && p.getY() < SAFE_MAX.getY();
  }

  private Stretch currentStretch() {
    for (Stretch s : stretches) {
      if (progress >= s.from() && progress <= s.to()) {
        return s;
      }
    }
    return null;
  }

  /**
   * Beside the marked stretch, and not already behind the robot.
   *
   * @param extra metres further than the stretch's reach that still count
   */
  private boolean isNear(Translation2d p, Stretch stretch, double extra) {
    double at = nearest(p, progress, stretch.to());
    return pointAt(corners, along, at).getDistance(p) <= stretch.reach() + extra;
  }

  // ---- Planning ----

  /** Straight at the piece, facing it, then back to the path. */
  private void chase(Pose2d here) {
    Rotation2d facing = piece.minus(here.getTranslation()).getAngle().orElse(here.getRotation());
    List<PathElement> elements = new ArrayList<>();
    elements.add(
        new Waypoint(piece.minus(new Translation2d(grabDistance, facing)), 0.1, facing));
    elements.addAll(rest(rejoinAt(piece)));
    follow(elements);
    plannedFor = piece;
  }

  private double rejoinAt(Translation2d piece) {
    // On the stretch it left. Another part of the path may pass closer, and it would skip what is between.
    return nearest(piece, progress, leftFrom.to()) + REJOIN_METERS;
  }

  /** The original path from a distance along it to its end. */
  private List<PathElement> rest(double from) {
    double end = along[along.length - 1];
    List<PathElement> left = new ArrayList<>();
    // Always starts with a place: BLine rejects a path that begins with a turn or an event.
    left.add(new TranslationTarget(pointAt(corners, along, Math.min(from, end)), Optional.of(0.3)));
    int corner = -1;
    List<PathElement> all = original.getPathElements();
    for (PathElement element : all) {
      if (isTarget(element)) {
        corner++;
        if (along[corner] > from + 0.05 || corner == along.length - 1) {
          left.add(element.copy());
        }
        continue;
      }
      if (corner < 0 || corner + 1 >= along.length) {
        continue;
      }
      // Turns and events sit part way along a side. If that side is cut short, move them to match.
      double start = along[corner];
      double stop = along[corner + 1];
      double newStart = Math.max(start, from);
      if (stop - newStart < 0.05) {
        continue;
      }
      if (element instanceof RotationTarget r) {
        double at = start + r.t_ratio() * (stop - start);
        if (at > newStart) {
          left.add(
              new RotationTarget(
                  r.rotation(), (at - newStart) / (stop - newStart), r.profiledRotation()));
        }
      } else if (element instanceof EventTrigger e && !isChaseMark(e)) {
        double at = start + e.t_ratio() * (stop - start);
        if (at > newStart) {
          left.add(new EventTrigger((at - newStart) / (stop - newStart), e.libKey()));
        }
      }
    }
    return left;
  }

  private void follow(List<PathElement> elements) {
    follow(elements, 0);
  }

  /** @param careful how many of the first places to drive to slowly enough to turn at */
  private void follow(List<PathElement> elements, int careful) {
    Path.PathConstraints old = original.getPathConstraints();
    Path.PathConstraints limits =
        new Path.PathConstraints()
            .setEndTranslationToleranceMeters(original.getEndTranslationToleranceMeters())
            .setEndRotationToleranceDeg(original.getEndRotationToleranceDeg());
    // The original's limits are per waypoint and the waypoints have changed, so use its first.
    old.getMaxVelocityMetersPerSec()
        .ifPresent(
            v -> {
              double top = v.get(0).value();
              if (careful == 0) {
                limits.setMaxVelocityMetersPerSec(top);
                return;
              }
              double braking =
                  old.getMaxAccelerationMetersPerSec2().map(a -> a.get(0).value()).orElse(3.0);
              double cornering = Math.min(top, Math.sqrt(2 * braking * CORNER_METERS));
              limits.setMaxVelocityMetersPerSec(
                  new Path.RangedConstraint(cornering, 0, careful - 1),
                  new Path.RangedConstraint(top, careful, careful + 50));
            });
    old.getMaxAccelerationMetersPerSec2()
        .ifPresent(v -> limits.setMaxAccelerationMetersPerSec2(v.get(0).value()));
    old.getMaxVelocityDegPerSec().ifPresent(v -> limits.setMaxVelocityDegPerSec(v.get(0).value()));
    old.getMinVelocityDegPerSec().ifPresent(v -> limits.setMinVelocityDegPerSec(v.get(0).value()));
    old.getMaxAccelerationDegPerSec2()
        .ifPresent(v -> limits.setMaxAccelerationDegPerSec2(v.get(0).value()));

    Path next = new Path(elements, limits);
    if (!next.isValid()) { // BLine would call it finished at once and end the auto early.
      DriverStationErrors.reportError("Chase: made a path BLine can't follow. Keeping the old one.", false);
      return;
    }
    path = next;
    // The old follower isn't ended, because that would brake. The new one takes over this loop.
    follower = nextFollower.apply(path);
    follower.initialize();
  }

  /** How many places the follower still has to drive to. */
  private int targetsLeft() {
    // BLine counts a waypoint as two steps, a place and a turn. The place comes first only at the start.
    int current = follower.getCurrentTranslationElementIndex();
    int step = 0;
    int left = 0;
    for (PathElement element : path.getPathElements()) {
      boolean waypoint = element instanceof Waypoint;
      int place = waypoint && step > 0 ? step + 1 : step;
      if (isTarget(element) && place >= current) {
        left++;
      }
      step += waypoint ? 2 : 1;
    }
    return left;
  }

  private static int countTargets(Path path) {
    return path.getTranslations().size();
  }

  private static boolean isTarget(PathElement element) {
    return element instanceof TranslationTarget || element instanceof Waypoint;
  }

  // ---- Measuring along a path ----

  private static boolean isChaseMark(EventTrigger e) {
    return e.libKey().startsWith(CHASE_ON) || e.libKey().equals(CHASE_OFF);
  }

  /** Where "Chase On" and "Chase Off" are on a path. */
  public static List<Stretch> stretches(Path path) {
    double[] along = distances(path.getTranslations());
    List<Stretch> found = new ArrayList<>();
    double from = Double.NaN;
    double reach = 0;
    int corner = -1;
    for (PathElement element : path.getPathElements()) {
      if (isTarget(element)) {
        corner++;
      } else if (element instanceof EventTrigger e && isChaseMark(e) && corner >= 0) {
        double next = along[Math.min(corner + 1, along.length - 1)];
        double at = along[corner] + e.t_ratio() * (next - along[corner]);
        if (e.libKey().startsWith(CHASE_ON)) {
          from = at;
          reach = reach(e.libKey().substring(CHASE_ON.length()).trim());
        } else if (!Double.isNaN(from)) {
          found.add(new Stretch(from, at, reach));
          from = Double.NaN;
        }
      }
    }
    if (!Double.isNaN(from)) { // No "Chase Off": all the way to the end.
      found.add(new Stretch(from, along[along.length - 1], reach));
    }
    return found;
  }

  private static double reach(String feet) {
    try {
      return UnitConversions.feetToMeters(feet.isEmpty() ? DEFAULT_REACH_FEET : Double.parseDouble(feet));
    } catch (NumberFormatException e) {
      return UnitConversions.feetToMeters(DEFAULT_REACH_FEET);
    }
  }

  /** The part of a path between two distances along it. */
  public static List<Translation2d> line(Path path, double from, double to) {
    List<Translation2d> corners = path.getTranslations();
    return line(corners, distances(corners), from, to);
  }

  private static List<Translation2d> line(
      List<Translation2d> corners, double[] along, double from, double to) {
    List<Translation2d> points = new ArrayList<>();
    points.add(pointAt(corners, along, from));
    for (int i = 0; i < along.length; i++) {
      if (along[i] > from && along[i] < to) {
        points.add(corners.get(i));
      }
    }
    points.add(pointAt(corners, along, to));
    return points;
  }

  private static double[] distances(List<Translation2d> corners) {
    double[] along = new double[corners.size()];
    for (int i = 1; i < along.length; i++) {
      along[i] = along[i - 1] + corners.get(i).getDistance(corners.get(i - 1));
    }
    return along;
  }

  private static Translation2d pointAt(List<Translation2d> corners, double[] along, double at) {
    for (int i = 1; i < along.length; i++) {
      if (at <= along[i] && along[i] > along[i - 1]) {
        double t = Math.clamp((at - along[i - 1]) / (along[i] - along[i - 1]), 0, 1);
        return corners.get(i - 1).interpolate(corners.get(i), t);
      }
    }
    return corners.get(corners.size() - 1);
  }

  /** The distance along the original path, between two limits, that is closest to a point. */
  private double nearest(Translation2d p, double from, double to) {
    to = Math.max(from, Math.min(to, along[along.length - 1]));
    double best = from;
    double bestDistance = Double.POSITIVE_INFINITY;
    int steps = (int) Math.ceil((to - from) / 0.02);
    for (int i = 0; i <= steps; i++) {
      double at = steps == 0 ? from : from + (to - from) * i / steps;
      double distance = pointAt(corners, along, at).getDistance(p);
      if (distance < bestDistance) {
        bestDistance = distance;
        best = at;
      }
    }
    return best;
  }

  // ---- Drawing ----

  private void draw(Pose2d here) {
    List<Translation2d> all = path.getTranslations();
    List<Translation2d> line = new ArrayList<>();
    line.add(here.getTranslation());
    line.addAll(all.subList(all.size() - targetsLeft(), all.size()));
    planned = List.copyOf(line);
    plannedPath.set(toPoses(line));
    pieceSeen.set(
        step == Step.CHASING
            ? new Pose3d[] {new Pose3d(piece.getX(), piece.getY(), 0.2, Rotation3d.ZERO)}
            : new Pose3d[0]);
  }

  private void setStep(Step step) {
    this.step = step;
    Telemetry.log("Chase/" + name, step.toString());
  }

  private static Pose2d[] toPoses(List<Translation2d> points) {
    return points.stream().map(p -> new Pose2d(p, Rotation2d.ZERO)).toArray(Pose2d[]::new);
  }
}
