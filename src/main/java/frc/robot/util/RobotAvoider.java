package frc.robot.util;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.PriorityQueue;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.system.Timer;

/**
 * Remembers where other robots are and where they are heading, and finds a way around them.
 *
 * <p>It knows nothing about cameras or the simulator: a {@link View} tells it what is in sight. Other
 * robots are treated as circles, because a camera can't tell which way one is turned.
 *
 * <p>It plans with time: for a place this robot reaches in 2 seconds, what matters is where the others
 * will be in 2 seconds, not where they are now or everywhere they pass on the way.
 */
public final class RobotAvoider {
  /** What is around. A real camera could fill this in. */
  public interface View {
    /** False switches avoiding off. */
    boolean isOn();

    /** Field positions of the other robots in sight right now. */
    List<Translation2d> robots(Pose2d here);

    /** Fixed things to stay clear of, each as {min x, min y, max x, max y}. */
    List<double[]> boxes();
  }

  /** Another robot, bumpers and corners included. */
  private static final double OTHER_RADIUS = 0.62;
  private static final double SPARE = 0.08;
  /** Closer than this to another robot's middle is a crash, whichever way both are turned. */
  private static final double CRASH_DISTANCE = 0.9;
  /** Nobody keeps going straight for longer than this, so don't guess further ahead. */
  private static final double MAX_GUESS_SECONDS = 3;
  /** Neither robot will be exactly on time, so stay clear of where the other is this much earlier or later. */
  private static final double TIMING_SECONDS = 0.35;
  private static final double MOVING_SPEED = 0.35;
  /** Speed is worked out over this long, so a shaky camera doesn't look like a moving robot. */
  private static final double SPEED_SECONDS = 0.3;
  private static final double FORGET_SECONDS = 1.5;

  // The part of the mill carpet the robot's middle may be on.
  private static final double MIN_X = 0.5;
  private static final double MIN_Y = 0.5;
  private static final double MAX_X = UnitConversions.feetToMeters(27.5) - 0.5;
  private static final double MAX_Y = UnitConversions.feetToMeters(15) - 0.5;
  private static final double CELL = 0.15;
  private static final int COLUMNS = (int) Math.ceil((MAX_X - MIN_X) / CELL) + 1;
  private static final int ROWS = (int) Math.ceil((MAX_Y - MIN_Y) / CELL) + 1;
  /** A cell too close to something costs this many times more, so it is only used to get out. */
  private static final double TIGHT_COST = 40;
  /** And this many times more again right up against another robot, so that getting out means straight away from it. */
  private static final double CLOSEST_COST = 25;
  /** Going around on the left costs a little more, so two robots meeting both keep right. */
  private static final double LEFT_COST = 1.12;

  private static final class Track {
    Translation2d at;
    Translation2d velocity = Translation2d.ZERO;
    double seen;
    /** Where and when its speed was last worked out from. */
    Translation2d anchor;
    double anchored;
    boolean isNew = true;

    Track(Translation2d at, double seen) {
      this.at = at;
      this.seen = seen;
      anchor = at;
      anchored = seen;
    }

    boolean isMoving() {
      return velocity.getNorm() > MOVING_SPEED;
    }

    /** Where it will be if it keeps going, but not through a wall. */
    private Translation2d after(double seconds) {
      Translation2d p = at.plus(velocity.times(seconds));
      return new Translation2d(
          Math.clamp(p.getX(), Math.min(MIN_X, at.getX()), Math.max(MAX_X, at.getX())),
          Math.clamp(p.getY(), Math.min(MIN_Y, at.getY()), Math.max(MAX_Y, at.getY())));
    }

    /** How close it will come to a place around some time from now. */
    double distanceTo(Translation2d p, double seconds) {
      if (!isMoving()) {
        return at.getDistance(p);
      }
      // It may slow down or stop, so it could still be well short of where it is heading.
      double early = Math.clamp(0.6 * seconds - TIMING_SECONDS, 0, MAX_GUESS_SECONDS);
      double late = Math.clamp(seconds + TIMING_SECONDS, 0, MAX_GUESS_SECONDS);
      return distanceToLine(p, after(early), after(late));
    }
  }

  private final View view;
  private final double keepAway;
  private final double ownRadius;
  private final List<Track> tracks = new ArrayList<>();
  private double speed = 1;

  /** @param ownRadius from this robot's middle to its bumper corner, in metres */
  public RobotAvoider(View view, double ownRadius) {
    this.view = view;
    this.ownRadius = ownRadius;
    keepAway = ownRadius + OTHER_RADIUS + SPARE;
  }

  public boolean isOn() {
    return view.isOn();
  }

  /**
   * Call every loop.
   *
   * @param speed how fast the robot drives when nothing is in the way, in metres per second
   */
  public void update(Pose2d here, double speed) {
    this.speed = speed;
    double now = Timer.getMonotonicTimestamp();
    for (Translation2d robot : view.robots(here)) {
      Track match = null;
      for (Track t : tracks) {
        double distance = t.at.getDistance(robot);
        if (distance < 0.6 && (match == null || distance < match.at.getDistance(robot))) {
          match = t;
        }
      }
      if (match == null) {
        tracks.add(new Track(robot, now));
      } else {
        match.at = robot;
        match.seen = now;
        double dt = now - match.anchored;
        if (dt >= SPEED_SECONDS) {
          // Half old, half new: a camera is shaky, and the guess ahead makes that 10 times bigger. But
          // believe it at once when a robot slows down, or this one would drive into the space it isn't leaving.
          Translation2d latest = robot.minus(match.anchor).div(dt);
          match.velocity =
              match.isNew || latest.getNorm() < match.velocity.getNorm()
                  ? latest
                  : match.velocity.interpolate(latest, 0.5);
          match.isNew = false;
          match.anchor = robot;
          match.anchored = now;
        }
      }
    }
    tracks.removeIf(t -> now - t.seen > FORGET_SECONDS);
  }

  /**
   * Whether the robot's middle can be here without coming near another robot.
   *
   * @param drive how far it has to drive to get here, in metres
   */
  public boolean isClear(Translation2d p, double drive) {
    return tracks.stream().allMatch(t -> t.distanceTo(p, drive / speed) >= keepAway);
  }

  /** Whether nobody is near a place now, wherever they are going. For places to stop at. */
  public boolean isEmptyNow(Translation2d p) {
    return tracks.stream().allMatch(t -> t.at.getDistance(p) >= keepAway);
  }

  /**
   * Whether a straight drive comes near another robot. Being near one already doesn't count.
   *
   * @param drive how far it has to drive to get to the start of the line, in metres
   */
  public boolean isClear(Translation2d from, Translation2d to, double drive) {
    double length = from.getDistance(to);
    int steps = Math.max(1, (int) Math.ceil(length / 0.1));
    for (Track t : tracks) {
      // A little closer than it plans for, or every shake of the camera would mean a new plan.
      double enough = Math.min(keepAway - 0.12, t.distanceTo(from, drive / speed) - 0.05);
      for (int i = 0; i <= steps; i++) {
        double along = (double) i / steps;
        if (t.distanceTo(from.interpolate(to, along), (drive + length * along) / speed) < enough) {
          return false;
        }
      }
    }
    return true;
  }

  /** Whether a straight drive comes near where the robots are now, wherever they are going. */
  public boolean isClearNow(Translation2d from, Translation2d to) {
    for (Track t : tracks) {
      double start = t.at.getDistance(from);
      if (distanceToLine(t.at, from, to) < Math.min(keepAway - 0.02, start - 0.02)) {
        return false;
      }
    }
    return true;
  }

  private static double distanceToLine(Translation2d p, Translation2d a, Translation2d b) {
    Translation2d ab = b.minus(a);
    double length = ab.getSquaredNorm();
    double t =
        length < 1e-9 ? 0 : Math.max(0, Math.min(1, p.minus(a).dot(ab) / length));
    return p.getDistance(a.plus(ab.times(t)));
  }

  /**
   * The corners to drive to get from one place to another around everything, the end included and the
   * start left out. Null if there is no way through.
   */
  public List<Translation2d> route(Translation2d from, Translation2d to) {
    Translation2d direct = to.minus(from);
    // What doesn't change with time: which side it is on, and fixed things.
    double[] fixed = new double[COLUMNS * ROWS];
    for (int c = 0; c < COLUMNS; c++) {
      for (int r = 0; r < ROWS; r++) {
        Translation2d p = center(c, r);
        double cost = direct.cross(p.minus(from)) > 0 ? LEFT_COST : 1;
        for (double[] box : view.boxes()) {
          double dx = Math.max(0, Math.max(box[0] - p.getX(), p.getX() - box[2]));
          double dy = Math.max(0, Math.max(box[1] - p.getY(), p.getY() - box[3]));
          double distance = Math.hypot(dx, dy);
          if (distance < 0.3) {
            cost = Double.POSITIVE_INFINITY;
          } else if (distance < ownRadius) {
            cost *= TIGHT_COST;
          }
        }
        fixed[c * ROWS + r] = cost;
      }
    }

    int start = cell(from);
    int goal = cell(to);
    if (price(fixed, center(goal / ROWS, goal % ROWS), from.getDistance(to)) == Double.POSITIVE_INFINITY) {
      return null;
    }
    double[] best = new double[fixed.length];
    double[] driven = new double[fixed.length]; // metres to get to each cell
    int[] cameFrom = new int[fixed.length];
    Arrays.fill(best, Double.POSITIVE_INFINITY);
    best[start] = 0;
    cameFrom[start] = start;
    PriorityQueue<double[]> open = new PriorityQueue<>((a, b) -> Double.compare(a[0], b[0]));
    open.add(new double[] {0, start});
    while (!open.isEmpty()) {
      int at = (int) open.poll()[1];
      if (at == goal) {
        break;
      }
      int c = at / ROWS;
      int r = at % ROWS;
      for (int dc = -1; dc <= 1; dc++) {
        for (int dr = -1; dr <= 1; dr++) {
          int nc = c + dc;
          int nr = r + dr;
          if ((dc == 0 && dr == 0) || nc < 0 || nr < 0 || nc >= COLUMNS || nr >= ROWS) {
            continue;
          }
          int next = nc * ROWS + nr;
          double step = Math.hypot(dc, dr) * CELL;
          double cost = best[at] + step * price(fixed, center(nc, nr), driven[at] + step);
          if (cost < best[next]) {
            best[next] = cost;
            driven[next] = driven[at] + step;
            cameFrom[next] = at;
            open.add(new double[] {cost + center(nc, nr).getDistance(to), next});
          }
        }
      }
    }
    if (best[goal] == Double.POSITIVE_INFINITY) {
      return null;
    }

    List<Translation2d> cells = new ArrayList<>();
    for (int at = goal; at != start; at = cameFrom[at]) {
      cells.add(0, center(at / ROWS, at % ROWS));
    }
    if (!cells.isEmpty()) {
      cells.remove(cells.size() - 1);
    }
    cells.add(to);
    // Keep only the corners that are needed: from each one, the farthest place in a clear line.
    List<Translation2d> corners = new ArrayList<>();
    Translation2d at = from;
    double drive = 0;
    int i = 0;
    while (i < cells.size()) {
      int far = i;
      for (int j = cells.size() - 1; j > i; j--) {
        if (isOpen(at, cells.get(j), drive, fixed)) {
          far = j;
          break;
        }
      }
      drive += at.getDistance(cells.get(far));
      at = cells.get(far);
      corners.add(at);
      i = far + 1;
    }
    return corners;
  }

  /** What a metre costs at a place this robot gets to after driving this far. */
  private double price(double[] fixed, Translation2d p, double drive) {
    double cost = fixed[cell(p)];
    for (Track t : tracks) {
      double distance = t.distanceTo(p, drive / speed);
      if (distance < CRASH_DISTANCE) {
        // Where a moving robot will be is a guess, so it is never a solid wall.
        cost = t.isMoving() ? cost * TIGHT_COST * TIGHT_COST : Double.POSITIVE_INFINITY;
      } else if (distance < keepAway) {
        double close = (keepAway - distance) / (keepAway - CRASH_DISTANCE);
        cost *= TIGHT_COST * (1 + (CLOSEST_COST - 1) * close * close);
      }
    }
    return cost;
  }

  /** A straight line that stays off crowded places, except the ones it starts in. */
  private boolean isOpen(Translation2d a, Translation2d b, double drive, double[] fixed) {
    double length = a.getDistance(b);
    int steps = (int) Math.ceil(length / (CELL / 2));
    double allowed = Math.max(LEFT_COST, price(fixed, a, drive));
    for (int i = 1; i <= steps; i++) {
      double along = (double) i / steps;
      double cost = price(fixed, a.interpolate(b, along), drive + length * along);
      if (cost > allowed + 1e-6) {
        return false;
      }
      allowed = Math.max(LEFT_COST, Math.min(allowed, cost));
    }
    return true;
  }

  private static int cell(Translation2d p) {
    int c = (int) Math.round((p.getX() - MIN_X) / CELL);
    int r = (int) Math.round((p.getY() - MIN_Y) / CELL);
    return Math.max(0, Math.min(COLUMNS - 1, c)) * ROWS + Math.max(0, Math.min(ROWS - 1, r));
  }

  private static Translation2d center(int c, int r) {
    return new Translation2d(MIN_X + c * CELL, MIN_Y + r * CELL);
  }
}
