package frc.robot.sim;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.PrintWriter;
import java.net.InetAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Queue;
import java.util.Random;
import java.util.TreeMap;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.stream.Stream;

import com.ctre.phoenix6.SignalLogger;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructSubscriber;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;

import frc.robot.Constants.DrivetrainConstants;
import frc.robot.Robot;

/**
 * Runs every auto in the chooser many times on the virtual robot, each time set down slightly wrong,
 * and reports how often it ends in the right place. How to run it: virtual-robot/README.md.
 *
 * <p>CTRE's simulated motors only run in real time, so this starts several copies of itself, each
 * with its own virtual robot, and hands out runs to whichever copy is free.
 *
 * <p>An auto's target is the end of the path file with the same name (punctuation and a leading
 * "BLine test:" don't matter). An auto that isn't one path needs a line in {@link #target}.
 */
public final class AutoTester {
  private static final double IN = 0.0254;
  private static final Path PATHS = Path.of("src/main/deploy/autos/paths");
  private static final Path OUT = Path.of("build/auto-tester");

  /** Longest one run may take. Well past any match's autonomous period. */
  private static final double GIVE_UP_SECONDS = 25;
  /** An auto is over once the robot has stood still this long. */
  private static final double STILL_SECONDS = 1.0;
  /** If the laptop freezes the robot code this long, the run is thrown out and repeated. */
  private static final double STALL_SECONDS = 0.25;
  private static final int TRIES = 4;
  /** A virtual robot that says nothing for this long is stuck. Covers every try of the longest run. */
  private static final int STUCK_SECONDS = (int) (TRIES * (GIVE_UP_SECONDS + 10));

  private record Job(String auto, int run, double x, double y, double deg) {}

  /**
   * Inches and degrees. miss: from the right spot on the field. own: the part the auto added itself,
   * measured from where the robot was really set down.
   */
  private record Result(
      Job job, double missX, double missY, double missDeg, double own, double ownDeg,
      double seconds, boolean wall, boolean timedOut, double turned, int stalls) {
    double miss() {
      return Math.hypot(missX, missY);
    }
  }

  public static void main(String[] args) throws Exception {
    Locale.setDefault(Locale.US);
    if (args.length > 0 && args[0].equals("--worker")) {
      try {
        work(Integer.parseInt(args[1]));
      } catch (Throwable e) {
        e.printStackTrace();
      }
      Runtime.getRuntime().halt(1); // The robot code's own threads would keep this alive forever.
    }
    int runs = 10;
    int workers = Math.max(1, Math.min(6, Runtime.getRuntime().availableProcessors() - 2));
    double startIn = 2;
    double startDeg = 2;
    double passIn = 3;
    double passDeg = 5;
    String only = "";
    for (int i = 0; i < args.length; i += 2) {
      if (i + 1 >= args.length) {
        throw new IllegalArgumentException(args[i] + " needs a value");
      }
      String value = args[i + 1];
      switch (args[i]) {
        case "--runs" -> runs = Integer.parseInt(value);
        case "--at-once" -> workers = Integer.parseInt(value);
        case "--start-in" -> startIn = Double.parseDouble(value);
        case "--start-deg" -> startDeg = Double.parseDouble(value);
        case "--pass-in" -> passIn = Double.parseDouble(value);
        case "--pass-deg" -> passDeg = Double.parseDouble(value);
        case "--only" -> only = value;
        default -> throw new IllegalArgumentException("unknown option " + args[i]);
      }
    }
    Files.createDirectories(OUT);

    List<Worker> pool = new ArrayList<>();
    List<Result> results = Collections.synchronizedList(new ArrayList<>());
    List<Job> failed = Collections.synchronizedList(new ArrayList<>());
    List<String> noTarget = new ArrayList<>();
    try {
      pool.add(new Worker(0));
      String[] options = pool.get(0).readLine().split("\\|");
      Queue<Job> jobs = new ConcurrentLinkedQueue<>();
      List<String> autos = new ArrayList<>();
      for (String auto : options) {
        if (auto.equals("Do Nothing") || !plain(auto).contains(plain(only))) {
          continue;
        }
        if (target(auto) == null) {
          noTarget.add(auto);
        } else {
          autos.add(auto);
        }
      }
      // The same random starts for every auto, and the same ones every time this is run.
      Random random = new Random(11);
      for (int run = 0; run < runs; run++) {
        boolean perfect = run == 0;
        double x = perfect ? 0 : (random.nextDouble() * 2 - 1) * startIn;
        double y = perfect ? 0 : (random.nextDouble() * 2 - 1) * startIn;
        double deg = perfect ? 0 : (random.nextDouble() * 2 - 1) * startDeg;
        for (String auto : autos) {
          jobs.add(new Job(auto, run, x, y, deg));
        }
      }
      int total = jobs.size();
      System.out.printf("%d autos, %d runs each, %d at a time%n", autos.size(), runs, workers);
      for (int i = 1; i < Math.min(workers, total); i++) {
        pool.add(new Worker(i));
      }
      List<Thread> threads = new ArrayList<>();
      for (Worker worker : pool) {
        Thread thread = new Thread(() -> {
          Job job = null;
          try {
            if (worker.number > 0) {
              worker.readLine();
            }
            while ((job = jobs.poll()) != null) {
              Result result = worker.run(job);
              results.add(result);
              System.out.printf("  %d/%d  %s: %.1f in off%n", results.size(), total, job.auto, result.miss());
            }
          } catch (IOException | RuntimeException e) {
            if (job != null) {
              failed.add(job);
            }
            System.out.println("  Virtual robot " + worker.number + " stopped: " + e.getMessage());
          }
        });
        thread.start();
        threads.add(thread);
      }
      for (Thread thread : threads) {
        thread.join();
      }
      failed.addAll(jobs);
    } finally {
      pool.forEach(Worker::close);
    }
    report(results, passIn, passDeg, startIn, startDeg);
    for (String auto : noTarget) {
      System.out.println("NOT TESTED: " + auto + " (no path file with that name; see AutoTester.target)");
    }
    if (!failed.isEmpty()) {
      System.out.println("NOT FINISHED: " + failed.size() + " runs. Look in " + OUT + "/robot-*.log");
    }
    System.out.println("Report: " + OUT.resolve("report.html").toAbsolutePath());
    if (results.isEmpty() || !failed.isEmpty()) {
      System.exit(1);
    }
  }

  // ---- Where each auto should end ----

  /** The move from an auto's start to where it should end, or null if unknown. */
  private static Transform2d target(String auto) throws IOException {
    if (auto.equals("Drive Forward 5s")) {
      return new Transform2d(
          DrivetrainConstants.AUTO_CREEP_SPEED_MPS * DrivetrainConstants.AUTO_DRIVE_SECONDS,
          0,
          Rotation2d.kZero);
    }
    try (Stream<Path> files = Files.list(PATHS)) {
      for (Path file : files.filter(f -> f.toString().endsWith(".json")).toList()) {
        String name = plain(file.getFileName().toString().replace(".json", ""));
        if (plain(auto).equals(name) || plain(auto.replace("BLine test:", "")).equals(name)) {
          JsonNode all = new ObjectMapper().readTree(file.toFile()).path("path_elements");
          return new Transform2d(pose(all.get(0)), pose(all.get(all.size() - 1)));
        }
      }
    }
    return null;
  }

  private static Pose2d pose(JsonNode waypoint) {
    JsonNode spot = waypoint.required("translation_target");
    return new Pose2d(
        spot.required("x_meters").asDouble(),
        spot.required("y_meters").asDouble(),
        new Rotation2d(waypoint.required("rotation_target").required("rotation_radians").asDouble()));
  }

  private static String plain(String name) {
    return name.toLowerCase(Locale.ROOT).replaceAll("[^a-z0-9]", "");
  }

  // ---- One virtual robot in its own process, seen from the main one ----

  private static final class Worker {
    final int number;
    private final Process process;
    private final Socket socket;
    private final BufferedReader in;
    private final PrintWriter out;

    Worker(int number) throws IOException {
      this.number = number;
      // Results come back over a local socket, because the robot code prints a lot to the console.
      try (ServerSocket door = new ServerSocket(0, 1, InetAddress.getLoopbackAddress())) {
        ProcessBuilder builder =
            new ProcessBuilder(
                Path.of(System.getProperty("java.home"), "bin", "java").toString(),
                "-Xmx512m",
                "-Djava.library.path=" + System.getProperty("java.library.path"),
                "-cp",
                System.getProperty("java.class.path"),
                AutoTester.class.getName(),
                "--worker",
                Integer.toString(door.getLocalPort()));
        builder.environment().put("VIRTUAL_ROBOT_TEST", "autos"); // run on real time, no pausing
        builder.redirectErrorStream(true);
        builder.redirectOutput(OUT.resolve("robot-" + number + ".log").toFile());
        process = builder.start();
        door.setSoTimeout(30_000);
        try {
          socket = door.accept();
        } catch (IOException e) {
          process.destroyForcibly();
          throw e;
        }
      }
      socket.setSoTimeout(STUCK_SECONDS * 1000);
      in = new BufferedReader(new InputStreamReader(socket.getInputStream()));
      out = new PrintWriter(socket.getOutputStream(), true);
    }

    String readLine() throws IOException {
      String line = in.readLine();
      if (line == null) {
        throw new IOException("it crashed");
      }
      return line;
    }

    Result run(Job job) throws IOException {
      out.printf("%s|%f|%f|%f%n", job.auto, job.x, job.y, job.deg);
      String[] v = readLine().split("\\|");
      return new Result(
          job, Double.parseDouble(v[0]), Double.parseDouble(v[1]), Double.parseDouble(v[2]),
          Double.parseDouble(v[3]), Double.parseDouble(v[4]), Double.parseDouble(v[5]),
          Boolean.parseBoolean(v[6]), Boolean.parseBoolean(v[7]), Double.parseDouble(v[8]),
          Integer.parseInt(v[9]));
    }

    void close() {
      process.destroyForcibly();
    }
  }

  // ---- The virtual robot's side ----

  private static final NetworkTableInstance nt = NetworkTableInstance.getDefault();

  private static volatile long lastLoop;
  private static volatile double longestLoop;

  /** The real robot code, plus a stopwatch on its loop. */
  private static final class TimedLoopRobot extends Robot {
    @Override
    public void simulationPeriodic() {
      super.simulationPeriodic();
      longestLoop = Math.max(longestLoop, seconds(lastLoop));
      lastLoop = System.nanoTime();
    }
  }

  private static void work(int port) throws Exception {
    Socket socket = new Socket(InetAddress.getLoopbackAddress(), port);
    BufferedReader in = new BufferedReader(new InputStreamReader(socket.getInputStream()));
    PrintWriter out = new PrintWriter(socket.getOutputStream(), true);
    HAL.initialize(500, 0);
    SignalLogger.setPath(Files.createDirectories(OUT.resolve("ctre-logs")).toString());
    DriverStation.silenceJoystickConnectionWarning(true);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.notifyNewData();
    Robot robot = new TimedLoopRobot();
    SignalLogger.stop();
    DataLogManager.stop();
    Thread loop = new Thread(robot::startCompetition, "robot");
    loop.setDaemon(true);
    loop.start();
    // If the robot code crashes, stop, so the main process hears about it.
    Thread watcher = new Thread(() -> {
      try {
        loop.join();
      } catch (InterruptedException e) {
        return;
      }
      Runtime.getRuntime().halt(1);
    });
    watcher.setDaemon(true);
    watcher.start();

    try (StructSubscriber<Pose2d> truePose =
        nt.getStructTopic("/VirtualRobot/TruePose", Pose2d.struct).subscribe(Pose2d.kZero)) {
      pause(3);
      Pose2d start = truePose.get();
      out.println(
          String.join("|", nt.getEntry("/SmartDashboard/Auto Chooser/options").getStringArray(new String[0])));
      String line;
      while ((line = in.readLine()) != null) {
        String[] job = line.split("\\|");
        int stalls = 0;
        String result;
        do {
          result = drive(truePose, start, job[0], Double.parseDouble(job[1]),
              Double.parseDouble(job[2]), Double.parseDouble(job[3]));
        } while (longestLoop > STALL_SECONDS && ++stalls < TRIES);
        out.println(result + "|" + stalls);
      }
    }
    Runtime.getRuntime().halt(0);
  }

  private static String drive(
      StructSubscriber<Pose2d> truePose, Pose2d start, String auto, double x, double y, double deg)
      throws Exception {
    nt.getEntry("/SmartDashboard/" + VirtualRobot.START_ERROR_KEY).setDoubleArray(new double[] {x, y, deg});
    nt.getEntry("/SmartDashboard/Auto Chooser/selected").setString(auto);
    long asked = System.nanoTime();
    String active;
    do {
      pause(0.1);
      active = nt.getEntry("/SmartDashboard/Auto Chooser/active").getString("");
      if (seconds(asked) > 10) {
        throw new IllegalStateException("asked for " + auto + " but the chooser says " + active);
      }
    } while (!active.equals(auto));
    pause(0.1);
    longestLoop = 0;
    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(true);
    long begin = System.nanoTime();
    pause(0.6); // set down on the start spot, and get going

    Pose2d last = truePose.get();
    double lastMoved = seconds(begin);
    boolean wall = false;
    double turned = 0; // Adds up, so a full spin counts as 360 and not 0.
    Rotation2d lastHeading = last.getRotation();
    while (seconds(begin) - lastMoved < STILL_SECONDS && seconds(begin) < GIVE_UP_SECONDS) {
      pause(0.02);
      Pose2d now = truePose.get();
      turned += now.getRotation().minus(lastHeading).getDegrees();
      lastHeading = now.getRotation();
      if (now.getTranslation().getDistance(last.getTranslation()) > 0.002
          || Math.abs(now.getRotation().minus(last.getRotation()).getDegrees()) > 0.2) {
        last = now;
        lastMoved = seconds(begin);
      }
      wall |= nt.getEntry("/SmartDashboard/VirtualRobot/TouchingWall").getBoolean(false);
    }
    longestLoop = Math.max(longestLoop, seconds(lastLoop));
    boolean timedOut = seconds(begin) >= GIVE_UP_SECONDS;
    Pose2d end = truePose.get();
    DriverStationSim.setEnabled(false);
    pause(0.5);

    Transform2d move = target(auto);
    Pose2d right = start.plus(move);
    Pose2d placed =
        new Pose2d(
            start.getX() + x * IN,
            start.getY() + y * IN,
            start.getRotation().plus(Rotation2d.fromDegrees(deg)));
    Pose2d fair = placed.plus(move);
    return String.format(
        "%f|%f|%f|%f|%f|%f|%b|%b|%f",
        (end.getX() - right.getX()) / IN,
        (end.getY() - right.getY()) / IN,
        end.getRotation().minus(right.getRotation()).getDegrees(),
        end.getTranslation().getDistance(fair.getTranslation()) / IN,
        end.getRotation().minus(fair.getRotation()).getDegrees(),
        lastMoved,
        wall,
        timedOut,
        turned);
  }

  private static double seconds(long since) {
    return (System.nanoTime() - since) / 1e9;
  }

  private static void pause(double seconds) throws InterruptedException {
    long begin = System.nanoTime();
    do {
      DriverStationSim.notifyNewData();
      Thread.sleep(20);
    } while (seconds(begin) < seconds);
  }

  // ---- The report ----

  private static void report(
      List<Result> results, double passIn, double passDeg, double startIn, double startDeg)
      throws IOException {
    Map<String, List<Result>> byAuto = new TreeMap<>();
    for (Result r : results) {
      byAuto.computeIfAbsent(r.job.auto, k -> new ArrayList<>()).add(r);
    }
    try (PrintWriter csv = new PrintWriter(OUT.resolve("runs.csv").toFile())) {
      csv.println("auto,run,start_x_in,start_y_in,start_deg,miss_x_in,miss_y_in,miss_deg,own_in,own_deg,seconds,wall,gave_up,turned_deg,stalls");
      results.stream()
          .sorted(Comparator.comparing((Result r) -> r.job.auto).thenComparing(r -> r.job.run))
          .forEach(r -> csv.printf("%s,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%b,%b,%.0f,%d%n",
              r.job.auto, r.job.run, r.job.x, r.job.y, r.job.deg, r.missX, r.missY, r.missDeg,
              r.own, r.ownDeg, r.seconds, r.wall, r.timedOut, r.turned, r.stalls));
    }

    String rule = String.format(
        "Right place = within %.1f in and %.0f degrees. Starts are up to %.1f in and %.1f degrees off.",
        passIn, passDeg, startIn, startDeg);
    System.out.printf("%n%s%n%n", rule);
    System.out.printf("%-26s %7s %9s %9s %10s %8s  %s%n",
        "Auto", "Right", "Usual", "Worst", "Auto's own", "Seconds", "What to do");
    StringBuilder rows = new StringBuilder();
    StringBuilder plots = new StringBuilder();
    List<Map.Entry<String, List<Result>>> worstFirst = new ArrayList<>(byAuto.entrySet());
    worstFirst.sort(Comparator.comparingDouble(e -> passed(e.getValue(), passIn, passDeg)));
    for (Map.Entry<String, List<Result>> e : worstFirst) {
      List<Result> all = e.getValue();
      double right = passed(all, passIn, passDeg);
      double usual = median(all.stream().mapToDouble(Result::miss).toArray());
      double worst = all.stream().mapToDouble(Result::miss).max().orElse(0);
      double own = median(all.stream().mapToDouble(Result::own).toArray());
      double ownDeg = median(all.stream().mapToDouble(r -> Math.abs(r.ownDeg)).toArray());
      double seconds = median(all.stream().mapToDouble(Result::seconds).toArray());
      String todo;
      if (all.stream().anyMatch(Result::timedOut)) {
        todo = String.format("Fix the auto: still driving after %.0f s", GIVE_UP_SECONDS);
      } else if (own > passIn || ownDeg > passDeg) {
        todo = String.format("Fix the auto: %.1f in, %.0f deg off by itself", own, ownDeg);
      } else if (all.stream().anyMatch(Result::wall)) {
        todo = "Touched a wall";
      } else if (right < 0.95) {
        todo = "Auto is fine; needs a better start or vision";
      } else {
        todo = "Good";
      }
      System.out.printf("%-26s %6.0f%% %6.1f in %6.1f in %7.1f in %8.1f  %s%n",
          e.getKey(), right * 100, usual, worst, own, seconds, todo);
      rows.append(String.format(
          "<tr><td>%s<td class=%s>%.0f%%<td>%.1f in<td>%.1f in<td>%.1f in<td>%.1f<td>%s</tr>%n",
          html(e.getKey()), right >= 0.95 ? "good" : "bad", right * 100, usual, worst, own, seconds, todo));
      plots.append(plot(e.getKey(), all, passIn, passDeg));
    }
    int repeated = results.stream().mapToInt(Result::stalls).sum();
    long shaky = results.stream().filter(r -> r.stalls >= TRIES).count();
    if (repeated > 0) {
      System.out.printf("%n%d runs were repeated because the laptop stalled.%n", repeated - shaky);
    }
    if (shaky > 0) {
      System.out.printf("DON'T TRUST %d runs: the laptop kept stalling. Close programs or use --at-once 2.%n", shaky);
    }
    Files.writeString(OUT.resolve("report.html"), PAGE
        .replace("{rule}", rule).replace("{rows}", rows).replace("{plots}", plots));
  }

  private static double passed(List<Result> all, double passIn, double passDeg) {
    return all.stream()
            .filter(r -> r.miss() <= passIn && Math.abs(r.missDeg) <= passDeg && !r.timedOut)
            .count()
        / (double) all.size();
  }

  private static double median(double[] values) {
    Arrays.sort(values);
    int n = values.length;
    return n == 0 ? 0 : (values[(n - 1) / 2] + values[n / 2]) / 2;
  }

  /** Where every run ended, around the right spot. Up is away from the driver (+X). */
  private static String plot(String auto, List<Result> all, double passIn, double passDeg) {
    double edge = Math.max(2 * passIn, all.stream().mapToDouble(Result::miss).max().orElse(0) * 1.15);
    double scale = 100 / edge;
    StringBuilder svg = new StringBuilder();
    svg.append(String.format(
        "<figure><svg viewBox='-105 -105 210 210'><path d='M-100 0H100M0 -100V100'/>"
            + "<circle class=ring r='%.1f'/>", passIn * scale));
    for (Result r : all) {
      boolean ok = r.miss() <= passIn && Math.abs(r.missDeg) <= passDeg;
      svg.append(String.format(
          "<circle class=%s cx='%.1f' cy='%.1f' r='4'><title>Run %d: %.1f in, %.1f deg off</title></circle>",
          ok ? "good" : "bad", -r.missY * scale, -r.missX * scale, r.job.run, r.miss(), r.missDeg));
    }
    return svg + String.format("</svg><figcaption>%s<br><small>%.0f in to each edge</small></figcaption></figure>%n",
        html(auto), edge);
  }

  private static String html(String s) {
    return s.replace("&", "&amp;").replace("<", "&lt;");
  }

  private static final String PAGE = """
      <!DOCTYPE html><meta charset=utf-8><title>Auto tester</title>
      <style>
      body{background:#161616;color:#eee;font:16px/1.45 system-ui,sans-serif;max-width:1000px;margin:32px auto;padding:0 20px}
      h1{color:#FFC100}table{border-collapse:collapse;width:100%}td,th{text-align:left;padding:8px 10px;border-bottom:1px solid #3a3a3a}
      td.good{color:#FFC100;font-weight:700}td.bad{color:#ff7a6b;font-weight:700}
      div{display:grid;grid-template-columns:repeat(auto-fill,minmax(210px,1fr));gap:20px;margin-top:24px}
      figure{margin:0;text-align:center}svg{background:#222;border-radius:8px}path{stroke:#444}
      .ring{fill:none;stroke:#FFC100;stroke-dasharray:4 3}circle.good{fill:#FFC100}circle.bad{fill:#ff7a6b}small{color:#aaa}
      </style>
      <h1>Auto tester</h1><p>{rule}</p>
      <table><tr><th>Auto<th>Right place<th>Usual miss<th>Worst miss<th>Auto's own miss<th>Seconds<th>What to do</tr>
      {rows}</table>
      <div>{plots}</div>
      <p><small>Each dot is where one run ended. The middle is the right spot, and up is away from the driver.
      "Auto's own miss" leaves out the wrong start. This is simulation: grip and weight are guesses, and
      it only checks driving, not scoring.</small></p>
      """;
}
