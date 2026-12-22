package frc.robot.sim;

import java.io.IOException;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.util.Units;

/**
 * The mill practice field, read from virtual-robot/mill_field.json in the project folder.
 * Simulation only. Everything here is in metres; the file is in feet and inches.
 */
final class MillField {
  /** A solid axis-aligned box on the floor: a post, a table. */
  record Box(double minX, double minY, double maxX, double maxY) {}

  record Tag(int id, Pose3d pose) {}

  /** Wall positions. Infinite where that side has no wall. */
  final double wallMinX;
  final double wallMaxX;
  final double wallMinY;
  final double wallMaxY;

  final List<Box> obstacles = new ArrayList<>();
  final List<Tag> tags = new ArrayList<>();
  final Pose2d start;

  private MillField(JsonNode json) {
    double length = Units.feetToMeters(number(json, "carpet_length_ft"));
    double width = Units.feetToMeters(number(json, "carpet_width_ft"));

    JsonNode gaps = json.path("wall_gap_ft");
    wallMinX = -gap(gaps, "near_short");
    wallMaxX = length + gap(gaps, "far_short");
    wallMinY = -gap(gaps, "bottom_long");
    wallMaxY = width + gap(gaps, "top_long");

    for (JsonNode o : json.path("obstacles")) {
      double x = Units.feetToMeters(number(o, "x_ft"));
      double y = Units.feetToMeters(number(o, "y_ft"));
      obstacles.add(
          new Box(
              x,
              y,
              x + Units.feetToMeters(number(o, "length_ft")),
              y + Units.feetToMeters(number(o, "width_ft"))));
    }
    for (JsonNode t : json.path("tags")) {
      tags.add(
          new Tag(
              (int) number(t, "id"),
              new Pose3d(
                  Units.feetToMeters(number(t, "x_ft")),
                  Units.feetToMeters(number(t, "y_ft")),
                  Units.inchesToMeters(number(t, "height_in")),
                  new Rotation3d(0, 0, Math.toRadians(number(t, "facing_deg"))))));
    }
    JsonNode s = json.path("start");
    start =
        new Pose2d(
            Units.feetToMeters(number(s, "x_ft")),
            Units.feetToMeters(number(s, "y_ft")),
            Rotation2d.fromDegrees(number(s, "heading_deg")));
  }

  static MillField load(Path file) {
    try {
      return new MillField(new ObjectMapper().readTree(file.toFile()));
    } catch (IOException e) {
      throw new IllegalStateException("Could not read the mill field file " + file, e);
    }
  }

  private static double gap(JsonNode gaps, String side) {
    JsonNode value = gaps.path(side);
    return value.isNumber() ? Units.feetToMeters(value.asDouble()) : Double.POSITIVE_INFINITY;
  }

  /** Strict, so a typo in a measurement stops the simulation instead of silently reading as 0. */
  private static double number(JsonNode node, String key) {
    JsonNode value = node.path(key);
    if (!value.isNumber()) {
      throw new IllegalArgumentException("mill_field.json: '" + key + "' is missing or not a number");
    }
    return value.asDouble();
  }
}
