package frc.robot.autonomous;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;

import bline.field.FlippingUtil;
import bline.path.Path;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.driverstation.DriverStationErrors;
import org.duewestrobotics.utils.LoggedChooser;
import org.duewestrobotics.utils.LoggedChooser.Option;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.sysid.SysIdRoutine;

import frc.robot.commands.drive.DriveCommands;
import frc.robot.subsystems.drive.Drive;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.function.Supplier;

public class AutomomousManager {

  public static enum AutoMode {
    PREDEFINED_AUTO,
    DYNAMIC_AUTO
  }

  private final LoggedChooser<Supplier<Command>> predefinedAutoChooser;
  private final LoggedChooser<AutoMode> autoMode;

  private List<LoggedChooser<Supplier<Object>>> dynamicAutoChoosers;

  Drive drive;

  public AutomomousManager(Drive drive) {

    this.drive = drive;

    this.autoMode = new LoggedChooser<>(
        "Autonomous/Autoselector/AutoMode",
        new Option<>("Dynamic Auto", AutoMode.DYNAMIC_AUTO),
        List.of(new Option<>("Predefined Auto", AutoMode.PREDEFINED_AUTO)));

    this.predefinedAutoChooser = new LoggedChooser<>(
        "Autonomous/Autoselector/PredefinedAutoChooser",
        new Option<>("DEFAULT", () -> Commands.print("Default Do Nothing Auto")),
        List.of());

    registerTriggerCommands();
    addPredefinedAutoOptions();
    publishDynamicAutoOptions();
  }

  public Command getAutonomousCommand() {
    AutoMode selectedAutoMode = autoMode.get();

    if (selectedAutoMode == AutoMode.PREDEFINED_AUTO) {
      try {
        return predefinedAutoChooser.get().get();
      } catch (Exception e) {
        DriverStationErrors.reportError("Predefined Auto Exception: " + e, true);
        return Commands.none();
      }
    } else {
      try {
      } catch (Exception e) {
        DriverStationErrors.reportError("Dynamic Auto Exception: " + e, true);
        return Commands.none();
      }
      return getDynamicAutoCommand();
    }
  }

  private void publishDynamicAutoOptions() {

    dynamicAutoChoosers = new ArrayList<>();

    dynamicAutoChoosers.add(
        new LoggedChooser<>(
            "Autonomous/DynamicAuto/ExitZoneAction",
            new Option<>("No Exit", () -> null),
            List.of(
                new Option<>("Exit Left Bump", () -> new BLinePathSource("ExitLeftBump", false)),
                new Option<>("Exit Right Bump", () -> new BLinePathSource("ExitLeftBump", true)))));

    dynamicAutoChoosers.add(
        new LoggedChooser<>(
            "Autonomous/DynamicAuto/IntakeAction",
            new Option<>("No Intake", () -> null),
            List.of(
                new Option<>(
                    "Sweep Neutral Zone (Deep Left, 1/2)",
                    () -> new BLinePathSource("NeutralZoneDeepLeftSweepHalf", false)),
                new Option<>(
                    "Sweep Neutral Zone (Deep Right, 1/2)",
                    () -> new BLinePathSource("NeutralZoneDeepLeftSweepHalf", true)),
                new Option<>(
                    "Sweep Neutral Zone (Deep Left, 1/4)",
                    () -> new BLinePathSource("NeutralZoneDeepLeftSweepQuarter", false)),
                new Option<>(
                    "Sweep Neutral Zone (Deep Right, 1/4)",
                    () -> new BLinePathSource("NeutralZoneDeepLeftSweepQuarter", true)),
                new Option<>(
                    "Sweep Neutral Zone (Shallow Left)",
                    () -> new BLinePathSource("NeutralZoneShallowLeftSweep", false)),
                new Option<>(
                    "Sweep Neutral Zone (Shallow Right)",
                    () -> new BLinePathSource("NeutralZoneShallowLeftSweep", true)),
                new Option<>(
                    "Custom Ball Seeking Command",
                    () -> Commands.print("I AM LOOKING FOR BALLS!!")))));
  }

  private Path combinePaths(List<BLinePathSource> paths) {

    JsonArray combinedElements = new JsonArray();
    JsonArray combinedVelocityConstraints = new JsonArray();

    int elementOffset = 0;

    for (BLinePathSource pathSource : paths) {

      String jsonText = "";
      try {
        jsonText = BLine.getPathJson(pathSource.name());
      } catch (IOException e) {
        e.printStackTrace();
      }

      JsonObject json = JsonParser.parseString(jsonText).getAsJsonObject();

      if (pathSource.mirrorVertically()) {
        mirrorJsonPath(json);
      }

      JsonArray elements = json.getAsJsonArray("path_elements");

      /*
       * Add path elements
       * Skip first element of additional paths to avoid duplicate connection point
       */
      for (int i = 0; i < elements.size(); i++) {

        if (elementOffset > 0 && i == 0) {
          continue;
        }

        combinedElements.add(elements.get(i));
      }

      /*
       * Add velocity constraints while shifting ordinals
       */
      if (json.has("constraints")) {

        JsonObject constraints = json.getAsJsonObject("constraints");

        if (constraints.has("max_velocity_meters_per_sec")) {

          JsonArray velocities = constraints.getAsJsonArray("max_velocity_meters_per_sec");

          for (JsonElement velocityElement : velocities) {

            JsonObject velocity = velocityElement.getAsJsonObject().deepCopy();

            int start = velocity.get("start_ordinal").getAsInt();

            int end = velocity.get("end_ordinal").getAsInt();

            velocity.addProperty("start_ordinal", start + elementOffset);

            velocity.addProperty("end_ordinal", end + elementOffset);

            combinedVelocityConstraints.add(velocity);
          }
        }
      }

      /*
       * Increase offset by the number of elements added
       * (minus one because we removed the duplicate first element)
       */
      elementOffset += elements.size();

      if (elementOffset > 0) {
        elementOffset--;
      }
    }

    JsonObject combinedConstraints = new JsonObject();
    combinedConstraints.add("max_velocity_meters_per_sec", combinedVelocityConstraints);

    JsonObject combined = new JsonObject();

    combined.add("path_elements", combinedElements);

    combined.add("constraints", combinedConstraints);

    return Path.fromJson(combined.toString(), null);
  }

  private static void mirrorWaypoint(JsonObject waypoint) {
    JsonObject translationTarget = waypoint.getAsJsonObject("translation_target");

    Translation2d mirroredTranslation = FlippingUtil.mirrorFieldPosition(
        new Translation2d(
            translationTarget.get("x_meters").getAsDouble(),
            translationTarget.get("y_meters").getAsDouble()));

    translationTarget.addProperty("x_meters", mirroredTranslation.getX());
    translationTarget.addProperty("y_meters", mirroredTranslation.getY());

    JsonObject rotationTarget = waypoint.getAsJsonObject("rotation_target");

    Rotation2d mirroredRotation = FlippingUtil.mirrorFieldRotation(
        Rotation2d.fromRadians(rotationTarget.get("rotation_radians").getAsDouble()));

    rotationTarget.addProperty("rotation_radians", mirroredRotation.getRadians());
  }

  private static void mirrorTranslation(JsonObject translation) {

    Translation2d mirrored = FlippingUtil.mirrorFieldPosition(
        new Translation2d(
            translation.get("x_meters").getAsDouble(),
            translation.get("y_meters").getAsDouble()));

    translation.addProperty("x_meters", mirrored.getX());
    translation.addProperty("y_meters", mirrored.getY());
  }

  private static void mirrorRotation(JsonObject rotation) {

    Rotation2d mirrored = FlippingUtil.mirrorFieldRotation(
        Rotation2d.fromRadians(rotation.get("rotation_radians").getAsDouble()));

    rotation.addProperty("rotation_radians", mirrored.getRadians());
  }

  private static void mirrorJsonPath(JsonObject json) {

    JsonArray elements = json.getAsJsonArray("path_elements");

    for (JsonElement element : elements) {

      JsonObject obj = element.getAsJsonObject();

      switch (obj.get("type").getAsString()) {
        case "waypoint":
          mirrorWaypoint(obj);
          break;

        case "translation":
          mirrorTranslation(obj);
          break;

        case "rotation":
          mirrorRotation(obj);
          break;

        default:
          break;
      }
    }
  }

  private Command getDynamicAutoCommand() {

    List<Command> finalCommands = new ArrayList<>();

    List<BLinePathSource> tempCombinedPaths = new ArrayList<>();

    List<Object> selections = dynamicAutoChoosers.stream()
        .map(LoggedChooser::get)
        .filter(Objects::nonNull) // chooser had no supplier
        .map(Supplier::get)
        .filter(Objects::nonNull) // supplier returned null
        .toList();


    for (Object item : selections) {
      if (item == null)
        continue;

      if (item instanceof Command command) {
        finalCommands.add(BLine.BLineTrajectory(drive, combinePaths(tempCombinedPaths), false));

        tempCombinedPaths.clear();

        finalCommands.add(command);
      } else if (item instanceof BLinePathSource path) {
        tempCombinedPaths.add(path);
      }
    }

    if (tempCombinedPaths.size() > 0) {
      finalCommands.add(BLine.BLineTrajectory(drive, combinePaths(tempCombinedPaths), false));
    }

    return Commands.sequence(finalCommands.stream().toArray(Command[]::new));
  }

  private void registerTriggerCommands() {
  }

  private void addPredefinedAutoOptions() {

    // Set up SysId routines
    predefinedAutoChooser.add(new Option<Supplier<Command>>("Drive Wheel Radius Characterization",
        () -> DriveCommands.wheelRadiusCharacterization(drive)));
    predefinedAutoChooser.add(new Option<Supplier<Command>>("Drive Simple FF Characterization",
        () -> DriveCommands.feedforwardCharacterization(drive)));
    predefinedAutoChooser.add(new Option<Supplier<Command>>("Drive SysId (Quasistatic Forward)",
        () -> drive.sysIdQuasistatic(SysIdRoutine.Direction.FORWARD)));
    predefinedAutoChooser.add(new Option<Supplier<Command>>("Drive SysId (Quasistatic Reverse)",
        () -> drive.sysIdQuasistatic(SysIdRoutine.Direction.REVERSE)));
    predefinedAutoChooser.add(new Option<Supplier<Command>>("Drive SysId (Dynamic Forward)",
        () -> drive.sysIdDynamic(SysIdRoutine.Direction.FORWARD)));
    predefinedAutoChooser.add(new Option<Supplier<Command>>("Drive SysId (Dynamic Reverse)",
        () -> drive.sysIdDynamic(SysIdRoutine.Direction.REVERSE)));

    predefinedAutoChooser.add(new Option<Supplier<Command>>("Test Auto",
        () -> Commands.sequence(BLine.BLineTrajectory(drive, "Path 1-2", false))));

    // other auto routine compositions

  }
}
