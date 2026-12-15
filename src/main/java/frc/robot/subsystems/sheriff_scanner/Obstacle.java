package frc.robot.subsystems.sheriff_scanner;

import org.wpilib.math.geometry.Translation2d;

public record Obstacle(Translation2d center, Translation2d half, Translation2d vel) {}
