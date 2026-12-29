package org.duewestrobotics.motors.base_motor_utils;

public record FFConfig(
        double kS,
        double kV,
        double kA,
        double kG,
        double kCos,
        double kCosRatio) {
            
    public static FFConfig defaults() {
        return new FFConfig(0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    }

    public static FFConfig forFlywheel(double kS, double kV, double kA) {
        return new FFConfig(kS, kV, kA, 0.0, 0.0, 1.0);
    }

    public static FFConfig forElevator(double kS, double kV, double kA, double kG) {
        return new FFConfig(kS, kV, kA, kG, 0.0, 1.0);
    }

    public static FFConfig forArm(double kS, double kV, double kA, double kCos, double kCosRatio) {
        return new FFConfig(kS, kV, kA, 0.0, kCos, kCosRatio);
    }
}
