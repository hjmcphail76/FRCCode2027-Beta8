package frc.robot.subsystems.drive.sheriff_scanner;

import org.wpilib.math.geometry.Translation2d;

public class LidarConstants {
    public static final double AVOID_ROBOT_RADIUS_M = 0.5; // half-diagonal of OUR bumper footprint, to be safe
    public static final double AVOID_MARGIN_M = 0.2; // extra clearance
    public static final double AVOID_HORIZON_S = 1.5; // ignore obstacles we wouldn't reach this soon
    public static final double AVOID_LATERAL_MAX_MPS = 3.0; // cap on the sideways nudge

    public static final Translation2d OBSTACLE_HALF = new Translation2d(0.64, 0.64); // covers a 0.9 m bumper box at
    // any angle
    public static final double FIELD_LENGTH_M = 17.55; // SET to this year's field
    public static final double FIELD_WIDTH_M = 8.05; // SET to this year's field
    public static final double FIELD_EDGE_MARGIN_M = 0.3; // detections this close to / beyond a wall are dropped

    public static final double ALPHA = 0.6;
    public static final double BETA = 0.25;
    public static final double GATE_M = 0.5;
    public static final double V_MAX = 5.0;
    public static final double STILL = 0.3;
    public static final double MAX_AGE = 0.3;
    public static final int CONFIRM_HITS = 2;

    // --- ego-motion rejection ---
    public static final double EGO_MIN_SPEED = 0.5; // m/s: robot must be moving for the check to apply
    public static final double EGO_MIN_COS = 0.7; // |cos(angle)| between track vel and robot vel (~45 deg)
    public static final double EGO_RATIO_MIN = 0.3; // track speed / robot speed range that counts as "similar"
    public static final double EGO_RATIO_MAX = 2.0;
    public static final double MAX_EXTRAPOLATE = 0.15; // s: never project a track further than this
}
