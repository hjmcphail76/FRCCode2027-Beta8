package org.duewestrobotics.utils;

import org.wpilib.math.geometry.Pose2d;

public record TimestampedPose(Pose2d pose, double timestamp) {}
