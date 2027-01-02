// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive.gyro;

import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.hardware.imu.OnboardIMU.MountOrientation;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.Units;

import frc.robot.subsystems.drive.gyro.GyroIO.GyroIOInputs;

public class GyroIOSystemcoreInternal {
    private final OnboardIMU imu;

    public GyroIOSystemcoreInternal(MountOrientation mountOrientation, boolean invertYaw) {
        imu = new OnboardIMU(MountOrientation.FLAT);
    }

    public void updateInputs(GyroIOInputs inputs) {
        inputs.connected = true;
        inputs.yawPosition = Rotation2d.fromDegrees(-imu.getAngleZ());
        inputs.yawVelocityRadPerSec = Units.degreesToRadians(-imu.getGyroRateZ());
    }
}
