package frc.robot.subsystems.drive.gyro;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.studica.frc.Navx;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Rotation2d;

public class GyroIONavX3 implements GyroIO {
    // private final Navx navx3;

    // public GyroIONavX3(CANPort canPort, int canId) {
    //     navx3 = new Navx(canId, canPort);
    // }

    // @Override
    // public void updateInputs(GyroIOInputs inputs) {
    //     inputs.connected = BaseStatusSignal.refreshAll(yaw, yawVelocity).equals(StatusCode.OK);
    //     inputs.yawPosition = Rotation2d.fromDegrees(yaw.getValueAsDouble());
    //     inputs.yawVelocityRadPerSec = Units.degreesToRadians(yawVelocity.getValueAsDouble());

    //     inputs.odometryYawTimestamps = yawTimestampQueue.stream().mapToDouble((Double value) -> value).toArray();
    //     inputs.odometryYawPositions = yawPositionQueue.stream()
    //             .map((Double value) -> Rotation2d.fromDegrees(value))
    //             .toArray(Rotation2d[]::new);
    //     yawTimestampQueue.clear();
    //     yawPositionQueue.clear();
    // }

}
