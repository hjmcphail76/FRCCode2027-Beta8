package frc.robot.subsystems.intake;

public interface IntakeIO {

    public default void periodic() {
    }

    public default void setSpeed(double percent){

    }

    public default void setDeploymentAngle(double angle){

    }

    public default double getDeploymentAngle() {
        return 0.0;
    }

}
