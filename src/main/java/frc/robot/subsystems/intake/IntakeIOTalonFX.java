package frc.robot.subsystems.intake;

import org.duewest.utils.TalonFXLogger;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.hardware.TalonFX;

public class IntakeIOTalonFX implements IntakeIO {
    TalonFX intakeRollerMotor;
    TalonFX intakeDeploymentMotor;
    TalonFXLogger intakeRollerMotorLogger;
    TalonFXLogger intakeDeploymentMotorLogger;

    DutyCycleOut intakeRollerMotorOutput = new DutyCycleOut(0);


    public IntakeIOTalonFX(){
        intakeRollerMotor = new TalonFX(0, new CANBus(IntakeConstants.INTAKE_SUBSYSTEM_CAN_PORT));
        intakeRollerMotorLogger = new TalonFXLogger("Intake Roller Motor", "Intake/", intakeRollerMotor);
    }

    @Override
    public void periodic() {
        intakeRollerMotorLogger.periodicLog();
    }

    @Override
    public void setSpeed(double percent){
        intakeRollerMotorOutput.Output = percent;
        intakeRollerMotor.setControl(intakeRollerMotorOutput);
    }
}