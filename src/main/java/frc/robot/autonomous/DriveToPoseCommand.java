package frc.robot.autonomous;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.command2.Command;
import frc.robot.subsystems.drive.Drive;
import java.util.function.Supplier;

public class DriveToPoseCommand extends Command {

  private final Drive drive;
  private final Supplier<Pose2d> targetSupplier;

  private final PIDController xController = new PIDController(2.0, 0.0, 0.0);
  private final PIDController yController = new PIDController(2.0, 0.0, 0.0);
  private final PIDController thetaController = new PIDController(4.0, 0.0, 0.0);

  private static final double POSITION_TOLERANCE = 0.05; // meters
  private static final double ANGLE_TOLERANCE = 3.0; // degrees

  public DriveToPoseCommand(Drive drive, Supplier<Pose2d> targetSupplier) {

    this.drive = drive;
    this.targetSupplier = targetSupplier;

    thetaController.enableContinuousInput(-Math.PI, Math.PI);

    addRequirements(drive);
  }

  @Override
  public void initialize() {

    // System.out.println("DriveToPoseCommand: Initializing");

    Pose2d current = drive.getPose();

    // System.out.println("Initial Pose : " + current);
    // System.out.println("Target Pose : " + targetSupplier.get());

    xController.reset();
    yController.reset();
    thetaController.reset();

    xController.setTolerance(POSITION_TOLERANCE);
    yController.setTolerance(POSITION_TOLERANCE);
    thetaController.setTolerance(Math.toRadians(ANGLE_TOLERANCE));
  }

  @Override
  public void execute() {

    Pose2d current = drive.getPose();
    Pose2d target = targetSupplier.get();

    double vx = xController.calculate(current.getX(), target.getX());

    double vy = yController.calculate(current.getY(), target.getY());

    double omega =
        thetaController.calculate(
            current.getRotation().getRadians(), target.getRotation().getRadians());

    vx = Math.clamp(vx, -2.0, 2.0);
    vy = Math.clamp(vy, -2.0, 2.0);
    omega = Math.clamp(omega, -2.0 * Math.PI, 2.0 * Math.PI);

    ChassisVelocities speeds = new ChassisVelocities(vx, vy, omega);

    // System.out.println("Current Pose : " + current);
    // System.out.println("Target Pose  : " + target);
    // System.out.printf(
    //     "Errors: x=%.3f y=%.3f theta=%.1f°%n",
    //     target.getX() - current.getX(),
    //     target.getY() - current.getY(),
    //     target.getRotation().minus(current.getRotation()).getDegrees());

    // System.out.printf("PID Outputs: vx=%.2f vy=%.2f omega=%.2f%n", vx, vy, omega);

    drive.runChassisVelocities(speeds.toRobotRelative(current.getRotation()), false);

    //drive.runChassisVelocities(speeds, true);
  }

  @Override
  public boolean isFinished() {
    return xController.atSetpoint() && yController.atSetpoint() && thetaController.atSetpoint();
  }

  @Override
  public void end(boolean interrupted) {
    drive.runChassisVelocities(new ChassisVelocities(), true);

    xController.reset();
    yController.reset();
    thetaController.reset();
  }
}
