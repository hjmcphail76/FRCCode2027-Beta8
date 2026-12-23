package frc.robot.subsystems.drive.constants;

import org.duewestrobotics.utils.CowboyUtils;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

import java.util.Arrays;

public class DriveConstants {

  enum DriveState {
    DISABLED, // DS disabled, no unexpected movement should occur on reenable
    TELEOP, // Driver full control
    TELEOP_OVERRIDE, // Driver control with override
    BLINE // Autonomous path following, auto or in teleop
  }

  public class TeleopInputConstants {
    public static final double DEADBAND = 0.1;
    public static final double ANGLE_KP = 5.0;
    public static final double ANGLE_KD = 0.4;
    public static final double ANGLE_MAX_VELOCITY = 8.0;
    public static final double ANGLE_MAX_ACCELERATION = 20.0;
    public static final double FF_START_DELAY = 2.0; // Secs
    public static final double FF_RAMP_RATE = 0.1; // Volts/Sec
    public static final double WHEEL_RADIUS_MAX_VELOCITY = 0.25; // Rad/Sec
    public static final double WHEEL_RADIUS_RAMP_RATE = 0.05; // Rad/Sec^2
    public static final double MAX_DRIVE_PERCENTAGE = 1;
  }

  public class PIDAutoAlignConstants {
    public static final double ALIGN_POSITION_TOLERANCE = 0.05; // meters
    public static final double ALIGN_ANGLE_TOLERANCE = Math.toRadians(3.0);
    public static final double ALIGN_MAX_LINEAR_SPEED = 2.0; // meters/sec
    public static final double ALIGN_MAX_ANGULAR_SPEED = 2.0 * Math.PI; // rad/sec

    public static final double XY_P = 0;
    public static final double XY_I = 0;
    public static final double XY_D = 0;

    public static final double ROT_P = 0;
    public static final double ROT_I = 0;
    public static final double ROT_D = 0;
  }

  public static final double ODOMETRY_FREQUENCY = 250; // 100
  public static final ChassisVelocities ZERO_CHASSIS_VELOCITIES = new ChassisVelocities();

  public static final double DRIVE_BASE_RADIUS = Arrays.stream(getModuleTranslations())
      .mapToDouble(Translation2d::getNorm).max().orElse(0.0);

  /**
   * Returns an array of module translations (FL, FR, BL, BR) for the active
   * robot.
   */
  public static Translation2d[] getModuleTranslations() {
    if (CowboyUtils.isCompBotMode()) {
      return new Translation2d[] {
          new Translation2d(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
          new Translation2d(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY),
          new Translation2d(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
          new Translation2d(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)
      };
    }

    // Alphabot
    return AlphaConstants.MODULE_TRANSLATIONS;
  }
}