package frc.robot;

import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/** Used to define/initilize tunable values, statically accessible from subsystems. */
public class Tuning {
  public Tuning() {}

  // Simulated lidar target, field coordinates in meters (used by LidarSimIO)
  public static final LoggedNetworkBoolean simLidarEnabled =
      new LoggedNetworkBoolean("/Tuning/SimLidar/Enabled", true);
  public static final LoggedNetworkNumber simLidarTargetX =
      new LoggedNetworkNumber("/Tuning/SimLidar/Target X", 3.0);
  public static final LoggedNetworkNumber simLidarTargetY =
      new LoggedNetworkNumber("/Tuning/SimLidar/Target Y", 2.0);
  public static final LoggedNetworkNumber simLidarNoiseMeters =
      new LoggedNetworkNumber("/Tuning/SimLidar/Noise Meters", 0.0);

//   public static final LoggedNetworkNumber tuningRPM =
//       new LoggedNetworkNumber("/Tuning/Shooter RPM", 6000);
//   public static final LoggedNetworkBoolean tuningEnabled =
//       new LoggedNetworkBoolean("/Tuning/Shooter/Tuning Enabled", false);
//   public static final LoggedNetworkBoolean sotmEnabled =
//       new LoggedNetworkBoolean("/Tuning/SOTM Rotation", true);
}
