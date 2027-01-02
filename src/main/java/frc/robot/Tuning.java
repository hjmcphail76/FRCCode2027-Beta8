package frc.robot;

import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/** Used to define/initilize tunable values, statically accessible from subsystems. */
public class Tuning {
  public Tuning() {}

  public static final LoggedNetworkBoolean simLidarEnabled =
      new LoggedNetworkBoolean("/Tuning/SimLidar/Enabled", true);
  public static final LoggedNetworkNumber simLidarTargetX =
      new LoggedNetworkNumber("/Tuning/SimLidar/Target X", 3.0);
  public static final LoggedNetworkNumber simLidarTargetY =
      new LoggedNetworkNumber("/Tuning/SimLidar/Target Y", 2.0);
  public static final LoggedNetworkNumber simLidarNoiseMeters =
      new LoggedNetworkNumber("/Tuning/SimLidar/Noise Meters", 0.0);
}
