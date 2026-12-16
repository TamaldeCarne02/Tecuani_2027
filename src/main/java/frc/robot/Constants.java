// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import java.util.LinkedHashMap;
import java.util.Map;
import com.revrobotics.spark.SparkLowLevel.MotorType;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class Constants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }

  public static final class DriveConstants {
    // Drive Motors
    public static final int FRONT_LEFT_DRIVE = 1;
    public static final int FRONT_RIGHT_DRIVE = 3;
    public static final int BACK_LEFT_DRIVE = 5;
    public static final int BACK_RIGHT_DRIVE = 7;

    // Turners Motors
    public static final int FRONT_LEFT_TURN = 2;
    public static final int FRONT_RIGHT_TURN = 4;
    public static final int BACK_LEFT_TURN = 6;
    public static final int BACK_RIGHT_TURN = 8;

    // Pigeon2 IMU
    public static final int PIGEON = 20;

    // Bus CAN del Pigeon: "rio" = bus del roboRIO.
    public static final String PIGEON_CAN_BUS = "rio";

    public static void validateCanIds() {
      // Nombre -> ID. LinkedHashMap para que el reporte salga en el mismo orden que arriba.
      Map<String, Integer> ids = new LinkedHashMap<>();
      ids.put("FL drive", DriveConstants.FRONT_LEFT_DRIVE);
      ids.put("FR drive", DriveConstants.FRONT_RIGHT_DRIVE);
      ids.put("BL drive", DriveConstants.BACK_LEFT_DRIVE);
      ids.put("BR drive", DriveConstants.BACK_RIGHT_DRIVE);
      ids.put("FL turn", DriveConstants.FRONT_LEFT_TURN);
      ids.put("FR turn", DriveConstants.FRONT_RIGHT_TURN);
      ids.put("BL turn", DriveConstants.BACK_LEFT_TURN);
      ids.put("BR turn", DriveConstants.BACK_RIGHT_TURN);
      ids.put("Pigeon2", DriveConstants.PIGEON);

      Map<Integer, String> seen = new LinkedHashMap<>();
      for (var entry : ids.entrySet()) {
        String previous = seen.putIfAbsent(entry.getValue(), entry.getKey());
        if (previous != null) {
          DriverStation.reportError(
              "[CAN] ID "
                  + entry.getValue()
                  + " repetido: '"
                  + previous
                  + "' y '"
                  + entry.getKey()
                  + "'. Corrige Constants.CanIds y el dispositivo.",
              false);
        }
      }
    }
  }

  public class GripperConstants {
    public final static int GripperID = 9;
    public final static double GripperVelocity = 0.5;
    public final static MotorType GripperType = MotorType.kBrushless;

    public final static int GripperArmID = 10;
    public final static double GripperArmVelocity = 0.3;
    public final static MotorType GripperArmType = MotorType.kBrushless;

    public final static double setpoint = Math.PI/2;
  }
}
