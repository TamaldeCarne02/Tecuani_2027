package frc.robot.commands;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.AllianceFlipUtil;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class AlignCommands {

      private AlignCommands() {}

  /**
   * Límites para pathfinding en teleop. Más bajos que el máximo del robot a propósito: en teleop
   * hay robots alrededor y la odometría sin visión todavía no es perfecta.
   */
  public static final PathConstraints TELEOP_CONSTRAINTS =
      new PathConstraints(
          3.0, // m/s
          3.0, // m/s²
          Units.degreesToRadians(540.0), // rad/s
          Units.degreesToRadians(720.0)); // rad/s²

  /** Distancia (m) antes del objetivo donde el pathfinding le entrega el control al PID fino. */
  public static final double APPROACH_DISTANCE = 0.5;

  /**
   * Velocidad (m/s) con la que el pathfinding llega al punto de aproximación. No es 0 para que la
   * transición al PID sea continua; DriveToPose arranca su perfil con esta velocidad.
   */
  public static final double HANDOFF_VELOCITY = 0.75;

  /**
   * Va a una pose de la cancha esquivando obstáculos con el pathfinder AD* de PathPlanner.
   *
   * <p>Usa {@code AutoBuilder.pathfindToPoseFlipped}, que voltea con la MISMA regla que las rutas.
   *
   * @param bluePose pose objetivo en coordenadas azules.
   */
  public static Command pathfindToPose(Pose2d bluePose) {
    return AutoBuilder.pathfindToPoseFlipped(bluePose, TELEOP_CONSTRAINTS, 0.0)
        .beforeStarting(() -> logTarget(bluePose));
  }

  /**
   * Alineación fina con PID a una pose (sin pathfinding). Termina sola al llegar.
   *
   * @param bluePose objetivo en coordenadas azules; se lee cada ciclo (puede cambiar).
   */
  public static Command alignToPose(Drive drive, Supplier<Pose2d> bluePose) {
    return new DriveToPose(drive, () -> AllianceFlipUtil.apply(bluePose.get()));
  }

  /**
   * Pathfinding hasta {@link #APPROACH_DISTANCE} antes del objetivo y luego PID hasta la pose
   * exacta. Si el robot YA está cerca, se salta el pathfinding (si no, daría una vuelta para
   * "aproximarse" desde atrás).
   *
   * @param bluePose pose final en coordenadas azules.
   */
  public static Command pathfindThenAlign(Drive drive, Pose2d bluePose) {
    // Punto de aproximación: APPROACH_DISTANCE "detrás" del objetivo según hacia dónde mira el
    // robot en la pose final. Se calcula en azul y se voltea junto con todo lo demás.
    Pose2d blueApproach =
        bluePose.transformBy(new Transform2d(-APPROACH_DISTANCE, 0.0, Rotation2d.kZero));

    Command fullApproach =
        Commands.sequence(
            AutoBuilder.pathfindToPoseFlipped(blueApproach, TELEOP_CONSTRAINTS, HANDOFF_VELOCITY),
            alignToPose(drive, () -> bluePose));

    return Commands.either(
            alignToPose(drive, () -> bluePose),
            fullApproach,
            () -> distanceTo(drive, bluePose) < APPROACH_DISTANCE * 1.5)
        .beforeStarting(() -> logTarget(bluePose));
  }

  /**
   * Pathfinding hasta el inicio de una ruta de PathPlanner y luego la sigue. PathPlanner la voltea
   * solo si somos rojos (usa la misma función que configuramos en AutoBuilder).
   *
   * <p>Si el archivo .path no existe, NO truena el robot: avisa en la DS y regresa un comando vacío
   * (en el código anterior, un .path faltante dejaba el auto sin funcionar sin aviso claro).
   *
   * @param pathName nombre del archivo en deploy/pathplanner/paths, sin ".path".
   */
  public static Command pathfindThenFollowPath(String pathName) {
    try {
      PathPlannerPath path = PathPlannerPath.fromPathFile(pathName);
      return AutoBuilder.pathfindThenFollowPath(path, TELEOP_CONSTRAINTS);
    } catch (Exception e) {
      DriverStation.reportError(
          "[AlignCommands] No se pudo cargar la ruta '" + pathName + "': " + e.getMessage(),
          e.getStackTrace());
      return Commands.none();
    }
  }

  /**
   * El piloto controla la traslación con el stick izquierdo y el robot gira SOLO para apuntar a un
   * punto de la cancha (por ejemplo el hub para disparar en movimiento).
   *
   * @param bluePoint punto en coordenadas azules (se voltea si somos rojos).
   * @param aimWithBack true si el launcher está atrás del robot (apunta con la espalda).
   */
  public static Command aimAtPoint(
      Drive drive,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      Translation2d bluePoint,
      boolean aimWithBack) {
    return DriveCommands.joystickDriveAtAngle(
        drive,
        xSupplier,
        ySupplier,
        () -> {
          Translation2d target = AllianceFlipUtil.apply(bluePoint);
          Rotation2d angle = target.minus(drive.getPose().getTranslation()).getAngle();
          Logger.recordOutput("AimAtPoint/Target", new Pose2d(target, Rotation2d.kZero));
          return aimWithBack ? angle.plus(Rotation2d.k180deg) : angle;
        });
  }

  /** Distancia del robot a una pose azul (ya volteada a nuestra alianza). */
  private static double distanceTo(Drive drive, Pose2d bluePose) {
    return drive
        .getPose()
        .getTranslation()
        .getDistance(AllianceFlipUtil.apply(bluePose).getTranslation());
  }

  private static void logTarget(Pose2d bluePose) {
    Logger.recordOutput("AlignCommands/Target", AllianceFlipUtil.apply(bluePose));
  }
    
}
