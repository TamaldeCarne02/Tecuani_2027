package frc.robot.commands;

import java.util.function.Supplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.Drive;
import org.littletonrobotics.junction.Logger;

public class DriveToPose extends Command {
  // ---- Ganancias y límites (empezar con estos, afinar viendo DriveToPose/* en AdvantageScope)
  // ----
  private static final double DRIVE_KP = 3.0;
  private static final double DRIVE_KD = 0.0;
  private static final double DRIVE_MAX_VELOCITY = 2.5; // m/s
  private static final double DRIVE_MAX_ACCELERATION = 3.0; // m/s²
  private static final double THETA_KP = 5.0;
  private static final double THETA_KD = 0.0;
  private static final double THETA_MAX_VELOCITY = Units.degreesToRadians(360.0); // rad/s
  private static final double THETA_MAX_ACCELERATION = Units.degreesToRadians(720.0); // rad/s²

  /** Tolerancias para considerar que ya llegó. */
  private static final double POSITION_TOLERANCE = 0.03; // m

  private static final double ANGLE_TOLERANCE = Units.degreesToRadians(2.0); // rad

  /**
   * Entre estas distancias el feedforward del perfil se va apagando. Cerca del objetivo solo manda
   * el PID, así no "se pasa" por inercia.
   */
  private static final double FF_MIN_RADIUS = 0.05; // m

  private static final double FF_MAX_RADIUS = 0.6; // m

  private final Drive drive;
  private final Supplier<Pose2d> targetSupplier;

  // Controla la DISTANCIA al objetivo (meta = 0). Un solo perfil en línea recta, en vez de uno
  // para X y otro para Y que harían una trayectoria en "L".
  private final ProfiledPIDController driveController =
      new ProfiledPIDController(
          DRIVE_KP,
          0.0,
          DRIVE_KD,
          new TrapezoidProfile.Constraints(DRIVE_MAX_VELOCITY, DRIVE_MAX_ACCELERATION));
  private final ProfiledPIDController thetaController =
      new ProfiledPIDController(
          THETA_KP,
          0.0,
          THETA_KD,
          new TrapezoidProfile.Constraints(THETA_MAX_VELOCITY, THETA_MAX_ACCELERATION));

  private double distanceError = Double.POSITIVE_INFINITY;
  private double angleError = Double.POSITIVE_INFINITY;

  /**
   * @param drive subsistema de drive (se agrega como requirement).
   * @param targetSupplier pose objetivo en coordenadas absolutas (origen azul), ya volteada.
   */
  public DriveToPose(Drive drive, Supplier<Pose2d> targetSupplier) {
    this.drive = drive;
    this.targetSupplier = targetSupplier;
    thetaController.enableContinuousInput(-Math.PI, Math.PI);
    addRequirements(drive);
  }

  @Override
  public void initialize() {
    Pose2d current = drive.getPose();
    Pose2d target = targetSupplier.get();

    // Velocidad actual en marco de CANCHA. Se usa para arrancar el perfil con la velocidad que
    // trae el robot (por ejemplo al terminar el pathfinding) y no dar un frenón.
    ChassisSpeeds fieldVelocity =
        ChassisSpeeds.fromRobotRelativeSpeeds(drive.getChassisSpeeds(), current.getRotation());
    Translation2d toTarget = target.getTranslation().minus(current.getTranslation());
    double distance = toTarget.getNorm();
    double velocityTowardTarget =
        distance > 1e-6
            ? (fieldVelocity.vxMetersPerSecond * toTarget.getX()
                    + fieldVelocity.vyMetersPerSecond * toTarget.getY())
                / distance
            : 0.0;

    // Estado del perfil: posición = distancia; velocidad = d(distancia)/dt = −(vel. hacia meta).
    driveController.reset(distance, -velocityTowardTarget);
    thetaController.reset(current.getRotation().getRadians(), fieldVelocity.omegaRadiansPerSecond);

    distanceError = distance;
    angleError = Math.abs(target.getRotation().minus(current.getRotation()).getRadians());
    Logger.recordOutput("DriveToPose/Active", true);
  }

  @Override
  public void execute() {
    Pose2d current = drive.getPose();
    Pose2d target = targetSupplier.get();

    // ---------------- Traslación ----------------
    // Vector del objetivo hacia el robot. Su magnitud es la distancia que hay que cerrar.
    Translation2d targetToRobot = current.getTranslation().minus(target.getTranslation());
    distanceError = targetToRobot.getNorm();

    double ffScaler =
        MathUtil.clamp((distanceError - FF_MIN_RADIUS) / (FF_MAX_RADIUS - FF_MIN_RADIUS), 0.0, 1.0);
    // calculate() PRIMERO (avanza el perfil) y luego se lee la velocidad del setpoint nuevo.
    double pidOutput = driveController.calculate(distanceError, 0.0);
    double driveVelocityScalar = driveController.getSetpoint().velocity * ffScaler + pidOutput;
    if (distanceError < POSITION_TOLERANCE) {
      driveVelocityScalar = 0.0;
    }
    // El escalar es NEGATIVO (la distancia debe bajar). Multiplicado por la dirección
    // objetivo→robot da un vector que apunta HACIA el objetivo.
    Translation2d driveVelocity =
        distanceError > 1e-6
            ? targetToRobot.div(distanceError).times(driveVelocityScalar)
            : Translation2d.kZero;

    // ---------------- Rotación ----------------
    double thetaPid =
        thetaController.calculate(
            current.getRotation().getRadians(), target.getRotation().getRadians());
    double omega = thetaController.getSetpoint().velocity * ffScaler + thetaPid;
    angleError = Math.abs(target.getRotation().minus(current.getRotation()).getRadians());
    if (angleError < ANGLE_TOLERANCE) {
      omega = 0.0;
    }

    // Velocidades de CANCHA -> de ROBOT (runVelocity recibe relativas al robot)
    drive.runVelocity(
        ChassisSpeeds.fromFieldRelativeSpeeds(
            driveVelocity.getX(), driveVelocity.getY(), omega, current.getRotation()));

    // Telemetría para AdvantageScope (gráfica de error y pose objetivo en el campo 2D/3D)
    Logger.recordOutput("DriveToPose/Target", target);
    Logger.recordOutput("DriveToPose/DistanceErrorMeters", distanceError);
    Logger.recordOutput("DriveToPose/AngleErrorDeg", Units.radiansToDegrees(angleError));
  }

  @Override
  public boolean isFinished() {
    return distanceError < POSITION_TOLERANCE && angleError < ANGLE_TOLERANCE;
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
    Logger.recordOutput("DriveToPose/Active", false);
  }

  /** true si ya está dentro de tolerancia (útil para encender un LED o vibrar el control). */
  public boolean atGoal() {
    return isFinished();
  }

    
}
