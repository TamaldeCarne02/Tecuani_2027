package frc.robot;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;

/**
 * Puntos de la cancha REBUILT (FRC 2026) en coordenadas del lado AZUL.
 *
 * <p>Para usarlos siempre pasen por {@code AllianceFlipUtil.apply(...)} o por los comandos de
 * {@code AlignCommands}, que ya voltean si somos rojos. NO escriban aquí versiones "rojas".
 *
 * <p><b>De dónde salen los números:</b> del layout oficial de AprilTags de WPILib 2026 ({@code
 * 2026-rebuilt-welded.json}). Ejemplo: el hub azul tiene las tags 18-21 y 24-27; su centro (centro
 * del rango de sus tags) es x = 4.626 m, y = 4.035 m. Las poses de "dónde se para el robot"
 * (disparo, outpost, torre) son PUNTOS DE PARTIDA: ajústenlas en la cancha o en AdvantageScope.
 *
 * <p>Convención: X hacia la alianza roja, Y hacia la izquierda viendo desde la DS azul, ángulos CCW
 * positivos, 0° = mirando hacia la alianza roja.
 */
public final class FieldConstants {
  private FieldConstants() {}

  /**
   * Layout oficial de AprilTags (versión "welded"). Si su evento usa cancha AndyMark, cambiar a
   * {@code k2026RebuiltAndymark}. Lo usará la visión (Limelight) cuando la integren.
   */
  public static final AprilTagFieldLayout aprilTagLayout =
      AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);

  public static final double fieldLength = aprilTagLayout.getFieldLength(); // ≈16.541 m
  public static final double fieldWidth = aprilTagLayout.getFieldWidth(); // ≈8.069 m

  /**
   * Medio largo del robot CON bumpers (m). Se usa para que el robot se pare pegado a una pared sin
   * chocar. VALOR SUPUESTO (~30 in de largo total): MÍDANLO.
   */
  public static final double robotHalfLengthWithBumpers = Units.inchesToMeters(15.0);

  // ----------------------------------- Hub -----------------------------------
  /** Centro del hub azul (centro del rango de las tags 18-21 y 24-27). */
  public static final Translation2d blueHubCenter = new Translation2d(4.626, 4.035);

  // ------------------------- Poses objetivo del robot -------------------------
  public static final class Poses {
    private Poses() {}

    /**
     * Distancia de disparo al centro del hub (m). Ajustar a la distancia donde su launcher encesta
     * mejor.
     */
    public static final double SHOOT_DISTANCE = 2.0;

    /**
     * Disparo frente al hub, del lado de nuestra zona, mirando hacia el hub (0°). Si el launcher
     * dispara por la PARTE TRASERA del robot, cambiar a Rotation2d.k180deg.
     */
    public static final Pose2d SHOOT_FRONT =
        new Pose2d(blueHubCenter.getX() - SHOOT_DISTANCE, blueHubCenter.getY(), Rotation2d.kZero);

    /**
     * Frente al OUTPOST azul (tags 29 y 30 en la pared, y ≈ 0.88 m), mirando a la pared (180°).
     * Verificar en el manual qué tags son outpost y cuáles torre antes de competir.
     */
    public static final Pose2d OUTPOST =
        new Pose2d(robotHalfLengthWithBumpers + 0.10, 0.882, Rotation2d.k180deg);

    /** Frente a la TORRE azul (tags 31 y 32, y ≈ 3.96 m), mirando a la pared (180°). */
    public static final Pose2d TOWER =
        new Pose2d(robotHalfLengthWithBumpers + 0.40, 3.962, Rotation2d.k180deg);
  }
}
