package frc.robot.util;

import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;

/**
 * Único lugar donde se decide si hay que "voltear" coordenadas para la alianza ROJA.
 *
 * <p><b>Regla de todo el proyecto:</b> todas las posiciones de la cancha se escriben del lado AZUL
 * (origen WPILib en la esquina azul, X hacia la alianza roja). Si somos rojos, se voltean justo
 * antes de usarlas. Así cada punto se escribe UNA vez y sirve para las dos alianzas.
 *
 * <p>REBUILT (2026) tiene simetría ROTACIONAL (comprobado con las AprilTags oficiales: el hub azul
 * en (4.63, 4.03) rota 180° exactamente al hub rojo en (11.92, 4.03)). Voltear = girar 180° la
 * cancha alrededor del centro: x → largo − x, y → ancho − y, ángulo → ángulo + 180°. {@link
 * FlippingUtil} de PathPlanner ya hace eso (su modo por defecto es kRotational), y es la MISMA
 * función que PathPlanner usa al voltear rutas, así que código y rutas nunca se contradicen.
 */
public final class AllianceFlipUtil {
  private AllianceFlipUtil() {}

  /**
   * true si somos alianza ROJA. Si la DS todavía no manda la alianza (robot recién prendido, sin
   * FMS), se asume AZUL: es lo mismo que hace PathPlanner por defecto.
   */
  public static boolean shouldFlip() {
    return DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red;
  }

  /** Voltea una pose (posición + rotación) si somos rojos. */
  public static Pose2d apply(Pose2d bluePose) {
    return shouldFlip() ? FlippingUtil.flipFieldPose(bluePose) : bluePose;
  }

  /** Voltea un punto si somos rojos. */
  public static Translation2d apply(Translation2d bluePosition) {
    return shouldFlip() ? FlippingUtil.flipFieldPosition(bluePosition) : bluePosition;
  }

  /** Voltea un ángulo de cancha si somos rojos (en simetría rotacional: +180°). */
  public static Rotation2d apply(Rotation2d blueRotation) {
    return shouldFlip() ? FlippingUtil.flipFieldRotation(blueRotation) : blueRotation;
  }
}
