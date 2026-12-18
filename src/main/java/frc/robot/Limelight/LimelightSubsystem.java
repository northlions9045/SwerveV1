package frc.robot.Limelight;


import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class LimelightSubsystem extends SubsystemBase {

    private final NetworkTable table;

    // Distância desejada: o RobotContainer passará esse valor ao método.
    private static final double DISTANCE_TOLERANCE_METERS = 0.05;
    private static final double LATERAL_TOLERANCE_METERS = 0.04;
    private static final double TX_TOLERANCE_DEGREES = 1.5;

    // Ganhos e limites iniciais. Ajuste testando em baixa velocidade.
    private static final double DISTANCE_KP = 0.8;
    private static final double LATERAL_KP = 0.8;
    private static final double ROTATION_KP = 0.025;

    private static final double MAX_FORWARD_SPEED = 0.4; // m/s
    private static final double MAX_LATERAL_SPEED = 0.3; // m/s
    private static final double MAX_ROTATION_SPEED = 0.7; // rad/s

    public LimelightSubsystem() {
        // Mantém o nome da tabela que você já usa no código.
        table = NetworkTableInstance.getDefault().getTable("limelight");
    }



    @Override
    public void periodic() {
        boolean targetVisible = table.getEntry("tv").getDouble(0.0) >= 1.0;
        double[] tagPose = table.getEntry("targetpose_robotspace")
                .getDoubleArray(new double[0]);

        SmartDashboard.putBoolean("Limelight/Target Visible", targetVisible);

        if (targetVisible && tagPose.length >= 6) {
            double distanciaMedida = tagPose[0];
            

            SmartDashboard.putNumber(
                    "Limelight/Distancia medida m", distanciaMedida);
            
        }
    }

    /**
     * Calcula as velocidades para aproximar, centralizar e girar em direção à tag.
     *
     * @param desiredDistanceMeters distância desejada da tag, em metros
     * @return velocidades relativas ao robô
     */
    public ChassisSpeeds getAlignmentSpeeds(double desiredDistanceMeters) {
        boolean targetVisible = table.getEntry("tv").getDouble(0.0) >= 1.0;
        double[] tagPose = table.getEntry("targetpose_robotspace")
                .getDoubleArray(new double[0]);

        // Sem tag ou sem uma pose 3D válida: não pedir movimento.
        if (!targetVisible || tagPose.length < 6) {
            publishTelemetry(false, tagPose, 0.0, 0.0, 0.0);
            return new ChassisSpeeds();
        }

        double forwardDistance = tagPose[0]; // metros; positivo = tag à frente
        double lateralOffset = tagPose[1];   // metros; positivo = tag à direita
        double txDegrees = table.getEntry("txnc").getDouble(0.0);

        double distanceError = forwardDistance - desiredDistanceMeters;
        double lateralError = lateralOffset; // alvo lateral: centro da tag alinhado ao robô

        double vx = Math.abs(distanceError) < DISTANCE_TOLERANCE_METERS
                ? 0.0
                : MathUtil.clamp(
                        DISTANCE_KP * distanceError,
                        -MAX_FORWARD_SPEED,
                        MAX_FORWARD_SPEED);

        // Limelight considera lateral positivo para a direita.
        // WPILib considera velocidade Y positiva para a esquerda.
        double vy = Math.abs(lateralError) < LATERAL_TOLERANCE_METERS
                ? 0.0
                : MathUtil.clamp(
                        -LATERAL_KP * lateralError,
                        -MAX_LATERAL_SPEED,
                        MAX_LATERAL_SPEED);

        // tx positivo significa tag à direita; a correção inicial gira à direita.
        double omega = Math.abs(txDegrees) < TX_TOLERANCE_DEGREES
                ? 0.0
                : MathUtil.clamp(
                        -ROTATION_KP * txDegrees,
                        -MAX_ROTATION_SPEED,
                        MAX_ROTATION_SPEED);

        publishTelemetry(true, tagPose, vx, vy, omega);
        return new ChassisSpeeds(vx, vy, omega);
    }





    public ChassisSpeeds getRotationAlignmentSpeeds() {
    boolean targetVisible = table.getEntry("tv").getDouble(0.0) >= 1.0;

    if (!targetVisible) {
        return new ChassisSpeeds();
    }

    double txDegrees = table.getEntry("txnc").getDouble(0.0);

    double omega = Math.abs(txDegrees) < TX_TOLERANCE_DEGREES
            ? 0.0
            : MathUtil.clamp(
                    ROTATION_KP * txDegrees,
                    -MAX_ROTATION_SPEED,
                    MAX_ROTATION_SPEED);

    return new ChassisSpeeds(0.0, 0.0, omega);
    }



    public ChassisSpeeds getDistanceAlignmentSpeeds(double desiredDistanceMeters) {
        boolean targetVisible = table.getEntry("tv").getDouble(0.0) >= 1.0;
        double[] tagPose = table.getEntry("targetpose_robotspace")
                .getDoubleArray(new double[0]);

        if (!targetVisible || tagPose.length < 6) {
            return new ChassisSpeeds();
        }

        double distanciaMedida = tagPose[0];
       

        double distanceError = distanciaMedida- desiredDistanceMeters;

        

        double vx = Math.abs(distanceError) < DISTANCE_TOLERANCE_METERS
                ? 0.0
                : MathUtil.clamp(
                        DISTANCE_KP * distanceError,
                        -MAX_FORWARD_SPEED,
                        MAX_FORWARD_SPEED);

        return new ChassisSpeeds(vx, 0.0, 0.0);
    }

    public ChassisSpeeds getTyAlignmentSpeeds(double tyDesejadoGraus) {
        boolean targetVisible = table.getEntry("tv").getDouble(0.0) >= 1.0;

        if (!targetVisible) {
            return new ChassisSpeeds();
        }

        double tyDegrees = table.getEntry("ty").getDouble(0.0);
        double erroTy = tyDegrees - tyDesejadoGraus;

        // Comece devagar. O sinal pode precisar ser invertido no teste.
        double vx = Math.abs(erroTy) < 1.0
                ? 0.0
                : MathUtil.clamp(
                        -0.03 * erroTy,
                        -0.3,
                        0.3);

        SmartDashboard.putNumber("Limelight/TY graus", tyDegrees);
        SmartDashboard.putNumber("Limelight/TY desejado graus", tyDesejadoGraus);
        SmartDashboard.putNumber("Limelight/Erro TY graus", erroTy);
        SmartDashboard.putNumber("Limelight/Alinhamento TY vx mps", vx);

        return new ChassisSpeeds(vx, 0.0, 0.0);
    }

    private void publishTelemetry(
            boolean targetVisible,
            double[] tagPose,
            double vx,
            double vy,
            double omega) {
        SmartDashboard.putBoolean("Limelight/Target Visible", targetVisible);
        SmartDashboard.putNumber("Limelight/Align vx mps", vx);
        SmartDashboard.putNumber("Limelight/Align vy mps", vy);
        SmartDashboard.putNumber("Limelight/Align omega radps", omega);

        if (tagPose.length >= 2) {
            SmartDashboard.putNumber("Limelight/Distance Forward m", tagPose[0]);
            SmartDashboard.putNumber("Limelight/Lateral Offset m", tagPose[1]);
        }
    }
}