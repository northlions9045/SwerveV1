package frc.robot.subsystems.IOmodules;

import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.geometry.Rotation2d;

public class SwerveGyroIOReal implements SwerveGyroIO {
    private final Pigeon2 gyro;

    public SwerveGyroIOReal(int canId) {
        gyro = new Pigeon2(canId);
    }

    @Override
    public Rotation2d getRotation2d() {
        return gyro.getRotation2d();
    }

    @Override
    public double getAngleDegrees() {
        return gyro.getYaw().getValueAsDouble();
    }

    @Override
    public void reset() {
        gyro.reset();
    }
}
