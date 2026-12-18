package frc.robot.subsystems.IOmodules;

import edu.wpi.first.math.geometry.Rotation2d;

public interface SwerveGyroIO {
    Rotation2d getRotation2d();
    double getAngleDegrees();
    void reset();
}
