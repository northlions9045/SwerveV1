package frc.robot.subsystems.IOmodules;

/** Hardware-independent inputs and outputs for one swerve module. */
public interface SwerveModuleIO {
    double getDrivePositionMeters();
    double getDriveVelocityMetersPerSecond();
    double getTurnPositionRadians();
    double getRawAbsoluteEncoderDegrees();

    void setDriveOutput(double output);
    void setTurnOutput(double output);
    void resetDrivePosition();
    void resetTurnPositionToAbsolute(double positionRadians);
    void stop();
}
