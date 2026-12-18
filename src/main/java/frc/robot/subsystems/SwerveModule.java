package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.Constants.SwerveConstants;
import frc.robot.subsystems.IOmodules.SwerveModuleIO;

/** Shared swerve module control used by both real hardware and Maple-Sim. */
public class SwerveModule {
    private final SwerveModuleIO io;
    private final PIDController turnPIDController;
    private final double absoluteEncoderOffsetDegrees;

    public SwerveModule(SwerveModuleIO io, double absoluteEncoderOffsetDegrees) {
        this.io = io;
        this.absoluteEncoderOffsetDegrees = absoluteEncoderOffsetDegrees;
        turnPIDController = new PIDController(
                SwerveConstants.kPTurn, SwerveConstants.kITurn, SwerveConstants.kDTurn);
        turnPIDController.enableContinuousInput(-Math.PI, Math.PI);
        resetEncoders();
    }

    public double getDrivePosition() {
        return io.getDrivePositionMeters();
    }

    public double getTurnPosition() {
        return io.getTurnPositionRadians();
    }

    public double getDriveVelocity() {
        return io.getDriveVelocityMetersPerSecond();
    }

    public double getRawAbsoluteEncoderDeg() {
        return io.getRawAbsoluteEncoderDegrees();
    }

    public double getAbsoluteEncoderRad() {
        double correctedDegrees = MathUtil.inputModulus(
                getRawAbsoluteEncoderDeg() - absoluteEncoderOffsetDegrees, -180.0, 180.0);
        return Math.toRadians(correctedDegrees);
    }

    public void resetEncoders() {
        io.resetDrivePosition();
        io.resetTurnPositionToAbsolute(getAbsoluteEncoderRad());
    }

    public SwerveModuleState getState() {
        return new SwerveModuleState(getDriveVelocity(), new Rotation2d(getTurnPosition()));
    }

    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(getDrivePosition(), new Rotation2d(getTurnPosition()));
    }

    public void setDesiredState(SwerveModuleState state) {
        if (Math.abs(state.speedMetersPerSecond) < 0.001) {
            stop();
            return;
        }

        state.optimize(getState().angle);
        io.setDriveOutput(state.speedMetersPerSecond / SwerveConstants.kMaxSpeed);
        io.setTurnOutput(turnPIDController.calculate(getTurnPosition(), state.angle.getRadians()));
    }

    public void stop() {
        io.stop();
    }
}
