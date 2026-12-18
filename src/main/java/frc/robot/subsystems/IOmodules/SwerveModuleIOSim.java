package frc.robot.subsystems.IOmodules;

import edu.wpi.first.math.MathUtil;

import static edu.wpi.first.units.Units.Volts;
import org.ironmaple.simulation.drivesims.SwerveModuleSimulation;
import org.ironmaple.simulation.motorsims.SimulatedMotorController;

/** Maple-Sim implementation for one swerve module. */
public class SwerveModuleIOSim implements SwerveModuleIO {
    private static final double NOMINAL_VOLTAGE = 12.0;

    private final SwerveModuleSimulation moduleSimulation;
    private final SimulatedMotorController.GenericMotorController driveMotor;
    private final SimulatedMotorController.GenericMotorController turnMotor;
    private final double encoderOffsetDegrees;

    public SwerveModuleIOSim(
            SwerveModuleSimulation moduleSimulation,
            double encoderOffsetDegrees) {
        this.moduleSimulation = moduleSimulation;
        this.encoderOffsetDegrees = encoderOffsetDegrees;
        driveMotor = moduleSimulation.useGenericMotorControllerForDrive()
                .withCurrentLimit(edu.wpi.first.units.Units.Amps.of(60));
        turnMotor = moduleSimulation.useGenericControllerForSteer()
                .withCurrentLimit(edu.wpi.first.units.Units.Amps.of(20));
    }

    @Override
    public double getDrivePositionMeters() {
        return moduleSimulation.getDriveWheelFinalPosition().in(edu.wpi.first.units.Units.Radians)
                * moduleSimulation.config.WHEEL_RADIUS.in(edu.wpi.first.units.Units.Meters);
    }

    @Override
    public double getDriveVelocityMetersPerSecond() {
        return moduleSimulation.getDriveWheelFinalSpeed()
                .in(edu.wpi.first.units.Units.RadiansPerSecond)
                * moduleSimulation.config.WHEEL_RADIUS.in(edu.wpi.first.units.Units.Meters);
    }

    @Override
    public double getTurnPositionRadians() {
        return moduleSimulation.getSteerAbsoluteFacing().getRadians();
    }

    @Override
    public double getRawAbsoluteEncoderDegrees() {
        // Return the sensor value after the configured inversion, matching the real IO contract.
        return MathUtil.inputModulus(
                Math.toDegrees(getTurnPositionRadians()) + encoderOffsetDegrees, 0.0, 360.0);
    }

    @Override
    public void setDriveOutput(double output) {
        driveMotor.requestVoltage(Volts.of(MathUtil.clamp(output, -1.0, 1.0) * NOMINAL_VOLTAGE));
    }

    @Override
    public void setTurnOutput(double output) {
        turnMotor.requestVoltage(Volts.of(MathUtil.clamp(output, -1.0, 1.0) * NOMINAL_VOLTAGE));
    }

    @Override
    public void resetDrivePosition() {
        // Maple-Sim starts the simulated wheel encoder at zero.
    }

    @Override
    public void resetTurnPositionToAbsolute(double positionRadians) {
        // Steering angle is read directly from the simulated absolute encoder.
    }

    @Override
    public void stop() {
        setDriveOutput(0.0);
        setTurnOutput(0.0);
    }
}
