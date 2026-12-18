package frc.robot.subsystems.IOmodules;

import edu.wpi.first.math.geometry.Rotation2d;

import org.ironmaple.simulation.drivesims.GyroSimulation;

public class SwerveGyroIOSim implements SwerveGyroIO {
    private final GyroSimulation gyroSimulation;

    public SwerveGyroIOSim(GyroSimulation gyroSimulation) {
        this.gyroSimulation = gyroSimulation;
    }

    @Override
    public Rotation2d getRotation2d() {
        return gyroSimulation.getGyroReading();
    }

    @Override
    public double getAngleDegrees() {
        return getRotation2d().getDegrees();
    }

    @Override
    public void reset() {
        gyroSimulation.setRotation(new Rotation2d());
    }
}
