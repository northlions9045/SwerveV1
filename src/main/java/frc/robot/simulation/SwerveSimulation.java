package frc.robot.simulation;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.COTS;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
import org.ironmaple.simulation.drivesims.configs.SwerveModuleSimulationConfig;


public class SwerveSimulation {
    private final SwerveDriveSimulation driveSimulation;

    public SwerveSimulation() {
        var moduleConfig = new SwerveModuleSimulationConfig(
                DCMotor.getNEO(1),       // motor de drive
                DCMotor.getNEO(1),       // motor de steering — ajuste se for outro
                6.75,                    // redução de drive MK4i L2
                150.0 / 7.0,             // redução de steering
                Units.Volts.of(0.1),     // atrito estimado do drive
                Units.Volts.of(0.1),     // atrito estimado do steering
                Units.Inches.of(2),      // raio da roda de 4"
                Units.KilogramSquareMeters.of(0.03), // estimativa de MOI do steering
                1.2                      // COF estimado
        );

        var config = DriveTrainSimulationConfig.Default()
                .withRobotMass(Units.Kilograms.of(15.0))
                .withGyro(COTS.ofPigeon2())
                .withSwerveModule(moduleConfig)
                // Ajuste para a distância entre centros das rodas do seu robô:
                .withTrackLengthTrackWidth(Units.Inches.of(24), Units.Inches.of(24))
                // Ajuste para o tamanho externo dos bumpers:
                .withBumperSize(Units.Inches.of(30), Units.Inches.of(30));

        driveSimulation = new SwerveDriveSimulation(
                config,
                new Pose2d(3, 3, new Rotation2d())
        );

        SimulatedArena.getInstance().addDriveTrainSimulation(driveSimulation);
    }

    public SwerveDriveSimulation getDriveSimulation() {
        return driveSimulation;
    }

    public org.ironmaple.simulation.drivesims.SwerveModuleSimulation[] getModuleSimulations() {
        return driveSimulation.getModules();
    }

    public org.ironmaple.simulation.drivesims.GyroSimulation getGyroSimulation() {
        return driveSimulation.getGyroSimulation();
    }

    public void update() {
        SimulatedArena.getInstance().simulationPeriodic();
    }
}
