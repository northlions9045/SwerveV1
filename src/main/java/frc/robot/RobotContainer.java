

package frc.robot;

import java.util.List;

import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.math.trajectory.TrajectoryConfig;
import edu.wpi.first.math.trajectory.TrajectoryGenerator;
import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.SwerveControllerCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj2.command.RunCommand;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.SwerveCommand;
import frc.robot.subsystems.SwerveSubsystem;
import frc.robot.simulation.SwerveSimulation;
import frc.robot.Limelight.LimelightHelpers;
import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class RobotContainer {
  
  

  private final SwerveSubsystem swerve;

  private final Joystick driverJoytick = new Joystick(OperatorConstants.kDriverControllerPort);

  private final SendableChooser<Command> autoChooser;
  private final ShuffleboardTab AutoChooser = Shuffleboard.getTab("AutoChooser");

  


  

    


  
  

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer(SwerveSimulation swerveSimulation) {

    swerve = new SwerveSubsystem(swerveSimulation);

    autoChooser = AutoBuilder.buildAutoChooser();
  
    AutoChooser.add("Auto Chooser", autoChooser);

    


    swerve.setDefaultCommand(new SwerveCommand(
                swerve,
                () -> -driverJoytick.getRawAxis(OperatorConstants.kDriverYAxis),
                () -> -driverJoytick.getRawAxis(OperatorConstants.kDriverXAxis),
                () -> -driverJoytick.getRawAxis(OperatorConstants.kDriverRotAxis),
                () -> OperatorConstants.fielRelative));
    
    
    configureButtonBindings();
  }

  

  
  private void configureButtonBindings() {
    new JoystickButton(driverJoytick, 2)
            .onTrue(new InstantCommand(() -> swerve.zeroHeading()));

    // Segure o botão 5 para alinhar com a AprilTag.
    new Trigger(() -> driverJoytick.getRawButton(5))
            .whileTrue(new RunCommand(() -> {
                String limelightName = "limelight";

                if (!LimelightHelpers.getTV(limelightName)) {
                    swerve.driveRobotRelative(new ChassisSpeeds());
                    return;
                }

                double[] tagPose = NetworkTableInstance.getDefault()
                        .getTable(limelightName)
                        .getEntry("targetpose_robotspace")
                        .getDoubleArray(new double[0]);

                // A pose precisa ter pelo menos X e Y.
                // Se estiver ausente ou inválida, mantenha o robô parado.
                if (tagPose.length < 2 || tagPose[0] <= 0.15) {
                    swerve.driveRobotRelative(new ChassisSpeeds());
                    return;
                }

                double tx = LimelightHelpers.getTX(limelightName);

                // X: distância à tag, em metros.
                // Ajuste 0.80 m para a distância que deseja manter.
                double erroDistancia = tagPose[0] - 0.80;

                // Y: posição lateral da tag. Y positivo da tag é para a direita.
                double erroLateral = tagPose[1];

                double velocidadeX = Math.abs(erroDistancia) < 0.05
                        ? 0.0
                        : MathUtil.clamp(0.8 * erroDistancia, -0.6, 0.6);

                double velocidadeY = Math.abs(erroLateral) < 0.05
                        ? 0.0
                        : MathUtil.clamp(-0.8 * erroLateral, -0.5, 0.5);

                double velocidadeGiro = Math.abs(tx) < 1.5
                        ? 0.0
                        : MathUtil.clamp(-0.025 * tx, -0.7, 0.7);

                swerve.driveRobotRelative(new ChassisSpeeds(
                        velocidadeX,
                        velocidadeY,
                        velocidadeGiro));
            }, swerve));
  }

  


    



  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }


}






  
  
