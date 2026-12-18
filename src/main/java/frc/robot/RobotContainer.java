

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
                    double vx = -driverJoytick.getRawAxis(OperatorConstants.kDriverXAxis)
                            * SwerveConstants.kMaxSpeed * 0.2;
                    double vy = 0.0;

                    double omega = 0.0; //base do giro

                    String limelightName = "limelight";

                    if (LimelightHelpers.getTV(limelightName)) {
                        
                        double tx = LimelightHelpers.getTX(limelightName); // localização pela localização horizontal da tag

                        omega = Math.abs(tx) < 1.5 // movimentação de giro
                                ? 0.0
                                : MathUtil.clamp(0.007 * tx, -0.7, 0.7);
                    }

                    swerve.driveRobotRelative(new ChassisSpeeds(vx, vy, omega));
                }, swerve));

    new Trigger(() -> driverJoytick.getRawButton(6))
                .whileTrue(new RunCommand(() -> {
                    double vx = 0.0;
                    double vy = -driverJoytick.getRawAxis(OperatorConstants.kDriverYAxis)
                            * SwerveConstants.kMaxSpeed * 0.2;

                    double omega = 0.0; //base do giro

                    String limelightName = "limelight";

                    if (LimelightHelpers.getTV(limelightName)) {
                        double ty = LimelightHelpers.getTY(limelightName); //movimentação pela localização da vertical da tag
                        
                        double tyDesejado = 6.0; // erro de  acordo com a localização do local ideal do tx
                        double erroTy = ty - tyDesejado;


                        vx = Math.abs(erroTy) < 2.0 // movimentaçaõ das swerves frente, trás
                                ? 0.0
                                : MathUtil.clamp(0.007 * erroTy, -0.5, 0.5);



                        
                    }

                    swerve.driveRobotRelative(new ChassisSpeeds(vx, vy, omega));
                }, swerve));

              }

              
    

  

  


    



  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }


}






  
  
