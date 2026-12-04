package frc.robot.commands;

import java.util.function.Supplier;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.SwerveConstants;
import frc.robot.subsystems.SwerveSubsystem;
import edu.wpi.first.math.kinematics.SwerveModuleState;

public class SwerveCommand extends Command{
    private final SwerveSubsystem swerve;
    private final Supplier<Double> xSpdFunction, ySpdFunction, turnSpdFunction;
    private final Supplier<Boolean> fieldOrientedFunction;
    private final SlewRateLimiter xLimiter, yLimiter, turnLimiter;

    public SwerveCommand(SwerveSubsystem swerve, 
    Supplier<Double> xSpdFunction,
    Supplier<Double> ySpdFunction,
    Supplier<Double> turnSpdFunction,
    Supplier<Boolean> fieldOrientedFunction) {
        this.swerve = swerve;
        this.xSpdFunction = xSpdFunction;
        this.ySpdFunction = ySpdFunction;
        this.turnSpdFunction = turnSpdFunction;
        this.fieldOrientedFunction = fieldOrientedFunction;
        this.xLimiter = new SlewRateLimiter(SwerveConstants.kMaxAcceleration);
        this.yLimiter = new SlewRateLimiter(SwerveConstants.kMaxAcceleration);
    this.turnLimiter = new SlewRateLimiter(SwerveConstants.kMaxAngularAcceleration);
        addRequirements(swerve);
        
    }

     @Override
  public void initialize() {}

  @Override
  public void execute() {
    double xSpeed = xSpdFunction.get();
    double ySpeed = ySpdFunction.get();
    double turnSpeed = turnSpdFunction.get();
    
    xSpeed = Math.abs(xSpeed) > SwerveConstants.kDeadband ? xSpeed : 0.0;
    ySpeed = Math.abs(ySpeed) > SwerveConstants.kDeadband ? ySpeed : 0.0;
    turnSpeed = Math.abs(turnSpeed) > SwerveConstants.kDeadband ? turnSpeed : 0.0;

    xSpeed = xLimiter.calculate(xSpeed) * SwerveConstants.kMaxSpeed;
    ySpeed = yLimiter.calculate(ySpeed) * SwerveConstants.kMaxSpeed;
    turnSpeed = turnLimiter.calculate(turnSpeed) * SwerveConstants.kMaxAngularSpeed;

    ChassisSpeeds chassisSpeeds;
    
    if (fieldOrientedFunction.get()) {
        chassisSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(
             xSpeed, ySpeed, turnSpeed, swerve.getRotation2d());
    } else {
        chassisSpeeds = new ChassisSpeeds(xSpeed, ySpeed, turnSpeed);
    }

    SwerveModuleState[] moduleStates =  SwerveConstants.kDriveKinematics.toSwerveModuleStates(chassisSpeeds);

    swerve.setModuleStates(moduleStates);
  }

  @Override
  public void end(boolean interrupted) {
    swerve.stopModules();
  }

  @Override
  public boolean isFinished() {
    return false;
  }


    
}
