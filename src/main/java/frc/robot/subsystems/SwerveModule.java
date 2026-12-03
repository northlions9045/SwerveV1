package frc.robot.subsystems;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.ResetMode;
import com.revrobotics.PersistMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import com.ctre.phoenix6.hardware.CANcoder;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotController;
import frc.robot.Constants.SwerveConstants;
import edu.wpi.first.math.kinematics.SwerveModulePosition;

public class SwerveModule {
     private final SparkMax driveMotor;
     private final SparkMax turnMotor;

     private final RelativeEncoder driveEncoder;
     private final RelativeEncoder turnEncoder;

     private final PIDController turnPIDController;

     private final CANcoder absoluteEncoder;
     private final boolean absoluteEncoderInverted;
     private final double absoluteEncoderOffset;

     

     public SwerveModule(int driveMotorID, int turnMotorID, boolean driveMotorInverted, boolean turnMotorInverted,
      int AbsoluteEncoderID, double absoluteEncoderOffset, boolean absoluteEncoderInverted) {

          this.absoluteEncoderOffset = absoluteEncoderOffset;
          this.absoluteEncoderInverted = absoluteEncoderInverted;
          absoluteEncoder = new CANcoder(AbsoluteEncoderID);

          driveMotor = new SparkMax(driveMotorID, MotorType.kBrushless);
          turnMotor = new SparkMax(turnMotorID, MotorType.kBrushless);

          driveEncoder = driveMotor.getEncoder();
          turnEncoder = turnMotor.getEncoder();

          double drivePositionFactor = (Math.PI * SwerveConstants.kWheelDiameterMeters) / SwerveConstants.kDriveGearRatio;
          double turnPositionFactor = (2.0 * Math.PI) / SwerveConstants.kTurnGearRatio;
          double driveVelocityFactor = (drivePositionFactor / 60.0);
          double turnVelocityFactor = (turnPositionFactor / 60.0);
    
          SparkMaxConfig driveConfig = new SparkMaxConfig();
          driveConfig.inverted(driveMotorInverted);
          driveConfig.encoder.positionConversionFactor(drivePositionFactor).velocityConversionFactor(driveVelocityFactor);
          
          
          SparkMaxConfig turnConfig = new SparkMaxConfig();
          turnConfig.inverted(turnMotorInverted);
          turnConfig.encoder.positionConversionFactor(turnPositionFactor).velocityConversionFactor(turnVelocityFactor);

          driveMotor.configure( driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
          turnMotor.configure(turnConfig, ResetMode.kResetSafeParameters,  PersistMode.kPersistParameters);
          
          turnPIDController = new PIDController(SwerveConstants.kPTurn, SwerveConstants.kITurn, SwerveConstants.kDTurn);
          turnPIDController.enableContinuousInput(-Math.PI, Math.PI);

          resetEncoders();
     }
     public double getDrivePosition() {
          return driveEncoder.getPosition();
     }
     public double getTurnPosition() {
          return turnEncoder.getPosition();
     }
     public double getDriveVelocity() {
          return driveEncoder.getVelocity();
     }
     public double getTurnVelocity() {
          return turnEncoder.getVelocity();
     }
     public double getRawAbsoluteEncoderDeg() {

     double rotations = absoluteEncoder.getAbsolutePosition().getValueAsDouble();
     double angle = rotations * 360.0;
     if (absoluteEncoderInverted) {
        angle = -angle;
    }

    return MathUtil.inputModulus(angle, 0.0, 360.0);
}

     public double getAbsoluteEncoderRad() {
         double correctedDegrees = getRawAbsoluteEncoderDeg() - absoluteEncoderOffset;

    correctedDegrees = MathUtil.inputModulus(correctedDegrees, -180.0, 180.0);

    return Math.toRadians(correctedDegrees);
     
     }

     public void resetEncoders() {
          driveEncoder.setPosition(0);
          turnEncoder.setPosition(getAbsoluteEncoderRad());
     }
     
     public SwerveModuleState getState() {
          return new SwerveModuleState(getDriveVelocity(), new Rotation2d(getTurnPosition()));

     }
     public void setDesiredState(SwerveModuleState state) {
          if (Math.abs(state.speedMetersPerSecond) < 0.001) {
               stop();
               return;
          }

          state.optimize(getState().angle);
          driveMotor.set(state.speedMetersPerSecond / SwerveConstants.kMaxSpeed);
          turnMotor.set(turnPIDController.calculate(getTurnPosition(), state.angle.getRadians()));

     }

     public SwerveModulePosition getPosition() {
          return new SwerveModulePosition(
               driveEncoder.getPosition(),
               new Rotation2d(getTurnPosition())
    );
}

     public void stop() {
          driveMotor.set(0);
          turnMotor.set(0);   
     }



}
