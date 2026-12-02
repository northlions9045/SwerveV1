package frc.robot.subsystems;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.ResetMode;
import com.revrobotics.PersistMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.AnalogInput;
import frc.robot.Constants.SwerveConstants;

public class SwerveModule {
     private final SparkMax driveMotor;
     private final SparkMax turnMotor;

     private final RelativeEncoder driveEncoder;
     private final RelativeEncoder turnEncoder;

     private final PIDController turnPIDController;

     private final AnalogInput absoluteEncoder;
     private final boolean absoluteEncoderInverted;
     private final double absoluteEncoderOffset;

     public SwerveModule(int driveMotorID, int turnMotorID, boolean driveMotorInverted, boolean turnMotorInverted,
      int AbsoluteEncoderID, double absoluteEncoderOffset, boolean absoluteEncoderInverted) {

          this.absoluteEncoderOffset = absoluteEncoderOffset;
          this.absoluteEncoderInverted = absoluteEncoderInverted;
          absoluteEncoder = new AnalogInput(AbsoluteEncoderID);

          driveMotor = new SparkMax(driveMotorID, MotorType.kBrushless);
          turnMotor = new SparkMax(turnMotorID, MotorType.kBrushless);

          driveEncoder = driveMotor.getEncoder();
          turnEncoder = turnMotor.getEncoder();

          double drivePositionFactor = (Math.PI * SwerveConstants.kWheelDiameterMeters) / SwerveConstants.kDriveGearRatio;
          double turnPositionFactor = (2.0 * Math.PI) / SwerveConstants.kTurnGearRatio;
    
          SparkMaxConfig driveConfig = new SparkMaxConfig();
          driveConfig.inverted(driveMotorInverted);
          driveConfig.encoder.positionConversionFactor(drivePositionFactor).velocityConversionFactor(drivePositionFactor / 60.0);
          
          
          SparkMaxConfig turnConfig = new SparkMaxConfig();
          turnConfig.inverted(turnMotorInverted);
          turnConfig.encoder.positionConversionFactor(turnPositionFactor).velocityConversionFactor(turnPositionFactor / 60.0);

          driveMotor.configure( driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
          turnMotor.configure(turnConfig, ResetMode.kResetSafeParameters,  PersistMode.kPersistParameters);
          
          turnPIDController = new PIDController(SwerveConstants.kPTurn, SwerveConstants.kITurn, SwerveConstants.kDTurn);



     }

}
