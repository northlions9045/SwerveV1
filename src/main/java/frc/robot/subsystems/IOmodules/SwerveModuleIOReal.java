package frc.robot.subsystems.IOmodules;

import com.ctre.phoenix6.hardware.CANcoder;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.MathUtil;
import frc.robot.Constants.SwerveConstants;

/** Real hardware implementation for Spark MAX motors and a Phoenix 6 CANcoder. */
public class SwerveModuleIOReal implements SwerveModuleIO {
    private final SparkMax driveMotor;
    private final SparkMax turnMotor;
    private final RelativeEncoder driveEncoder;
    private final RelativeEncoder turnEncoder;
    private final CANcoder absoluteEncoder;
    private final boolean absoluteEncoderInverted;

    private final double drivePositionFactor =
            (Math.PI * SwerveConstants.kWheelDiameterMeters) / SwerveConstants.kDriveGearRatio;
    private final double turnPositionFactor = (2.0 * Math.PI) / SwerveConstants.kTurnGearRatio;

    public SwerveModuleIOReal(
            int driveMotorID,
            int turnMotorID,
            boolean driveMotorInverted,
            boolean turnMotorInverted,
            int absoluteEncoderID,
            boolean absoluteEncoderInverted) {
        this.absoluteEncoderInverted = absoluteEncoderInverted;
        absoluteEncoder = new CANcoder(absoluteEncoderID);
        driveMotor = new SparkMax(driveMotorID, MotorType.kBrushless);
        turnMotor = new SparkMax(turnMotorID, MotorType.kBrushless);
        driveEncoder = driveMotor.getEncoder();
        turnEncoder = turnMotor.getEncoder();

        SparkMaxConfig driveConfig = new SparkMaxConfig();
        driveConfig.inverted(driveMotorInverted);
        driveConfig.encoder.positionConversionFactor(drivePositionFactor)
                .velocityConversionFactor(drivePositionFactor / 60.0);

        driveConfig.openLoopRampRate(SwerveConstants.kOpenLoopRampRateDrive);

        SparkMaxConfig turnConfig = new SparkMaxConfig();
        turnConfig.inverted(turnMotorInverted);
        turnConfig.encoder.positionConversionFactor(turnPositionFactor)
                .velocityConversionFactor(turnPositionFactor / 60.0);

        turnConfig.openLoopRampRate(SwerveConstants.kOpenLoopRampRateTurn);

        driveMotor.configure(driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        turnMotor.configure(turnConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public double getDrivePositionMeters() {
        return driveEncoder.getPosition();
    }

    @Override
    public double getDriveVelocityMetersPerSecond() {
        return driveEncoder.getVelocity();
    }

    @Override
    public double getTurnPositionRadians() {
        return turnEncoder.getPosition();
    }

    @Override
    public double getRawAbsoluteEncoderDegrees() {
        double degrees = absoluteEncoder.getAbsolutePosition().getValueAsDouble() * 360.0;
        if (absoluteEncoderInverted) {
            degrees = -degrees;
        }
        return MathUtil.inputModulus(degrees, 0.0, 360.0);
    }

    @Override
    public void setDriveOutput(double output) {
        driveMotor.set(MathUtil.clamp(output, -1.0, 1.0));
    }

    @Override
    public void setTurnOutput(double output) {
        turnMotor.set(MathUtil.clamp(output, -1.0, 1.0));
    }

    @Override
    public void resetDrivePosition() {
        driveEncoder.setPosition(0.0);
    }

    @Override
    public void resetTurnPositionToAbsolute(double positionRadians) {
        turnEncoder.setPosition(positionRadians);
    }

    @Override
    public void stop() {
        driveMotor.set(0.0);
        turnMotor.set(0.0);
    }
}
