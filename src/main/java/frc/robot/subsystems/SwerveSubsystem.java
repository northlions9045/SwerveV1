package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.BackLeft;
import frc.robot.Constants.BackRight;
import frc.robot.Constants.FrontLeft;
import frc.robot.Constants.FrontRight;
import frc.robot.Constants.SwerveConstants;

import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.wpilibj.DriverStation;

import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;


public class SwerveSubsystem extends SubsystemBase {

    

    private final SwerveModule frontLeft = new SwerveModule(
        FrontLeft.kFLDriveMotorID,
        FrontLeft.kFLTurnMotorID,
        FrontLeft.kFLDriveMotorInverted,
        FrontLeft.kFLTurnMotorInverted,
        FrontLeft.kFLAbsoluteEncoderID,
        FrontLeft.kFLAbsoluteEncoderOffset,
        FrontLeft.kFLAbsoluteEncoderInverted);

    private final SwerveModule frontRight = new SwerveModule(
        FrontRight.kFRDriveMotorID,
        FrontRight.kFRTurnMotorID,
        FrontRight.kFRDriveMotorInverted,
        FrontRight.kFRTurnMotorInverted,
        FrontRight.kFRAbsoluteEncoderID,
        FrontRight.kFRAbsoluteEncoderOffset,
        FrontRight.kFRAbsoluteEncoderInverted);
    private final SwerveModule backLeft = new SwerveModule(
        BackLeft.kBLDriveMotorID,
        BackLeft.kBLTurnMotorID,
        BackLeft.kBLDriveMotorInverted,
        BackLeft.kBLTurnMotorInverted,
        BackLeft.kBLAbsoluteEncoderID,
        BackLeft.kBLAbsoluteEncoderOffset,
        BackLeft.kBLAbsoluteEncoderInverted);
    private final SwerveModule backRight = new SwerveModule(
        BackRight.kBRDriveMotorID,
        BackRight.kBRTurnMotorID,
        BackRight.kBRDriveMotorInverted,
        BackRight.kBRTurnMotorInverted,
        BackRight.kBRAsoluteEncoderID,
        BackRight.kBRAbsoluteEncoderOffset,
        BackRight.kBRAbsoluteEncoderInverted);

    private Pigeon2 gyro = new Pigeon2(SwerveConstants.kGyroID);
    private final SwerveDriveOdometry odometry;
    private final Field2d field = new Field2d();
    
    private final ShuffleboardTab robotHeadingTab = Shuffleboard.getTab("Robot Heading");
    private final GenericEntry robotHeadingEntry = robotHeadingTab.add("Robot Heading", 0).getEntry();
    private final ShuffleboardTab encoderTab =
    Shuffleboard.getTab("Absolute Encoders");
    
    

    private final GenericEntry frontLeftEncoderEntry = // entradas para enviar ao shuffleboard
        encoderTab.add("Front Left", 0).getEntry();
    private final GenericEntry frontRightEncoderEntry =
        encoderTab.add("Front Right", 0).getEntry();
    private final GenericEntry backLeftEncoderEntry =
        encoderTab.add("Back Left", 0).getEntry();
    private final GenericEntry backRightEncoderEntry =
        encoderTab.add("Back Right", 0).getEntry();

    public SwerveSubsystem() {

        SmartDashboard.putData("Field", field);

        odometry = new SwerveDriveOdometry(
            SwerveConstants.kDriveKinematics,
            getRotation2d(),
            getModulePositions()
            );

            configurePathPlanner();
        

        
        new Thread(() -> {
        
        try {
            Thread.sleep(1000);
        } catch (Exception e) {
            zeroHeading();
        }
    }).start();
    }

    private SwerveModulePosition[] getModulePositions() {
        return new SwerveModulePosition[] {
            frontLeft.getPosition(),
            frontRight.getPosition(),
            backLeft.getPosition(),
            backRight.getPosition()
        };
    }

    private void configurePathPlanner() {
    // configuração do AutoBuilder

        try {
            RobotConfig config = RobotConfig.fromGUISettings();

            AutoBuilder.configure(
                this::getPose,
                this::resetPose,
                this::getRobotRelativeSpeeds,
                (speeds, feedforwards) -> driveRobotRelative(speeds),
                new PPHolonomicDriveController(
                    new PIDConstants(5.0, 0.0, 0.0), // PID de deslocamento
                    new PIDConstants(5.0, 0.0, 0.0)  // PID de rotação
                ),
                config,
                () -> DriverStation.getAlliance()
                    .map(alliance -> alliance == DriverStation.Alliance.Red)
                    .orElse(false),
                this
            );
        } catch (Exception e) {
            throw new RuntimeException("Não foi possível carregar o RobotConfig do PathPlanner", e);
        }
    }
    
    
    public void zeroHeading() {
        gyro.reset();
    }

    public double getAngle() {
        return gyro.getYaw().getValueAsDouble();
    }

    public double getHeading() {
        return Math.IEEEremainder(getAngle(), 360);
    }

    public Rotation2d getRotation2d() {
        return gyro.getRotation2d();
    }
    @Override
    
    public void periodic() {
        field.setRobotPose(getPose());

        robotHeadingEntry.setDouble(getAngle()); // enviando informações pro shuffleboard

        odometry.update(getRotation2d(), getModulePositions());

        frontLeftEncoderEntry.setDouble(frontLeft.getRawAbsoluteEncoderDeg()); 
        frontRightEncoderEntry.setDouble(frontRight.getRawAbsoluteEncoderDeg());
        backLeftEncoderEntry.setDouble(backLeft.getRawAbsoluteEncoderDeg());
        backRightEncoderEntry.setDouble(backRight.getRawAbsoluteEncoderDeg());
}

    public void stopModules() {
        frontLeft.stop();
        frontRight.stop();
        backLeft.stop();
        backRight.stop();
    }
    
    public void setModuleStates(SwerveModuleState[] desiredStates) {
        SwerveDriveKinematics.desaturateWheelSpeeds(desiredStates, SwerveConstants.kMaxSpeed);
        frontLeft.setDesiredState(desiredStates[0]);
        frontRight.setDesiredState(desiredStates[1]);
        backLeft.setDesiredState(desiredStates[2]);
        backRight.setDesiredState(desiredStates[3]);
    }

    private SwerveModuleState[] getModuleStates() {
        return new SwerveModuleState[] {
            frontLeft.getState(),
            frontRight.getState(),
            backLeft.getState(),
            backRight.getState()
        };
    }

    public Pose2d getPose() {
        return odometry.getPoseMeters();
    }

    public void resetPose(Pose2d pose) {
        odometry.resetPosition(getRotation2d(), getModulePositions(), pose);
    }

    public ChassisSpeeds getRobotRelativeSpeeds() {
        return SwerveConstants.kDriveKinematics.toChassisSpeeds(getModuleStates());
    }

    public void driveRobotRelative(ChassisSpeeds speeds) {
        SwerveModuleState[] states =
            SwerveConstants.kDriveKinematics.toSwerveModuleStates(speeds);

        setModuleStates(states);
    }

}