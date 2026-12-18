package frc.robot.subsystems;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Limelight.LimelightHelpers;

import frc.robot.Constants.BackLeft;
import frc.robot.Constants.BackRight;
import frc.robot.Constants.FrontLeft;
import frc.robot.Constants.FrontRight;
import frc.robot.Constants.SwerveConstants;
import frc.robot.simulation.SwerveSimulation;
import frc.robot.subsystems.IOmodules.SwerveGyroIO;
import frc.robot.subsystems.IOmodules.SwerveGyroIOReal;
import frc.robot.subsystems.IOmodules.SwerveGyroIOSim;
import frc.robot.subsystems.IOmodules.SwerveModuleIOReal;
import frc.robot.subsystems.IOmodules.SwerveModuleIOSim;
import frc.robot.Limelight.LimelightHelpers;

public class SwerveSubsystem extends SubsystemBase {
    private final SwerveModule frontLeft;
    private final SwerveModule frontRight;
    private final SwerveModule backLeft;
    private final SwerveModule backRight;
    private final SwerveGyroIO gyro;

    private final SwerveDrivePoseEstimator poseEstimator;
    private final Field2d field = new Field2d();
    private final ShuffleboardTab robotHeadingTab = Shuffleboard.getTab("Robot Heading");
    private final GenericEntry robotHeadingEntry = robotHeadingTab.add("Robot Heading", 0).getEntry();
    private final ShuffleboardTab encoderTab = Shuffleboard.getTab("Absolute Encoders");
    private final GenericEntry frontLeftEncoderEntry = encoderTab.add("Front Left", 0).getEntry();
    private final GenericEntry frontRightEncoderEntry = encoderTab.add("Front Right", 0).getEntry();
    private final GenericEntry backLeftEncoderEntry = encoderTab.add("Back Left", 0).getEntry();
    private final GenericEntry backRightEncoderEntry = encoderTab.add("Back Right", 0).getEntry();

    public SwerveSubsystem(SwerveSimulation simulation) {
        boolean useSimulation = RobotBase.isSimulation() && simulation != null;

        if (useSimulation) {
            var modules = simulation.getModuleSimulations();
            frontLeft = new SwerveModule(new SwerveModuleIOSim(
                    modules[0], FrontLeft.kFLAbsoluteEncoderOffset),
                    FrontLeft.kFLAbsoluteEncoderOffset);
            frontRight = new SwerveModule(new SwerveModuleIOSim(
                    modules[1], FrontRight.kFRAbsoluteEncoderOffset),
                    FrontRight.kFRAbsoluteEncoderOffset);
            backLeft = new SwerveModule(new SwerveModuleIOSim(
                    modules[2], BackLeft.kBLAbsoluteEncoderOffset),
                    BackLeft.kBLAbsoluteEncoderOffset);
            backRight = new SwerveModule(new SwerveModuleIOSim(
                    modules[3], BackRight.kBRAbsoluteEncoderOffset),
                    BackRight.kBRAbsoluteEncoderOffset);
            gyro = new SwerveGyroIOSim(simulation.getGyroSimulation());
        } else {
            frontLeft = createRealModule(
                    FrontLeft.kFLDriveMotorID, FrontLeft.kFLTurnMotorID,
                    FrontLeft.kFLDriveMotorInverted, FrontLeft.kFLTurnMotorInverted,
                    FrontLeft.kFLAbsoluteEncoderID, FrontLeft.kFLAbsoluteEncoderOffset,
                    FrontLeft.kFLAbsoluteEncoderInverted);
            frontRight = createRealModule(
                    FrontRight.kFRDriveMotorID, FrontRight.kFRTurnMotorID,
                    FrontRight.kFRDriveMotorInverted, FrontRight.kFRTurnMotorInverted,
                    FrontRight.kFRAbsoluteEncoderID, FrontRight.kFRAbsoluteEncoderOffset,
                    FrontRight.kFRAbsoluteEncoderInverted);
            backLeft = createRealModule(
                    BackLeft.kBLDriveMotorID, BackLeft.kBLTurnMotorID,
                    BackLeft.kBLDriveMotorInverted, BackLeft.kBLTurnMotorInverted,
                    BackLeft.kBLAbsoluteEncoderID, BackLeft.kBLAbsoluteEncoderOffset,
                    BackLeft.kBLAbsoluteEncoderInverted);
            backRight = createRealModule(
                    BackRight.kBRDriveMotorID, BackRight.kBRTurnMotorID,
                    BackRight.kBRDriveMotorInverted, BackRight.kBRTurnMotorInverted,
                    BackRight.kBRAbsoluteEncoderID, BackRight.kBRAbsoluteEncoderOffset,
                    BackRight.kBRAbsoluteEncoderInverted);
            gyro = new SwerveGyroIOReal(SwerveConstants.kGyroID);
        }

        SmartDashboard.putData("Field", field);
        poseEstimator = new SwerveDrivePoseEstimator(
                SwerveConstants.kDriveKinematics, getRotation2d(), getModulePositions(), new Pose2d());
        if (useSimulation) {
            poseEstimator.resetPosition(
                    getRotation2d(),
                    getModulePositions(),
                    simulation.getDriveSimulation().getSimulatedDriveTrainPose());
        }
        configurePathPlanner();
    }

    private SwerveModule createRealModule(
            int driveID, int turnID, boolean driveInverted, boolean turnInverted,
            int encoderID, double offsetDegrees, boolean encoderInverted) {
        SwerveModuleIOReal io = new SwerveModuleIOReal(
                driveID, turnID, driveInverted, turnInverted, encoderID, encoderInverted);
        return new SwerveModule(io, offsetDegrees);
    }

    private SwerveModulePosition[] getModulePositions() {
        return new SwerveModulePosition[] {
            frontLeft.getPosition(), frontRight.getPosition(), backLeft.getPosition(), backRight.getPosition()
        };
    }

    private SwerveModuleState[] getModuleStates() {
        return new SwerveModuleState[] {
            frontLeft.getState(), frontRight.getState(), backLeft.getState(), backRight.getState()
        };
    }

    private void configurePathPlanner() {
        try {
            RobotConfig config = RobotConfig.fromGUISettings();
            AutoBuilder.configure(
                    this::getPose,
                    this::resetPose,
                    this::getRobotRelativeSpeeds,
                    (speeds, feedforwards) -> driveRobotRelative(speeds),
                    new PPHolonomicDriveController(
                            new PIDConstants(4.0, 0.0, 0.01),
                            new PIDConstants(4.0, 0.0, 0.01)),
                    config,
                    () -> DriverStation.getAlliance()
                            .map(alliance -> alliance == DriverStation.Alliance.Red)
                            .orElse(false),
                    this);
        } catch (Exception e) {
            throw new RuntimeException("Não foi possível carregar o RobotConfig do PathPlanner", e);
        }
    }

    public void zeroHeading() {
        gyro.reset();
        poseEstimator.resetPosition(getRotation2d(), getModulePositions(), getPose());
    }

    public double getAngle() {
        return gyro.getAngleDegrees();
    }

    public double getHeading() {
        return Math.IEEEremainder(getAngle(), 360.0);
    }

    public Rotation2d getRotation2d() {
        return gyro.getRotation2d();
    }


    
    @Override
    public void periodic() {
        poseEstimator.update(getRotation2d(), getModulePositions());
        LimelightHelpers.SetRobotOrientation("limelight", getAngle(), 0.0, 0.0, 0.0, 0.0, 0.0);
        LimelightHelpers.PoseEstimate measurement = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2("limelight");
        if (measurement.tagCount > 0) {
            poseEstimator.addVisionMeasurement(measurement.pose, measurement.timestampSeconds); //ao ver uma tag, envia o heading do pigeon pra lime, le a pose calculada pelo megatag e adiciona a pose ao poseestimator
        }
        field.setRobotPose(getPose());
        robotHeadingEntry.setDouble(getAngle());
        frontLeftEncoderEntry.setDouble(frontLeft.getRawAbsoluteEncoderDeg());
        frontRightEncoderEntry.setDouble(frontRight.getRawAbsoluteEncoderDeg());
        backLeftEncoderEntry.setDouble(backLeft.getRawAbsoluteEncoderDeg());
        backRightEncoderEntry.setDouble(backRight.getRawAbsoluteEncoderDeg());
        

        double tx = LimelightHelpers.getTXNC("limelight");

        
        SmartDashboard.putNumber("limelight TX", tx);
        SmartDashboard.putNumber("LimeLight tag count", measurement.tagCount);
        SmartDashboard.putNumber("LimeLight X", measurement.pose.getX());
        SmartDashboard.putNumber("LimeLight Y", measurement.pose.getY());
        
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

    public Pose2d getPose() {
        return poseEstimator.getEstimatedPosition();
    }

    public void resetPose(Pose2d pose) {
        poseEstimator.resetPosition(getRotation2d(), getModulePositions(), pose);
    }

    public ChassisSpeeds getRobotRelativeSpeeds() {
        return SwerveConstants.kDriveKinematics.toChassisSpeeds(getModuleStates());
    }

    public void driveRobotRelative(ChassisSpeeds speeds) {
        setModuleStates(SwerveConstants.kDriveKinematics.toSwerveModuleStates(speeds));
    }
}
