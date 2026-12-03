// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;

    public static final int kDriverYAxis = 1;
    public static final int kDriverXAxis = 0;
    public static final int kDriverRotAxis = 2;
    public static final int kDriverFieldOrientedButtonIdx = 1;
    public static final boolean fielRelative = true;

    public static final double kDeadband = 0.05;
    
  }
  public static class SwerveConstants {
    public static final double kWheelDiameterMeters = 0.1016; //diametro da roda
    public static final double kDriveGearRatio = 6.75; //quantas rotaçoes pra completar uma volta
    public static final double kTurnGearRatio = 150.0 / 7.0; //rotaçoes de giro
<<<<<<< HEAD
    public static final double kMaxSpeed = 3; //metros por segundo 
    public static final double kPTurn = 1;
=======
    public static final double kMaxSpeed = 1.5; //metros por segundo 
    public static final double kPTurn = 0.7;
>>>>>>> 4ad35388f8a4d366cf948052924027de3e1bd439
    public static final double kITurn = 0;
    public static final double kDTurn = 0.001;
    public static final int kGyroID = 0; //pigeon2 ID
    public static final double kDeadband = 0.1;
    public static final double kMaxAcceleration = 0; //limita a aceleração maxima pra se movimentar mais suave
    public static final double kMaxAngularSpeed = 0; // radianos

    public static final double kTrackWidth = Units.inchesToMeters(24); //distancia entre a roda direita e esquerda
    public static final double kWheelBase = Units.inchesToMeters(24); //distancia entre a roda da frente e de tras 
    public static final SwerveDriveKinematics kDriveKinematics = new SwerveDriveKinematics(
      new Translation2d(kWheelBase / 2, kTrackWidth / 2), 
      new Translation2d(kWheelBase / 2, -kTrackWidth / 2),
      new Translation2d(-kWheelBase / 2, kTrackWidth / 2),
      new Translation2d(-kWheelBase / 2, -kTrackWidth / 2)); 
  }
    
    public static class FrontLeft {
      public static final int kFLDriveMotorID = 1;
      public static final int kFLTurnMotorID = 2;
      public static final boolean kFLDriveMotorInverted = false;
      public static final boolean kFLTurnMotorInverted = true;
      public static final int kFLAbsoluteEncoderID = 3;
      public static final double kFLAbsoluteEncoderOffset = 38.583984375; //graus
      public static final boolean kFLAbsoluteEncoderInverted = false;
    }
    public static class FrontRight {
      public static final int kFRDriveMotorID = 4;
      public static final int kFRTurnMotorID = 5;
      public static final boolean kFRDriveMotorInverted = true;
      public static final boolean kFRTurnMotorInverted = true;
      public static final int kFRAbsoluteEncoderID = 6;
      public static final double kFRAbsoluteEncoderOffset = 200.21484375; //graus
      public static final boolean kFRAbsoluteEncoderInverted = false;
    }
    public static class BackLeft {
      public static final int kBLDriveMotorID = 7;
      public static final int kBLTurnMotorID = 8;
      public static final boolean kBLDriveMotorInverted = false;
      public static final boolean kBLTurnMotorInverted = true;
      public static final int kBLAbsoluteEncoderID = 9;
      public static final double kBLAbsoluteEncoderOffset = 119.970703125; //graus
      public static final boolean kBLAbsoluteEncoderInverted = false;
    }
    public static class BackRight {
      public static final int kBRDriveMotorID = 10;
      public static final int kBRTurnMotorID = 11;
      public static final boolean kBRDriveMotorInverted = true;
      public static final boolean kBRTurnMotorInverted = true;
      public static final int kBRAsoluteEncoderID = 12;
      public static final double kBRAbsoluteEncoderOffset = 32.431640625; //graus 
      public static final boolean kBRAbsoluteEncoderInverted = false;
    }
}
