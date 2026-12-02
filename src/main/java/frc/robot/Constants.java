// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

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
  }
  public static class SwerveConstants {
    public static final double kWheelDiameterMeters = 0.1016; //diametro da roda
    public static final double kDriveGearRatio = 6.75; //quantas rotaçoes pra completar uma volta
    public static final double kTurnGearRatio = 150.0 / 7.0; //rotaçoes de giro
    public static final double kPTurn = 0;
    public static final double kITurn = 0;
    public static final double kDTurn = 0;
  }
}
