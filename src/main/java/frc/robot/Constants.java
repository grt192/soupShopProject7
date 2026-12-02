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
    public static final int K_DRIVER_CONTROLLER_PORT = 0;
  }
  public static class ShoulderPivotConstants {

      public static final int K_SHOULDER = 3;

      public static final double ROTATION_PER_ANGLE = 1;
      public static final double ANGLE_TOLERANCE = 1;

      public static final double KP = 1;
      public static final double KI = 1;
      public static final double KD = 1;
      public static final double KS = 1;
      public static final double KG = 1;
      public static final double KV = 1;
      public static final double KA = 1;

      public static final double MAX_ACCELERATION = 1;
      public static final double MAX_VELOCITY = 1;

      public static final double MAX_ANGLE = 1;
      public static final double MIN_ANGLE = 1;

      public static final double NOMINAL_VOLTAGE = 1;

      public static final double MIN_ANGLE_RADIANS = Math.toRadians(MIN_ANGLE);
      public static final double MAX_ANGLE_RADIANS = Math.toRadians(MAX_ANGLE);

    }
  public static class ArmPivotConstants {

      public static final int K_ARM = 2;

      public static final double ROTATION_PER_ANGLE = 1;
      public static final double ANGLE_TOLERANCE = 1;

      public static final double KP = 1;
      public static final double KI = 1;
      public static final double KD = 1;
      public static final double KS = 1;
      public static final double KG = 1;
      public static final double KV = 1;
      public static final double KA = 1;

      public static final double MAX_ACCELERATION = 1;
      public static final double MAX_VELOCITY = 1;

      public static final double MAX_ANGLE = 1;
      public static final double MIN_ANGLE = 1;

      public static final double NOMINAL_VOLTAGE = 1;

      public static final double MIN_ANGLE_RADIANS = Math.toRadians(MIN_ANGLE);
      public static final double MAX_ANGLE_RADIANS = Math.toRadians(MAX_ANGLE);

  }
  
  public static class EndEffectorConstants{
      
      public static final int K_END_EFFECTOR = 3; 
      public static final double RPS_TOLERANCE = 1;

      public static final double MAX_RPS = 1;

      public static final double KP = 1;
      public static final double KI = 1;
      public static final double KD = 1;
      public static final double KS = 1;
      public static final double KV = 1;

  }
  public static class PresetConstants {
    public static final double END_EFFECTOR_OUTTAKE_SPEED = 1;
    public static final double END_EFFECTOR_INTAKE_SPEED = 1;
    
    /** carrying ball */
    public static final double SHOULDER_CARRY_ANGLE = 1;
    public static final double ARM_CARRY_ANGLE = 1;
    
    /** intaking ball */
    public static final double SHOULDER_INTAKE_ANGLE = 1;
    public static final double ARM_INTAKE_ANGLE = 1;

    /** outtaking low shelf */
    public static final double SHOULDER_LOW_OUTTAKE_ANGLE = 1;
    public static final double ARM_LOW_OUTTAKE_ANGLE = 1;

    /** outtaking high shelf */
    public static final double SHOULDER_HIGH_OUTTAKE_ANGLE = 1;
    public static final double ARM_HIGH_OUTTAKE_ANGLE = 1;

  }
  
}
