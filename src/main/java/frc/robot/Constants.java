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
  public static class OIConstants {
    public static final int kDriverControllerPort = 0;
    public static final int kDriverTranslateStickPort = 1;
    public static final int kDriverRotateStickPort = 2;
    public static final int kOperatorControllerPort = 3;
  }

  public static class PositionConstants {
    public static final int positionMotorId = 30;

    public static final double positionStatorCurrentLimit = 30.0;

    public static final double gearRatio = (1.0/4.0); //output gear/input gear

    public static final double positionMaxVelocity = 100.0;
    public static final double positionMaxAcceleration = 1000.0;
    public static final double positionMaxJerk = 10000.0;

    public static final double positionKg = 0.0; // V overcome gravitational force
    public static final double positionKs = 0.15; // V overcome static friction
    public static final double positionKv = 0.095; // V/RPS increase by 1 RPS, 0.095 for x44, 0.1175 for x60
    public static final double positionKa = 0.009; // V/(RPS^2) increase by 1 RPS^2 (acceleration)
    public static final double positionKp = 1.2; // V/RPS correct error (number of rotations from target)
    public static final double positionKi = 0.0; // V/rotations correct accumulated error per rotation
    public static final double positionKd = 0.05; // V/(RPS^2) correct error in smaller scale
  }

  public static class VelocityConstants { 
    public static final int velocityMotorId = 31;

    public static final double velocityStatorCurrentLimit = 40.0;
    public static final double gearRatio = (1.0/4.0); //output gear/input gear
    public static final double velocityMaxVelocity = 100.0;
    public static final double velocityMaxAcceleration = 1000.0;
    public static final double velocityMaxJerk = 10000.0;
    
    public static final double velocityKg = 0.0; // V overcome gravity
    public static final double velocityKs = 0.05; //V overcome static friction
    public static final double velocityKv = 0.1; //V/RPS output per unit target velocity
    public static final double velocityKa = 0.005; //V/(RPS/s) output per unit of acceleration
    public static final double velocityKp = 0.03; // V/RPS output per unit of error
    public static final double velocityKi = 0.0; // V/rot output per unit integrated error (keep at zero)
    public static final double velocityKd = 0.0; //V/(RPS^2) output per unit error derivative (keep at zero or at least very low)

  }
  
  public static class PositionLeaderFollowerConstants {
    public static final int positionMotor1Id = 32;
    public static final int positionMotor2Id = 33;

    public static final double positionLeaderFollowerStatorCurrentLimit = 30.0;
    public static final double gearRatio = (1.0/4.0);
    public static final double positionLeaderFollowerMaxVelocity = 100.0; //RPS
    public static final double positionLeaderFollowerMaxAcceleration = 1000.0; // RPS/S
    public static final double positionLeaderFollowerMaxJerk = 10000.0;

    public static final double positionLeaderFollowerKg = 0.0;
    public static final double positionLeaderFollowerKs = 0.16;
    public static final double positionLeaderFollowerKv = 0.095;
    public static final double positionLeaderFollowerKa = 0.0008;
    public static final double positionLeaderFollowerKp = 0.7;
    public static final double positionLeaderFollowerKi = 0.0;
    public static final double positionLeaderFollowerKd = 0.0; 

  }

  public static class VelocityLeaderFollowerConstants {
    public static final int velocityMotor1Id = 34;
    public static final int velocityMotor2Id = 35; 

    public static final double velocityLeaderFollowerStatorCurrentLimit = 40.0;
    public static final double gearRatio = (1.0/4.0);
    public static final double velocityLeaderFollowerMaxVelocity = 100.0; //RPS
    public static final double velocityLeaderFollowerMaxAcceleration = 1000.0; // RPS/S
    public static final double velocityLeaderFollowerMaxJerk = 10000.0;

    public static final double velocityLeaderFollowerKg = 0.0;
    public static final double velocityLeaderFollowerKs = 0.16;
    public static final double velocityLeaderFollowerKv = 0.095;
    public static final double velocityLeaderFollowerKa = 0.0008;
    public static final double velocityLeaderFollowerKp = 0.7;
    public static final double velocityLeaderFollowerKi = 0.0;
    public static final double velocityLeaderFollowerKd = 0.0; 
  }

  public static class DifferentialConstants {
    public static final int differentialMotorId1 = 36;
    public static final int differentialMotorId2 = 37;

    public static final double differentialStatorCurrentLimit = 40.0;
    public static final double averageGearRatio = (4.0); //output gear/input gear
    public static final double differenceGearRatio = (1.0/4.0); //output gear/input gear
    public static final double differentialMaxVelocity = 80.0;
    public static final double differentialMaxAcceleration = 320.0;
    public static final double differentialMaxJerk = 1000.0;

    public static final double averageKg = 0.0; // V overcome gravity
    public static final double averageKs = 0.05; //V overcome static friction
    public static final double averageKv = 0.1; //V/RPS output per unit target velocity
    public static final double averageKa = 0.005; //V/(RPS/s) output per unit of acceleration
    public static final double averageKp = 0.03; // V/RPS output per unit of error
    public static final double averageKi = 0.0; // V/rot output per unit integrated error (keep at zero)
    public static final double averageKd = 0.0; //V/(RPS^2) output per unit error derivative (keep at zero or at least very low)
    
    public static final double differenceKg = 0.0; // V overcome gravity
    public static final double differenceKs = 0.05; //V overcome static friction
    public static final double differenceKv = 0.1; //V/RPS output per unit target velocity
    public static final double differenceKa = 0.005; //V/(RPS/s) output per unit of acceleration
    public static final double differenceKp = 0.03; // V/RPS output per unit of error
    public static final double differenceKi = 0.0; // V/rot output per unit integrated error (keep at zero)
    public static final double differenceKd = 0.0; //V/(RPS^2) output per unit error derivative (keep at zero or at least very low)

   }

}
