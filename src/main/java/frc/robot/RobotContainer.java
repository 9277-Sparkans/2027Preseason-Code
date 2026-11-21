// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.OIConstants;
import frc.robot.commands.Autos;
import frc.robot.subsystems.ExamplePositionSubsystem;
import frc.robot.subsystems.ExampleVelocitySubsystem;
import frc.robot.subsystems.ExampleLeaderFollowerPositionSubsystem;
import frc.robot.subsystems.ExampleLeaderFollowerVelocitySubsystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;


/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  private final ExamplePositionSubsystem examplePositionSubsystem = new ExamplePositionSubsystem();
  private final ExampleVelocitySubsystem exampleVelocitySubsystem = new ExampleVelocitySubsystem();
  private final ExampleLeaderFollowerPositionSubsystem exampleLeaderFollowerPositionSubsystem = new ExampleLeaderFollowerPositionSubsystem();
  private final ExampleLeaderFollowerVelocitySubsystem exampleLeaderFollowerVelocitySubsystem = new ExampleLeaderFollowerVelocitySubsystem();

  // Replace with CommandPS4Controller or CommandJoystick if needed
  private final CommandXboxController joystick = new CommandXboxController(OIConstants.kDriverControllerPort);
  public final CommandJoystick translateStick = new CommandJoystick(OIConstants.kDriverTranslateStickPort);
  public final CommandJoystick rotateStick = new CommandJoystick(OIConstants.kDriverRotateStickPort);


  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    // Configure the trigger bindings
    configureBindings();
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link
   * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for {@link
   * CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
   * PS4} controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
   * joysticks}.
   */
  private void configureBindings() {

    //Example positional controls
    joystick.b().onTrue(examplePositionSubsystem.turnPositiveCommand())
                .onFalse(examplePositionSubsystem.stopTurnCommand());
    joystick.x().onTrue(examplePositionSubsystem.turnNegativeCommand())
                .onFalse(examplePositionSubsystem.stopTurnCommand());

    //Example velocity controls
    joystick.povUp().onTrue(Commands.runOnce(() -> exampleVelocitySubsystem.increaseVelocity()));
    joystick.povDown().onTrue(Commands.runOnce(() -> exampleVelocitySubsystem.decreaseVelocity()));
    joystick.a().onTrue(Commands.runOnce(() -> exampleVelocitySubsystem.stopSpin()));

    // Example leader follower positional controls
    joystick.leftTrigger().onTrue(exampleLeaderFollowerPositionSubsystem.turnPositiveCommand())
                .onFalse(exampleLeaderFollowerPositionSubsystem.stopTurnCommand());
    joystick.rightTrigger().onTrue(exampleLeaderFollowerPositionSubsystem.turnNegativeCommand())
                .onFalse(exampleLeaderFollowerPositionSubsystem.stopTurnCommand());

    //Example leader follower velocity controls
    joystick.leftBumper().onTrue(Commands.runOnce(() -> exampleLeaderFollowerVelocitySubsystem.increaseVelocity()));
    joystick.rightBumper().onTrue(Commands.runOnce(() -> exampleLeaderFollowerVelocitySubsystem.decreaseVelocity()));
    joystick.y().onTrue(Commands.runOnce(() -> exampleLeaderFollowerVelocitySubsystem.stopSpin()));


    //run sysid routines, run each exactly once in a log
    joystick.start().and(joystick.povUp()).whileTrue(examplePositionSubsystem.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    joystick.start().and(joystick.povDown()).whileTrue(examplePositionSubsystem.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    joystick.start().and(joystick.povRight()).whileTrue(examplePositionSubsystem.sysIdDynamic(SysIdRoutine.Direction.kForward));
    joystick.start().and(joystick.povLeft()).whileTrue(examplePositionSubsystem.sysIdDynamic(SysIdRoutine.Direction.kReverse));
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
  //   // An example command will be run in autonomous
    return Autos.exampleAuto(examplePositionSubsystem);
  }
}
