package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Second;


import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.controls.Follower;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.VelocityLeaderFollowerConstants;
import frc.robot.Constants.PositionConstants;
import frc.robot.Constants.VelocityConstants;

public class ExampleLeaderFollowerVelocitySubsystem extends SubsystemBase{
  private final TalonFX velocityMotor1;
  private final TalonFX velocityMotor2;
  private final TalonFXConfiguration velocityMotor1Config;
  final MotionMagicVelocityVoltage m_request = new MotionMagicVelocityVoltage(0.0);

  private final VoltageOut sysIdControl = new VoltageOut(0);
  private final SysIdRoutine sysIdRoutine;

public ExampleLeaderFollowerVelocitySubsystem(){
  //initialization
  velocityMotor1 = new TalonFX(PositionConstants.positionMotorId);
  velocityMotor2 = new TalonFX(VelocityLeaderFollowerConstants.velocityMotor2Id);
  velocityMotor1Config = new TalonFXConfiguration();

  //current limits
  velocityMotor1Config.CurrentLimits.SupplyCurrentLimit = (VelocityConstants.velocitySupplyCurrentLimit); //A current being drawn from battery, distribution of battery current to different motors
  velocityMotor1Config.CurrentLimits.SupplyCurrentLimitEnable = (true);
  velocityMotor1Config.CurrentLimits.StatorCurrentLimit = (VelocityConstants.velocityStatorCurrentLimit); //A current running through motor
  velocityMotor1Config.CurrentLimits.StatorCurrentLimitEnable = (true);

  //motion magic maxes
  velocityMotor1Config.MotionMagic.MotionMagicCruiseVelocity = (VelocityConstants.velocityMaxVelocity); //RPS
  velocityMotor1Config.MotionMagic.MotionMagicAcceleration = (VelocityConstants.velocityMaxAcceleration); //RPS^2
  velocityMotor1Config.MotionMagic.MotionMagicJerk = (VelocityConstants.velocityMaxJerk); //RPS^3

  //tuning values
  velocityMotor1Config.Slot0.kG = VelocityConstants.velocityKg; //V
  velocityMotor1Config.Slot0.kS = VelocityConstants.velocityKs; //V
  velocityMotor1Config.Slot0.kV = VelocityConstants.velocityKv; //V/RPS
  velocityMotor1Config.Slot0.kA = VelocityConstants.velocityKa; //V/(RPS^2)
  velocityMotor1Config.Slot0.kP = VelocityConstants.velocityKp; //V/RPS
  velocityMotor1Config.Slot0.kI = VelocityConstants.velocityKi; //V/rotations
  velocityMotor1Config.Slot0.kD = VelocityConstants.velocityKd; //V/(RPS^2)
  //state when motor has no commands
  velocityMotor1Config.MotorOutput.NeutralMode = NeutralModeValue.Coast; //spin freely, no added resistance

  //apply config
  velocityMotor1.getConfigurator().apply(velocityMotor1Config);
  velocityMotor2.getConfigurator().apply(velocityMotor1Config); //same configs to both motors

  velocityMotor2.setControl(new Follower(VelocityLeaderFollowerConstants.velocityMotor1Id, MotorAlignmentValue.Opposed)); //will needs to figure out for specific instances if motors go in same direction or opposite direction

  sysIdRoutine = new SysIdRoutine( 
      new SysIdRoutine.Config(
          Volts.of(0.5).per(Second), //Quasistatic V/second
          Volts.of(5), //0-7v dynamic test
          Seconds.of(10) // max 10 seconds/test
      ),
      new SysIdRoutine.Mechanism (
  (Voltage volts) -> {
    velocityMotor1.setControl(sysIdControl.withOutput(volts.in(Volts)));
  },
  (SysIdRoutineLog log) -> {
    log.motor("velocityMotor1")
      .voltage(Volts.of(velocityMotor1.getMotorVoltage().
        getValueAsDouble()))
      .angularPosition (Rotations.of(velocityMotor1.getPosition().
        getValueAsDouble()))
      .angularVelocity(RotationsPerSecond.of(velocityMotor1.
        getVelocity().getValueAsDouble()));
  },
  this
  )
  );
}

  public void spinAtVelocity(double rps){
      velocityMotor1.setControl(m_request.withVelocity(rps));
  
  }
  public void stopSpin(){
      velocityMotor1.set(0);
  }
  public boolean atTargetRPS(double targetRPS, double tolerance){
      return Math.abs(velocityMotor1.getVelocity().getValueAsDouble() - targetRPS) < tolerance;
  }
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction){
      return sysIdRoutine.quasistatic(direction);
  }
  public Command sysIdDynamic(SysIdRoutine.Direction direction){
      return sysIdRoutine.dynamic(direction);
  }
}