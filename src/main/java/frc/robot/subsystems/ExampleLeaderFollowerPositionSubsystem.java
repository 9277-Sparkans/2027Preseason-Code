package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Second;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.PositionConstants;
import frc.robot.Constants.PositionLeaderFollowerConstants;

public class ExampleLeaderFollowerPositionSubsystem extends SubsystemBase{
private final TalonFX positionMotor1;
  private final TalonFX positionMotor2;
  private final TalonFXConfiguration positionMotor1Config;
  public double targetAngle;
  final MotionMagicVoltage m_request = new MotionMagicVoltage(0.0);

  private final VoltageOut sysIdControl = new VoltageOut(0);
  private final SysIdRoutine sysIdRoutine;

public ExampleLeaderFollowerPositionSubsystem(){
  //initialization
  positionMotor1 = new TalonFX(PositionConstants.positionMotorId);
  positionMotor2 = new TalonFX(PositionLeaderFollowerConstants.positionMotor2Id);
  positionMotor1Config = new TalonFXConfiguration();
  targetAngle = 0.0;

  //current limits
  positionMotor1Config.CurrentLimits.SupplyCurrentLimit = (PositionConstants.positionSupplyCurrentLimit); //A current being drawn from battery, distribution of battery current to different motors
  positionMotor1Config.CurrentLimits.SupplyCurrentLimitEnable = (true);
  positionMotor1Config.CurrentLimits.StatorCurrentLimit = (PositionConstants.positionStatorCurrentLimit); //A current running through motor
  positionMotor1Config.CurrentLimits.StatorCurrentLimitEnable = (true);

  //motion magic maxes
  positionMotor1Config.MotionMagic.MotionMagicCruiseVelocity = (PositionConstants.positionMaxVelocity); //RPS
  positionMotor1Config.MotionMagic.MotionMagicAcceleration = (PositionConstants.positionMaxAcceleration); //RPS^2
  positionMotor1Config.MotionMagic.MotionMagicJerk = (PositionConstants.positionMaxJerk); //RPS^3

  //tuning values
  positionMotor1Config.Slot0.kG = PositionConstants.positionKg; //V
  positionMotor1Config.Slot0.kS = PositionConstants.positionKs; //V
  positionMotor1Config.Slot0.kV = PositionConstants.positionKv; //V/RPS
  positionMotor1Config.Slot0.kA = PositionConstants.positionKa; //V/(RPS^2)
  positionMotor1Config.Slot0.kP = PositionConstants.positionKp; //V/RPS
  positionMotor1Config.Slot0.kI = PositionConstants.positionKi; //V/rotations
  positionMotor1Config.Slot0.kD = PositionConstants.positionKd; //V/(RPS^2)
  //state when motor has no commands
  positionMotor1Config.MotorOutput.NeutralMode = NeutralModeValue.Coast; //spin freely, no added resistance

  //apply config
  positionMotor1.getConfigurator().apply(positionMotor1Config);
  positionMotor2.getConfigurator().apply(positionMotor1Config); //same configs to both motors

  positionMotor2.setControl(new Follower(PositionLeaderFollowerConstants.positionMotor1Id, MotorAlignmentValue.Opposed)); //will needs to figure out for specific instances if motors go in same direction or opposite direction

  sysIdRoutine = new SysIdRoutine( 
      new SysIdRoutine.Config(
          Volts.of(0.5).per(Second), //Quasistatic V/second
          Volts.of(5), //0-7v dynamic test
          Seconds.of(10) // max 10 seconds/test
      ),
      new SysIdRoutine.Mechanism (
  (Voltage volts) -> {
    positionMotor1.setControl(sysIdControl.withOutput(volts.in(Volts)));
  },
  (SysIdRoutineLog log) -> {
    log.motor("positionMotor1")
      .voltage(Volts.of(positionMotor1.getMotorVoltage().
        getValueAsDouble()))
      .angularPosition (Rotations.of(positionMotor1.getPosition().
        getValueAsDouble()))
      .angularVelocity(RotationsPerSecond.of(positionMotor1.
        getVelocity().getValueAsDouble()));
  },
  this
  )
  );
}

//functions
public void turnPositive() {
targetAngle += 10.0; //turn 10 degrees
double targetPosition = (targetAngle / 360.0 * PositionConstants.gearRatio); //convert angle into motor rotations
positionMotor1.setControl(m_request.withPosition(targetPosition));
}

public void turnNegative() {
targetAngle -= 10.0; //turn -10 degrees
double targetPosition = (targetAngle / 360.0 * PositionConstants.gearRatio); //convert angle into motor rotations
positionMotor1.setControl(m_request.withPosition(targetPosition));
}

public void stopTurn() {
double targetPosition = (targetAngle / 360.0 * PositionConstants.gearRatio); //convert angle into motor rotations
positionMotor1.setControl(m_request.withPosition(targetPosition));
}

//commands calling functions
public Command turnPositiveCommand() {
return runOnce(() -> turnPositive());
}

public Command turnNegativeCommand() {
return runOnce(() -> turnNegative());
}

public Command stopTurnCommand() {
return runOnce(() -> stopTurn());
}

//commands for sysid
public Command sysIdQuasistatic ( SysIdRoutine . Direction direction ) {
return sysIdRoutine . quasistatic ( direction ) ;
}

public Command sysIdDynamic ( SysIdRoutine . Direction direction ) {
return sysIdRoutine . dynamic ( direction ) ;
}
    

    
}
