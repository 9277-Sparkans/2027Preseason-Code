package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Second;

import com.ctre.phoenix6.SignalLogger;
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
import frc.robot.Constants.PositionLeaderFollowerConstants;

public class ExampleLeaderFollowerPositionSubsystem extends SubsystemBase{
private final TalonFX positionMotor1;
  private final TalonFX positionMotor2;
  private final TalonFXConfiguration positionMotor1Config;
  public double targetAngle;
  final MotionMagicVoltage m_request = new MotionMagicVoltage(0.0);

  private final VoltageOut m_voltReq = new VoltageOut(0);
  private final SysIdRoutine sysIdRoutine;

public ExampleLeaderFollowerPositionSubsystem(){
  //initialization
  positionMotor1 = new TalonFX(PositionLeaderFollowerConstants.positionMotor1Id);
  positionMotor2 = new TalonFX(PositionLeaderFollowerConstants.positionMotor2Id);
  positionMotor1Config = new TalonFXConfiguration();
  targetAngle = 0.0;

  //sets gear ratio !!! ANY COMMAND TO MOTOR WILL AFFECT MECHANISM !!! 10 rotation means 10 rotation of the arm/turret/etc
  positionMotor1Config.Feedback.SensorToMechanismRatio = (PositionLeaderFollowerConstants.gearRatio); //output gear/input gear

  //current limits
  positionMotor1Config.CurrentLimits.StatorCurrentLimit = (PositionLeaderFollowerConstants.positionLeaderFollowerStatorCurrentLimit); //A current running through motor
  positionMotor1Config.CurrentLimits.StatorCurrentLimitEnable = (true);

  //motion magic maxes
  positionMotor1Config.MotionMagic.MotionMagicCruiseVelocity = (PositionLeaderFollowerConstants.positionLeaderFollowerMaxVelocity); //RPS
  positionMotor1Config.MotionMagic.MotionMagicAcceleration = (PositionLeaderFollowerConstants.positionLeaderFollowerMaxAcceleration); //RPS^2
  positionMotor1Config.MotionMagic.MotionMagicJerk = (PositionLeaderFollowerConstants.positionLeaderFollowerMaxJerk); //RPS^3

  //tuning values
  positionMotor1Config.Slot0.kG = PositionLeaderFollowerConstants.positionLeaderFollowerKg; //V
  positionMotor1Config.Slot0.kS = PositionLeaderFollowerConstants.positionLeaderFollowerKs; //V
  positionMotor1Config.Slot0.kV = PositionLeaderFollowerConstants.positionLeaderFollowerKv; //V/RPS
  positionMotor1Config.Slot0.kA = PositionLeaderFollowerConstants.positionLeaderFollowerKa; //V/(RPS^2)
  positionMotor1Config.Slot0.kP = PositionLeaderFollowerConstants.positionLeaderFollowerKp; //V/RPS
  positionMotor1Config.Slot0.kI = PositionLeaderFollowerConstants.positionLeaderFollowerKi; //V/rotations
  positionMotor1Config.Slot0.kD = PositionLeaderFollowerConstants.positionLeaderFollowerKd; //V/(RPS^2)
  //state when motor has no commands
  positionMotor1Config.MotorOutput.NeutralMode = NeutralModeValue.Coast; //spin freely, no added resistance

  //apply config
  positionMotor1.getConfigurator().apply(positionMotor1Config);
  positionMotor2.getConfigurator().apply(positionMotor1Config); //same configs to both motors

  positionMotor2.setControl(new Follower(PositionLeaderFollowerConstants.positionMotor1Id, MotorAlignmentValue.Opposed)); //will needs to figure out for specific instances if motors go in same direction or opposite direction

  sysIdRoutine = new SysIdRoutine(
    new SysIdRoutine.Config(
      null,        // Use default ramp rate (1 V/s)
      Volts.of(4), // Reduce dynamic step voltage to 4 to prevent brownout
      null,        // Use default timeout (10 s)
                  // Log state with Phoenix SignalLogger class
      (state) -> SignalLogger.writeString("LeadFollowPosition-Motor", state.toString())
    ),
    new SysIdRoutine.Mechanism(
      (volts) -> positionMotor1.setControl(m_voltReq.withOutput(volts.in(Volts))),
      null,
      this
    )
  );
}

//functions
public void turnPositive() {
targetAngle += 10.0; //turn 10 degrees
double targetPosition = (targetAngle / 360.0 * PositionLeaderFollowerConstants.gearRatio); //convert angle into motor rotations
positionMotor1.setControl(m_request.withPosition(targetPosition));
}

public void turnNegative() {
targetAngle -= 10.0; //turn -10 degrees
double targetPosition = (targetAngle / 360.0 * PositionLeaderFollowerConstants.gearRatio); //convert angle into motor rotations
positionMotor1.setControl(m_request.withPosition(targetPosition));
}

public void stopTurn() {
double targetPosition = (targetAngle / 360.0 * PositionLeaderFollowerConstants.gearRatio); //convert angle into motor rotations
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
