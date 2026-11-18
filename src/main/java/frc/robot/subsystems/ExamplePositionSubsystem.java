package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.ctre.phoenix6.controls.VoltageOut;
import edu.wpi.first.units.measure.Voltage;

import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import frc.robot.Constants.PositionConstants;



public class ExamplePositionSubsystem extends SubsystemBase {

  private final TalonFX positionMotor;
  private final TalonFXConfiguration positionMotorConfig;
  public double targetAngle;
  final MotionMagicVoltage m_request = new MotionMagicVoltage(0.0);

  private final VoltageOut m_voltReq = new VoltageOut(0);
  private final SysIdRoutine sysIdRoutine;

  /** Creates a new ExamplePositionSubsystem. */
  public ExamplePositionSubsystem() {
    //initialization
    positionMotor = new TalonFX(PositionConstants.positionMotorId);
    positionMotorConfig = new TalonFXConfiguration();
    targetAngle = 0.0;

    //current limits
    positionMotorConfig.CurrentLimits.SupplyCurrentLimit = (PositionConstants.positionSupplyCurrentLimit); //A current being drawn from battery, distribution of battery current to different motors
    positionMotorConfig.CurrentLimits.SupplyCurrentLimitEnable = (true);
    positionMotorConfig.CurrentLimits.StatorCurrentLimit = (PositionConstants.positionStatorCurrentLimit); //A current running through motor
    positionMotorConfig.CurrentLimits.StatorCurrentLimitEnable = (true);

    //motion magic maxes
    positionMotorConfig.MotionMagic.MotionMagicCruiseVelocity = (PositionConstants.positionMaxVelocity); //RPS
    positionMotorConfig.MotionMagic.MotionMagicAcceleration = (PositionConstants.positionMaxAcceleration); //RPS^2
    positionMotorConfig.MotionMagic.MotionMagicJerk = (PositionConstants.positionMaxJerk); //RPS^3

    //tuning values
    positionMotorConfig.Slot0.kG = PositionConstants.positionKg; //V
    positionMotorConfig.Slot0.kS = PositionConstants.positionKs; //V
    positionMotorConfig.Slot0.kV = PositionConstants.positionKv; //V/RPS
    positionMotorConfig.Slot0.kA = PositionConstants.positionKa; //V/(RPS^2)
    positionMotorConfig.Slot0.kP = PositionConstants.positionKp; //V/RPS
    positionMotorConfig.Slot0.kI = PositionConstants.positionKi; //V/rotations
    positionMotorConfig.Slot0.kD = PositionConstants.positionKd; //V/(RPS^2)

    //state when motor has no commands
    positionMotorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake; //keep position, resistance added (not too effective, use default commands for effective position holding)
    
    //apply config
    positionMotor.getConfigurator().apply(positionMotorConfig);

    //sysid
    sysIdRoutine = new SysIdRoutine(
        new SysIdRoutine.Config(
            null,        // Use default ramp rate (1 V/s)
            Volts.of(4), // Reduce dynamic step voltage to 4 to prevent brownout
            null,        // Use default timeout (10 s)
                        // Log state with Phoenix SignalLogger class
            (state) -> SignalLogger.writeString("Position-Motor", state.toString())
        ),
        new SysIdRoutine.Mechanism(
            (volts) -> positionMotor.setControl(m_voltReq.withOutput(volts.in(Volts))),
            null,
            this
        )
    );
}


@Override
public void periodic() {
  // This method will be called once per scheduler run
}

@Override
public void simulationPeriodic() {
  // This method will be called once per scheduler run during simulation
}

//functions
public void turnPositive() {
  targetAngle += 10.0; //turn 10 degrees
  double targetPosition = (targetAngle / 360.0 * PositionConstants.gearRatio); //convert angle into motor rotations
  positionMotor.setControl(m_request.withPosition(targetPosition));
}

public void turnNegative() {
  targetAngle -= 10.0; //turn -10 degrees
  double targetPosition = (targetAngle / 360.0 * PositionConstants.gearRatio); //convert angle into motor rotations
  positionMotor.setControl(m_request.withPosition(targetPosition));
}

public void stopTurn() {
  double targetPosition = (targetAngle / 360.0 * PositionConstants.gearRatio); //convert angle into motor rotations
  positionMotor.setControl(m_request.withPosition(targetPosition));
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
