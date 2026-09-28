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

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

import frc.robot.Constants.PositionConstants;



public class ExamplePositionSubsystem extends SubsystemBase {

  private final TalonFX positionMotor;
  private final TalonFXConfiguration positionMotorConfig;
  public double target;
  final MotionMagicVoltage m_request = new MotionMagicVoltage(0.0);

  private final VoltageOut sysIdControl = new VoltageOut(0);
  private final SysIdRoutine sysIdRoutine;

  /** Creates a new positionSubsystem. */
  public ExamplePositionSubsystem() {
    //initialization
    positionMotor = new TalonFX(PositionConstants.positionMotorId);
    positionMotorConfig = new TalonFXConfiguration();
    target = 0.0;

    //current limits
    positionMotorConfig.CurrentLimits.SupplyCurrentLimit = (PositionConstants.positionSupplyCurrentLimit);
    positionMotorConfig.CurrentLimits.SupplyCurrentLimitEnable = (true);
    positionMotorConfig.CurrentLimits.StatorCurrentLimit = (PositionConstants.positionStatorCurrentLimit);
    positionMotorConfig.CurrentLimits.StatorCurrentLimitEnable = (true);

    //motion magic maxes
    positionMotorConfig.MotionMagic.MotionMagicCruiseVelocity = (PositionConstants.positionMaxVelocity);
    positionMotorConfig.MotionMagic.MotionMagicAcceleration = (PositionConstants.positionMaxAcceleration);
    positionMotorConfig.MotionMagic.MotionMagicJerk = (PositionConstants.positionMaxJerk);

    //tuning values
    positionMotorConfig.Slot0.kG = PositionConstants.positionKg; //V
    positionMotorConfig.Slot0.kS = PositionConstants.positionKs; //V
    positionMotorConfig.Slot0.kV = PositionConstants.positionKv; //V/RPS
    positionMotorConfig.Slot0.kA = PositionConstants.positionKa; //V/(RPS^2)
    positionMotorConfig.Slot0.kP = PositionConstants.positionKp; //V/RPS
    positionMotorConfig.Slot0.kI = PositionConstants.positionKi; //V/rotations
    positionMotorConfig.Slot0.kD = PositionConstants.positionKd; //V/(RPS^2)

    //apply config
    positionMotor.getConfigurator().apply(positionMotorConfig);

    sysIdRoutine = new SysIdRoutine(
      new SysIdRoutine.Config(
        Volts.of(0.5).per(Second) , // Quasi - increases by 0.1 V per sec
        Volts.of(1.5), // Dynamic - jumps to 0.5 V
        Seconds.of(10) // maxes at 10s
      ),
      new SysIdRoutine.Mechanism (
        (Voltage volts) -> {
          positionMotor.setControl(sysIdControl.withOutput(volts.in(Volts)));
        },
        (SysIdRoutineLog log) -> {
          log.motor("Position-Motor")
            .voltage(Volts.of(positionMotor.getMotorVoltage().
              getValueAsDouble()))
            .angularPosition (Rotations.of(positionMotor.getPosition().
              getValueAsDouble()))
            .angularVelocity(RotationsPerSecond.of(positionMotor.
              getVelocity().getValueAsDouble()));
        },
        this
      )
    );
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }

  //functions
  public void turnPositive() {
    target += 0.5; //arbitrary number that should be changed to match position movement units
    positionMotor.setControl(m_request.withPosition(target));
  }

  public void turnNegative() {
    target -= 0.5; //arbitrary number that should be changed to match position movement units
    positionMotor.setControl(m_request.withPosition(target));
  }

  public void stopTurn() {
    positionMotor.setControl(m_request.withPosition(target));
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

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }

  public Command sysIdQuasistatic ( SysIdRoutine . Direction direction ) {
  return sysIdRoutine . quasistatic ( direction ) ;
  }
 
  public Command sysIdDynamic ( SysIdRoutine . Direction direction ) {
    return sysIdRoutine . dynamic ( direction ) ;
  }
}
