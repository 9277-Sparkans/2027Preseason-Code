package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Second;

import com.ctre.phoenix6.SignalLogger;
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

public class ExampleLeaderFollowerVelocitySubsystem extends SubsystemBase{
  private final TalonFX velocityMotor1;
  private final TalonFX velocityMotor2;
  private final TalonFXConfiguration velocityMotor1Config;
  final MotionMagicVelocityVoltage m_request = new MotionMagicVelocityVoltage(0.0);

  private final VoltageOut m_voltReq = new VoltageOut(0);
  private final SysIdRoutine sysIdRoutine;

  private double vel;

public ExampleLeaderFollowerVelocitySubsystem(){
  //initialization
  velocityMotor1 = new TalonFX(VelocityLeaderFollowerConstants.velocityMotor1Id);
  velocityMotor2 = new TalonFX(VelocityLeaderFollowerConstants.velocityMotor2Id);
  velocityMotor1Config = new TalonFXConfiguration();

  vel = 0.0;

  //sets gear ratio !!! ANY COMMAND TO MOTOR WILL AFFECT MECHANISM !!! 10 rotation means 10 rotation of the arm/turret/etc
  velocityMotor1Config.Feedback.SensorToMechanismRatio = (VelocityLeaderFollowerConstants.gearRatio); //output gear/input gear

  //current limits
  velocityMotor1Config.CurrentLimits.StatorCurrentLimit = (VelocityLeaderFollowerConstants.velocityLeaderFollowerStatorCurrentLimit); //A current running through motor
  velocityMotor1Config.CurrentLimits.StatorCurrentLimitEnable = (true);

  //motion magic maxes
  velocityMotor1Config.MotionMagic.MotionMagicCruiseVelocity = (VelocityLeaderFollowerConstants.velocityLeaderFollowerMaxVelocity); //RPS
  velocityMotor1Config.MotionMagic.MotionMagicAcceleration = (VelocityLeaderFollowerConstants.velocityLeaderFollowerMaxAcceleration); //RPS^2
  velocityMotor1Config.MotionMagic.MotionMagicJerk = (VelocityLeaderFollowerConstants.velocityLeaderFollowerMaxJerk); //RPS^3

  //tuning values
  velocityMotor1Config.Slot0.kG = VelocityLeaderFollowerConstants.velocityLeaderFollowerKg; //V
  velocityMotor1Config.Slot0.kS = VelocityLeaderFollowerConstants.velocityLeaderFollowerKs; //V
  velocityMotor1Config.Slot0.kV = VelocityLeaderFollowerConstants.velocityLeaderFollowerKv; //V/RPS
  velocityMotor1Config.Slot0.kA = VelocityLeaderFollowerConstants.velocityLeaderFollowerKa; //V/(RPS^2)
  velocityMotor1Config.Slot0.kP = VelocityLeaderFollowerConstants.velocityLeaderFollowerKp; //V/RPS
  velocityMotor1Config.Slot0.kI = VelocityLeaderFollowerConstants.velocityLeaderFollowerKi; //V/rotations
  velocityMotor1Config.Slot0.kD = VelocityLeaderFollowerConstants.velocityLeaderFollowerKd; //V/(RPS^2)
  //state when motor has no commands
  velocityMotor1Config.MotorOutput.NeutralMode = NeutralModeValue.Coast; //spin freely, no added resistance

  //apply config
  velocityMotor1.getConfigurator().apply(velocityMotor1Config);
  velocityMotor2.getConfigurator().apply(velocityMotor1Config); //same configs to both motors

  velocityMotor2.setControl(new Follower(VelocityLeaderFollowerConstants.velocityMotor1Id, MotorAlignmentValue.Opposed)); //will needs to figure out for specific instances if motors go in same direction or opposite direction

  sysIdRoutine = new SysIdRoutine(
    new SysIdRoutine.Config(
      null,        // Use default ramp rate (1 V/s)
      Volts.of(4), // Reduce dynamic step voltage to 4 to prevent brownout
      null,        // Use default timeout (10 s)
                  // Log state with Phoenix SignalLogger class
      (state) -> SignalLogger.writeString("LeadFollowVelocity-Motor", state.toString())
    ),
    new SysIdRoutine.Mechanism(
      (volts) -> velocityMotor1.setControl(m_voltReq.withOutput(volts.in(Volts))),
      null,
      this
    )
  );
}

@Override
public void periodic() {
  // This method will be called once per scheduler run
  spinAtVelocity();
}

//functions
public void spinAtVelocity(){
    velocityMotor1.setControl(m_request.withVelocity(vel));
}

public void increaseVelocity(){
    vel+= 10.0;
}

public void decreaseVelocity(){
    vel-= 10.0;
}

public void stopSpin(){
    vel = 0.0;
}

public Command sysIdQuasistatic(SysIdRoutine.Direction direction){
    return sysIdRoutine.quasistatic(direction);
}

public Command sysIdDynamic(SysIdRoutine.Direction direction){
    return sysIdRoutine.dynamic(direction);
}

}