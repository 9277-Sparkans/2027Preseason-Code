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
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;

import edu.wpi.first.units.measure.Velocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.VelocityConstants;

public class ExampleVelocitySubsystem extends SubsystemBase{

private final TalonFX velocityMotor;
  private final TalonFXConfiguration velocityMotorConfig;
  final MotionMagicVelocityVoltage m_request = new MotionMagicVelocityVoltage(0.0);

  private final VoltageOut m_voltReq = new VoltageOut(0.0);

  private final SysIdRoutine sysIdRoutine;

  private double vel;


public ExampleVelocitySubsystem(){

    //initialization
    velocityMotor = new TalonFX(VelocityConstants.velocityMotorId);
    velocityMotorConfig = new TalonFXConfiguration();

    vel = 0.0;

    //sets gear ratio !!! ANY COMMAND TO MOTOR WILL AFFECT MECHANISM !!! 10 rotation means 10 rotation of the arm/turret/etc
    velocityMotorConfig.Feedback.SensorToMechanismRatio = (VelocityConstants.gearRatio); //output gear/input gear

    //current limits
    velocityMotorConfig.CurrentLimits.StatorCurrentLimit = (VelocityConstants.velocityStatorCurrentLimit); //A current running through motor
    velocityMotorConfig.CurrentLimits.StatorCurrentLimitEnable = (true);

    //motion magic maxes
    velocityMotorConfig.MotionMagic.MotionMagicCruiseVelocity = (VelocityConstants.velocityMaxVelocity); //RPS
    velocityMotorConfig.MotionMagic.MotionMagicAcceleration = (VelocityConstants.velocityMaxAcceleration); //RPS^2
    velocityMotorConfig.MotionMagic.MotionMagicJerk = (VelocityConstants.velocityMaxJerk); //RPS^3

    //tuning values
    velocityMotorConfig.Slot0.kG = VelocityConstants.velocityKg; //V
    velocityMotorConfig.Slot0.kS = VelocityConstants.velocityKs; //V
    velocityMotorConfig.Slot0.kV = VelocityConstants.velocityKv; //V/RPS
    velocityMotorConfig.Slot0.kA = VelocityConstants.velocityKa; //V/(RPS^2)
    velocityMotorConfig.Slot0.kP = VelocityConstants.velocityKp; //V/RPS
    velocityMotorConfig.Slot0.kI = VelocityConstants.velocityKi; //V/rotations
    velocityMotorConfig.Slot0.kD = VelocityConstants.velocityKd; //V/(RPS^2)

    //state when motor has no commands
    velocityMotorConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast; //spin freely, no added resistance

    //apply config
    velocityMotor.getConfigurator().apply(velocityMotorConfig);

    sysIdRoutine = new SysIdRoutine(
        new SysIdRoutine.Config(
            null,        // Use default ramp rate (1 V/s)
            Volts.of(4), // Reduce dynamic step voltage to 4 to prevent brownout
            null,        // Use default timeout (10 s)
                        // Log state with Phoenix SignalLogger class
            (state) -> SignalLogger.writeString("Velocity-Motor", state.toString())
        ),
        new SysIdRoutine.Mechanism(
            (volts) -> velocityMotor.setControl(m_voltReq.withOutput(volts.in(Volts))),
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
    velocityMotor.setControl(m_request.withVelocity(vel));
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

//sysid commands
public Command sysIdQuasistatic(SysIdRoutine.Direction direction){
    return sysIdRoutine.quasistatic(direction);
}

public Command sysIdDynamic(SysIdRoutine.Direction direction){
    return sysIdRoutine.dynamic(direction);
}
}