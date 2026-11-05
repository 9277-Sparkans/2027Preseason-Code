package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Second;


import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;

import edu.wpi.first.units.measure.Velocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.PositionConstants;
import frc.robot.Constants.VelocityConstants;

public class ExampleVelocitySubsystem extends SubsystemBase{

private final TalonFX velocityMotor;
  private final TalonFXConfiguration velocityMotorConfig;
  final MotionMagicVelocityVoltage m_request = new MotionMagicVelocityVoltage(0.0);

  private final VoltageOut sysIdControl = new VoltageOut(0);
  private final SysIdRoutine sysIdRoutine;


    public ExampleVelocitySubsystem(){

        //initialization
        velocityMotor = new TalonFX(VelocityConstants.velocityMotorId);
        velocityMotorConfig = new TalonFXConfiguration();

        //current limits
        velocityMotorConfig.CurrentLimits.SupplyCurrentLimit = (VelocityConstants.velocitySupplyCurrentLimit); //A current being drawn from battery, distribution of battery current to different motors
        velocityMotorConfig.CurrentLimits.SupplyCurrentLimitEnable = (true);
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

        //apply config
        velocityMotor.getConfigurator().apply(velocityMotorConfig);

        sysIdRoutine = new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.of(0.5).per(Second), //Quasistatic V/second
                Volts.of(5), //0-7v dynamic test
                Seconds.of(10) // max 10 seconds/test
            ),

            new SysIdRoutine.Mechanism(
                (Voltage volts) -> {
                    velocityMotor.setControl(sysIdControl.withOutput(volts.in(Volts)));

                },
                (SysIdRoutineLog log) -> {
                    log.motor("velocityMotor")
                    .voltage(Volts.of(velocityMotor.getMotorVoltage().getValueAsDouble()))
                    .angularPosition(Rotations.of(velocityMotor.getPosition().getValueAsDouble()))
                    .angularVelocity(RotationsPerSecond.of(velocityMotor.getVelocity().getValueAsDouble()));

                },
                this
            )
        );
    }

    //functions
    public void spinAtVelocity(double rps){
        velocityMotor.setControl(m_request.withVelocity(rps));
    }

    public void stopSpin(){
        velocityMotor.set(0);
    }

    public boolean atTargetRPS(double targetRPS, double tolerance){
        return Math.abs(velocityMotor.getVelocity().getValueAsDouble() - targetRPS) < tolerance;
    }

    //sysid commands
    public Command sysIdQuasistatic(SysIdRoutine.Direction direction){
        return sysIdRoutine.quasistatic(direction);
    }

    public Command sysIdDynamic(SysIdRoutine.Direction direction){
        return sysIdRoutine.dynamic(direction);
    }

}