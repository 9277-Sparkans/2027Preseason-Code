package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Second;


import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.controls.Follower;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.motorcontrol.Talon;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.VelocityLeaderFollowerConstants;
import frc.robot.Constants.VelocityConstants;

public class ExampleLeaderFollowerVelocitySubsystem extends SubsystemBase{

    private final TalonFX velocityMotor1 = new TalonFX(VelocityLeaderFollowerConstants.velocityMotor1Id);
    private final TalonFX velocityMotor2 = new TalonFX(VelocityLeaderFollowerConstants.velocityMotor2Id);
    private final MotionMagicVelocityVoltage request = new MotionMagicVelocityVoltage(0).withSlot(0).withAcceleration(120);
    
    public final VoltageOut sysIdControl = new VoltageOut(0);
    private final SysIdRoutine sysIdRoutine;


    public ExampleLeaderFollowerVelocitySubsystem(){

        TalonFXConfiguration config = new TalonFXConfiguration(); //create motor configuration

        //configure velocity tuning 
        config.Slot0.kG = VelocityConstants.velocityKg;
        config.Slot0.kS = VelocityConstants.velocityKs;
        config.Slot0.kV = VelocityConstants.velocityKv;
        config.Slot0.kA = VelocityConstants.velocityKa;
        config.Slot0.kP = VelocityConstants.velocityKp;
        config.Slot0.kI = VelocityConstants.velocityKi;
        config.Slot0.kD = VelocityConstants.velocityKd;


        config.CurrentLimits.StatorCurrentLimit = 80; //limits current to motor
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;

        velocityMotor1.getConfigurator().apply(config); //applies all configurations to the motor
        velocityMotor2.getConfigurator().apply(config);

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

    public void runAtVelocity(double rps){
        velocityMotor1.setControl(request.withVelocity(rps));
    
    }
    public void stop(){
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