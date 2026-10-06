package frc.robot.subsystems;

import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.generated.Constants.PositionLeaderFollowerConstants;


public class ExampleLeaderFollowerPositionSubsystem extends SubsystemBase{
    private final TalonFX positionMotor1 = new TalonFX(PositionLeaderFollowerConstants.positionMotor1Id );
    private final TalonFX positionMotor2 = new TalonFX(PositionLeaderFollowerConstants.positionMotor2Id);
    private final MotionMagicVoltage request = new MotionMagicVoltage(0).withSlot(0);
    

    //note that an absolute encoder was used here instead of the built in encoder 

    public ExampleLeaderFollowerPositionSubsystem(){
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotionMagic.MotionMagicAcceleration = PositionLeaderFollowerConstants.Acceleration;
        config.MotionMagic.MotionMagicCruiseVelocity = PositionLeaderFollowerConstants.CruiseVelocity;
        config.MotionMagic.MotionMagicJerk = PositionLeaderFollowerConstants.HingeConstants.Jerk;
        config.Slot0.kG = PositionLeaderFollowerConstants.positionKg;
        config.Slot0.kS = PositionLeaderFollowerConstants.positionKs;
        config.Slot0.kV = PositionLeaderFollowerConstants.positionKv;
        config.Slot0.kP = PositionLeaderFollowerConstants.positionKp;
        config.Slot0.kI = PositionLeaderFollowerConstants.positionKi;
        config.Slot0.kD = PositionLeaderFollowerConstants.positionKd;
        config.Feedback.FeedbackRemoteSensorID = PositionLeaderFollowerConstants.encoderID;
        config.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
        config.Feedback.RotorToSensorRatio = 12;
        config.CurrentLimits.StatorCurrentLimit = PositionLeaderFollowerConstants.MaxCurrent;
        config.CurrentLimits.StatorCurrentLimitEnable = true; 
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        positionMotor1.getConfigurator().apply(config);
        positionMotor1.getConfigurator().apply(config);

        positionMotor2.setControl(new Follower(PositionLeaderFollowerConstants.positionMotor1Id, MotorAlignmentValue.Opposed)); //will need to figure out if opposed or not 
    }

    public void down(double rotation){
        positionMotor1.setControl(request.withPosition(rotation));
        
        
    }
    
   



    
}
