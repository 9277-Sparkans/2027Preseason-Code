package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Amps;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.configs.ClosedLoopGeneralConfigs;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.Slot1Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.mechanisms.DifferentialMotorConstants;
import com.ctre.phoenix6.mechanisms.DifferentialMotorConstants.DifferentialPigeon2Source;
import com.ctre.phoenix6.mechanisms.SimpleDifferentialMechanism;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.controls.DifferentialMotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;

import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.units.measure.Velocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.DifferentialConstants;

public class ExampleDifferentialSubsystem extends SubsystemBase{

  private final VoltageOut m_voltReq = new VoltageOut(0.0);

  private final SysIdRoutine sysIdRoutine;

  // Average axis gains typically go in Slot 0
  private static final Slot0Configs averageGains = new Slot0Configs()
    .withKP(DifferentialConstants.averageKp).withKI(DifferentialConstants.averageKi).withKD(DifferentialConstants.averageKd)
    .withKG(DifferentialConstants.averageKg).withKS(DifferentialConstants.averageKs).withKV(DifferentialConstants.averageKv).withKA(DifferentialConstants.averageKa)
    .withGravityType(GravityTypeValue.Arm_Cosine);

  // Difference axis gains typically go in Slot 1
  private static final Slot1Configs differenceGains = new Slot1Configs()
    .withKP(DifferentialConstants.differenceKp).withKI(DifferentialConstants.differenceKi).withKD(DifferentialConstants.differenceKd)
    .withKS(DifferentialConstants.differenceKs).withKV(DifferentialConstants.differenceKv);

  private static final double kAverageGearRatio = DifferentialConstants.averageGearRatio; //output gear/input gear
  private static final double kDifferenceGearRatio = DifferentialConstants.differenceGearRatio; //output gear/input gear

  // Initial configs for the differential leader and follower motor controllers.
  // Some configs will be overwritten; check the `with*InitialConfigs()` API documentation.
  private static final TalonFXConfiguration leaderInitialConfigs = new TalonFXConfiguration()
    .withMotorOutput(
        new MotorOutputConfigs()
          .withNeutralMode(NeutralModeValue.Brake)
    )
    .withCurrentLimits(
        new CurrentLimitsConfigs()
          .withStatorCurrentLimit(Amps.of(DifferentialConstants.differentialStatorCurrentLimit))
          .withStatorCurrentLimitEnable(true)
    )
    .withFeedback(
        new FeedbackConfigs()
          .withSensorToMechanismRatio(kAverageGearRatio)
    )
    .withClosedLoopGeneral(
        new ClosedLoopGeneralConfigs()
          // differential wrist is continuous on the difference axis
          .withDifferentialContinuousWrap(true)
    )
    .withSlot0(averageGains)
    .withSlot1(differenceGains)
    .withMotionMagic(
      new MotionMagicConfigs()
          .withMotionMagicCruiseVelocity(DifferentialConstants.differentialMaxVelocity)
          .withMotionMagicAcceleration(DifferentialConstants.differentialMaxAcceleration)
    );
  private static final TalonFXConfiguration followerInitialConfigs = new TalonFXConfiguration()
    .withFeedback(
        new FeedbackConfigs()
          .withSensorToMechanismRatio(kAverageGearRatio)
    );

  // CAN bus that the devices are located on;
  // All mechanism devices must share the same CAN bus
  private static final CANBus kCANBus = new CANBus("canivore", "./logs/diff.hoot");

  private static final DifferentialMotorConstants<TalonFXConfiguration> differentialConstants =
    new DifferentialMotorConstants<TalonFXConfiguration>()
        .withCANBusName(kCANBus.getName())
        .withLeaderId(DifferentialConstants.differentialMotorId1)
        .withFollowerId(DifferentialConstants.differentialMotorId2)
        .withAlignment(MotorAlignmentValue.Aligned)
        .withSensorToDifferentialRatio(kDifferenceGearRatio)
        .withClosedLoopRate(200.0)
        .withLeaderInitialConfigs(leaderInitialConfigs)
        .withFollowerInitialConfigs(followerInitialConfigs)
        .withFollowerUsesCommonLeaderConfigs(true);

  // Construct the mechanism, Difference axis uses half the difference between the motors
  private final SimpleDifferentialMechanism<TalonFX> diffMech =
    new SimpleDifferentialMechanism<TalonFX>(TalonFX::new, differentialConstants);

  // // Construct the mechanism, Difference axis uses the yaw of a Pigeon 2
  // private final Pigeon2 pigeon2 = new Pigeon2(0, kCANBus);
  // private final SimpleDifferentialMechanism<TalonFX> diffMech =
  //    new SimpleDifferentialMechanism<TalonFX>(
  //       TalonFX::new, differentialConstants,
  //       pigeon2, DifferentialPigeon2Source.Yaw
  //    );

  // Run Motion Magic on the Average axis, Position on the Difference axis
  final DifferentialMotionMagicVoltage diffRequest = new DifferentialMotionMagicVoltage(0, 0).withAverageSlot(0).withDifferentialSlot(1);

  // Apply a TrapezoidProfile to the Difference axis for smoother motion
  final TrapezoidProfile diffProfile = new TrapezoidProfile(
    new TrapezoidProfile.Constraints(DifferentialConstants.differentialMaxVelocity, DifferentialConstants.differentialMaxAcceleration)
  );
  TrapezoidProfile.State diffSetpoint = new TrapezoidProfile.State();
  TrapezoidProfile.State diffGoal = new TrapezoidProfile.State();



  public ExampleDifferentialSubsystem(){

      //state when diff. mechanism has no commands
      diffMech.configNeutralMode(NeutralModeValue.Brake); //spin freely, no added resistance

      // Update the Difference setpoint and control the mechanism
      diffGoal = new TrapezoidProfile.State(5.0, 0.0);
      diffSetpoint = diffProfile.calculate(0.020, diffSetpoint, diffGoal);

      sysIdRoutine = new SysIdRoutine(
          new SysIdRoutine.Config(
              null,        // Use default ramp rate (1 V/s)
              Volts.of(4), // Reduce dynamic step voltage to 4 to prevent brownout
              null,        // Use default timeout (10 s)
                          // Log state with Phoenix SignalLogger class
              (state) -> SignalLogger.writeString("Differential-Motor", state.toString())
          ),
          new SysIdRoutine.Mechanism(
              (volts) -> diffMech.getLeader().setControl(m_voltReq.withOutput(volts.in(Volts))),
              null,
              this
          )
      );
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }

  public void controlMech() {
    diffMech.setControl(diffRequest.withAveragePosition(10.0));
  }

  public Command controlMechCommand(){
    return runOnce(() -> controlMech());
  }

  //sysid commands
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction){
      return sysIdRoutine.quasistatic(direction);
  }

  public Command sysIdDynamic(SysIdRoutine.Direction direction){
      return sysIdRoutine.dynamic(direction);
  }
}