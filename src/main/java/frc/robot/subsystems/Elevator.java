package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import java.util.function.DoubleSupplier;

public class Elevator extends SubsystemBase {
  private static final double kDtSeconds = 0.02;

  private SparkFlex m_leader;
  private RelativeEncoder m_enc;
  private ElevatorSim m_sim;

  private final ProfiledPIDController m_pid =
      new ProfiledPIDController(
          Constants.ElevatorConstants.kP,
          Constants.ElevatorConstants.kI,
          Constants.ElevatorConstants.kD,
          new TrapezoidProfile.Constraints(
              Constants.ElevatorConstants.kMaxVelMps, Constants.ElevatorConstants.kMaxAccelMps2));
  private final ElevatorFeedforward m_ff =
      new ElevatorFeedforward(Constants.ElevatorConstants.kS, Constants.ElevatorConstants.kG, Constants.ElevatorConstants.kV);

  private double m_goalM = Constants.ElevatorConstants.kMinM;
  private boolean m_wasDisabled = true;

  public Elevator() {
    int[] ids = Constants.ElevatorConstants.kMotorIds;
    if (RobotBase.isReal()) {
      m_leader = new SparkFlex(ids[0], MotorType.kBrushless);
      SparkFlexConfig cfg = baseCfg();
      cfg.inverted(Constants.ElevatorConstants.kLeaderInverted);
      cfg.encoder
          .positionConversionFactor(Constants.ElevatorConstants.kMetersPerRot)
          .velocityConversionFactor(Constants.ElevatorConstants .kMetersPerRot / 60.0);
      m_leader.configure(cfg, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
      m_enc = m_leader.getEncoder();
      m_enc.setPosition(Constants.ElevatorConstants.kMinM);

      for (int i = 1; i < ids.length; i++) {
        SparkFlex follower = new SparkFlex(ids[i], MotorType.kBrushless);
        SparkFlexConfig fCfg = baseCfg();
        fCfg.follow(m_leader, Constants.ElevatorConstants.kFollowerInverted[i]);
        follower.configure(fCfg, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
      }
    } else {
      double drumRad =
          Constants.ElevatorConstants.kMetersPerRot * Constants.ElevatorConstants.kReduction / (2.0 * Math.PI);
      m_sim =
          new ElevatorSim(
              DCMotor.getNeoVortex(ids.length),
              Constants.ElevatorConstants.kReduction,
              6.0,
              drumRad,
              Constants.ElevatorConstants.kMinM,
              Constants.ElevatorConstants.kMaxM,
              true,
              Constants.ElevatorConstants.kMinM);
    }
    m_pid.setTolerance(Constants.ElevatorConstants.kPosTolM, Constants.ElevatorConstants.kVelTolMps);
    m_pid.reset(Constants.ElevatorConstants.kMinM, 0.0);
  }

  private static SparkFlexConfig baseCfg() {
    SparkFlexConfig cfg = new SparkFlexConfig();
    cfg.idleMode(IdleMode.kBrake)
    .smartCurrentLimit(Constants.ElevatorConstants.kCurrentLimit)
    .voltageCompensation(12.0);
    return cfg;
  }
  
  public double getPosM() {
    return RobotBase.isReal() ? m_enc.getPosition() : m_sim.getPositionMeters();
  }

  public double getVelMps() {
    return RobotBase.isReal() ? m_enc.getVelocity() : m_sim.getVelocityMetersPerSecond();
  }

  public boolean atGoal() {
    return m_pid.atGoal();
  }

  public void setGoalM(double meters) {
    m_goalM = MathUtil.clamp(meters, Constants.ElevatorConstants.kMinM, Constants.ElevatorConstants.kMaxM);
  }

  public void zero() {
    double pos = Constants.ElevatorConstants.kMinM;
    if (RobotBase.isReal()) {
      m_enc.setPosition(pos);
    } else {
      m_sim.setState(pos, 0.0);
    }
    m_goalM = pos;
    m_pid.reset(pos, 0.0);
  }

  public Command goToCommand(double meters) {
    return runOnce(() -> setGoalM(meters)).andThen(run(() -> {})).until(this::atGoal);
  }

  public Command manualCommand(DoubleSupplier stick, DoubleSupplier scale) {
    return run(
        () -> {
          double raw = stick.getAsDouble();
          double shaped = Math.copySign(raw * raw, raw);
          double vel = shaped * Constants.ElevatorConstants.kMaxVelMps * scale.getAsDouble();
          double pos = getPosM();
          double next =
              MathUtil.clamp(
                  m_goalM + vel * kDtSeconds,
                  pos - Constants.ElevatorConstants.kMaxGoalLeadM,
                  pos + Constants.ElevatorConstants.kMaxGoalLeadM);
          setGoalM(next);
        });
  }

  @Override
  public void periodic() {
    double pos = getPosM();
    double vel = getVelMps();
    boolean disabled = DriverStation.isDisabled();

    double volts = 0.0;
    if (disabled) {
      m_goalM = pos;
      m_pid.reset(pos, vel);
      m_wasDisabled = true;
    } else {
      if (m_wasDisabled) {
        m_pid.reset(pos, vel);
        m_wasDisabled = false;
      }
      m_pid.setGoal(m_goalM);
      double pidOut = m_pid.calculate(pos);
      double ffOut = m_ff.calculate(m_pid.getSetpoint().velocity);
      volts = MathUtil.clamp(pidOut + ffOut, -12.0, 12.0);
    }

    if (RobotBase.isReal()) {
      m_leader.setVoltage(volts);
    } else {
      m_sim.setInputVoltage(volts);
      m_sim.update(kDtSeconds);
    }

    SmartDashboard.putNumber("Elevator/PosIn", Units.metersToInches(pos));
    SmartDashboard.putNumber("Elevator/GoalIn", Units.metersToInches(m_goalM));
    SmartDashboard.putNumber("Elevator/Volts", volts);
    SmartDashboard.putBoolean("Elevator/AtGoal", atGoal());
  }
}