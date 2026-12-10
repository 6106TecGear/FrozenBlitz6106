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
import edu.wpi.first.math.filter.Debouncer;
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
import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;

public class Elevator extends SubsystemBase {
  private static final double kDtSeconds = 0.02;

  private SparkFlex m_leader;
  private final List<SparkFlex> m_followers = new ArrayList<>();
  private RelativeEncoder m_enc;
  private ElevatorSim m_sim;

  private double m_kP = Constants.ElevatorConstants.kP;
  private double m_kI = Constants.ElevatorConstants.kI;
  private double m_kD = Constants.ElevatorConstants.kD;
  private double m_kG = Constants.ElevatorConstants.kG;

  private final ProfiledPIDController m_pid =
      new ProfiledPIDController(
          m_kP,
          m_kI,
          m_kD,
          new TrapezoidProfile.Constraints(
              Constants.ElevatorConstants.kMaxVelMps, Constants.ElevatorConstants.kMaxAccelMps2));
  private ElevatorFeedforward m_ff =
      new ElevatorFeedforward(Constants.ElevatorConstants.kS, m_kG, Constants.ElevatorConstants.kV);

  private double m_goalM = Constants.ElevatorConstants.kMinM;
  private boolean m_wasDisabled = true;

  // Closed-loop PID + kG hold by default (openLoopTestMode only if openLoopTestCommand is used)
  private boolean m_openLoopTestMode = false;
  private double m_testDutyCycle = 0.0;
  private final Debouncer m_stallDebouncer = new Debouncer(Constants.ElevatorConstants.kStallDebounceSec);
  private int m_stalledDir = 0; // +1 stalled going up, -1 stalled going down, 0 not stalled

  public Elevator() {
    int[] ids = Constants.ElevatorConstants.kMotorIds;
    if (RobotBase.isReal()) {
      m_leader = new SparkFlex(ids[0], MotorType.kBrushless);
      SparkFlexConfig cfg = baseCfg();
      cfg.inverted(Constants.ElevatorConstants.kLeaderInverted);
      cfg.encoder
          .positionConversionFactor(Constants.ElevatorConstants.kMetersPerRot)
          .velocityConversionFactor(Constants.ElevatorConstants .kMetersPerRot / 60.0);
      cfg.softLimit
          .forwardSoftLimit(Constants.ElevatorConstants.kMaxM)
          .forwardSoftLimitEnabled(true)
          .reverseSoftLimit(Constants.ElevatorConstants.kMinM)
          .reverseSoftLimitEnabled(true);
      m_leader.configure(cfg, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
      m_enc = m_leader.getEncoder();
      m_enc.setPosition(Constants.ElevatorConstants.kMinM);

      for (int i = 1; i < ids.length; i++) {
        SparkFlex follower = new SparkFlex(ids[i], MotorType.kBrushless);
        SparkFlexConfig fCfg = baseCfg();
        fCfg.follow(m_leader, Constants.ElevatorConstants.kFollowerInverted[i]);
        follower.configure(fCfg, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        m_followers.add(follower);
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

    SmartDashboard.putNumber("Elevator/kP", m_kP);
    SmartDashboard.putNumber("Elevator/kI", m_kI);
    SmartDashboard.putNumber("Elevator/kD", m_kD);
    SmartDashboard.putNumber("Elevator/kG", m_kG);
  }

  private static SparkFlexConfig baseCfg() {
    SparkFlexConfig cfg = new SparkFlexConfig();
    cfg.idleMode(IdleMode.kBrake)
        .smartCurrentLimit(Constants.ElevatorConstants.kCurrentLimit)
        .openLoopRampRate(Constants.ElevatorConstants.kRampRateSec)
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
    m_openLoopTestMode = false;
    m_goalM = MathUtil.clamp(meters, Constants.ElevatorConstants.kMinM, Constants.ElevatorConstants.kMaxM);
  }

  public boolean isStalled() {
    return m_stalledDir != 0;
  }

  public void clearStall() {
    m_stalledDir = 0;
    m_stallDebouncer.calculate(false);
  }

  /** Slow controlled open-loop test command (clamped to kTestMaxDutyCycle, stops on chain stop). */
  public Command openLoopTestCommand(DoubleSupplier dutyCycleSupplier) {
    return run(
            () -> {
              m_openLoopTestMode = true;
              m_testDutyCycle =
                  MathUtil.clamp(
                      dutyCycleSupplier.getAsDouble(),
                      -Constants.ElevatorConstants.kTestMaxDutyCycle,
                      Constants.ElevatorConstants.kTestMaxDutyCycle);
            })
        .finallyDo(() -> m_testDutyCycle = 0.0);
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
    // Live PID & kG tuning from SmartDashboard / Glass
    double p = SmartDashboard.getNumber("Elevator/kP", m_kP);
    double i = SmartDashboard.getNumber("Elevator/kI", m_kI);
    double d = SmartDashboard.getNumber("Elevator/kD", m_kD);
    double g = SmartDashboard.getNumber("Elevator/kG", m_kG);
    if (p != m_kP || i != m_kI || d != m_kD || g != m_kG) {
      m_kP = p;
      m_kI = i;
      m_kD = d;
      m_kG = g;
      m_pid.setPID(m_kP, m_kI, m_kD);
      m_ff = new ElevatorFeedforward(Constants.ElevatorConstants.kS, m_kG, Constants.ElevatorConstants.kV);
    }

    double pos = getPosM();
    double vel = getVelMps();
    boolean disabled = DriverStation.isDisabled();

    double volts = 0.0;
    if (disabled) {
      m_goalM = pos;
      m_testDutyCycle = 0.0;
      m_pid.reset(pos, vel);
      clearStall();
      m_wasDisabled = true;
    } else if (m_openLoopTestMode) {
      volts = MathUtil.clamp(m_testDutyCycle * 12.0, -12.0, 12.0);
      m_goalM = pos;
      m_pid.reset(pos, vel);
      m_wasDisabled = false;
    } else {
      if (m_wasDisabled) {
        m_pid.reset(pos, vel);
        m_wasDisabled = false;
      }
      m_pid.setGoal(m_goalM);
      if (m_goalM <= Constants.ElevatorConstants.kMinM + 0.005
          && pos <= Constants.ElevatorConstants.kMinM + 0.01) {
        // Resting at the bottom: don't apply kG so it never creeps up on Enable
        volts = 0.0;
      } else {
        double pidOut = m_pid.calculate(pos);
        double ffOut = m_ff.calculate(m_pid.getSetpoint().velocity);
        volts = MathUtil.clamp(pidOut + ffOut, -12.0, 12.0);
      }
    }

    double leaderAmps = RobotBase.isReal() ? m_leader.getOutputCurrent() : 0.0;
    double followerAmps = 0.0;
    if (RobotBase.isReal()) {
      for (SparkFlex f : m_followers) {
        followerAmps = Math.max(followerAmps, f.getOutputCurrent());
      }
    }
    double maxAmps = Math.max(leaderAmps, followerAmps);

    int cmdDir = Math.abs(volts) > 0.25 ? (int) Math.signum(volts) : 0;
    if (cmdDir != 0 && m_stalledDir != 0 && cmdDir != m_stalledDir) {
      // Moving in the opposite direction clears the physical-stop lock
      clearStall();
    }

    boolean stallingNow =
        cmdDir != 0
            && maxAmps >= Constants.ElevatorConstants.kStallCurrentAmps
            && Math.abs(vel) <= Constants.ElevatorConstants.kStallVelThresholdMps;
    if (m_stallDebouncer.calculate(stallingNow)) {
      m_stalledDir = cmdDir;
    }

    if (m_stalledDir != 0 && cmdDir == m_stalledDir) {
      volts = 0.0;
    }

    // Software position limits: never move below kMinM or above kMaxM even in open-loop test
    if ((pos <= Constants.ElevatorConstants.kMinM && volts < 0.0)
        || (pos >= Constants.ElevatorConstants.kMaxM && volts > 0.0)) {
      volts = 0.0;
    }

    if (Constants.ElevatorConstants.kTrainingWheelsMode) {
      double maxTestVolts = Constants.ElevatorConstants.kTestMaxDutyCycle * 12.0;
      volts = MathUtil.clamp(volts, -maxTestVolts, maxTestVolts);
    }

    if (RobotBase.isReal()) {
      m_leader.setVoltage(volts);
    } else {
      m_sim.setInputVoltage(volts);
      m_sim.update(kDtSeconds);
    }

    SmartDashboard.putBoolean("Elevator/TrainingWheels", Constants.ElevatorConstants.kTrainingWheelsMode);
    SmartDashboard.putNumber("Elevator/PosIn", Units.metersToInches(pos));
    SmartDashboard.putNumber("Elevator/GoalIn", Units.metersToInches(m_goalM));
    SmartDashboard.putNumber("Elevator/VelMps", vel);
    SmartDashboard.putNumber("Elevator/Volts", volts);
    SmartDashboard.putNumber("Elevator/LeaderAmps", leaderAmps);
    SmartDashboard.putNumber("Elevator/FollowerAmps", followerAmps);
    SmartDashboard.putNumber("Elevator/StalledDir", m_stalledDir);
    SmartDashboard.putBoolean("Elevator/AtGoal", atGoal());
  }
}