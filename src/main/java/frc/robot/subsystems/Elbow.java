package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import java.util.function.DoubleSupplier;

public class Elbow extends SubsystemBase {
  private final SparkFlex m_motor = new SparkFlex(Constants.ElbowConstants.kMotorId, MotorType.kBrushless);
  private final SparkFlexConfig m_cfg = new SparkFlexConfig();
  private final SparkClosedLoopController m_pid = m_motor.getClosedLoopController();
  private final RelativeEncoder m_enc = m_motor.getEncoder();

  private double m_kP = Constants.ElbowConstants.kP, m_kI = Constants.ElbowConstants.kI;
  private double m_kD = Constants.ElbowConstants.kD, m_kG = Constants.ElbowConstants.kG;
  private double m_targetDeg = Constants.ElbowConstants.kStartDeg;

  public Elbow() {
    m_cfg.inverted(Constants.ElbowConstants.kInverted)
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(Constants.ElbowConstants.kCurrentLimit);
    m_cfg.encoder
        .positionConversionFactor(Constants.ElbowConstants.kDegPerRot)
        .velocityConversionFactor(Constants.ElbowConstants.kDegPerRot / 60.0);
    m_cfg.softLimit
        .forwardSoftLimit(Constants.ElbowConstants.kMaxDeg).forwardSoftLimitEnabled(true)
        .reverseSoftLimit(Constants.ElbowConstants.kMinDeg).reverseSoftLimitEnabled(true);
    m_cfg.closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(m_kP, m_kI, m_kD, ClosedLoopSlot.kSlot0)
        .outputRange(-Constants.ElbowConstants.kMaxOutput, Constants.ElbowConstants.kMaxOutput, ClosedLoopSlot.kSlot0);
    m_motor.configure(m_cfg, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    m_enc.setPosition(Constants.ElbowConstants.kStartDeg);

    SmartDashboard.putNumber("Elbow/kP", m_kP);
    SmartDashboard.putNumber("Elbow/kI", m_kI);
    SmartDashboard.putNumber("Elbow/kD", m_kD);
    SmartDashboard.putNumber("Elbow/kG", m_kG);
  }

  public void setAngle(double deg) {
    m_targetDeg = MathUtil.clamp(deg, Constants.ElbowConstants.kMinDeg, Constants.ElbowConstants.kMaxDeg);
  }

  public double getAngle() { return m_enc.getPosition(); }
  public boolean atTarget() { return Math.abs(getAngle() - m_targetDeg) <= Constants.ElbowConstants.kToleranceDeg; }
  public Command goToCommand(double deg) {
    return runOnce(() -> setAngle(deg)).andThen(run(() -> {})).until(this::atTarget);
  }

  public Command manualCommand(DoubleSupplier axis) {
    return run(() -> {
      double in = axis.getAsDouble();
      if (in != 0.0) setAngle(m_targetDeg + in * Constants.ElbowConstants.kManualMaxDegPerSec * 0.02);
    });
  }

  @Override
  public void periodic() {
    double p = SmartDashboard.getNumber("Elbow/kP", m_kP);
    double i = SmartDashboard.getNumber("Elbow/kI", m_kI);
    double d = SmartDashboard.getNumber("Elbow/kD", m_kD);
    m_kG = SmartDashboard.getNumber("Elbow/kG", m_kG);
    if (p != m_kP || i != m_kI || d != m_kD) {
      m_kP = p; m_kI = i; m_kD = d;
      m_cfg.closedLoop.pid(m_kP, m_kI, m_kD, ClosedLoopSlot.kSlot0);
      m_motor.configure(m_cfg, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    if (DriverStation.isDisabled()) m_targetDeg = getAngle();

    double ffVolts = m_kG * Math.cos(Math.toRadians(getAngle()));
    m_pid.setSetpoint(m_targetDeg, ControlType.kPosition, ClosedLoopSlot.kSlot0, ffVolts);

    SmartDashboard.putNumber("Elbow/Angle", getAngle());
    SmartDashboard.putNumber("Elbow/Target", m_targetDeg);
    SmartDashboard.putBoolean("Elbow/AtTarget", atTarget());
  }
}
