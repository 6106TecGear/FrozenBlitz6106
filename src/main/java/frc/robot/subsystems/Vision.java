package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.LimelightHelpers;
import frc.robot.LimelightHelpers.PoseEstimate;
import java.util.Optional;

public class Vision extends SubsystemBase {
  private final String m_name = Constants.VisionConstants.kName;
  private final PIDController m_aimPid =
      new PIDController(Constants.VisionConstants.kAimP, Constants.VisionConstants.kAimI, Constants.VisionConstants.kAimD);
  private double m_kP = Constants.VisionConstants.kAimP, m_kI = Constants.VisionConstants.kAimI, m_kD = Constants.VisionConstants.kAimD;

  public Vision() {
    LimelightHelpers.setPipelineIndex(m_name, Constants.VisionConstants.kPipeline);
    LimelightHelpers.setLEDMode_PipelineControl(m_name);
    LimelightHelpers.setCameraPose_RobotSpace(m_name,
        Constants.VisionConstants.kCamForwardM, Constants.VisionConstants.kCamSideM, Constants.VisionConstants.kCamUpM,
        Constants.VisionConstants.kCamRollDeg, Constants.VisionConstants.kCamPitchDeg, Constants.VisionConstants.kCamYawDeg);
    m_aimPid.setTolerance(Constants.VisionConstants.kAimTolDeg);

    SmartDashboard.putNumber("Vision/Aim kP", m_kP);
    SmartDashboard.putNumber("Vision/Aim kI", m_kI);
    SmartDashboard.putNumber("Vision/Aim kD", m_kD);
  }

  public boolean hasTarget() { return LimelightHelpers.getTV(m_name); }
  public double getTx()      { return LimelightHelpers.getTX(m_name); }
  public boolean isAimed()   { return hasTarget() && m_aimPid.atSetpoint(); }

  public double getDistanceM() {
    if (!hasTarget()) return Double.NaN;
    double tan = Math.tan(Math.toRadians(Constants.VisionConstants.kCamPitchDeg + LimelightHelpers.getTY(m_name)));
    return Math.abs(tan) < 1e-6 ? Double.NaN : (Constants.VisionConstants.kTagHeightM - Constants.VisionConstants.kCamUpM) / tan;
  }

  public double getAimOutput() {
    if (!hasTarget()) { m_aimPid.reset(); return 0.0; }
    return MathUtil.clamp(-m_aimPid.calculate(getTx(), 0.0), -Constants.VisionConstants.kAimMaxOut, Constants.VisionConstants.kAimMaxOut);
  }

  /* Uncomment when Swerve is active
  public Command aimCommand(Swerve swerve) {
    return runEnd(
            () -> swerve.drive(new Translation2d(), getAimOutput() * swerve.getMaximumChassisAngularVelocity(), false),
            swerve::stop)
        .until(this::isAimed);
  }
  */

  public Optional<PoseEstimate> getPoseEstimate(double yawDeg, double yawRateDegPerSec) {
    LimelightHelpers.SetRobotOrientation(m_name, yawDeg, yawRateDegPerSec, 0, 0, 0, 0);
    PoseEstimate est = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(m_name);
    if (est == null || est.tagCount == 0
        || Math.abs(yawRateDegPerSec) > Constants.VisionConstants.kMaxYawRateDegPerSec
        || est.avgTagDist > Constants.VisionConstants.kMaxTagDistM) {
      return Optional.empty();
    }
    return Optional.of(est);
  }

  @Override
  public void periodic() {
    double p = SmartDashboard.getNumber("Vision/Aim kP", m_kP);
    double i = SmartDashboard.getNumber("Vision/Aim kI", m_kI);
    double d = SmartDashboard.getNumber("Vision/Aim kD", m_kD);
    if (p != m_kP || i != m_kI || d != m_kD) {
      m_kP = p; m_kI = i; m_kD = d;
      m_aimPid.setPID(m_kP, m_kI, m_kD);
    }
    SmartDashboard.putBoolean("Vision/HasTarget", hasTarget());
    SmartDashboard.putNumber("Vision/DistanceM", getDistanceM());
  }
}
