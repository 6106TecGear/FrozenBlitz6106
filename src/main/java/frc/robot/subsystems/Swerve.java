
package frc.robot.subsystems;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import java.io.File;
import java.io.IOException;
import java.util.function.Supplier;
import swervelib.SwerveDrive;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;

public class Swerve extends SubsystemBase {
  private final SwerveDrive m_drive;

  public Swerve() {
    SwerveDriveTelemetry.verbosity = TelemetryVerbosity.HIGH;
    try {
      m_drive = new SwerveParser(new File(Filesystem.getDeployDirectory(), "swerve"))
          .createSwerveDrive(Constants.Swerve.kMaxSpeedMps);
    } catch (IOException e) {
      throw new RuntimeException("Failed to load YAGSL swerve configs", e);
    }
    m_drive.setHeadingCorrection(false);
    m_drive.setCosineCompensator(!RobotBase.isSimulation());
    m_drive.setAngularVelocityCompensation(true, true, 0.1);
    m_drive.setModuleEncoderAutoSynchronize(false, 1);
  }

  public Command driveFieldOriented(Supplier<ChassisSpeeds> speeds) {
    return run(() -> m_drive.driveFieldOriented(speeds.get()));
  }

  public void drive(Translation2d translation, double rotRadPerSec, boolean fieldRelative) {
    m_drive.drive(translation, rotRadPerSec, fieldRelative, false);
  }

  public void stop() { m_drive.drive(new ChassisSpeeds()); }
  public Command lockCommand() { return run(m_drive::lockPose); }

  /** Points all 4 modules straight forward (0 deg) without driving. */
  public Command alignForwardCommand() {
    SwerveModuleState straight = new SwerveModuleState(0.0, Rotation2d.kZero);
    SwerveModuleState[] states = {straight, straight, straight, straight};
    return run(() -> m_drive.setModuleStates(states, false));
  }

  public Command zeroGyroCommand() {
    return runOnce(() -> {
      m_drive.zeroGyro();
      if (DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red) {
        m_drive.resetOdometry(new Pose2d(getPose().getTranslation(), Rotation2d.k180deg));
      }
    }).ignoringDisable(true);
  }

  public Pose2d getPose() { return m_drive.getPose(); }
  public Rotation2d getHeading() { return getPose().getRotation(); }
  public double getYawRateDegPerSec() { return m_drive.getGyro().getYawAngularVelocity().in(Units.DegreesPerSecond); }
  public double getMaximumChassisAngularVelocity() { return m_drive.getMaximumChassisAngularVelocity(); }
  public SwerveDrive getSwerveDrive() { return m_drive; }

  public void addVisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {
    m_drive.addVisionMeasurement(pose, timestamp, stdDevs);
  }
}

