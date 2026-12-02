package frc.robot;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.Climber;
import frc.robot.subsystems.Elbow;
import frc.robot.subsystems.Elevator;
// import frc.robot.subsystems.Swerve;
import frc.robot.subsystems.Vision;
import frc.robot.util.Controller;
import frc.robot.Constants.OIConstants;
import frc.robot.Constants.ElbowConstants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.ClimberConstants;
// import swervelib.SwerveInputStream;
// import swervelib.SwerveInputStream;

public class RobotContainer {
  // private final Swerve m_swerve = new Swerve();
  private final Climber m_climber = new Climber();
  private final Elbow m_elbow = new Elbow();
  private final Elevator m_elevator = new Elevator();
  private final Vision m_vision = new Vision();
  private final Controller m_oi = new Controller(OIConstants.kDriverPort, OIConstants.kOperatorPort);

  public RobotContainer() {
    configureBindings();
  }

  private void configureBindings() {
    // --- ELBOW (Extreme 3D Pro Y-Axis & Buttons 3, 4, 5) ---
    m_elbow.setDefaultCommand(m_elbow.manualCommand(m_oi::joyY));
    new Trigger(() -> m_oi.joyBtn(3)).onTrue(m_elbow.goToCommand(ElbowConstants.kStowDeg));
    new Trigger(() -> m_oi.joyBtn(4)).onTrue(m_elbow.goToCommand(ElbowConstants.kMidDeg));
    new Trigger(() -> m_oi.joyBtn(5)).onTrue(m_elbow.goToCommand(ElbowConstants.kHighDeg));

    // --- ELEVATOR (Hold Trigger + Stick Y for manual; Buttons 6, 7, 8 presets; 12 zero) ---
    new Trigger(m_oi::joyTrigger).whileTrue(m_elevator.manualCommand(m_oi::joyY, m_oi::joySpeedScale));
    new Trigger(() -> m_oi.joyBtn(6)).onTrue(m_elevator.goToCommand(ElevatorConstants.kStowM));
    new Trigger(() -> m_oi.joyBtn(7)).onTrue(m_elevator.goToCommand(ElevatorConstants.kMidM));
    new Trigger(() -> m_oi.joyBtn(8)).onTrue(m_elevator.goToCommand(ElevatorConstants.kHighM));
    new Trigger(() -> m_oi.joyBtn(12)).onTrue(Commands.runOnce(m_elevator::zero, m_elevator));

    // --- CLIMBER (Xbox Bumpers = slow, Y/B = fast) ---
    new Trigger(() -> m_oi.rb() ^ m_oi.lb())
        .whileTrue(m_climber.runCommand((m_oi.rb() ? ClimberConstants.kSlowSpeed : -ClimberConstants.kSlowSpeed)));
    new Trigger(() -> m_oi.y() ^ m_oi.b())
        .whileTrue(m_climber.runCommand((m_oi.y() ? ClimberConstants.kFastSpeed : -ClimberConstants.kFastSpeed)));
      m_climber.runCommand(0.0).schedule(); // stop climber when no buttons pressed
    /* --- SWERVE & VISION (Uncomment when swerve JSON configs are ready) ---
    SwerveInputStream driveInput = SwerveInputStream.of(
            m_swerve.getSwerveDrive(), m_oi::leftYRaw, () -> -m_oi.leftXRaw())
        .withControllerRotationAxis(() -> -m_oi.rightXRaw())
        .deadband(OIConstants.kXboxDeadband)
        .scaleTranslation(SwerveConstants.kTranslationScale)
        .allianceRelativeControl(true);

    m_swerve.setDefaultCommand(m_swerve.driveFieldOriented(driveInput));
    new Trigger(m_oi::start).onTrue(m_swerve.zeroGyroCommand());
    new Trigger(m_oi::back).whileTrue(m_swerve.lockCommand());
    new Trigger(m_oi::a).whileTrue(m_vision.aimCommand(m_swerve));
    */
  }

  /*
  public void updateVisionPose() {
    m_vision.getPoseEstimate(m_swerve.getHeading().getDegrees(), m_swerve.getYawRateDegPerSec())
        .ifPresent(est -> m_swerve.addVisionMeasurement(
            est.pose, est.timestampSeconds, VecBuilder.fill(0.7, 0.7, 9999999)));
  }
  */

  public Command getAutonomousCommand() {
    return Commands.none();
  }
}
