package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

public class Robot extends TimedRobot {
  private final RobotContainer m_container = new RobotContainer();
  private Command m_autoCommand;

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
    // m_container.updateVisionPose(); // Uncomment when Swerve is active
  }

  @Override
  public void autonomousInit() {
    m_autoCommand = m_container.getAutonomousCommand();
    if (m_autoCommand != null) m_autoCommand.schedule();
  }

  @Override
  public void teleopInit() {
    if (m_autoCommand != null) m_autoCommand.cancel();
  }

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }
}
