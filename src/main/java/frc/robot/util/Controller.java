package frc.robot.util;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.XboxController;

public class Controller {
  private static final double kXboxDeadband = 0.08;
  private static final double kJoyDeadband = 0.08;
  private static final double kMinSpeedScale = 0.25;

  private final XboxController m_xbox;
  private final Joystick m_joy;

  public Controller(int xboxPort, int joyPort) {
    m_xbox = new XboxController(xboxPort);
    m_joy = new Joystick(joyPort);
  }

  // Xbox Buttons
  public boolean a()     { return m_xbox.getAButton(); }
  public boolean b()     { return m_xbox.getBButton(); }
  public boolean x()     { return m_xbox.getXButton(); }
  public boolean y()     { return m_xbox.getYButton(); }
  public boolean lb()    { return m_xbox.getLeftBumperButton(); }
  public boolean rb()    { return m_xbox.getRightBumperButton(); }
  public boolean start() { return m_xbox.getStartButton(); }
  public boolean back()  { return m_xbox.getBackButton(); }

  // Xbox Axes (Y inverted so up = +1)
  public double leftXRaw()  { return m_xbox.getLeftX(); }
  public double leftYRaw()  { return -m_xbox.getLeftY(); }
  public double rightXRaw() { return m_xbox.getRightX(); }
  public double leftX()     { return MathUtil.applyDeadband(leftXRaw(), kXboxDeadband); }
  public double leftY()     { return MathUtil.applyDeadband(leftYRaw(), kXboxDeadband); }
  public double rightX()    { return MathUtil.applyDeadband(rightXRaw(), kXboxDeadband); }

  // Extreme 3D Pro
  public double joyY() {
    return m_joy == null ? 0.0 : MathUtil.applyDeadband(-m_joy.getRawAxis(1), kJoyDeadband);
  }

  public double joySpeedScale() {
    if (m_joy == null) return 1.0;
    double slider01 = (1.0 - m_joy.getRawAxis(3)) / 2.0; // 0 (back) to 1 (forward)
    return MathUtil.interpolate(kMinSpeedScale, 1.0, slider01);
  }

  public boolean joyTrigger()      { return joyBtn(1); }
  public boolean joyBtn(int index) { return m_joy != null && m_joy.getRawButton(index); }
}
