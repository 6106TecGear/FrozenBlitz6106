package frc.robot.subsystems;

import com.ctre.phoenix.motorcontrol.ControlMode;
import com.ctre.phoenix.motorcontrol.NeutralMode;
import com.ctre.phoenix.motorcontrol.can.VictorSPX;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import java.util.function.DoubleSupplier;

public class Climber extends SubsystemBase {
  private final VictorSPX m_left = new VictorSPX(Constants.ClimberConstants.kLeftId);
  private final VictorSPX m_right = new VictorSPX(Constants.ClimberConstants.kRightId);
  private double m_output = 0.0;

  public Climber() {
    for (VictorSPX v : new VictorSPX[] {m_left, m_right}) {
      v.configFactoryDefault();
      v.setNeutralMode(NeutralMode.Brake);
    }
    m_left.setInverted(Constants.ClimberConstants.kLeftInverted);
    m_right.setInverted(Constants.ClimberConstants.kRightInverted);
  }

  public void setPercent(double percent) {
    m_output = MathUtil.clamp(percent, -1.0, 1.0);
  }

  public Command runCommand(DoubleSupplier speed) {
    return runEnd(() -> setPercent(speed.getAsDouble()), () -> setPercent(0.0));
  }

  public Command runCommand(double speed) {
    return runCommand(() -> speed);
  }

  @Override
  public void periodic() {
    m_left.set(ControlMode.PercentOutput, m_output);
    m_right.set(ControlMode.PercentOutput, m_output);
    SmartDashboard.putNumber("Climber/Output", m_output);
  }
}
