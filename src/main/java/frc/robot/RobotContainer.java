// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.controller;
import frc.robot.commands.Controller;
import frc.robot.commands.ElbowManualCommand;
import frc.robot.subsystems.Climber;
import frc.robot.subsystems.Elbow;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.ExampleSubsystem;
import frc.robot.subsystems.Swerve;
import frc.robot.subsystems.Vision;

/**
 * This class is where the bulk of the robot should be declared. Since
 * Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in
 * the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of
 * the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  // private final Climber m_climber = new Climber(); // Disabled: no Climber/Victor SPX on robot (ID 1 collided with CANCoder FL)
  private final Elbow m_elbow = new Elbow();
  private final Elevator m_elevator = new Elevator();
  private final Swerve m_swerve = new Swerve();
  private final Vision m_vision = new Vision();

  /**
   * Xbox (driver) + Logitech Extreme 3D Pro (operator), both read through our
   * Controller class.
   */
  private final Controller m_controller = new Controller(controller.kDriverControllerPort,
      controller.kOperatorJoystickPort);

  /**
   * Lets Robot.java use the SAME climber (never create a second Climber: same CAN
   * IDs).
   */
  // public Climber getClimber() {
  //   return m_climber;
  // }

  public Swerve getSwerve() {
    return m_swerve;
  }

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {
    // Configure the trigger bindings
    configureBindings();
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be
   * created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with
   * an arbitrary
   * predicate.
   */
  private void configureBindings() {
    // ---------------- ELBOW (Extreme 3D base buttons 7/8 - slow & safe) ----------------
    // Hold button 7 to raise slowly (20 deg/s), button 8 to lower slowly; PID holds when released.
    m_elbow.setDefaultCommand(
        new ElbowManualCommand(
            m_elbow,
            () ->
                (m_controller.joyButtonHeld(7) ? 1.0 : 0.0)
                    - (m_controller.joyButtonHeld(8) ? 1.0 : 0.0)));

    // Presets disabled during initial slow testing (re-enable after verifying 0..180 travel):
    // new Trigger(() -> m_controller.joyButtonHeld(3)).onTrue(m_elbow.stowCommand());
    // new Trigger(() -> m_controller.joyButtonHeld(4)).onTrue(m_elbow.midCommand());
    // new Trigger(() -> m_controller.joyButtonHeld(5)).onTrue(m_elbow.highCommand());

    // ---------------- CLIMBER (Xbox) ----------------
    // NOTE: no default command on the climber while testing from
    // Robot.teleopPeriodic(),
    // otherwise the scheduler overwrites the test output every loop.
    // Full-speed manual control (right trigger = up, left trigger = down), enable
    // after testing:
    // m_climber.setDefaultCommand(m_climber.manualCommand(m_controller::triggersDifference));

    // Preset positions need an encoder on the climber (see Constants.Climber)
    // if (m_climber.hasEncoder()) {
    //   new Trigger(m_controller::yHeld).onTrue(m_climber.extendCommand());
    //   new Trigger(m_controller::xHeld).onTrue(m_climber.climbCommand());
    //   new Trigger(m_controller::bHeld).onTrue(m_climber.stowCommand());
    // }

    // ---------------- ELEVATOR (Logitech Extreme 3D Pro POV Hat - Profiled PID + kG hold) ----------------
    // Hold Hat Up to raise smoothly, Hat Down to lower smoothly; PID + kG holds height when released.
    m_elevator.setDefaultCommand(
        m_elevator.manualCommand(
            () -> (m_controller.joyHatUp() ? 1.0 : 0.0) - (m_controller.joyHatDown() ? 1.0 : 0.0),
            () -> 1.0));

    // ---------------- SWERVE (Logitech Extreme 3D Pro - Field Oriented) ----------------
    // Forward/Back = joyY, Strafe = -joyX, Rotate = -joyTwist, Speed limit = base slider (25%..100%)
    m_swerve.setDefaultCommand(
        m_swerve.driveFieldOriented(
            () -> {
              double scale =
                  MathUtil.interpolate(
                      Constants.Swerve.kMinSpeedScale, 1.0, m_controller.joySlider());
              double vx = m_controller.joyY() * Constants.Swerve.kMaxSpeedMps * scale;
              double vy = -m_controller.joyX() * Constants.Swerve.kMaxSpeedMps * scale;
              double omega =
                  -m_controller.joyTwist() * m_swerve.getMaximumChassisAngularVelocity() * scale;
              return new ChassisSpeeds(vx, vy, omega);
            }));

    // Thumb button (2) zeroes the gyro; button 6 locks wheels in X-stance; trigger (1) aligns all wheels forward
    new Trigger(m_controller::joyThumbHeld).onTrue(m_swerve.zeroGyroCommand());
    new Trigger(() -> m_controller.joyButtonHeld(6)).whileTrue(m_swerve.lockCommand());
    new Trigger(m_controller::joyTriggerHeld).whileTrue(m_swerve.alignForwardCommand());

    // ---------------- VISION (Limelight 3) ----------------
    // Once the Swerve has a drive method, hold A to rotate toward the AprilTag:
    // new Trigger(m_controller::aHeld)
    // .whileTrue(new AimAtTagCommand(m_vision, rot -> m_swerve.drive(0, 0, rot)));
  }
}
