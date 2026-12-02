package frc.robot;

import edu.wpi.first.math.util.Units;

public final class Constants {
  private Constants() {}

  public static final class OIConstants {
    public static final int kDriverPort = 0;   // Xbox
    public static final int kOperatorPort = 1; // Logitech Extreme 3D Pro
    public static final double kXboxDeadband = 0.08;
    public static final double kJoyDeadband = 0.10;
  }

  public static final class ClimberConstants {
    public static final int kLeftId = 1, kRightId = 0;
    public static final boolean kLeftInverted = false, kRightInverted = true;
    public static final double kSlowSpeed = 0.04, kFastSpeed = 0.60;
  }

  public static final class ElbowConstants {
    public static final int kMotorId = 5;
    public static final boolean kInverted = false;
    public static final int kCurrentLimit = 40;
    public static final double kGearRatio = 100.0;
    public static final double kDegPerRot = 360.0 / kGearRatio;

    public static final double kMinDeg = 0.0, kMaxDeg = 120.0, kStartDeg = 0.0;
    public static final double kManualMaxDegPerSec = 60.0;
    public static final double kToleranceDeg = 2.0;

    public static final double kP = 0.02, kI = 0.0, kD = 0.001, kG = 0.0;
    public static final double kMaxOutput = 0.5;

    public static final double kStowDeg = 0.0, kMidDeg = 60.0, kHighDeg = 110.0;
  }
  
  public static final class ElevatorConstants {
    public static final int[] kMotorIds = {10, 11, 12, 13};
    public static final boolean kLeaderInverted = false;
    public static final boolean[] kFollowerInverted = {false, true, false, true};
    public static final int kCurrentLimit = 50;

    public static final double kReduction = 25.0;
    public static final double kDrumDiameterM = Units.inchesToMeters(2.0);
    public static final double kCascadeMultiplier = 2.0;
    public static final double kMetersPerRot =
        (Math.PI * kDrumDiameterM / kReduction) * kCascadeMultiplier;

    public static final double kMinM = 0.0, kMaxM = Units.inchesToMeters(40.0);
    public static final double kStowM = kMinM, kMidM = Units.inchesToMeters(20.0), kHighM = kMaxM;

    public static final double kMaxVelMps = 1.0, kMaxAccelMps2 = 2.0;
    public static final double kMaxGoalLeadM = Units.inchesToMeters(6.0);
    public static final double kMinSpeedScale = 0.25;

    public static final double kS = 0.10, kG = 0.40;
    public static final double kV = 12.0 / ((6784.0 / 60.0) * kMetersPerRot);
    public static final double kP = 20.0, kI = 0.0, kD = 0.5;
    public static final double kPosTolM = Units.inchesToMeters(0.4), kVelTolMps = 0.05;
  }

  public static final class SwerveConstants {
    public static final double kMaxSpeedMps = 4.5;
    public static final double kTranslationScale = 0.8;
  }

  public static final class VisionConstants {
    public static final String kName = "limelight";
    public static final int kPipeline = 0;
    public static final double kCamForwardM = 0.30, kCamSideM = 0.0, kCamUpM = 0.50;
    public static final double kCamRollDeg = 0.0, kCamPitchDeg = 25.0, kCamYawDeg = 0.0;
    public static final double kTagHeightM = 1.45;

    public static final double kAimP = 0.03, kAimI = 0.0, kAimD = 0.0015;
    public static final double kAimTolDeg = 1.5, kAimMaxOut = 0.6;
    public static final double kMaxTagDistM = 4.0, kMaxYawRateDegPerSec = 720.0;
  }
}
