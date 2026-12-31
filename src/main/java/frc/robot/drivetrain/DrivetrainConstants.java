package frc.robot.drivetrain;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;

public class DrivetrainConstants {
    // Swerve Kinematics, X forward/backward and Y is left/right
    public static final double wheelBase = Units.inchesToMeters(27); // distance between inside front wheels
    public static final double trackWidth = Units.inchesToMeters(24); // distance between side wheels
    public static final double wheelDiameter = Units.inchesToMeters(4.0);
    public static final SwerveDriveKinematics SwerveDriveKinematics = new SwerveDriveKinematics(
        new Translation2d(wheelBase / 2.0, trackWidth / 2.0), // front left (+,+)
        new Translation2d(wheelBase / 2.0, -trackWidth / 2.0), // front right (+,-)
        new Translation2d(-wheelBase / 2.0, trackWidth / 2.0), // back left (-,+)
        new Translation2d(-wheelBase / 2.0, -trackWidth / 2.0) // back right (-,-)
    );

    /* ================== */
    /* CONVERSION FACTORS */
    /* ================== */

    public static final double driveGearRatio = 6.746;
    public static final double rotationGearRatio = 21.4286;

    // Given motor rotations, convert to meters traveled
    // (1 rev / Gear Ratio) * ((2 * PI * r) / (1 Rev)) = 
    // (2 * PI * r) / (Gear Ratio) = 
    public static final double drivePositionConversionFactor = Math.PI * Units.inchesToMeters(wheelDiameter) / driveGearRatio; // 0.0472867872

    // dx/dt
    // Given RPM, convert to m/s
    public static final double driveVelocityConversionFactor = drivePositionConversionFactor / 60.0;

    // Given Motor Rotations, convert to Radians travelled
    // (1 rev / Gear Ratio) * ((2 * PI) RAD / (1 Rev))
    // (2 * PI) RAD / (Gear Ratio)
    public static final double rotationPositionConversionFactor = 2 * Math.PI / rotationGearRatio; // 0.293215

    // Given RPM, convert to radians/seconds
    public static final double rotationVelocityConversionFactor = rotationPositionConversionFactor / 60.0;

    /* =========== */
    /* CONSTRAINTS */
    /* =========== */

    // maximillian
    public static final double attainableMaxVelocity = 5; // m/s
    public static final double maxVelocity = 5; // m/s
    public static final double maxAcceleration = 7; // m/s^2
    public static final double maxAngularVelocity = 2 * Math.PI; // rad/s
    public static final double maxAngularAcceleration = 4 * Math.PI; // rad/s^2
    // Teleop Max Speeds
    public static final double kTeleDriveMaxSpeed = 1; // m/s
    public static final double kTeleDriveMaxAngularSpeed = 2; // rad/s


    /* ============== */
    /* SWERVE MODULES */
    /* ============== */

    // Front Left Module
    public static final int kFLDrive = 2;
    public static final int kFLRotate = 7;
    public static final int kFLCanCoder = 51;
    public static final double kFLOffsetRad = 0.12793 * 2 * Math.PI;
    public static final boolean fLIsInverted = true;

    // Front Right Module
    public static final int kFRDrive = 3;
    public static final int kFRRotate = 17;
    public static final int kFRCanCoder = 53;
    public static final double kFROffsetRad = 0.470215 * 2 * Math.PI;
    public static final boolean fRIsInverted = true;

    // Back Left Module
    public static final int kBLDrive = 6;
    public static final int kBLRotate = 9;
    public static final int kBLCanCoder = 54;
    public static final double kBLOffsetRad = 0.586182 * 2 * Math.PI;
    public static final boolean bLIsInverted = true;

    // Back Right Module
    public static final int kBRDrive = 15;
    public static final int kBRRotate = 5;
    public static final int kBRCanCoder = 52;
    public static final double kBROffsetRad = 0.647461 * 2 * Math.PI;
    public static final boolean bRIsInverted = true;

    // Pigeon Gyro ID
    public static final int kGyroID = 50;

    /* =============================== */
    /* SWERVE MODULE CONTROL CONSTANTS */
    /* =============================== */

    public static final double kPDrive = .21;
    public static final double kIDrive = 0.0;
    public static final double kDDrive  = 0.0;
    // public static final SimpleMotorFeedforward driveFF = new SimpleMotorFeedforward(0.2, 2.5, 0.0);

    public static final double kPRotation = 0.57; // working BL and FR p-value: .56
    public static final double kIRotation = 0.0;
    public static final double kDRotation = 0.005;
    public static final double kToleranceRotation = 0.01;
}
