package frc.robot.drivetrain;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class SwerveModule extends SubsystemBase {
    private final SparkMax driveMotor;
    private final SparkMax rotationMotor;

    // built-in spark max encoders
    private final RelativeEncoder driveEncoder;
    private final RelativeEncoder rotationEncoder;

    private final CANcoder canCoder;
    private final double canCoderOffsetRad;
    
    // PID controllers
    private final PIDController drivePIDController;
    private final PIDController rotationPIDController;

    
    public SwerveModule(
      int driveMotorID,
      int rotationMotorID,
      int canCoderID,
      double canCoderOffsetRad,
      boolean isDriveInverted
    ) {
      // motor controller initialization
      driveMotor = new SparkMax(driveMotorID, MotorType.kBrushless);
      rotationMotor = new SparkMax(rotationMotorID, MotorType.kBrushless);

      // motor controller configuration
      configureMotor(driveMotor, 
                      isDriveInverted, 
                      IdleMode.kBrake,
                      DrivetrainConstants.drivePositionConversionFactor, 
                      DrivetrainConstants.driveVelocityConversionFactor
      );
      configureMotor(rotationMotor, 
                      isDriveInverted, 
                      IdleMode.kBrake,
                      DrivetrainConstants.rotationPositionConversionFactor, 
                      DrivetrainConstants.rotationVelocityConversionFactor
      );
      driveMotor.clearFaults();
      rotationMotor.clearFaults();

      // PIDs
      drivePIDController = new PIDController(DrivetrainConstants.kPDrive, DrivetrainConstants.kIDrive, DrivetrainConstants.kDDrive);

      rotationPIDController = new PIDController(DrivetrainConstants.kPRotation, DrivetrainConstants.kIRotation, DrivetrainConstants.kDRotation);
      rotationPIDController.setTolerance(DrivetrainConstants.kToleranceRotation);
      rotationPIDController.enableContinuousInput(-Math.PI, Math.PI);

      // encoders
      canCoder = new CANcoder(canCoderID);
      this.canCoderOffsetRad = canCoderOffsetRad;
      configureCanCoder();
      driveEncoder = driveMotor.getEncoder();
      rotationEncoder = rotationMotor.getEncoder();
    }

    /** Easy configuration for SparkMax motor controllers */
    public void configureMotor(
      SparkMax motorController,
      boolean isInverted,
      IdleMode idleMode,
      double positionConversionFactor,
      double velocityConversionFactor
    ) {
        SparkMaxConfig config = new SparkMaxConfig();
        config
          .inverted(isInverted)
          .idleMode(idleMode);
        config.encoder
          .positionConversionFactor(positionConversionFactor)
          .velocityConversionFactor(velocityConversionFactor);
        motorController.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    /** Easy configuration for CANcoders<p>
     * [0,1) wrap range, apply offset, CCW+ direction
     */
    public void configureCanCoder(){
      CANcoderConfiguration config = new CANcoderConfiguration();

      // makes rotation range [0,1) for calculating radians (wraps the output)
      config.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 1;

      // makes CCW positive
      config.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
      
      // TESTTESTTESTTESTTESTTESTTESTTESTTESTTESTTESTTESTTESTTESTTESTTEST
      // apply offset in rotations
      // config.MagnetSensor.MagnetOffset = canCoderOffsetRad / (2 * Math.PI);

      // apply config
      canCoder.getConfigurator().apply(config);
    }

    /** Set the desired state of the swerve module */
    public void setState(SwerveModuleState desiredState){
      if (Math.abs(desiredState.speedMetersPerSecond) < 0.0001){
        stop();
        return;
      }

      // minimizes rotation magnitude
      desiredState = optimize(desiredState, getState().angle);

      // set rotation motor with PID controller
      rotationMotor.set(rotationPIDController.calculate(getCANCoderRad(), desiredState.angle.getRadians()));

      // set drive motor speed
      driveMotor.set(drivePIDController.calculate(getDriveVelocity(), desiredState.speedMetersPerSecond / DrivetrainConstants.maxVelocity));
    }

    /** Optimize the desired swerve module state to prevent rotation greater than 90 degrees */
    public static SwerveModuleState optimize(SwerveModuleState desiredState, Rotation2d currentAngle){
      var delta = (desiredState.angle).minus(currentAngle);
      if (Math.abs(delta.getDegrees()) > 90){
        return new SwerveModuleState(-desiredState.speedMetersPerSecond, desiredState.angle.rotateBy(Rotation2d.kPi));
      }
      else{
        return desiredState;
      }
    }

    /** Returns the current state of the swerve module */
    public SwerveModuleState getState(){
      return new SwerveModuleState(getDriveVelocity(), new Rotation2d(getCANCoderRad()));
    }

    /** Set the initial rotation encoder offset to that of the CANcoder */
    public void initRotationOffset() {
      rotationEncoder.setPosition(getCANCoderRad());
    }

    /** Returns the current position of the CANCoder in radians */
    public double getCANCoderRad() {
      double absolutePosition = canCoder.getAbsolutePosition().getValueAsDouble();
      double angle = (2 * Math.PI * absolutePosition) - canCoderOffsetRad;
      return angle % (2 * Math.PI);
    }

    /**
     * Reset the encoder positions
     * <p>Drive encoder to 0; Rotation encoder to CANCoder position
     */
    public void resetEncoder() {
      driveEncoder.setPosition(0);
      rotationEncoder.setPosition(getCANCoderRad());
    }

    /** Returns the current drive velocity */
    public double getDriveVelocity(){
      return driveEncoder.getVelocity();
    }

    /** Returns the current rotation velocity */
    public double getRotationVelocity(){
      return rotationEncoder.getVelocity();
    }

    /** Stops the swerve module */
    public void stop(){
      driveMotor.stopMotor();
      rotationMotor.stopMotor();
    }

    /** Returns the current drive position */
    public double getDrivePosition() {
      return driveEncoder.getPosition();
    }
  
    /** Returns the current rotation position */
    public double getRotationPosition() {
      return getCANCoderRad();
    }
  
    @Override
    public void periodic() {
      // This method will be called once per scheduler run
    }
}
