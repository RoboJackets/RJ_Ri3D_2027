package frc.robot.drivetrain;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.Constants.OperatorConstants;

public class SwerveJoystickCmd extends Command {
    public final SwerveSubsystem drivetrain;
    private final DoubleSupplier forwardX, forwardY, rotation;
    private final SlewRateLimiter xLimiter, yLimiter, rLimiter;

    public SwerveJoystickCmd(
        SwerveSubsystem swerveSubsystem,
        DoubleSupplier forwardX,
        DoubleSupplier forwardY,
        DoubleSupplier rotation
    ) {
        this.drivetrain = swerveSubsystem;
        this.forwardX = forwardX;
        this.forwardY = forwardY;
        this.rotation = rotation;

        xLimiter = new SlewRateLimiter(DrivetrainConstants.maxAcceleration);
        yLimiter = new SlewRateLimiter(DrivetrainConstants.maxAcceleration);
        rLimiter = new SlewRateLimiter(DrivetrainConstants.maxAngularAcceleration);

        addRequirements(swerveSubsystem);
    }

    @Override
    public void initialize(){}

    @Override
    public void execute(){
        double xSpeed = -forwardX.getAsDouble();
        double ySpeed = -forwardY.getAsDouble();
        double rot = -rotation.getAsDouble();
        
        xSpeed = applyDeadbandAndLimiter(xSpeed, OperatorConstants.xDeadband, xLimiter, DrivetrainConstants.maxVelocity);
        ySpeed = applyDeadbandAndLimiter(ySpeed, OperatorConstants.yDeadband, yLimiter, DrivetrainConstants.maxVelocity);
        rot = applyDeadbandAndLimiter(rot, OperatorConstants.rDeadband, rLimiter, DrivetrainConstants.maxAngularVelocity);

        drivetrain.drive(
            xSpeed,
            ySpeed,
            rot,
            SwerveSubsystem.isFieldRelative
        );
    }

    public double applyDeadbandAndLimiter(
        double value,
        double deadband,
        SlewRateLimiter limiter,
        double maxSpeed
    ) {
        value = Math.abs(value) < deadband ? 0 : value;
        return limiter.calculate(value)*maxSpeed;
    }

    @Override
    public void end(boolean interrupted){
        drivetrain.stopModules();
    }

    @Override
    public boolean isFinished(){
        drivetrain.stopModules();
        return false;
    }
}
