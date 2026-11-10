package org.carlmontrobotics.commands;

import static org.carlmontrobotics.Constants.DrivetrainC.*;

import org.carlmontrobotics.subsystems.Drivetrain;

// math
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;

public class DriveToPoint extends Command {

  private Pose2d currentPosition;
  private Drivetrain drivetrain;
  private Pose2d targetPosition;
  
  public DriveToPoint(
      Drivetrain drivetrain, 
      Pose2d targetPosition
    ) {
    this.drivetrain = drivetrain;
    this.targetPosition = targetPosition; 
    
    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {
    drivetrain.setIsPID(true); //turn on velocity pid thing
    drivetrain.resetPositionalPID(); 
  }
  
  @Override
  public void execute() {
    drivetrain.driveToPoint(targetPosition.getX(), targetPosition.getY(), targetPosition.getRotation());
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.stop();
  }

  @Override
  public boolean isFinished() {
    Pose2d currentPosition = drivetrain.getPose();
    double distanceError = currentPosition.getTranslation().getDistance(targetPosition.getTranslation());
    double rotationError = Math.abs(currentPosition.getRotation().minus(targetPosition.getRotation()).getDegrees());
    return distanceError < POSITION_TOLERANCE_METERS && rotationError < ROTATION_TOLERANCE_DEGREES;
  }
}

 

