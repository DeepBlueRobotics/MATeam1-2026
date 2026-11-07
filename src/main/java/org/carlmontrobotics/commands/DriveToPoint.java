package org.carlmontrobotics.commands;

import static org.carlmontrobotics.Constants.DrivetrainC.*;

import org.carlmontrobotics.subsystems.Drivetrain;

// math
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

import edu.wpi.first.wpilibj2.command.Command;

public class DriveToPoint extends Command {

  private final Drivetrain drivetrain;
  private final Pose2d targetPosition;
  
  public DriveToPoint(
      Drivetrain drivetrain, 
      double targetX, 
      double targetY, 
      Rotation2d targetR
    ) {
    this.drivetrain = drivetrain;
    this.targetPosition = new Pose2d(targetX, targetY, targetR);
    
    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {}
  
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

 

