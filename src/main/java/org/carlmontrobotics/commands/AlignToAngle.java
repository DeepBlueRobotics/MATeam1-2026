package org.carlmontrobotics.commands;

import org.carlmontrobotics.subsystems.Drivetrain;
import static org.carlmontrobotics.Constants.DrivetrainC.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;

import edu.wpi.first.wpilibj2.command.Command;

public class AlignToAngle extends Command {

  private Drivetrain drivetrain;
  private final PIDController turnPID;
  private final double targetAngle;
  
  public AlignToAngle(Drivetrain drivetrain, double targetAngle) {
    this.drivetrain = drivetrain;
    this.targetAngle = targetAngle;
    this.turnPID = new PIDController(0.015, 0.0, 0.0);
    this.turnPID.enableContinuousInput(-180.0, 180.0);
    this.turnPID.setTolerance(ROTATION_TOLERANCE_DEGREES); // 5deg

    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {
    drivetrain.setIsPID(false);
    turnPID.reset();
  }
  
  @Override
  public void execute() {
    double rotateSpeed = MathUtil.clamp(turnPID.calculate(drivetrain.getHeadingDegrees(), targetAngle), -0.5, 0.5);
    drivetrain.drive(0.0, 0.0, rotateSpeed);
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.stop();
    drivetrain.setIsPID(true);
  }

  @Override
  public boolean isFinished() {
    return turnPID.atSetpoint(); //stops turning when at angle
}
}

 

