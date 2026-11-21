package org.carlmontrobotics.commands;

import org.carlmontrobotics.subsystems.Drivetrain;
import static org.carlmontrobotics.Constants.DrivetrainC.*;
import static org.carlmontrobotics.Constants.AutonC.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

public class AlignToAngle extends Command {

  private final Drivetrain drivetrain;
  private final PIDController turnPID;
  private final double targetAngle;
  private final Timer timeoutTimer = new Timer();
  private static final double TIMEOUT_SECONDS = 2.0;
  
  /**
    * @param drivetrain drivetrain subsystem
    * @param targetAngle the angle you want the robot to align to
    */

  public AlignToAngle(Drivetrain drivetrain, double targetAngle) {
    this.drivetrain = drivetrain;
    this.targetAngle = targetAngle;
    this.turnPID = new PIDController(turnkP, turnkI, turnkD);
    this.turnPID.enableContinuousInput(-180.0, 180.0);
    this.turnPID.setTolerance(ROTATION_TOLERANCE_DEGREES); // 5deg

    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {
    
    turnPID.reset();
  }
  
  @Override
  public void execute() {
    double rotateSpeed = MathUtil.clamp(
      turnPID.calculate(
        drivetrain.getHeadingDegrees(), 
        targetAngle), 
        -AUTON_ALIGN_PERCENTAGE, AUTON_ALIGN_PERCENTAGE);
    drivetrain.drive(0.0, 0.0, rotateSpeed);
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.stop();
  }

  @Override
  public boolean isFinished() {
    return turnPID.atSetpoint() || timeoutTimer.hasElapsed(TIMEOUT_SECONDS); //stops turning when at angle
  }
}

 

