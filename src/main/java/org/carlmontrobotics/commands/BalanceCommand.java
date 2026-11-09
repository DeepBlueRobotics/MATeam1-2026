package org.carlmontrobotics.commands;

import org.carlmontrobotics.subsystems.Drivetrain;

import edu.wpi.first.wpilibj2.command.Command;

public class BalanceCommand extends Command {
    private final Drivetrain drivetrain;
  
  public BalanceCommand(Drivetrain drivetrain) {
    this.drivetrain = drivetrain;
    
    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {
    drivetrain.stop();
  }
  
  @Override
  public void execute() {
    double currentPitch = drivetrain.getPitch();
    double pitchVelocity = drivetrain.getPitchVelocity();
    drivetrain.drive(0.1, 0.0, 0.0); //drive onto ramp
    
    if (Math.abs(pitchVelocity) > 10.0) {
        drivetrain.stop(); //when ramp tilts too fast
    } 
    else if (currentPitch > 10.0) {
        drivetrain.drive(0.12, 0.0, 0.0);
    } 
    else if (currentPitch < -10.0) {
        drivetrain.drive(-0.1, 0.0, 0.0);
    } 
    else {
        drivetrain.stop();
    }
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.stop();
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}

 
