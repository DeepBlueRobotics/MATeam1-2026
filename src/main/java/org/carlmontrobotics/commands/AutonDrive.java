package org.carlmontrobotics.commands;

import org.carlmontrobotics.subsystems.Drivetrain;

// math
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

public class AutonDrive extends Command {

  private Drivetrain drivetrain;
  private final Timer timer = new Timer();
  
  public AutonDrive(Drivetrain drivetrain) {
    this.drivetrain = drivetrain;

    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {
    drivetrain.setIsPID(true);
    timer.reset();
    timer.start();
  }
  
  @Override
  public void execute() {
    drivetrain.drive(0.25, 0, 0); //since maxspeed 4mps, speed here is 1mps
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.stop();
    drivetrain.setIsPID(true);
    timer.stop();
  }

  @Override
  public boolean isFinished() {
    return timer.get() > 2.0; //robot drives for about 2m
}
}

 

