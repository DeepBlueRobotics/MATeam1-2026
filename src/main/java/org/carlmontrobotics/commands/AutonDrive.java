package org.carlmontrobotics.commands;
import static org.carlmontrobotics.Constants.AutonC.*;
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
    timer.restart();
  }
  
  @Override
  public void execute() {
    drivetrain.drive(AUTON_DRIVE_PERCENTAGE, 0, 0); //since maxspeed 2mps, speed here is 1mps
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.stop();
    timer.stop();
  }

  @Override
  public boolean isFinished() {
    return timer.get() > AUTON_DRIVE_TIME; //robot drives for about 2m
}
}

 

