package org.carlmontrobotics.commands;
import static org.carlmontrobotics.Constants.AutonC.*;
import org.carlmontrobotics.subsystems.Drivetrain;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

public class AutonDrive extends Command {

  private final Drivetrain drivetrain;
  private final int direction;
  private final double driveTime;
  private final Timer timer = new Timer();

  /**
    * @param drivetrain drivetrain subsystem
    * @param direction 1 for forward, -1 for backward
    * @param driveTime how long auton drives, in seconds
    */
  
  public AutonDrive(Drivetrain drivetrain, int direction, double driveTime) {
    this.drivetrain = drivetrain;
    this.direction = direction;
    this.driveTime = driveTime;

    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {
    timer.restart();
  }
  
  @Override
  public void execute() {
    drivetrain.drive(AUTON_DRIVE_PERCENTAGE*direction, 0, 0); 
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.stop();
    timer.stop();
  }

  @Override
  public boolean isFinished() {
    return timer.get() > driveTime; //robot drives given time in command
  }
}

 

