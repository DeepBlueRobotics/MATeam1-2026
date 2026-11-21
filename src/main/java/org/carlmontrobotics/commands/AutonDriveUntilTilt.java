package org.carlmontrobotics.commands;

import static org.carlmontrobotics.Constants.AutonC.*;
import org.carlmontrobotics.subsystems.Drivetrain;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

public class AutonDriveUntilTilt extends Command {

  private final Drivetrain drivetrain;
  private final int direction;
  private final double maxDriveTime;
  private final Timer timer = new Timer();

  /**
    * @param drivetrain drivetrain subsystem
    * @param direction 1 for forward, -1 for backward
    * @param maxDriveTime safety timeout in seconds if balance beam is missed
    */
  public AutonDriveUntilTilt(Drivetrain drivetrain, int direction, double maxDriveTime) {
    this.drivetrain = drivetrain;
    this.direction = direction;
    this.maxDriveTime = maxDriveTime;

    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {
    timer.restart();
  }
  
  @Override
  public void execute() {
    drivetrain.drive(AUTON_DRIVE_PERCENTAGE * direction, 0, 0); 
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.stop();
    timer.stop();
  }

  @Override
  public boolean isFinished() {
    boolean tilted = Math.abs(drivetrain.getPitch()) >= RAMP_TILT_THRESHOLD 
                  || Math.abs(drivetrain.getRoll()) >= RAMP_TILT_THRESHOLD;

    return tilted || timer.get() > maxDriveTime;
  }
}
