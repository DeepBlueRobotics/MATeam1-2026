// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.commands;

import org.carlmontrobotics.subsystems.MyRamp;
import edu.wpi.first.wpilibj2.command.Command;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class RampBackward extends Command {

  private final MyRamp ramp;
  double rampSpeed = -0.2; // The speed is higher because there are no cubes when the ramp is resetting.
  /** Creates a new RampBackwards. */
  public RampBackward(MyRamp ramp) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.ramp = ramp;
    this.addRequirements(this.ramp);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    ramp.moveRamp(rampSpeed);
  }
  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    ramp.moveRamp(0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
