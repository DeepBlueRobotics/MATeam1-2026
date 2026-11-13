package org.carlmontrobotics.commands;

import org.carlmontrobotics.subsystems.Dumper;
import edu.wpi.first.wpilibj2.command.Command;
import static org.carlmontrobotics.Constants.OI.DumperC.*;

public class MoveDumper extends Command {

  private final Dumper dumper;
  public MoveDumper(Dumper dumper) {
    this.dumper = dumper;
    this.addRequirements(dumper);
  }

  @Override
  public void initialize() {
  }

  @Override
  public void execute() {
    dumper.move(DUMPER_FORWARD_SPEED);
  }

  @Override
  public void end(boolean interrupted) {
    dumper.move(DUMPER_BACKWARD_SPEED);
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}
