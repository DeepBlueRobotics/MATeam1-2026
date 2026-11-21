package org.carlmontrobotics.commands;

import org.carlmontrobotics.subsystems.Dumper;
import edu.wpi.first.wpilibj2.command.Command;
import static org.carlmontrobotics.Constants.OI.DumperC.*;

public class MoveUp extends Command {

  private final Dumper dumper;

  public MoveUp(Dumper dumper) {
    this.dumper = dumper;
    this.addRequirements(dumper);
  }

  @Override
  public void initialize() {
    dumper.move(DUMPER_FORWARD_SPEED);
  }

  @Override
  public void execute() {
  }

  @Override
  public void end(boolean interrupted) {
    dumper.stop();
  }

  @Override
  public boolean isFinished() {
    return dumper.getAngle()>=MAX_ANGLE_DEG - TOLERANCE_ANGLE_DEG;
  }
}
