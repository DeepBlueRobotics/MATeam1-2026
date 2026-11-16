package org.carlmontrobotics.commands;

import org.carlmontrobotics.subsystems.Dumper;
import edu.wpi.first.wpilibj2.command.Command;
import static org.carlmontrobotics.Constants.OI.DumperC.*;

import java.util.function.BooleanSupplier;

public class MoveDumper extends Command {

  private final Dumper dumper;
  private final BooleanSupplier triggerSupplier;

  public MoveDumper(Dumper dumper, BooleanSupplier triggerSupplier) {
    this.dumper = dumper;
    this.triggerSupplier = triggerSupplier;
    this.addRequirements(dumper);
  }

  @Override
  public void initialize() {
  }

  @Override
  public void execute() {
    if (triggerSupplier.getAsBoolean()) {
      dumper.move(DUMPER_FORWARD_SPEED);
    } else if (dumper.getAngle() > MIN_ANGLE_DEG) {
      dumper.move(DUMPER_BACKWARD_SPEED); 
    } else {
      dumper.stop();    
    }
  }

  @Override
  public void end(boolean interrupted) {
    dumper.stop();
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}
