package org.carlmontrobotics.commands;

import edu.wpi.first.wpilibj2.command.Command;
import org.carlmontrobotics.subsystems.Drivetrain;
import java.util.function.DoubleSupplier;

public class MainCommand extends Command {

  private final Drivetrain drivetrain;
  
  private final DoubleSupplier strafeSupplier;
  private final DoubleSupplier forwardSupplier;
  private final DoubleSupplier rotateSupplier;

  /** Creates a new command. */
  public MainCommand(
    Drivetrain drivetrain, 

    DoubleSupplier strafeSupplier, 
    DoubleSupplier forwardSupplier,
    DoubleSupplier rotateSupplier
  ) {

    this.drivetrain = drivetrain;

    this.strafeSupplier = strafeSupplier;
    this.forwardSupplier = forwardSupplier;
    this.rotateSupplier = rotateSupplier;

    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {
  }

  @Override
  public void execute() {
    double strafe = -strafeSupplier.getAsDouble();
    double forward = forwardSupplier.getAsDouble();
    double rotate = rotateSupplier.getAsDouble();
    drivetrain.driveCartesian(strafe, forward, rotate);
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.driveCartesian(0, 0, 0);
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}

