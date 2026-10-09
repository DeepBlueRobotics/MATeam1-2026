package org.carlmontrobotics.commands;

import edu.wpi.first.wpilibj2.command.Command;
import org.carlmontrobotics.subsystems.Drivetrain;
import java.util.function.DoubleSupplier;
import edu.wpi.first.math.MathUtil;

public class MainCommand extends Command {

  private final Drivetrain drivetrain;
  
  private final DoubleSupplier forwardSupplier;
  private final DoubleSupplier strafeSupplier;
  private final DoubleSupplier rotateSupplier;

  /** Creates a new command. */
  public MainCommand(
    Drivetrain drivetrain, 
 
    DoubleSupplier forwardSupplier,
    DoubleSupplier strafeSupplier,
    DoubleSupplier rotateSupplier
  ) {

    this.drivetrain = drivetrain;
    
    this.forwardSupplier = forwardSupplier;
    this.strafeSupplier = strafeSupplier;
    this.rotateSupplier = rotateSupplier;

    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {
  }

  @Override
  public void execute() {
    
    double forward = MathUtil.applyDeadband(forwardSupplier.getAsDouble(), 0.05);
    double strafe  = MathUtil.applyDeadband(-strafeSupplier.getAsDouble(), 0.05); 
    double rotate  = MathUtil.applyDeadband(-rotateSupplier.getAsDouble(), 0.05);
    
    drivetrain.driveCartesian(forward, strafe, rotate);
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

