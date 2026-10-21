

package org.carlmontrobotics.commands;

import org.carlmontrobotics.subsystems.Drivetrain;
import java.util.function.DoubleSupplier;
import java.util.function.BooleanSupplier;
import edu.wpi.first.math.MathUtil;

// wpilib
import edu.wpi.first.wpilibj2.command.Command;

// constants
import static org.carlmontrobotics.Constants.DrivetrainC.DEAD_BAND_VALUE;

public class TeleopDrive extends Command {

  private final Drivetrain drivetrain;
  
  private final DoubleSupplier forwardSupplier;
  private final DoubleSupplier strafeSupplier;
  private final DoubleSupplier rotateSupplier;
  private final BooleanSupplier slowModeSupplier;

  public TeleopDrive(
    Drivetrain drivetrain, 
    
    DoubleSupplier forwardSupplier,
    DoubleSupplier strafeSupplier,
    DoubleSupplier rotateSupplier, 
    BooleanSupplier slowModeSupplier
  ) {
    this.drivetrain = drivetrain;
    
    this.forwardSupplier = forwardSupplier;
    this.strafeSupplier = strafeSupplier;
    this.rotateSupplier = rotateSupplier;
    this.slowModeSupplier = slowModeSupplier;

    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {}
  
  @Override
  public void execute() {
    double multiplier = slowModeSupplier.getAsBoolean() ? 0.4 : 1;

    double forward = forwardSupplier.getAsDouble() * multiplier;
    double strafe = strafeSupplier.getAsDouble() * multiplier; 
    double rotate = rotateSupplier.getAsDouble() * multiplier;

    drivetrain.drive(forward, strafe, rotate);
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.stop();
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}

