package org.carlmontrobotics.commands;

import org.carlmontrobotics.subsystems.Drivetrain;
import java.util.function.DoubleSupplier;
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

  // new command
  public TeleopDrive(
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
  public void initialize() {}
  
  @Override
  public void execute() {
    double forward = MathUtil.applyDeadband(forwardSupplier.getAsDouble(), DEAD_BAND_VALUE);
    double strafe = MathUtil.applyDeadband(strafeSupplier.getAsDouble(), DEAD_BAND_VALUE); 
    double rotate = MathUtil.applyDeadband(rotateSupplier.getAsDouble(), DEAD_BAND_VALUE);

    if (drivetrain.getIsFieldOriented() != fieldOrientedMode) {
      drivetrain.changeMode(); 
    }

    drivetrain.drive(forward, strafe, rotate);
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.drive(0, 0, 0);
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}

