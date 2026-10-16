package org.carlmontrobotics.commands;

import org.carlmontrobotics.subsystems.Drivetrain;
import java.util.function.DoubleSupplier;
import java.util.function.BooleanSupplier;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.util.sendable.SendableBuilder;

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

  // new command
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
    double multiplier = slowModeSupplier.getAsBoolean() ? 0.4 : 1.0;

    double forward = MathUtil.applyDeadband(forwardSupplier.getAsDouble(), DEAD_BAND_VALUE) * multiplier;
    double strafe = MathUtil.applyDeadband(strafeSupplier.getAsDouble(), DEAD_BAND_VALUE) * multiplier; 
    double rotate = MathUtil.applyDeadband(rotateSupplier.getAsDouble(), DEAD_BAND_VALUE) * multiplier;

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

  @Override
  public void initSendable(SendableBuilder builder) {
    super.initSendable(builder);
    builder.addBooleanProperty("Driver/Slow Mode Active", slowModeSupplier::getAsBoolean, null);
  }
}

