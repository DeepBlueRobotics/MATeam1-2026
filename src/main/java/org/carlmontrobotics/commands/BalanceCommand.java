package org.carlmontrobotics.commands;

import static org.carlmontrobotics.Constants.AutoBalanceC.*;

import org.carlmontrobotics.subsystems.Drivetrain;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;

public class BalanceCommand extends Command {
    private final Drivetrain drivetrain;
    private final PIDController balancePID;
    private boolean hasClimbed;
  
  public BalanceCommand(Drivetrain drivetrain) {
    this.drivetrain = drivetrain;
    this.balancePID = new PIDController(balancekP,balancekI,balancekD);
    this.balancePID.setTolerance(BALANCE_TOLERANCE_DEG); //within 5 deg
    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {
    drivetrain.stop();
    balancePID.reset();
    hasClimbed = false;
    drivetrain.setIsPID(true);
    if (drivetrain.getIsFieldOriented()) {
      drivetrain.changeFieldOriented();
    }
  }
  
  @Override
  public void execute() {
    double currentPitch = drivetrain.getPitch();

    if (!hasClimbed && Math.abs(currentPitch) > 10.0) {
      hasClimbed = true;
      balancePID.reset();
    }

    double forward;
    if (!hasClimbed) {
      forward = 0.15;
    } else {
      forward = -balancePID.calculate(currentPitch, 0.0);
      forward = MathUtil.clamp(forward, -0.5, 0.5);
      if (balancePID.atSetpoint()) {
        forward = 0.0;
      }
    }
    drivetrain.drive(forward, 0.0, 0.0);
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.stop();
    if (!drivetrain.getIsFieldOriented()) {
      drivetrain.changeFieldOriented();
    }
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}

 
