package org.carlmontrobotics.commands;

import static org.carlmontrobotics.Constants.AutoBalanceC.*;

import org.carlmontrobotics.subsystems.Drivetrain;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;

public class BalanceCommand extends Command {
    private final Drivetrain drivetrain;
    private final int direction;
    private final PIDController balancePID;
    private boolean hasClimbed;
    private final Timer timer = new Timer();
    private Debouncer balanceDebouncer;
  
  public BalanceCommand(Drivetrain drivetrain, int direction) {
    this.drivetrain = drivetrain;
    this.direction = direction;
    this.balancePID = new PIDController(balancekP,balancekI,balancekD);
    this.balancePID.setTolerance(BALANCE_TOLERANCE_DEG); //within 10 deg
    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {
    drivetrain.setIsFieldOriented(false);
    drivetrain.stop();
    balancePID.setPID(balancekP, balancekI, balancekD);
    balancePID.reset();
    hasClimbed = false;
    timer.restart();
    balanceDebouncer = new Debouncer(BALANCE_TIME, DebounceType.kRising);
  }
  
  @Override
  public void execute() {
    double currentPitch = drivetrain.getPitch();

    if (!hasClimbed && timer.hasElapsed(CLIMB_TIME)) {
      hasClimbed = true;
      balancePID.reset();
    }
    double forward;
    if (!hasClimbed) {
      forward = direction*CLIMB_SPEED;
    } else {
      forward = -balancePID.calculate(currentPitch, 0.0);
      forward = MathUtil.clamp(forward, -SPEED_LIMIT, SPEED_LIMIT);
      if (balancePID.atSetpoint()) {
        forward = 0.0;
      }
    }
    drivetrain.drive(forward, 0.0, 0.0);
    /*
     * 
    double pitchVelocity = drivetrain.getPitchVelocity();
    drivetrain.drive(CLIMB_SPEED, 0.0, 0.0); //drive onto ramp
    
    if (Math.abs(pitchVelocity) > 10.0) {
        drivetrain.stop(); //when ramp tilts too fast
    } 
    else if (currentPitch > BALANCE_TOLERANCE_DEG) {
        drivetrain.drive(0.12, 0.0, 0.0);
    } 
    else if (currentPitch < -BALANCE_TOLERANCE_DEG) {
        drivetrain.drive(-0.1, 0.0, 0.0);
    } 
    else {
        drivetrain.stop();
    }
     */
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.setIsFieldOriented(true);
    drivetrain.stop();
  }

  @Override
  public boolean isFinished() {
    return balanceDebouncer.calculate(hasClimbed && balancePID.atSetpoint());
  }
}

 
