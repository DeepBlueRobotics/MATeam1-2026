package org.carlmontrobotics;

// 199 files
import org.carlmontrobotics.subsystems.*;
import org.carlmontrobotics.commands.*;

//constants
import static org.carlmontrobotics.Constants.OI.DumperC.*;

import java.util.function.BooleanSupplier;

import org.carlmontrobotics.Constants.OI;

import edu.wpi.first.math.MathUtil;
//controllers
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController.Axis;
//commands
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class RobotContainer {
  
  public final GenericHID driverController = new GenericHID(OI.Driver.port);
  Dumper dumper = new Dumper();

  public RobotContainer() {
    setBindingsDriver();
  }

  private void setBindingsDriver() {
    axisTrigger(driverController, RAMP_TRIGGER, TRIGGER_TOLERANCE)
    .whileTrue(new MoveUp(dumper))
    .whileFalse(new MoveDown(dumper));
  }

  public Command getAutonomousCommand() {
    return Commands.sequence(
      //new MoveDumper(dumper, () -> true).withTimeout(4), // 4sec
      //new MoveDumper(dumper, () -> false).withTimeout(2) // Lower 2sec
    );
  }

  /**
   * Flips an axis' Y coordinates upside down if the select axis is a joystick axis and applies the deadband value to the joystick axis
   * 
   * @param hid The controller/plane joystick the axis is on
   * @param axis The processed axis
   * @return The processed value.
   */
  private double getStickValue(GenericHID hid, Axis axis) {
    double deadbandVal = MathUtil.applyDeadband(hid.getRawAxis(axis.value), Constants.OI.JOY_THRESH);
    return deadbandVal * (axis == Axis.kLeftY || axis == Axis.kRightY ? -1 : 1);
  }

  private Trigger axisTrigger(GenericHID controller, Axis axis, double threshold) {
    return new Trigger((BooleanSupplier)(() -> Math.abs(getStickValue(controller, axis)) > threshold));
  }
}
