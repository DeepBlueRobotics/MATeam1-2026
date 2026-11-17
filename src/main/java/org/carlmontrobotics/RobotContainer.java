package org.carlmontrobotics;

//199 files 
import org.carlmontrobotics.subsystems.Drivetrain;

import org.carlmontrobotics.commands.*;
import static org.carlmontrobotics.Constants.OI.Driver.*;

import org.carlmontrobotics.Constants.OI;

import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
//commands
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.POVButton;

public class RobotContainer {
  private final Drivetrain drivetrain = new Drivetrain();
  public final GenericHID driverController = new GenericHID(OI.Driver.port);
  private SendableChooser<Command> autoChooser = new SendableChooser<>();   
  
  public RobotContainer() {
    setBindingsDriver();
    registerCustomAutos();
    SmartDashboard.putData("Auto Chooser", autoChooser);
  }

  private void setBindingsDriver() {
    new JoystickButton(driverController, BRAKE_BUTTON) //button so that robot doesnt run away during testing auton
      .onTrue(Commands.runOnce(() -> {
            drivetrain.stop();
            CommandScheduler.getInstance().cancelAll();
        }, drivetrain));
      
    new POVButton(driverController, 0)
      .whileTrue(new AlignToAngle(drivetrain, 0.0)); //forwards

    new POVButton(driverController, 90) //turns directly right 
      .whileTrue(new AlignToAngle(drivetrain, 90.0));

    new POVButton(driverController, 180) //turns directly backwards 
      .whileTrue(new AlignToAngle(drivetrain, 180.0));

    new POVButton(driverController, 270) //turns directly left 
      .whileTrue(new AlignToAngle(drivetrain, -90.0));
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }

  private void registerCustomAutos(){
    autoChooser.addOption("Drive forward", new AutonDrive(drivetrain, 1, 1.0));
  }
}