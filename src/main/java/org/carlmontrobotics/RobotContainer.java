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
    
    new POVButton(driverController, 0)
      .onTrue(new AlignToAngle(drivetrain, 0.0)); //forwards

    new POVButton(driverController, 90) //turns directly right 
      .onTrue(new AlignToAngle(drivetrain, 90.0));

    new POVButton(driverController, 180) //turns directly backwards 
      .onTrue(new AlignToAngle(drivetrain, 180.0));

    new POVButton(driverController, 270) //turns directly left 
      .onTrue(new AlignToAngle(drivetrain, -90.0));
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }

  private void registerCustomAutos(){
    autoChooser.addOption("Drive forward 1sec", new AutonDrive(drivetrain, 1, 1.0));
    autoChooser.addOption("Drive forward 1.5sec", new AutonDrive(drivetrain, 1, 1.0));
    autoChooser.addOption("Drive forward 2sec", new AutonDrive(drivetrain, 1, 1.0));
    autoChooser.addOption("Drive backward 1sec", new AutonDrive(drivetrain, -1, 1.0));
    autoChooser.addOption("Drive backward 1.5sec", new AutonDrive(drivetrain, -1, 1.0));
    autoChooser.addOption("Drive backward 2sec", new AutonDrive(drivetrain, -1, 1.0));
    autoChooser.addOption("Drive until edge of balance beam", 
      new AutonDriveUntilTilt(drivetrain, -1, 3.0) // drive backward until ramp tilt, max 3s
      //.andThen(new AutoBalance(drivetrain));
    );
    
  }
}