// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.subsystems;

import org.carlmontrobotics.lib199.MotorConfig;
import org.carlmontrobotics.lib199.MotorControllerFactory;

import com.revrobotics.spark.SparkBase;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.drive.MecanumDrive;

public class Drivetrain extends SubsystemBase {
  /** Creates a new Drivetrain. */

  SparkBase[] mecanumMotors = new SparkBase[4];
  MecanumDrive drivetrain;
  public Drivetrain() {
    for (int i = 1; i < 5; i++){
      mecanumMotors[i] = MotorControllerFactory.createSpark(i, MotorConfig.NEO);
    }

    drivetrain = new MecanumDrive(mecanumMotors[0]::set, mecanumMotors[1]::set, mecanumMotors[2]::set, mecanumMotors[3]::set);
  }
  public void drive(double forward, double strafe, double rotate) {
    drivetrain.driveCartesian(strafe, forward, rotate);
  }
  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
