// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

import com.revrobotics.spark.SparkBase;

import org.carlmontrobotics.lib199.MotorConfig;
import org.carlmontrobotics.lib199.MotorControllerFactory;


public class Drivetrain extends SubsystemBase {
  /** Creates a new Drivetrain. */
  SparkBase leftMotor;
  SparkBase rightMotor;

  public Drivetrain() {
    leftMotor = MotorControllerFactory.createSpark(12, MotorConfig.NEO_550);
    rightMotor = MotorControllerFactory.createSpark(13, MotorConfig.NEO_550);

  }

  public void drive(double leftSpeed, double rightSpeed){
    leftMotor.set(leftSpeed);
    rightMotor.set(rightSpeed);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
