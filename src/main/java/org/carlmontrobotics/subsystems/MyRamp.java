// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.revrobotics.spark.SparkBase;

import org.carlmontrobotics.subsystems.MyRamp;
import org.carlmontrobotics.Constants;
import org.carlmontrobotics.lib199.MotorConfig;
import org.carlmontrobotics.lib199.MotorControllerFactory;

import com.revrobotics.spark.config.SparkBaseConfig;

public class MyRamp extends SubsystemBase {
  /** Creates a new MyRamp. */
  SparkBase rampMotor;
  SparkBaseConfig config;
  public MyRamp() {
    SparkBaseConfig config = MotorControllerFactory.sparkConfig(MotorConfig.NEO);
    rampMotor = MotorControllerFactory.createSpark(4, MotorConfig.NEO, config);

  }
  
  public void moveRamp(double speed){
  }
  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
