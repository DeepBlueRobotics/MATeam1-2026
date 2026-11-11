// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.subsystems;

import org.carlmontrobotics.lib199.MotorConfig;
import org.carlmontrobotics.lib199.MotorControllerFactory;

import com.revrobotics.spark.SparkBase;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class RampTwo extends SubsystemBase {
  /** Creates a new RampTwo. */
  SparkBase rampMotor;
  public RampTwo() {
    rampMotor = MotorControllerFactory.createSpark(20, MotorConfig.NEO_550);
  }
  public void moveRamp() {
    motor.set(0.2);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
