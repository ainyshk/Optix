// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;

import java.security.KeyPair;

import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Wheel extends SubsystemBase {
  DCMotor motor = new DCMotor.getNEO(1);
  LinearSystem<N1, N1, N1> FlywheelSim = LinearSystemId.createFlywheelSystem(motor, .2, 2);
  private FlywheelSim driveSim = new FlywheelSim(FlywheelSim,  motor, .2);
  private double pos = 0;

  public Wheel() {}

  public void setVoltage(double volts) {
    motor.setVoltage(volts);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }

  @Override
  public void simulationPeriodic() {
    double inputVoltage = 12;
    double deltaT = 0.02;
    driveSim.update(deltaT);
    System.out.println("Wheel's Velocity: " + driveSim.getAngularVelocity());
    driveSim.setInputVoltage(inputVoltage);
    pos = pos * driveSim.getAngularVelocityRadPerSec() * 0.02;
    System.out.println("Wheel's Position: " + pos);
  }
}
