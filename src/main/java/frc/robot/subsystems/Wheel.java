// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;

import java.security.KeyPair;

import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Wheel extends SubsystemBase {
  DCMotor motor = DCMotor.getNEO(1);
  LinearSystem<N1, N1, N1> FlywheelSim = LinearSystemId.createFlywheelSystem(motor, .2, 2);
  private FlywheelSim driveSim = new FlywheelSim(FlywheelSim,  motor, .2);
  private double pos; // Initialize variables
  private double previousPos;
  private double target = 10;
  private double error;
  private double errorDerivative;
  private double errorIntegral;
  private double kP = 0.1; // Set PID constants
  private double kD = 0.1;
  private double kI = 0.1;

  public Wheel() {}

  public void setVoltage(double volts) { // Created setter for voltage
    driveSim.setInputVoltage(volts);
  }

  public void setTarget(double target) { // Created setter for target
    this.target = target;
  }

  @Override
  public void simulationPeriodic() {

    double deltaT = 0.02;
    driveSim.update(deltaT);

    previousPos = pos;

    pos = pos * driveSim.getAngularVelocityRadPerSec() * 0.02;
    System.out.println("Wheel's Position: " + pos);

    error = target - pos;
    errorDerivative = (pos - previousPos) / deltaT;
    errorIntegral += error * deltaT;
    double inputVoltage = kP * error + kD * errorDerivative + kI * errorIntegral;

    System.out.println("Wheel's Velocity: " + driveSim.getAngularVelocity());

    driveSim.setInputVoltage(inputVoltage);
  }
}
