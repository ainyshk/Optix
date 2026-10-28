package frc.robot.subsystems;

import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Turning extends SubsystemBase {
  DCMotor motor = new DCMotor(1);
  LinearSystem<N1, N1, N1> FlywheelSim = LinearSystemId.createFlywheelSystem(motor, .2, 2);
  private FlywheelSim driveSim = new FlywheelSim(FlywheelSim,  motor, .2);
  double pos = 0;
  private double volts = 0;
  double error = 0;
  double target = 0;
  double kp = 0.1;
  double kd = 0.1;
  double ki = 0.1;

  public void setVoltage(double volts) {
    this.volts = volts;
  }

  public void setTarget(double target) {
    this.target = target;
  }

  public void initialize() {
    volts = 0;
  }
  
  public void periodic() {
    update(0.02);
    pos = pos * driveSim.getAngularVelocityRadPerSec() * 0.02;
    error = target - pos;
    volts = error * kp + error * kd + error * ki;
    setVoltage(volts);
  }

  public void end() {
    System.out.println("This method will be called once when the subsystem is ended");
  }

  public boolean isFinished() {
    return false;
  }
}
