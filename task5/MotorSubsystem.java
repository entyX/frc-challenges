package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.Encoder;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.motorcontrol.PWMSparkMax;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.EncoderSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class MotorSubsystem extends SubsystemBase {

  private final PWMSparkMax motor = new PWMSparkMax(2);
  private final Encoder encoder = new Encoder(0, 1);
  private final PIDController pid = new PIDController(0.4, 0, 0.01);

  private final EncoderSim encoderSim = new EncoderSim(encoder);
  private final DCMotorSim motorSim = new DCMotorSim(
      LinearSystemId.createDCMotorSystem(DCMotor.getNEO(1), 0.001, 10), DCMotor.getNEO(1));

  public MotorSubsystem() {
    motor.setSafetyEnabled(true);
    encoder.setDistancePerPulse(1.0 / 2048);
    stop();
    setDefaultCommand(run(this::stop));
  }

  public void forward() {
    motor.set(0.5);
  }

  public void reverse() {
    motor.set(-0.5);
  }

  public void stop() {
    motor.set(0);
  }

  public double getPosition() {
    return encoder.getDistance();
  }

  public Command runForward() {
    return runEnd(this::forward, this::stop);
  }

  public Command goTo(double setpoint) {
    return startRun(pid::reset, () -> motor.set(MathUtil.clamp(pid.calculate(getPosition(), setpoint), -0.5, 0.5)))
        .until(() -> Math.abs(setpoint - getPosition()) < 0.05)
        .finallyDo(this::stop);
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Position", getPosition());
  }

  @Override
  public void simulationPeriodic() {
    motorSim.setInputVoltage(motor.get() * RobotController.getBatteryVoltage());
    motorSim.update(0.02);
    encoderSim.setDistance(motorSim.getAngularPositionRotations());
  }

}
