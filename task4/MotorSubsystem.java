package frc.robot.subsystems;

import edu.wpi.first.wpilibj.motorcontrol.PWMSparkMax;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class MotorSubsystem extends SubsystemBase {

  private final PWMSparkMax motor = new PWMSparkMax(2);

  public MotorSubsystem() {
    motor.setSafetyEnabled(true);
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

  public Command runForward() {
    return runEnd(this::forward, this::stop);
  }

}
