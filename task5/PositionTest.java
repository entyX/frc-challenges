package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.PWMSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.MotorSubsystem;
import org.junit.jupiter.api.Test;

class PositionTest {

  @Test
  void motorReachesSetpoint() {
    HAL.initialize(500, 0);

    MotorSubsystem motor = new MotorSubsystem();
    PWMSim pwm = new PWMSim(2);

    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    CommandScheduler.getInstance().schedule(motor.goTo(5));

    for (int i = 0; i <= 100; i++) {
      CommandScheduler.getInstance().run();
      if (i % 10 == 0) {
        System.out.printf("t = %.1fs   position = %.2f rot   output = %.2f%n", i * 0.02, motor.getPosition(), pwm.getSpeed());
      }
    }

    assertEquals(5, motor.getPosition(), 0.1);
    assertEquals(0, pwm.getSpeed(), 0.01);
  }

}
