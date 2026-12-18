package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.EncoderSim;
import edu.wpi.first.wpilibj.simulation.PWMSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import org.junit.jupiter.api.Test;

class AutoTest {

  @Test
  void autoRunsAndEndsStopped() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();

    Robot robot = new Robot();
    PWMSim drive = new PWMSim(0);
    PWMSim motor = new PWMSim(2);
    EncoderSim encoder = EncoderSim.createForChannel(0);

    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    robot.autonomousInit();

    for (int i = 0; i <= 500; i++) {
      robot.robotPeriodic();
      robot.autonomousPeriodic();
      SimHooks.stepTimingAsync(0.02);
      if (i % 25 == 0) {
        System.out.printf("t = %.1fs   drive = %.2f   motor = %.2f   position = %.2f   auto running = %b%n",
            i * 0.02, drive.getSpeed(), motor.getSpeed(), encoder.getDistance(), robot.isAutoRunning());
      }
    }

    assertFalse(robot.isAutoRunning());
    assertEquals(0, drive.getSpeed(), 0.01);
    assertEquals(0, motor.getSpeed(), 0.01);
    assertEquals(0, encoder.getDistance(), 0.1);
  }

}
