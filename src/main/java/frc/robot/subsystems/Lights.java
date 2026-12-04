package frc.robot.subsystems;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Lights extends SubsystemBase {
    AddressableLED leds;
    AddressableLEDBuffer buffer;

    LEDPattern pattern;

    public Lights(int port, int length) {
        leds = new AddressableLED(port);
        buffer = new AddressableLEDBuffer(length);

        leds.setLength(length);
        leds.start();

        register();
        setDefaultCommand(display(Color.kDarkRed));
    }

    @Override
    public void periodic() {
        leds.setData(buffer);
    }

    public void blink(Color color) {
        run(() -> LEDPattern.solid(color).blink(Time.ofBaseUnits(1, Units.Second)).applyTo(buffer));
    }
    public Command display(Color color) {
        return run(() -> LEDPattern.solid(color).applyTo(buffer));
    }
}
