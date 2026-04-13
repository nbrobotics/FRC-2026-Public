package frc.robot.subsystems;
import edu.wpi.first.wpilibj.motorcontrol.Spark;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import static frc.robot.Constants.BlinkinPatterns.BlinkinPattern.*;
import frc.robot.Constants.BlinkinPatterns.BlinkinPattern;

public class LEDSubsystem extends SubsystemBase {
    private final Spark blinkin1 = new Spark(1);
    private final Spark blinkin2 = new Spark(2);

    public LEDSubsystem() {
        setPattern(BLACK);
    }

    public void setPattern(BlinkinPattern pattern) {
        blinkin1.set(pattern.value);
        blinkin2.set(pattern.value);
    }

    // Convenience methods
    public void setIdleBlue()     { setPattern(BlinkinPattern. COLOR_WAVES_OCEAN_PALETTE); }
    public void setIdleRed()      { setPattern(BlinkinPattern. COLOR_WAVES_LAVA_PALETTE); }
    public void setAligned()      { setPattern(BlinkinPattern.GREEN); }
    public void setShootingLong() { setPattern(BlinkinPattern.STROBE_GOLD); }
    public void setShootingShort() { setPattern(BlinkinPattern.BEATS_PER_MINUTE_FOREST_PALETTE); }
    public void fillHopper()      { setPattern(BlinkinPattern.STROBE_WHITE); }
    public void setLowBattery()   { setPattern(BlinkinPattern.FIRE_LARGE); }
    public void setEndgame()      { setPattern(BlinkinPattern.SINELON_FOREST_PALETTE); }
}