package org.firstinspires.ftc.teamcode.subsystems;

import android.graphics.Color;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.ColorSorterConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/** Reads the two ball color sensors and positions the servo0 color diverter. */
public final class ColorSorter {
    public enum Seen { POLLEN, NECTAR, NONE }

    private final NormalizedColorSensor top;
    private final NormalizedColorSensor bottom;
    private final Servo diverter;
    private final float[] topHsv = new float[3];
    private final float[] bottomHsv = new float[3];
    private Seen topSeen = Seen.NONE;
    private Seen bottomSeen = Seen.NONE;
    private Seen selected = Seen.NONE;
    private int loops;
    private String status = "waiting for color";

    public ColorSorter(HardwareMap hardwareMap) {
        top = hardwareMap.get(NormalizedColorSensor.class, RobotConfig.COLOR_SENSOR_TOP);
        bottom = hardwareMap.get(NormalizedColorSensor.class, RobotConfig.COLOR_SENSOR_BOTTOM);
        diverter = hardwareMap.get(Servo.class, RobotConfig.COLOR_SORTER_SERVO);
        top.setGain((float) ColorSorterConfig.SENSOR_GAIN);
        bottom.setGain((float) ColorSorterConfig.SENSOR_GAIN);
    }

    /**
     * Call every robot loop; each I2C sensor is read once every configured interval. The two reads are
     * half an interval apart so no single loop pays for both (each read is a slow I2C transfer).
     */
    public void update() {
        int phase = ++loops % ColorSorterConfig.LOOP_INTERVAL;
        if (phase == 0) {
            Color.colorToHSV(top.getNormalizedColors().toColor(), topHsv);
            topSeen = classify(topHsv, topSeen);
        } else if (phase == ColorSorterConfig.LOOP_INTERVAL / 2) {
            Color.colorToHSV(bottom.getNormalizedColors().toColor(), bottomHsv);
            bottomSeen = classify(bottomHsv, bottomSeen);
        } else {
            return;
        }

        Seen next = topSeen == Seen.NECTAR || bottomSeen == Seen.NECTAR ? Seen.NECTAR
                : topSeen == Seen.POLLEN || bottomSeen == Seen.POLLEN ? Seen.POLLEN : Seen.NONE;
        if (next == Seen.NONE) return;
        if (next != selected) {
            diverter.setPosition(next == Seen.POLLEN
                    ? ColorSorterConfig.POLLEN_POSITION : ColorSorterConfig.NECTAR_POSITION);
            selected = next;
        }
        status = next.name();
    }

    /** Same color thresholds and hold-last-recognized behavior as TwoBallSpinTest. */
    public static Seen classify(float[] hsv, Seen previous) {
        float hue = hsv[0], saturation = hsv[1];
        if (saturation > ColorSorterConfig.MIN_SATURATION) {
            if (hue >= ColorSorterConfig.YELLOW_MIN && hue <= ColorSorterConfig.YELLOW_MAX) return Seen.POLLEN;
            if (hue >= ColorSorterConfig.BLUE_MIN && hue <= ColorSorterConfig.BLUE_MAX) return Seen.NECTAR;
            if (hue <= ColorSorterConfig.RED_MAX && hue >= ColorSorterConfig.RED_MIN) return Seen.NECTAR;
        } else {
            return Seen.NONE;
        }
        return previous;
    }

    public String status() { return status; }
    public Seen topSeen() { return topSeen; }
    public Seen bottomSeen() { return bottomSeen; }
}
