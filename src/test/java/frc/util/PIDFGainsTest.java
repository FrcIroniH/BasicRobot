package frc.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;

import edu.wpi.first.math.controller.PIDController;
import org.junit.jupiter.api.Test;

class PIDFGainsTest {
    private static final double EPS = 1e-9;

    @Test
    void createPIDControllerCopiesGains() {
        PIDFGains gains = new PIDFGains(1.5, 0.25, 0.05, 0, 0.01, 0.3);
        PIDController controller = gains.createPIDController();

        assertEquals(1.5, controller.getP(), EPS);
        assertEquals(0.25, controller.getI(), EPS);
        assertEquals(0.05, controller.getD(), EPS);
        assertEquals(0.3, controller.getIZone(), EPS);
        assertEquals(0.01, controller.getErrorTolerance(), EPS);
    }

    @Test
    void fromControllerRoundTrips() {
        PIDController controller = new PIDController(3, 2, 1);
        PIDFGains gains = PIDFGains.fromController(controller);

        assertEquals(3, gains.getP(), EPS);
        assertEquals(2, gains.getI(), EPS);
        assertEquals(1, gains.getD(), EPS);
    }

    @Test
    void equalGainsAreEqual() {
        assertEquals(new PIDFGains(1, 2, 3), new PIDFGains(1, 2, 3));
        assertEquals(new PIDFGains(1, 2, 3).hashCode(), new PIDFGains(1, 2, 3).hashCode());
    }

    // MarinersController.runController relies on equals() to detect gains changed from the dashboard
    // during live PID tuning, so every gain has to take part in the comparison.
    @Test
    void differentGainsAreNotEqual() {
        PIDFGains base = new PIDFGains(1, 2, 3, 4);

        assertNotEquals(base, new PIDFGains(9, 2, 3, 4), "kP must be compared");
        assertNotEquals(base, new PIDFGains(1, 9, 3, 4), "kI must be compared");
        assertNotEquals(base, new PIDFGains(1, 2, 9, 4), "kD must be compared");
        assertNotEquals(base, new PIDFGains(1, 2, 3, 9), "kF must be compared");
    }

    @Test
    void notEqualToOtherTypes() {
        assertNotEquals(new PIDFGains(1, 2, 3), "not gains");
    }
}
