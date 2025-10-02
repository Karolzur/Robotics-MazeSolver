import lejos.hardware.motor.BaseRegulatedMotor;
import lejos.hardware.motor.EV3LargeRegulatedMotor;
import lejos.hardware.Button;
import lejos.hardware.port.MotorPort;
import lejos.hardware.port.Port;
import lejos.hardware.port.SensorPort;
import lejos.hardware.sensor.EV3ColorSensor;
import lejos.hardware.lcd.LCD;
import lejos.robotics.Color;
import lejos.robotics.SampleProvider;
import lejos.robotics.chassis.Chassis;
import lejos.robotics.chassis.Wheel;
import lejos.robotics.chassis.WheeledChassis;
import lejos.robotics.subsumption.Arbitrator;
import lejos.robotics.subsumption.Behavior;
import lejos.robotics.navigation.MovePilot;
import java.util.Random;
import lejos.hardware.sensor.EV3UltrasonicSensor;
import lejos.hardware.sensor.NXTTouchSensor;
import lejos.hardware.Battery;
import lejos.hardware.Sound;
import lejos.utility.Delay;
//import lejos.robotics.Touch;

public class MazeSolver {
    public static final float linearSpeed = 150;
    public static final float angularSpeed = 230;

    public static void main(String[] args) {
        MovePilot pilot = getPilot(MotorPort.A, MotorPort.B, 51, 44); // Create shared pilot object
        EV3ColorSensor cs = new EV3ColorSensor(SensorPort.S3); // Create shared colour sensor object
        EV3UltrasonicSensor us = new EV3UltrasonicSensor(SensorPort.S2);

        pilot.setLinearSpeed(linearSpeed);
        pilot.setAngularSpeed(angularSpeed);

        Behavior calibrate = new Calibrate(cs);
        Behavior trundle = new Trundle(pilot);
        Behavior randTurn = new RandTurn(pilot, us);
        Behavior startEnd = new CheckStartEnd(pilot, cs);
        Behavior emergency = new EmergencyStop(pilot);
        Behavior battery = new BatteryLevel();
        Behavior reverse = new Reverse(pilot);

        // Welcome screen and info
        while (!Button.ENTER.isDown()) {
            LCD.drawString("Welcome!", 2, 1);
            LCD.drawString("Program: Maze Solver", 2, 2);
            LCD.drawString("Version: 2.1", 2, 3);
            LCD.drawString("Authors: Alex, Karol, Siman", 2, 4);
        }
        LCD.clear();

        // Higher index in the array = higher priority (e.g 0 = lowest priority)
        Arbitrator ab = new Arbitrator(
                new Behavior[] { trundle, randTurn, reverse, startEnd, calibrate, battery, emergency });
        ab.go(); // Start the behaviour system (Blocking call, never returns)
    }

    // Creates and returns a pilot object
    private static MovePilot getPilot(Port left, Port right, int wheel_diam, int axle_len) {
        BaseRegulatedMotor mLeft = new EV3LargeRegulatedMotor(left);
        BaseRegulatedMotor mRight = new EV3LargeRegulatedMotor(right);
        Wheel wLeft = WheeledChassis.modelWheel(mLeft, wheel_diam).offset(-axle_len / 2);
        Wheel wRight = WheeledChassis.modelWheel(mRight, wheel_diam).offset(axle_len / 2);
        Wheel[] wheels = new Wheel[] { wRight, wLeft };
        Chassis chassis = new WheeledChassis(wheels, WheeledChassis.TYPE_DIFFERENTIAL);
        return new MovePilot(chassis);
    }
}

// TRUNDLE - Move forwards continuously in a straight line
class Trundle implements Behavior {
    private MovePilot pilot;
    public boolean suppressed;

    Trundle(MovePilot p) {
        this.pilot = p;
    }

    // Trundle forwards until another behaviour has prio
    // Suppressed will be false when another behaviour has prio
    public void action() {
        suppressed = false;
        pilot.forward();

        while (!suppressed) {
            Thread.yield();
        }
        pilot.stop();
    }

    public void suppress() {
        this.suppressed = true;
    }

    // Return true when no other behaviour has priority
    public boolean takeControl() {
        return true;
    }
}

// CALIBRATE - Calibrate the light sensor
class Calibrate implements Behavior {
    private EV3ColorSensor cs;
    public boolean calibrated;
    public boolean suppressed;

    Calibrate(EV3ColorSensor color) {
        this.cs = color;
    }

    public void action() {
        float highValue = 0.0f;
        float lowValue = 1.0f;

        float[] samples = new float[1];
        SampleProvider sp = cs.getAmbientMode();

        LCD.drawString("Press ENTER = end calibration", 2, 1);

        // Calibrate until the button is pressed
        while (!Button.ENTER.isDown()) {
            sp.fetchSample(samples, 0);

            // Light is higher than current max lvl
            if (samples[0] > highValue) {
                highValue = samples[0]; // Update value
                LCD.drawString("Max light:" + highValue, 2, 2);
            }

            // Light is lower than current min lvl
            if (samples[0] < lowValue) {
                lowValue = samples[0]; // Update value
                LCD.drawString("Min light:" + lowValue, 2, 3);
            }
        }

        LCD.clear();
        this.calibrated = true;
    }

    public void suppress() {
        this.suppressed = true;
    }

    // Once calibrated, ignore this behaviour
    public boolean takeControl() {
        if (calibrated != true)
            return true;
        else
            return false;
    }

}

/*
 * RANDTURN:
 * Check if there is a wall in front of the robot
 * Randomly pick left or right and only turn in the direction picked (e.g left
 * picked, only turn left)
 * Turn while checking sensor until there isn't a wall in front of it
 * If there isn't a wall in front of it, return to trundling
 */
class RandTurn implements Behavior {
    private MovePilot pilot;
    private EV3UltrasonicSensor us;
    private final float nineCM = 0.09f; // 0.09f = 9cm
    private final int right = 225;
    private final int left = -225;

    private final int[] directions = { right, left };
    public boolean suppressed;

    RandTurn(MovePilot p, EV3UltrasonicSensor us) {
        this.pilot = p;
        this.us = us;
    }

    private SampleProvider sp;
    private float[] distance = new float[1];

    // Pick random direction and turn until there isn't a wall
    public void action() {
        // Checks to avoid null pointer exceptions
        if (us != null) {
            sp = us.getDistanceMode();
        }
        if (sp != null) {
            // Fetch the current distance
            sp.fetchSample(distance, 0);
        }

        if (pilot != null && sp != null) {
            // Choose a directionf from the array
            // either left or right
            int rand = new Random().nextInt(directions.length);
            int randDir = directions[rand];

            // Once a direction is picked, continue turning in that direction
            // Until there isn't a wall in front of the robot
            while (distance[0] < nineCM && !suppressed) {
                pilot.rotate(randDir);
                if (us != null) {
                    sp.fetchSample(distance, 0);
                }

            }
        }
    }

    public void suppress() {
        this.suppressed = true;
    }

    // Return true if robot is within 6cm of a wall
    public boolean takeControl() {
        if (us != null) {
            sp = us.getDistanceMode();
        }
        if (sp != null) {
            sp.fetchSample(distance, 0);
            return (distance[0] < nineCM);
        }
        return false;
    }
}

// EMERGENCYSTOP: Stop all processes and exit if escape button is pressed
class EmergencyStop implements Behavior {
    public MovePilot pilot;

    EmergencyStop(MovePilot p) {
        this.pilot = p;
    }

    // Stop movement and exit the program
    public void action() {
        pilot.setLinearSpeed(1);
        pilot.stop();
        System.exit(0);
    }

    // Not sensible to suppress this Behaviour. Ignore suppress.
    public void suppress() {
    }

    // Return true if escape is held
    public boolean takeControl() {
        if (Button.ESCAPE.isDown())
            return true;
        else
            return false;
    }
}

// BATTERYLEVEL: Beep and Stop all processes if battery is low
class BatteryLevel implements Behavior {
    public boolean suppressed;
    private static final int BatteryLow = 5;

    // Flash screen and exit the program
    public void action() {
        LCD.clear();
        LCD.drawString("Battery Low", 2, 2);
        LCD.refresh();
        Sound.buzz();

        try {
            Thread.sleep(500);
        } catch (InterruptedException e) {
            e.printStackTrace();
        }

        LCD.clear();
        Sound.beep();
        System.exit(0);

    }

    // Not suitable to ignore this behaviour
    public void suppress() {
    }

    // Return true if voltage is under 5V
    public boolean takeControl() {
        return (Battery.getVoltage() < BatteryLow);
    }

}

// REVERSE - Backup the robot slightly if a wall is touched
class Reverse implements Behavior {
    private MovePilot pilot; // The passed in shared pilot
    private NXTTouchSensor ts = new NXTTouchSensor(SensorPort.S1);
    public boolean suppressed;

    private SampleProvider sp = ts.getTouchMode();
    private float[] samples = new float[1];

    public Reverse(MovePilot p) {
        this.pilot = p;
    }

    // Beep twice and reverse slightly
    public void action() {
        Sound.twoBeeps();
        pilot.stop();
        pilot.travel(-100);
        Delay.msDelay(500);
    }

    public void suppress() {
        this.suppressed = true;
    }

    // Returns true if the touch sensor is pressed
    public boolean takeControl() {
        sp.fetchSample(samples, 0);
        return (samples[0] > 0);
    }
}

/*
 * CHECKSTARTEND:
 * Place Robot at start, don't check for green
 * If it detects green later (if distance travelled is > 50 cm)
 * it knows that it shouldn't leave the maze;
 * so turn 180 back into maze.
 * If colour is red, maze is complete, close program
 */
class CheckStartEnd implements Behavior {
    private MovePilot pilot;
    private EV3ColorSensor cs;
    private boolean atStart = false;
    private boolean atEnd = false;
    public boolean suppressed;
    private static final double distThreshold = 500.0; // 50 cm
    private static final int RED = Color.RED;
    private static final int GREEN = Color.GREEN;

    public CheckStartEnd(MovePilot p, EV3ColorSensor cs) {
        this.pilot = p;
        this.cs = cs;
    }

    public void action() {
        // Exit program once maze is finished
        if (atEnd) {
            pilot.stop();
            LCD.drawString("Maze completed", 2, 3);
            Delay.msDelay(2000);
            System.exit(0);

        // Turn robot 180 degrees, back into the maze
        } else if (atStart) {
            pilot.stop();
            pilot.rotate(450);
            LCD.drawString("Redirecting...", 2, 3);
            Delay.msDelay(500);
            LCD.clear();
            atStart = false;
        }
    }

    public void suppress() {
        this.suppressed = true;
    }

    public boolean takeControl() {
        try {
            float distTravelled = pilot.getMovement().getDistanceTraveled();
            int colour = cs.getColorID();

            // Check for red
            if (colour == RED) {
                atEnd = true;
                action();
                return true;

            // Check for green and if distTravelled 
	    // is greater than threshold
            } else if (colour == GREEN && distTravelled >= distThreshold) {
                atStart = true;
                action();
                return true;
            } else
                return false;

        } catch (Exception e) {
            // Catch any uncaught exceptions
            return false;
        }
    }
}
