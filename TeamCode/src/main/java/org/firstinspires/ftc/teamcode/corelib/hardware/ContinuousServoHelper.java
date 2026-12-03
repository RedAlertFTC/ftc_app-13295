/* Copyright (c) 2025 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided by the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSE TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode.corelib.hardware;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Helper class for controlling a continuous-rotation servo using the standard {@link Servo} class
 * (no CRServo required).
 * <p>
 * A continuous servo rotates continuously rather than positioning to an angle. Internally the
 * power value is mapped to a servo position: -1.0 -> position 0.0 (full reverse),
 * 0.0 -> position 0.5 (stop), 1.0 -> position 1.0 (full forward).
 * Use {@link #setPower(double)} or the convenience methods below to control speed and direction.
 * Power ranges from -1.0 (full reverse) through 0.0 (stop/coast) to 1.0 (full forward).
 * <p>
 * Example usage:
 * <pre>
 * // In your OpMode:
 * ContinuousServoHelper intake = new ContinuousServoHelper(hardwareMap, telemetry, "intakeServo");
 *
 * // Set specific power (-1.0 to 1.0)
 * intake.setPower(0.5);
 *
 * // Convenience methods
 * intake.forward();          // full forward
 * intake.forward();          // full forward
 * intake.reverse();          // full reverse
 *
 * // Direction is a setting (like DcMotor.setDirection): it flips the sign of all power
 * // commands and never starts the servo by itself.
 * intake.setDirection(Direction.REVERSE);
 * Direction d = intake.getCurrentDirection();
 * intake.inverseDirection();   // flip FORWARD <-> REVERSE
 * </pre>
 */
public class ContinuousServoHelper {

    /** Enum representing the two possible continuous servo directions. */
    public enum Direction {
        /** Forward rotation (positive power). */
        FORWARD,
        /** Reverse rotation (negative power). */
        REVERSE
    }

    /** The underlying Servo hardware instance. */
    private final Servo servo;

    /** Last power value commanded (Servo has no power readback). */
    private double currentPower = 0.0;

    /** End time (System.nanoTime) of an active non-blocking pulse, or 0 if none. */
    private long pulseEndNanos = 0;

    /**
     * Direction setting. Like DcMotor.setDirection, REVERSE flips the sign of every power command.
     * Changing it never starts the servo on its own.
     */
    private Direction currentDirection = Direction.FORWARD;

    /** Minimum (reverse) power value. */
    public static final double POWER_MIN = -1.0;
    /** Maximum (forward) power value. */
    public static final double POWER_MAX = 1.0;
    /** Stopped (coast / brake) power value. */
    public static final double POWER_STOP = 0.0;

    /** Servo position at which a continuous servo is stopped. */
    public static final double SERVO_STOP_POSITION = 0.5;

    /** Default forward speed for convenience methods. */
    public static final double DEFAULT_FORWARD_SPEED = 1.0;
    /** Default reverse speed for convenience methods. */
    public static final double DEFAULT_REVERSE_SPEED = -1.0;

    /**
     * Creates a new ContinuousServoHelper connected to the given servo on the hardware map.
     *
     * @param hardwareMap  the HardwareMap containing the servo port.
     * @param telemetry    telemetry for debugging (can be null if unused).
     * @param servoName    the name of the Servo as configured in the robot configuration.
     */
    public ContinuousServoHelper(HardwareMap hardwareMap, Telemetry telemetry, String servoName) {
        servo = hardwareMap.get(Servo.class, servoName);
        stopServo();
    }

    /**
     * Creates a new ContinuousServoHelper with no telemetry.
     *
     * @param hardwareMap the HardwareMap containing the servo port.
     * @param servoName   the name of the Servo as configured in the robot configuration.
     */
    public ContinuousServoHelper(HardwareMap hardwareMap, String servoName) {
        this(hardwareMap, null, servoName);
    }

    /**
     * Sets the servo power to a value between -1.0 and 1.0.
     * <p>
     * Negative values rotate in reverse, positive values rotate forward,
     * and 0.0 stops the servo (coast or brake depending on hardware).
     *
     * @param power the power level from -1.0 (full reverse) to 1.0 (full forward).
     */
    public void setPower(double power) {
        double clamped = Math.max(POWER_MIN, Math.min(POWER_MAX, power));
        pulseEndNanos = 0; // any direct power command cancels a pending pulse
        applyPower(clamped);
    }

    /**
     * Stores the logical power and writes the servo position, applying the direction setting.
     * Does not touch a pending pulse.
     */
    private void applyPower(double clamped) {
        currentPower = clamped;
        double physical = (currentDirection == Direction.REVERSE) ? -clamped : clamped;
        servo.setPosition(SERVO_STOP_POSITION + physical * 0.5);
    }

    /**
     * Returns the current power level being sent to the servo.
     * Note: this reads from our local state, not from the hardware.
     *
     * @return the last set power value (-1.0 to 1.0).
     */
    public double getPower() {
        return currentPower;
    }

    /**
     * Turns the servo forward at the default full speed (1.0).
     */
    public void forward() {
        setPower(DEFAULT_FORWARD_SPEED);
    }

    /**
     * Turns the servo forward at half speed (0.5).
     */
    public void forwardHalf() {
        setPower(0.5);
    }

    /**
     * Turns the servo forward at the given speed.
     *
     * @param speed the forward speed from 0.0 to 1.0.
     */
    public void forward(double speed) {
        if (speed > 0) {
            setPower(speed);
        } else {
            stopServo();
        }
    }

    /**
     * Turns the servo in reverse at the default full speed (-1.0).
     */
    public void reverse() {
        setPower(DEFAULT_REVERSE_SPEED);
    }

    /**
     * Turns the servo in reverse at half speed (-0.5).
     */
    public void reverseHalf() {
        setPower(-0.5);
    }

    /**
     * Turns the servo in reverse at the given speed.
     *
     * @param speed the reverse speed from 0.0 to 1.0 (magnitude).
     */
    public void reverse(double speed) {
        if (speed > 0) {
            setPower(-speed);
        } else {
            stopServo();
        }
    }

    /**
     * Stops the servo (power = 0.0).
     */
    public void stopServo() {
        setPower(POWER_STOP);
    }

    /**
     * Sets the direction setting (like {@code DcMotor.setDirection}). REVERSE flips the sign of
     * every power command, including pulses. This does NOT start the servo: a stopped servo stays
     * stopped, and a running servo (or pending pulse) continues in the newly set direction.
     *
     * @param direction the desired {@link Direction} (FORWARD or REVERSE).
     */
    public void setDirection(Direction direction) {
        this.currentDirection = direction;
        applyPower(currentPower);
    }

    /**
     * Returns the current {@link Direction} setting.
     *
     * @return FORWARD or REVERSE based on the last {@code setDirection()} call.
     */
    public Direction getCurrentDirection() {
        return currentDirection;
    }

    /**
     * Inverts (flips) the direction setting: FORWARD <-> REVERSE. Does not start the servo.
     *
     * @return the new {@link Direction} after inversion.
     */
    public Direction inverseDirection() {
        setDirection(currentDirection == Direction.FORWARD ? Direction.REVERSE : Direction.FORWARD);
        return currentDirection;
    }

    /**
     * Toggles between forward and reverse at full speed.
     * If currently running forward, reverses it. If stopped or reversing, goes forward.
     *
     * @return true if now running forward, false if now running reverse.
     */
    public boolean toggleDirection() {
        if (currentPower > 0) {
            reverse();
            return false;
        } else {
            forward();
            return true;
        }
    }

    /**
     * Returns whether the servo is currently running (non-zero power).
     *
     * @return true if the servo is active.
     */
    public boolean isRunning() {
        return Math.abs(currentPower) > 0.01;
    }

    /**
     * Returns the underlying Servo for advanced usage.
     *
     * @return the raw Servo instance.
     */
    public Servo getServo() {
        return servo;
    }

    /**
     * Applies a power ramp over time (useful in a non-blocking context).
     * Call this repeatedly from your opmode loop to smoothly accelerate/decelerate.
     * <p>
     * Usage example:
     * <pre>
     * while (opModeIsActive()) {
     *     servo.rampPower(gamepad1.left_stick_y, 0.02); // ramp by 0.02 per call
     *     telemetry.addData("Power", servo.getPower());
     * }
     * </pre>
     *
     * @param targetPower the desired power level (-1.0 to 1.0).
     * @param increment   the amount to move toward targetPower each call.
     */
    public void rampPower(double targetPower, double increment) {
        double current = currentPower;
        if (Math.abs(targetPower - current) <= increment) {
            setPower(targetPower);
        } else if (targetPower > current) {
            setPower(current + increment);
        } else {
            setPower(current - increment);
        }
    }

    /**
     * Pulses the servo: runs at the given power for a duration, then stops.
     * Positive power pulses forward, negative power pulses in reverse.
     * This method blocks until the pulse is complete.
     *
     * @param power      the power for the pulse (-1.0 to 1.0); sign sets the direction.
     * @param durationMs milliseconds to run before stopping.
     */
    public void pulse(double power, long durationMs) {
        setPower(power);
        try { Thread.sleep(durationMs); } catch (InterruptedException e) { Thread.currentThread().interrupt(); }
        stopServo();
    }

    /**
     * Pulses the servo forward at full speed for a duration, then stops.
     *
     * @param durationMs milliseconds to run forward.
     */
    public void pulseForward(long durationMs) {
        pulse(DEFAULT_FORWARD_SPEED, durationMs);
    }

    /**
     * Pulses the servo in reverse at full speed for a duration, then stops.
     *
     * @param durationMs milliseconds to run in reverse.
     */
    public void pulseReverse(long durationMs) {
        pulse(DEFAULT_REVERSE_SPEED, durationMs);
    }

    /**
     * Starts a non-blocking pulse: runs at the given power and returns immediately.
     * Call {@link #update()} every loop iteration so the servo is stopped when time is up.
     * Positive power pulses forward, negative power pulses in reverse.
     * Setting power directly (or calling {@link #stopServo()}) cancels the pulse.
     *
     * @param power      the power for the pulse (-1.0 to 1.0); sign sets the direction.
     * @param durationMs milliseconds to run before {@link #update()} stops the servo.
     */
    public void startPulse(double power, long durationMs) {
        setPower(power);
        pulseEndNanos = System.nanoTime() + durationMs * 1_000_000L;
    }

    /**
     * Must be called every loop to finish a pulse started with {@link #startPulse(double, long)}.
     * Stops the servo once the pulse duration has elapsed. Safe to call when no pulse is active.
     * <pre>
     * servo.startPulse(1.0, 300);
     * while (opModeIsActive()) {
     *     servo.update();
     *     // ... other robot work ...
     * }
     * </pre>
     *
     * @return true if a pulse is still in progress, false if finished or none active.
     */
    public boolean update() {
        if (pulseEndNanos == 0) {
            return false;
        }
        if (System.nanoTime() - pulseEndNanos >= 0) {
            stopServo(); // also clears pulseEndNanos
            return false;
        }
        return true;
    }

    /**
     * Returns whether a non-blocking pulse is still in progress.
     * Does not stop the servo; call {@link #update()} for that.
     *
     * @return true if a pulse has been started and its duration has not yet elapsed.
     */
    public boolean isPulsing() {
        return pulseEndNanos != 0 && System.nanoTime() - pulseEndNanos < 0;
    }
}
