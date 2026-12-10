/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

package org.firstinspires.ftc.teamcode;

// "Imports" tell Java which ready-made tools (from the FTC kit) this file uses.
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;
import static org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.INCH;
import static org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.MM;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.ArrayList;
import java.util.List;

/*
 * =================================================================================================
 *  BIOBUZZ AUTO - the program that drives the robot BY ITSELF for the first 30 seconds of a match.
 * =================================================================================================
 *
 * During AUTO, nobody is allowed to touch the controllers. The robot follows a list of steps
 * we write ahead of time, called a "routine". This ONE program holds ALL of our routines.
 *
 * BEFORE THE MATCH (after pressing INIT, before START):
 *   D-PAD UP / DOWN ... choose which routine to run (it shows on the Driver Station screen)
 *   CIRCLE ............ we are RED alliance
 *   SQUARE ............ we are BLUE alliance
 *   CHECK THE SCREEN before the match starts! It shows the routine and alliance you picked.
 *
 * WHAT A ROUTINE LOOKS LIKE
 *   Each routine is a list of steps, done in order, like a recipe:
 *       shoot ... drive ... turn ... strafe ...
 *   Look for "THE ROUTINES" below. To change a path, change the numbers in a step.
 *   To make a new routine, copy one, give it a new name, and add the name to ROUTINE_NAMES.
 *
 * HOW THE STEPS RUN (important!)
 *   loop() runs about 50 times a second. Each time, we do a tiny bit of the CURRENT step and check
 *   "is this step finished?" If yes, we move on to the next step.
 *   We NEVER use a "while" loop to wait for a step to finish. A while loop freezes the whole
 *   program: the screen stops updating, and the robot might not stop when the 30 seconds are up
 *   or when someone presses STOP. (Our old auto programs had this bug.)
 */

// preselectTeleOp: when AUTO ends, the Driver Station automatically picks our TeleOp program,
// so the drive team doesn't have to find it in the menu during the short break.
@Autonomous(name = "BioBuzz Auto", group = "StarterBot", preselectTeleOp = "Mec BioBuzz StarterBot Teleop")
public class BioBuzzAuto extends OpMode {

    // =============================================================================================
    //  SETTINGS - numbers you can tune
    // =============================================================================================

    // ---------- RED vs BLUE ----------
    // Our routines were written for ONE alliance's side of the field. On the other side, the
    // robot may need to turn and strafe the OPPOSITE way (left instead of right).
    //
    // TODO - CHECK THESE ON THE REAL FIELD:
    //  PATHS_WRITTEN_FOR_RED: true if the numbers in the routines were tested on the RED side.
    //  FLIP_FOR_OTHER_ALLIANCE: stand where each alliance's robot starts and look at the field.
    //    - If blue's side looks like a MIRROR IMAGE of red's side (things on your left on one side
    //      are on your right on the other), set this to true. Turns and strafes will be flipped.
    //    - If blue's side looks EXACTLY THE SAME as red's side from the robot's point of view,
    //      set this to false. The robot will do the exact same moves on both sides.
    // Forward and backward drives are never flipped. Only turns and strafes.
    final boolean PATHS_WRITTEN_FOR_RED = true;
    final boolean FLIP_FOR_OTHER_ALLIANCE = true;

    // ---------- LAUNCHER ----------
    // Launcher speeds are in "ticks per second" (the motor's sensor counts 28 ticks per turn).
    // Each routine says which speed it shoots at. These are the speeds our old programs used.
    final double STRAIGHT_SPEED = 1275;           // straight shot (StraightShoot routines)
    final double CORNER_SPEED = 1440;             // corner shot (CornerShoot)
    final double CORNER_PARK_SPEED = 1450;        // corner shot (CornerShoot + Park)
    final double CORNER_STRAFE_SPEED = 1425;      // first corner shot (CornerShoot + Strafe)
    final double CENTER_STRAFE_SPEED = 1300;      // second shot from the center (CornerShoot + Strafe)

    // The launcher is "ready to fire" when it's within this many ticks/sec of its target speed.
    final double LAUNCHER_READY_MARGIN = 50;

    // ---------- DRIVING ----------
    // Speeds go from 0 (stopped) to 1 (full speed).
    final double DRIVE_SPEED = 1;

    // These describe our drivetrain, so we can turn "drive 20 inches" into wheel turns.
    final double WHEEL_DIAMETER_MM = 104;         // goBILDA Strafer kit: 104 mm GripForce mecanum wheels
    final double ENCODER_TICKS_PER_REV = 537.7;   // how many ticks the motor counts per wheel turn
    // Ticks per millimeter = ticks per turn / distance the wheel rolls in one turn (its circumference).
    final double TICKS_PER_MM = ENCODER_TICKS_PER_REV / (WHEEL_DIAMETER_MM * Math.PI);

    // Distance from the center of the left wheels to the center of the right wheels.
    // TODO: measure this on our robot! If turns go too far, make it smaller. Not far enough? Bigger.
    final double TRACK_WIDTH_MM = 406.4;

    // A move counts as "there" when the wheels are within this many mm of where they should be.
    final double TOLERANCE_MM = 10;

    // =============================================================================================
    //  THE ROUTINES
    //  The names here are what the drive team scrolls through with the D-pad.
    //  Each name must match a "case" in buildRoutine() below.
    // =============================================================================================
    // "String[]" means a LIST OF WORDS (an "array"). The first one is number 0, the next is 1, etc.
    final String[] ROUTINE_NAMES = {
            "StraightShoot",
            "StraightShoot + Park",
            "CornerShoot",
            "CornerShoot + Park",
            "CornerShoot + Strafe",
    };

    /*
     * Builds the list of steps for one routine. These are the same paths as our old
     * separate auto programs.
     *
     * The steps you can use:
     *   shootUntil(speed, clockSeconds)  spin up the launcher and fire until the AUTO clock
     *                                    reaches clockSeconds (the clock starts at 0 at START)
     *   intakeOn()                       turn on the intake (stays on until the routine ends)
     *   drive(distance, unit, pause)     forward (+) or backward (-), then pause this many seconds
     *   strafe(distance, unit, pause)    slide right (+) or left (-), then pause
     *   turn(degrees, speed, pause)      turn left (+) or right (-), then pause
     *   Units: INCH or MM.
     */
    List<Step> buildRoutine(String name) {
        // A "List" is like a numbered to-do list that can grow. "new ArrayList<>()" makes an
        // empty one. Each "steps.add(...)" below adds one more step to the END of the list.
        List<Step> steps = new ArrayList<>();

        // "switch" picks ONE "case" that matches the name and runs the lines under it.
        // "break" means "stop here, this routine is done". Without it, Java would keep going
        // into the NEXT case too - a classic bug! Every case must end with break.
        switch (name) {
            case "StraightShoot":
                steps.add(shootUntil(STRAIGHT_SPEED, 10));
                steps.add(drive(-300, MM, 2));               // back away from the wall
                break;

            case "StraightShoot + Park":
                steps.add(shootUntil(STRAIGHT_SPEED, 5));
                steps.add(drive(-300, MM, 0));
                steps.add(drive(-110, INCH, 1));
                steps.add(turn(150, 1, 1));
                steps.add(drive(-70, INCH, 1));
                break;

            case "CornerShoot":
                steps.add(shootUntil(CORNER_SPEED, 10));
                steps.add(drive(-120, MM, 2));               // back away from the wall
                break;

            case "CornerShoot + Park":
                steps.add(shootUntil(CORNER_PARK_SPEED, 5));
                steps.add(intakeOn());
                steps.add(turn(-70, 0.2, 1));
                steps.add(strafe(-20, INCH, 1));
                steps.add(drive(-10, INCH, 1));
                break;

            case "CornerShoot + Strafe":
                steps.add(shootUntil(CORNER_STRAFE_SPEED, 5));
                steps.add(intakeOn());
                steps.add(turn(45, 1, 1));
                steps.add(strafe(20, INCH, 1));
                steps.add(drive(20, INCH, 1));
                steps.add(strafe(-54, INCH, 1));
                steps.add(drive(15, INCH, 1));
                steps.add(shootUntil(CENTER_STRAFE_SPEED, 20));   // second round of shooting
                // WARNING: the rest of this routine probably won't finish before AUTO ends at
                // 30 seconds. The robot just stops wherever it is when time runs out.
                steps.add(drive(-110, INCH, 1));
                steps.add(turn(150, 1, 1));
                steps.add(drive(-70, INCH, 1));
                break;
        }
        return steps;
    }

    // =============================================================================================
    //  STEPS - what a "step" is, and the shortcuts used to make them
    // =============================================================================================

    // The kinds of steps a routine can have.
    // An "enum" is a short list of choices that are allowed, and nothing else. A step's type
    // must be one of these five. (If you misspell one, Android Studio shows an error right away,
    // which is safer than using plain words.)
    enum StepType { SHOOT, INTAKE_ON, DRIVE, STRAFE, TURN }

    /*
     * One step of a routine. Think of it as one line of a recipe.
     * Not every step uses every number. A SHOOT step uses speed and amount (clock seconds),
     * a DRIVE step uses amount (millimeters) and pauseSeconds, and so on.
     *
     * A "class" is a blueprint. This blueprint says "every Step has a type, an amount, a speed,
     * a pause and a description". Each time we write "new Step(...)", Java builds one Step
     * from the blueprint and fills in those five things.
     */
    class Step {
        StepType type;
        double amount;          // how far (mm), how much to turn (degrees), or the clock time to stop shooting
        double speed;           // launcher speed for SHOOT, or turning speed for TURN
        double pauseSeconds;    // how long to wait once a move is finished
        String description;     // shown on the Driver Station screen

        // This is the "constructor": the code that runs when someone writes "new Step(...)".
        // It copies the five values it was given into the new Step.
        // "this.type" means "THIS Step's type" (the one being built), and plain "type" means the
        // value that was handed in. They have the same name, so "this." tells them apart.
        Step(StepType type, double amount, double speed, double pauseSeconds, String description) {
            this.type = type;
            this.amount = amount;
            this.speed = speed;
            this.pauseSeconds = pauseSeconds;
            this.description = description;
        }
    }

    // These "shortcut" methods make the routines above easy to read. Instead of writing
    // new Step(StepType.DRIVE, ...) with five values every time, we just write drive(-20, INCH, 1).
    // Each one builds a Step and hands it back ("return").
    // "(int) launcherSpeed" turns a decimal number into a whole number (1275.0 -> 1275) so the
    // description on the screen looks neat.
    Step shootUntil(double launcherSpeed, double clockSeconds) {
        return new Step(StepType.SHOOT, clockSeconds, launcherSpeed, 0,
                "Shoot at " + (int) launcherSpeed + " until " + (int) clockSeconds + " s");
    }

    Step intakeOn() {
        return new Step(StepType.INTAKE_ON, 0, 0, 0, "Intake on");
    }

    Step drive(double distance, DistanceUnit unit, double pauseSeconds) {
        // unit.toMm() converts to millimeters, whatever unit you gave (inches or mm).
        return new Step(StepType.DRIVE, unit.toMm(distance), DRIVE_SPEED, pauseSeconds,
                "Drive " + distance + " " + unit);
    }

    Step strafe(double distance, DistanceUnit unit, double pauseSeconds) {
        return new Step(StepType.STRAFE, unit.toMm(distance), DRIVE_SPEED, pauseSeconds,
                "Strafe " + distance + " " + unit);
    }

    Step turn(double degrees, double turnSpeed, double pauseSeconds) {
        return new Step(StepType.TURN, degrees, turnSpeed, pauseSeconds,
                "Turn " + degrees + " degrees");
    }

    // =============================================================================================
    //  HARDWARE - the motors and servos on the robot (same names as in the TeleOp)
    // =============================================================================================
    private DcMotor leftFrontDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private CRServo windmillServo = null;

    // =============================================================================================
    //  MEMORY - variables the program uses to remember things from one loop to the next
    // =============================================================================================

    // What the drive team picked before START.
    private int selectedRoutine = 0;          // which name in ROUTINE_NAMES (0 = the first one)
    private boolean isRedAlliance = true;

    // We remember if a D-pad button was down LAST loop, so holding it down only moves one spot.
    // (Without this, the choice would zoom through the whole list in a split second.)
    private boolean dpadUpWasDown = false;
    private boolean dpadDownWasDown = false;

    // The steps we're running, which one we're on, and whether we've set it up yet.
    private List<Step> steps = new ArrayList<>();
    private int stepNumber = 0;
    private boolean stepStarted = false;

    // Is the intake turned on (by an intakeOn() step)?
    private boolean intakeRunning = false;

    // The power for the intake motor this loop.
    private double intakePower = 0;

    // autoClock counts seconds since START. pauseTimer measures how long we've been "there".
    private ElapsedTime autoClock = new ElapsedTime();
    private ElapsedTime pauseTimer = new ElapsedTime();

    // =============================================================================================
    //  init() - runs ONE time when the driver presses INIT
    // =============================================================================================
    @Override
    public void init() {
        // Connect to the hardware. Names must match the robot configuration EXACTLY.
        leftFrontDrive = hardwareMap.get(DcMotor.class, "frontleft");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "frontright");
        leftBackDrive = hardwareMap.get(DcMotor.class, "backleft");
        rightBackDrive = hardwareMap.get(DcMotor.class, "backright");
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "shooter");
        windmillServo = hardwareMap.get(CRServo.class, "intakeshooter");
        leftIntakeServo = hardwareMap.get(CRServo.class, "frontintakeleft");
        rightIntakeServo = hardwareMap.get(CRServo.class, "frontintakeright");

        // Wheel directions. These MUST match the TeleOp, so both programs agree on "forward".
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        // Set the wheel distance counters (encoders) back to 0.
        resetDriveEncoders();

        // BRAKE: stop quickly instead of coasting.
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        // Launcher holds an exact speed (same settings as the TeleOp - see the comments there).
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        // Servos start stopped. The right intake servo and windmill spin backward (they face the
        // other way), same as in the TeleOp.
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        windmillServo.setPower(0);
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        windmillServo.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addData("Status", "Initialized");
    }

    // =============================================================================================
    //  init_loop() - runs OVER AND OVER after INIT, until START
    //  The drive team picks the routine and alliance here.
    // =============================================================================================
    @Override
    public void init_loop() {
        // D-pad: move through the list of routines, one press at a time.
        // "!dpadUpWasDown" means: it was NOT down last loop, so this is a NEW press.
        if (gamepad1.dpad_up && !dpadUpWasDown) {
            selectedRoutine = selectedRoutine - 1;
            if (selectedRoutine < 0) {
                selectedRoutine = ROUTINE_NAMES.length - 1;   // wrap around to the bottom
            }
        }
        if (gamepad1.dpad_down && !dpadDownWasDown) {
            selectedRoutine = selectedRoutine + 1;
            if (selectedRoutine >= ROUTINE_NAMES.length) {
                selectedRoutine = 0;                          // wrap around to the top
            }
        }
        dpadUpWasDown = gamepad1.dpad_up;
        dpadDownWasDown = gamepad1.dpad_down;

        // Alliance.
        if (gamepad1.circle) {
            isRedAlliance = true;
        } else if (gamepad1.square) {
            isRedAlliance = false;
        }

        // Show the choices. The ">" marks the selected routine.
        telemetry.addLine("D-PAD up/down = routine,  CIRCLE = red,  SQUARE = blue");
        telemetry.addLine("");
        // A "for" loop repeats once for each routine name: i = 0, then 1, then 2...
        // ROUTINE_NAMES.length is how many names there are. (This loop is fine: it finishes
        // instantly. Only loops that WAIT for something are a problem.)
        // "condition ? A : B" is a shortcut for "if condition is true use A, otherwise use B".
        for (int i = 0; i < ROUTINE_NAMES.length; i++) {
            telemetry.addLine((i == selectedRoutine ? " >  " : "     ") + ROUTINE_NAMES[i]);
        }
        telemetry.addLine("");
        telemetry.addData("Alliance", isRedAlliance ? "RED" : "BLUE");
        telemetry.addData("Turns and strafes", flipDirections() ? "FLIPPED for this alliance" : "as written");
    }

    // =============================================================================================
    //  start() - runs ONE time when START is pressed
    // =============================================================================================
    @Override
    public void start() {
        steps = buildRoutine(ROUTINE_NAMES[selectedRoutine]);
        stepNumber = 0;
        stepStarted = false;
        autoClock.reset();   // the AUTO clock starts at 0 now
    }

    // =============================================================================================
    //  loop() - runs about 50 times a second until AUTO ends
    // =============================================================================================
    @Override
    public void loop() {
        if (stepNumber < steps.size()) {
            Step step = steps.get(stepNumber);

            // First time on this step? Get it ready.
            if (!stepStarted) {
                startStep(step);
                stepStarted = true;
            }

            // Do a little bit of the step. If it says it's finished, clean up and go to the next one.
            boolean finished = runStep(step);
            if (finished) {
                finishStep(step);
                stepNumber = stepNumber + 1;
                stepStarted = false;
            }
        } else {
            // All steps done. Turn off the launcher, intake and servos. (The wheels keep holding
            // their last position.)
            intakeRunning = false;
            intakePower = 0;
            launcher.setVelocity(0);
            windmillServo.setPower(0);
            leftIntakeServo.setPower(0);
            rightIntakeServo.setPower(0);
        }

        intake.setPower(intakePower);
        showTelemetry();
    }

    @Override
    public void stop() {
    }

    // =============================================================================================
    //  RUNNING A STEP
    // =============================================================================================

    // Runs ONCE when a step begins.
    void startStep(Step step) {
        if (step.type == StepType.DRIVE || step.type == StepType.STRAFE || step.type == StepType.TURN) {
            // Every move measures from where the robot is NOW, so set the wheel counters to 0.
            resetDriveEncoders();
            pauseTimer.reset();
        }
    }

    // Runs EVERY loop while the step is happening. Returns true when the step is finished.
    boolean runStep(Step step) {
        switch (step.type) {
            case SHOOT:
                return shoot(step.speed, step.amount);
            case INTAKE_ON:
                turnIntakeOn();
                return true;   // this step finishes right away
            case DRIVE:
                return driveTo(step.amount, step.speed, step.pauseSeconds);
            case STRAFE:
                return strafeTo(step.amount * directionFlip(), step.speed, step.pauseSeconds);
            case TURN:
                return turnTo(step.amount * directionFlip(), step.speed, step.pauseSeconds);
        }
        return true;
    }

    // Runs ONCE when a step is finished.
    void finishStep(Step step) {
        if (step.type == StepType.SHOOT) {
            // Done shooting: turn off the launcher and the feeder.
            launcher.setVelocity(0);
            windmillServo.setPower(0);
            intakePower = intakeRunning ? 1 : 0;   // intake on? then 1, otherwise 0
        }
    }

    // =============================================================================================
    //  SHOOTING AND INTAKE
    // =============================================================================================

    /*
     * Spin the launcher up to launcherSpeed. Once it's close enough to that speed, run the
     * windmill servo and intake to feed game pieces in. Keep going until the AUTO clock
     * reaches stopAtSeconds. Returns true when it's time to stop.
     */
    boolean shoot(double launcherSpeed, double stopAtSeconds) {
        launcher.setVelocity(launcherSpeed);

        boolean launcherReady = launcher.getVelocity() > launcherSpeed - LAUNCHER_READY_MARGIN;
        if (launcherReady) {
            windmillServo.setPower(1);
            intakePower = 1;     // push game pieces toward the launcher
        } else {
            windmillServo.setPower(0);
            intakePower = intakeRunning ? 1 : 0;
        }

        return autoClock.seconds() > stopAtSeconds;
    }

    // Turn on the intake motor and both intake servos at full speed.
    void turnIntakeOn() {
        intakeRunning = true;
        intakePower = 1;
        leftIntakeServo.setPower(1);
        rightIntakeServo.setPower(1);
    }

    // =============================================================================================
    //  DRIVING
    //  We use RUN_TO_POSITION: we tell each wheel motor how many ticks to turn, and the motor
    //  drives there by itself and stops. Each loop we check if the wheels have gotten there.
    // =============================================================================================

    // Drive straight forward (+) or backward (-) this many millimeters.
    boolean driveTo(double distanceMm, double speed, double pauseSeconds) {
        double target = distanceMm * TICKS_PER_MM;
        // All four wheels turn the same way, the same amount.
        setDriveTargets(target, target, target, target, speed);
        return arrived(target, pauseSeconds);
    }

    /*
     * Slide sideways: right (+) or left (-), this many millimeters.
     * The wheels on each diagonal spin opposite ways (same idea as the strafe math in the TeleOp).
     * Mecanum wheels slip a little sideways, so the robot usually goes a bit less than asked.
     */
    boolean strafeTo(double distanceMm, double speed, double pauseSeconds) {
        double target = distanceMm * TICKS_PER_MM;
        setDriveTargets(target, -target, -target, target, speed);
        return arrived(target, pauseSeconds);
    }

    /*
     * Turn in place: left (+) or right (-), this many degrees.
     * When the robot spins in place, each wheel rolls around a circle. The radius of that circle
     * is half the track width. The distance a wheel rolls = angle (in radians) x radius.
     */
    boolean turnTo(double degrees, double speed, double pauseSeconds) {
        double wheelMm = Math.toRadians(degrees) * (TRACK_WIDTH_MM / 2);
        double leftTarget = -wheelMm * TICKS_PER_MM;    // left wheels go backward...
        double rightTarget = wheelMm * TICKS_PER_MM;    // ...right wheels go forward = turn left
        setDriveTargets(leftTarget, rightTarget, leftTarget, rightTarget, speed);
        return arrived(leftTarget, pauseSeconds);
    }

    /*
     * Have the wheels gotten to where they're going, AND stayed there for pauseSeconds?
     * We check the front-left wheel. If it's NOT close enough yet, we restart the pause timer,
     * so the timer only counts up once we've arrived.
     */
    boolean arrived(double frontLeftTarget, double pauseSeconds) {
        double ticksAway = Math.abs(frontLeftTarget - leftFrontDrive.getCurrentPosition());
        if (ticksAway > TOLERANCE_MM * TICKS_PER_MM) {
            pauseTimer.reset();
        }
        return pauseTimer.seconds() > pauseSeconds;
    }

    // Tell each wheel where to go (in ticks), switch to RUN_TO_POSITION, and set the speed.
    void setDriveTargets(double leftFront, double rightFront, double leftBack, double rightBack,
                         double speed) {
        // Motors want a whole number of ticks, so "(int)" chops off the decimals.
        leftFrontDrive.setTargetPosition((int) leftFront);
        rightFrontDrive.setTargetPosition((int) rightFront);
        leftBackDrive.setTargetPosition((int) leftBack);
        rightBackDrive.setTargetPosition((int) rightBack);

        leftFrontDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightFrontDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        leftBackDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightBackDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        leftFrontDrive.setPower(speed);
        rightFrontDrive.setPower(speed);
        leftBackDrive.setPower(speed);
        rightBackDrive.setPower(speed);
    }

    // Stop the drive motors and set their distance counters back to 0.
    void resetDriveEncoders() {
        leftFrontDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightFrontDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftBackDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightBackDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    }

    // =============================================================================================
    //  RED / BLUE FLIPPING
    // =============================================================================================

    // True if we're on the "other" alliance AND the field needs turns/strafes flipped.
    boolean flipDirections() {
        boolean onOtherAlliance = (isRedAlliance != PATHS_WRITTEN_FOR_RED);
        return FLIP_FOR_OTHER_ALLIANCE && onOtherAlliance;
    }

    // Multiply a turn or strafe by this: 1 = as written, -1 = the opposite direction.
    double directionFlip() {
        return flipDirections() ? -1 : 1;
    }

    // =============================================================================================
    //  DRIVER STATION SCREEN
    // =============================================================================================
    void showTelemetry() {
        telemetry.addData("Routine", ROUTINE_NAMES[selectedRoutine]);
        telemetry.addData("Alliance", (isRedAlliance ? "RED" : "BLUE")
                + (flipDirections() ? " (turns/strafes flipped)" : ""));
        // "%.1f" = show a number with 1 decimal place. "%d" = show a whole number.
        // "%s" = show some text. The values after the comma fill those spots in order.
        telemetry.addData("Clock", "%.1f s", autoClock.seconds());

        if (stepNumber < steps.size()) {
            telemetry.addData("Step", "%d of %d: %s", stepNumber + 1, steps.size(),
                    steps.get(stepNumber).description);
        } else {
            telemetry.addLine("Auto Complete!");
        }

        telemetry.addData("Launcher", "%.0f", launcher.getVelocity());
        telemetry.addData("Wheels now", "LF %d, RF %d, LB %d, RB %d",
                leftFrontDrive.getCurrentPosition(), rightFrontDrive.getCurrentPosition(),
                leftBackDrive.getCurrentPosition(), rightBackDrive.getCurrentPosition());
        telemetry.addData("Wheels target", "LF %d, RF %d, LB %d, RB %d",
                leftFrontDrive.getTargetPosition(), rightFrontDrive.getTargetPosition(),
                leftBackDrive.getTargetPosition(), rightBackDrive.getTargetPosition());
    }
}
