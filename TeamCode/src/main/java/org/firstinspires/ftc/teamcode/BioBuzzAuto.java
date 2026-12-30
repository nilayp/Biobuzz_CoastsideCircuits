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

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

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
 *       aim ... shoot ... turn back ... drive ... turn ... strafe ...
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
    //
    // CHECKED 12/30: the field is NOT a mirror image. The two GARDENs are in opposite corners,
    // so blue's side is red's side turned halfway around. From each robot's own starting spot,
    // both alliances see the same thing, so the robot does the EXACT SAME moves on both sides.
    // (With flipping on, "StraightShoot + Collect + Shoot + Park" worked on blue but went the
    // wrong way on red.)
    final boolean PATHS_WRITTEN_FOR_RED = false;   // our newest routine was tested on BLUE
    final boolean FLIP_FOR_OTHER_ALLIANCE = false; // same moves on both alliances

    // ---------- LAUNCHER ----------
    // Launcher speeds are in "ticks per second" (the motor's sensor counts 28 ticks per turn).
    // Each routine says which speed it shoots at. These are the speeds our old programs used.
    final double STRAIGHT_SPEED = 1250;           // straight shot (StraightShoot routines)
    final double CORNER_SPEED = 1440;             // corner shot (CornerShoot)
    final double CORNER_PARK_SPEED = 1450;        // corner shot (CornerShoot + Park)
    final double CORNER_STRAFE_SPEED = 1350;      // first corner shot (CornerShoot + Strafe)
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

    // ---------- AUTO-AIM (the aimCorner / aimStraight steps) ----------
    // Same idea as holding CROSS in the TeleOp: the Limelight camera finds our goal's AprilTag
    // and the robot turns until it's pointed the right way.
    // KEEP THESE THE SAME AS IN THE TELEOP, so the robot aims the same way in both programs.
    final double AIM_DIVISOR = 40.0;          // turn speed = degrees off / AIM_DIVISOR
    final double AIM_TOLERANCE = 5.0;         // within this many degrees = "aimed"
    final double AIM_MAX_POWER = 0.4;         // fastest the robot may turn while aiming
    final double CORNER_AIM_OFFSET_DEG = 5.0; // corner shot: turn this many degrees PAST the tag

    // The robot has to STAY aimed for this long before we call it done. Robots drift a little
    // after they stop turning, so this makes sure it has really settled.
    final double AIM_SETTLE_SECONDS = 0.2;

    // Which way to turn for a CORNER shot, for each tag. Copied from the TeleOp:
    // if you change a row there, change it here too!
    // Each row: { tag number, which way }.
    final int TURN_RIGHT = 1;
    final int TURN_LEFT = -1;
    final int[][] CORNER_TURN_FOR_TAG = {
            // tag, which way
            {  35,  TURN_RIGHT },   // red, tested in TeleOp 12/11
            {  32,  TURN_LEFT  },   // red, the opposite of tag 35
            {  40,  TURN_LEFT  },   // blue - NOT TESTED YET
            {  43,  TURN_RIGHT },   // blue - NOT TESTED YET
    };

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
            "LeaveOnly",
            "Leave + Park",
            "StraightShoot + Collect + Shoot + Park",
    };

    /*
     * Builds the list of steps for one routine. These are the same paths as our old
     * separate auto programs.
     *
     * The steps you can use:
     *   shootUntil(speed, clockSeconds)  spin up the launcher and fire until the AUTO clock
     *                                    reaches clockSeconds (the clock starts at 0 at START)
     *   intakeOn()                       turn on the intake (stays on until intakeOff()
     *                                    or the end of the routine)
     *   intakeOff()                      turn off the intake motor
     *   drive(distance, unit, pause)     forward (+) or backward (-), then pause this many seconds
     *                                    (drives at DRIVE_SPEED, which is full speed)
     *   drive(distance, unit, pause, speed)  same, but at the speed you give: 0.1 (slow) to 1 (full)
     *                                    Example: drive(20, INCH, 0.3, 0.5) = 20 inches at half speed
     *   strafe(distance, unit, pause)    slide right (+) or left (-), then pause
     *   turn(degrees, speed, pause)      turn left (+) or right (-), then pause
     *   aimCorner(maxSeconds)            use the camera to aim for a CORNER shot (turns a little
     *                                    past the tag, like SQUARE + CROSS in the TeleOp)
     *   aimStraight(maxSeconds)          use the camera to aim STRAIGHT at the tag
     *                                    (like TRIANGLE + CROSS in the TeleOp)
     *                                    If the camera can't see the tag, the robot doesn't
     *                                    turn. It gives up after maxSeconds and moves on.
     *   undoAim()                        turn back by exactly how much the last aim step turned,
     *                                    so the rest of the path starts from the same direction
     *                                    as before aiming. Put it right AFTER the shoot step.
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
                //steps.add(shootUntil(STRAIGHT_SPEED, 5));
                steps.add(drive(-100, INCH, 1));
                steps.add(turn(150, 1, 1));
                steps.add(drive(-60, INCH, 1));
                steps.add(drive(5, INCH, 1));
                break;

            case "StraightShoot + Collect + Shoot + Park":
                // Turns and strafes here are the moves that worked on BLUE (12/30). They used to
                // be written the opposite way, and the old flip setting reversed them for blue.
                // Now nothing is flipped, so both alliances do these exact moves.
                steps.add(shootUntil(STRAIGHT_SPEED, 5));
                steps.add(turn(-150,1,0.3));
                steps.add(intakeOn());
                steps.add(drive(35,INCH,0.6,1));
                steps.add(drive(20,INCH,0.6,0.3));
                // steps.add(drive(-5,INCH,0.3));
                // steps.add(drive(10,INCH,0.3,0.5));
                steps.add(drive(-55,INCH,0.6));
                steps.add(intakeOff());
                steps.add(turn(-150,1,0.3));
                steps.add(drive(110, INCH, 0.3));
                steps.add(aimStraight(1.5));
                steps.add(shootUntil(STRAIGHT_SPEED, 25));   // until 25 s: AUTO ends at 30
                steps.add(undoAim());
                steps.add(strafe(-55, INCH, 0.3));
                steps.add(drive(-7, INCH, 0.3));
                steps.add(strafe(5, INCH, 0.3));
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
                steps.add(aimCorner(1.5));                       // camera aims for the corner shot
                steps.add(shootUntil(CORNER_STRAFE_SPEED, 5));
                steps.add(undoAim());                            // face the way we started again
                steps.add(intakeOn());
                steps.add(turn(45, 1, 1));
                steps.add(strafe(20, INCH, 1));
                steps.add(drive(20, INCH, 1));
                steps.add(strafe(-54, INCH, 1));
                steps.add(drive(15, INCH, 1));
                steps.add(aimStraight(1.5));                     // camera aims straight at the goal
                steps.add(shootUntil(CENTER_STRAFE_SPEED, 20));   // second round of shooting
                steps.add(undoAim());
                // WARNING: the rest of this routine probably won't finish before AUTO ends at
                // 30 seconds. The robot just stops wherever it is when time runs out.
                steps.add(drive(-110, INCH, 1));
                steps.add(turn(150, 1, 1));
                steps.add(drive(-70, INCH, 1));
                break;

            case "LeaveOnly":
                steps.add(drive(-5, INCH, 1));
                break;
            case "Leave + Park":
                steps.add(drive(-100, INCH, 1));
                steps.add(turn(150, 1, 1));
                steps.add(drive(-20, INCH, 1));
                steps.add(drive(20, INCH, 1));

                break;
        }
        return steps;
    }

    // =============================================================================================
    //  STEPS - what a "step" is, and the shortcuts used to make them
    // =============================================================================================

    // The kinds of steps a routine can have.
    // An "enum" is a short list of choices that are allowed, and nothing else. A step's type
    // must be one of these. (If you misspell one, Android Studio shows an error right away,
    // which is safer than using plain words.)
    enum StepType { SHOOT, INTAKE_ON, INTAKE_OFF, DRIVE, STRAFE, TURN, AIM_CORNER, AIM_STRAIGHT, UNDO_AIM }

    /*
     * One step of a routine. Think of it as one line of a recipe.
     * Not every step uses every number. A SHOOT step uses speed and amount (clock seconds),
     * a DRIVE step uses amount (millimeters) and pauseSeconds, an AIM step uses amount
     * (the most seconds it may take), and so on.
     *
     * A "class" is a blueprint. This blueprint says "every Step has a type, an amount, a speed,
     * a pause and a description". Each time we write "new Step(...)", Java builds one Step
     * from the blueprint and fills in those five things.
     */
    class Step {
        StepType type;
        double amount;          // how far (mm), how much to turn (degrees), the clock time to stop
                                // shooting, or the most seconds an aim step may take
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

    Step intakeOff() {
        return new Step(StepType.INTAKE_OFF, 0, 0, 0, "Intake off");
    }

    // There are TWO drive() shortcuts with the same name. Java picks one by counting the numbers
    // you give it. This is called "overloading".
    //   drive(20, INCH, 0.3)       -> 3 values: the first one below, at DRIVE_SPEED (full speed)
    //   drive(20, INCH, 0.3, 0.5)  -> 4 values: the second one, at the speed you give (0.5)
    Step drive(double distance, DistanceUnit unit, double pauseSeconds) {
        // This one just calls the other drive() and fills in DRIVE_SPEED for the speed.
        return drive(distance, unit, pauseSeconds, DRIVE_SPEED);
    }

    Step drive(double distance, DistanceUnit unit, double pauseSeconds, double speed) {
        // Keep the speed between 0.1 and 1. A speed of 0 would mean the robot never gets there,
        // and AUTO would sit on this step until time ran out.
        speed = Range.clip(speed, 0.1, 1.0);
        // unit.toMm() converts to millimeters, whatever unit you gave (inches or mm).
        return new Step(StepType.DRIVE, unit.toMm(distance), speed, pauseSeconds,
                "Drive " + distance + " " + unit + " at speed " + speed);
    }

    Step strafe(double distance, DistanceUnit unit, double pauseSeconds) {
        return new Step(StepType.STRAFE, unit.toMm(distance), DRIVE_SPEED, pauseSeconds,
                "Strafe " + distance + " " + unit);
    }

    Step turn(double degrees, double turnSpeed, double pauseSeconds) {
        return new Step(StepType.TURN, degrees, turnSpeed, pauseSeconds,
                "Turn " + degrees + " degrees");
    }

    Step aimCorner(double maxSeconds) {
        return new Step(StepType.AIM_CORNER, maxSeconds, 0, 0,
                "Aim (corner shot), up to " + maxSeconds + " s");
    }

    Step aimStraight(double maxSeconds) {
        return new Step(StepType.AIM_STRAIGHT, maxSeconds, 0, 0,
                "Aim (straight shot), up to " + maxSeconds + " s");
    }

    Step undoAim() {
        return new Step(StepType.UNDO_AIM, 0, DRIVE_SPEED, 0, "Turn back from aiming");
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
    // CORNER-WHEELS: private CRServo leftIntakeServo = null;
    // CORNER-WHEELS: private CRServo rightIntakeServo = null;
    // ---------------------------------------------------------------------------------------------
    //  CORNER WHEELS REMOVED (12/30): we replaced the two front-corner intake wheels (the servos
    //  "frontintakeleft" and "frontintakeright") with wedges, to test them.
    //  Every line that used those servos is turned OFF with "// CORNER-WHEELS: " in front of it,
    //  so the computer skips it. Nothing was deleted.
    //  TO BRING THE WHEELS BACK: in Android Studio use Edit > Find > Replace, search for
    //  "// CORNER-WHEELS: " (with the space at the end), leave "Replace" empty, and click Replace All.
    //  Make sure both servos are back in the robot configuration on the Driver Station first.
    // ---------------------------------------------------------------------------------------------
    private CRServo windmillServo = null;
    private Limelight3A limelight = null;     // the camera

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

    // aimTimer: how long the current aim step has been going (so we can give up).
    // aimedTimer: how long we've STAYED aimed (so we know the robot has settled).
    private ElapsedTime aimTimer = new ElapsedTime();
    private ElapsedTime aimedTimer = new ElapsedTime();

    // The newest information from the camera. "null" means it can't see our goal's tag.
    private LLResult cameraResult = null;

    // Which camera pipeline we last asked for (0 = red tags, 1 = blue tags, -1 = not set yet).
    private int currentPipeline = -1;

    // How far each wheel turned during the last aim step, in ticks.
    // undoAim() turns the wheels back by these amounts.
    private int aimTicksLeftFront = 0;
    private int aimTicksRightFront = 0;
    private int aimTicksLeftBack = 0;
    private int aimTicksRightBack = 0;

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
        // CORNER-WHEELS: leftIntakeServo = hardwareMap.get(CRServo.class, "frontintakeleft");
        // CORNER-WHEELS: rightIntakeServo = hardwareMap.get(CRServo.class, "frontintakeright");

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

        // Servos start stopped. The windmill spins backward (it faces the other way), same as in
        // the TeleOp. (The corner-wheel servo lines are turned off for now.)
        // CORNER-WHEELS: leftIntakeServo.setPower(0);
        // CORNER-WHEELS: rightIntakeServo.setPower(0);
        windmillServo.setPower(0);
        // CORNER-WHEELS: rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        windmillServo.setDirection(DcMotorSimple.Direction.REVERSE);

        // Limelight camera: same as the TeleOp. Look for "limelight", and if the Driver Station
        // named it something else ("Ethernet Device"), use any Limelight that's plugged in.
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight == null) {
            List<Limelight3A> allLimelights = hardwareMap.getAll(Limelight3A.class);
            if (allLimelights.isEmpty()) {
                throw new IllegalStateException(
                        "No Limelight in the robot configuration. On the Driver Station: Configure Robot, "
                        + "Edit, Scan, make sure 'Ethernet Device' is listed, then Save and restart.");
            }
            limelight = allLimelights.get(0);
        }
        limelight.start();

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

        // Tell the camera which alliance's tags to look for RIGHT NOW, during INIT, so it's
        // already looking at the right tags when START is pressed. (Switching only at START
        // gave the camera no time: for the first moment it could still be showing the OTHER
        // alliance's tags, and the first aim step could turn toward the wrong goal.)
        // We only switch when the alliance changes, not 50 times a second.
        int wantedPipeline = isRedAlliance ? 0 : 1;   // pipeline 0 = RED tags, 1 = BLUE tags
        if (wantedPipeline != currentPipeline) {
            limelight.pipelineSwitch(wantedPipeline);
            currentPipeline = wantedPipeline;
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

        // Can the camera see our tag from where the robot is sitting? Check this before START!
        readCamera();
        if (canSeeGoal()) {
            telemetry.addData("Camera", "sees tag %d, Tx %.1f", getTagId(), getTx());
        } else {
            telemetry.addData("Camera", "can't see our tag from here");
        }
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

        // Tell the camera which alliance's tags to look for (same pipelines as the TeleOp):
        // pipeline 0 = RED tags, pipeline 1 = BLUE tags.
        if (isRedAlliance) {
            limelight.pipelineSwitch(0);
        } else {
            limelight.pipelineSwitch(1);
        }
    }

    // =============================================================================================
    //  loop() - runs about 50 times a second until AUTO ends
    // =============================================================================================
    @Override
    public void loop() {
        // Get the newest camera info ONCE per loop, so everything below uses the same picture.
        readCamera();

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
            // CORNER-WHEELS: leftIntakeServo.setPower(0);
            // CORNER-WHEELS: rightIntakeServo.setPower(0);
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
        if (step.type == StepType.DRIVE || step.type == StepType.STRAFE || step.type == StepType.TURN
                || step.type == StepType.UNDO_AIM) {
            // Every move measures from where the robot is NOW, so set the wheel counters to 0.
            resetDriveEncoders();
            pauseTimer.reset();
        }
        if (step.type == StepType.AIM_CORNER || step.type == StepType.AIM_STRAIGHT) {
            // Set the wheel counters to 0, so at the end we know exactly how far aiming turned.
            resetDriveEncoders();
            // While aiming, we set each wheel's POWER directly (like the TeleOp does), instead
            // of telling it a position to drive to. RUN_USING_ENCODER lets us do that while
            // still counting ticks.
            setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);
            aimTimer.reset();
            aimedTimer.reset();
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
            case INTAKE_OFF:
                turnIntakeOff();
                return true;   // this step finishes right away too
            case DRIVE:
                return driveTo(step.amount, step.speed, step.pauseSeconds);
            case STRAFE:
                return strafeTo(step.amount * directionFlip(), step.speed, step.pauseSeconds);
            case TURN:
                return turnTo(step.amount * directionFlip(), step.speed, step.pauseSeconds);
            case AIM_CORNER:
                return aim(true, step.amount);
            case AIM_STRAIGHT:
                return aim(false, step.amount);
            case UNDO_AIM:
                return undoAimTo(step.speed, step.pauseSeconds);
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
        if (step.type == StepType.AIM_CORNER || step.type == StepType.AIM_STRAIGHT) {
            // Done aiming: stop the wheels (BRAKE holds them), and write down how far each
            // wheel turned, so undoAim() can turn back by exactly that much later.
            setTurnPower(0);
            aimTicksLeftFront = leftFrontDrive.getCurrentPosition();
            aimTicksRightFront = rightFrontDrive.getCurrentPosition();
            aimTicksLeftBack = leftBackDrive.getCurrentPosition();
            aimTicksRightBack = rightBackDrive.getCurrentPosition();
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

    // Turn on the intake motor at full speed. (Corner-wheel servos are turned off for now.)
    void turnIntakeOn() {
        intakeRunning = true;
        intakePower = 1;
        // CORNER-WHEELS: leftIntakeServo.setPower(1);
        // CORNER-WHEELS: rightIntakeServo.setPower(1);
    }

    // Turn off the intake motor.
    // intakeRunning = false also tells the SHOOT step not to leave the intake on afterward.
    void turnIntakeOff() {
        intakeRunning = false;
        intakePower = 0;
        // CORNER-WHEELS: leftIntakeServo.setPower(0);
        // CORNER-WHEELS: rightIntakeServo.setPower(0);
    }

    // =============================================================================================
    //  AUTO-AIM (same idea as holding CROSS in the TeleOp)
    // =============================================================================================

    /*
     * Turns the robot until the camera says we're aimed, then returns true.
     *   cornerShot = true  -> aim a little PAST the tag (see CORNER_TURN_FOR_TAG)
     *   cornerShot = false -> aim straight at the tag
     * Gives up and returns true after maxSeconds, even if we're not aimed, so AUTO never gets
     * stuck here (for example, if the camera can't see the tag at all).
     */
    boolean aim(boolean cornerShot, double maxSeconds) {
        if (aimTimer.seconds() > maxSeconds) {
            return true;   // out of time: give up and move on
        }

        if (!canSeeGoal()) {
            // Can't see the tag: don't turn (we don't know which way!), just wait.
            setTurnPower(0);
            aimedTimer.reset();
            return false;
        }

        // Same math as the TeleOp: degrees off = where the tag IS minus where we WANT it.
        double degreesOff = getTx() - aimTargetTx(cornerShot);

        // "Math.abs" ignores the minus sign, so -3 and 3 both count as 3 degrees off.
        if (Math.abs(degreesOff) < AIM_TOLERANCE) {
            setTurnPower(0);
            // Aimed! But only finish once we've STAYED aimed for AIM_SETTLE_SECONDS.
            return aimedTimer.seconds() > AIM_SETTLE_SECONDS;
        }

        // Not aimed yet: turn toward the target. Farther off = turn faster (up to the max).
        aimedTimer.reset();
        double power = Range.clip(degreesOff / AIM_DIVISOR, -AIM_MAX_POWER, AIM_MAX_POWER);
        setTurnPower(power);
        return false;
    }

    /*
     * WHERE we want the tag in the camera picture (Tx) when we're aimed. Same as the TeleOp:
     *   straight shot: 0 (dead center)
     *   corner shot:   5 degrees to one side. When the robot turns RIGHT, the tag slides LEFT
     *                  in the picture (negative Tx), so TURN_RIGHT means a MINUS target.
     */
    double aimTargetTx(boolean cornerShot) {
        if (!cornerShot) {
            return 0.0;
        }
        int whichWay = cornerTurnForTag(getTagId());
        return -whichWay * CORNER_AIM_OFFSET_DEG;
    }

    // Looks up which way to turn for a tag. Returns 1 (right), -1 (left), or 0 if the tag
    // isn't in the table (then we just aim straight at it).
    int cornerTurnForTag(int tagId) {
        for (int[] row : CORNER_TURN_FOR_TAG) {
            if (row[0] == tagId) {
                return row[1];
            }
        }
        return 0;
    }

    // Turn in place with this power: positive = turn RIGHT, negative = turn LEFT.
    // (Left wheels forward and right wheels backward = turn right, same as the TeleOp.)
    void setTurnPower(double power) {
        leftFrontDrive.setPower(power);
        leftBackDrive.setPower(power);
        rightFrontDrive.setPower(-power);
        rightBackDrive.setPower(-power);
    }

    /*
     * Turns back by exactly how far the last aim step turned: each wheel goes back the same
     * number of ticks it moved while aiming. Then the rest of the path starts out facing the
     * same way it would have without aiming.
     */
    boolean undoAimTo(double speed, double pauseSeconds) {
        setDriveTargets(-aimTicksLeftFront, -aimTicksRightFront,
                -aimTicksLeftBack, -aimTicksRightBack, speed);
        return arrived(-aimTicksLeftFront, pauseSeconds);
    }

    // =============================================================================================
    //  LIMELIGHT CAMERA (same as the TeleOp)
    // =============================================================================================

    // Ask the camera for its newest result. If it can't see a valid tag, remember "nothing" (null).
    void readCamera() {
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            cameraResult = result;
        } else {
            cameraResult = null;
        }
    }

    boolean canSeeGoal() {
        return cameraResult != null;
    }

    // Tx: how many degrees the tag is LEFT (negative) or RIGHT (positive) of the picture's center.
    double getTx() {
        return cameraResult.getTx();
    }

    // Which tag number the camera sees (the biggest one, if it sees more than one). -1 = none.
    int getTagId() {
        if (!canSeeGoal()) {
            return -1;
        }
        List<LLResultTypes.FiducialResult> tags = cameraResult.getFiducialResults();
        if (tags == null || tags.isEmpty()) {
            return -1;
        }
        LLResultTypes.FiducialResult biggest = tags.get(0);
        for (LLResultTypes.FiducialResult tag : tags) {
            if (tag.getTargetArea() > biggest.getTargetArea()) {
                biggest = tag;
            }
        }
        return biggest.getFiducialId();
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
        setDriveMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    }

    // Put all four drive motors in the same mode.
    void setDriveMode(DcMotor.RunMode mode) {
        leftFrontDrive.setMode(mode);
        rightFrontDrive.setMode(mode);
        leftBackDrive.setMode(mode);
        rightBackDrive.setMode(mode);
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
        if (canSeeGoal()) {
            telemetry.addData("Camera", "tag %d, Tx %.1f", getTagId(), getTx());
        } else {
            telemetry.addData("Camera", "can't see our tag");
        }
        telemetry.addData("Wheels now", "LF %d, RF %d, LB %d, RB %d",
                leftFrontDrive.getCurrentPosition(), rightFrontDrive.getCurrentPosition(),
                leftBackDrive.getCurrentPosition(), rightBackDrive.getCurrentPosition());
        telemetry.addData("Wheels target", "LF %d, RF %d, LB %d, RB %d",
                leftFrontDrive.getTargetPosition(), rightFrontDrive.getTargetPosition(),
                leftBackDrive.getTargetPosition(), rightBackDrive.getTargetPosition());
    }
}
