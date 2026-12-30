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
// You usually don't need to touch these. Android Studio adds them for you.
import static com.qualcomm.hardware.rev.RevHubOrientationOnRobot.xyzOrientation;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.List;

/*
 * =================================================================================================
 *  BIOBUZZ TELEOP - the program the drivers use during the driver-controlled part of a match.
 * =================================================================================================
 *
 * WHAT THIS PROGRAM DOES
 *   - Drives our mecanum-wheel robot (it can go forward, sideways, and turn).
 *   - Runs the intake that pulls game pieces in.
 *   - Spins up the launcher and fires game pieces.
 *   - Uses the Limelight camera to AIM at our goal and to measure how FAR away the goal is.
 *   - Uses the IMU (a motion sensor inside the Control Hub) to know which way the robot is facing.
 *
 * HOW AN FTC PROGRAM RUNS (the five parts, in order)
 *   init()       runs ONE time when the driver presses INIT.     -> set everything up
 *   init_loop()  runs OVER AND OVER after INIT, before START.   -> pick our alliance color
 *   start()      runs ONE time when the driver presses START.    -> tell the camera our alliance
 *   loop()       runs OVER AND OVER (about 50 times a second)    -> the actual driving!
 *                until the driver presses STOP.
 *   stop()       runs ONE time when the driver presses STOP.
 *
 *   Because loop() runs so fast, each trip through it is a tiny "moment": read the controller,
 *   decide what to do, tell the motors, show info on the screen... then do it all again.
 *
 * CONTROLLER (gamepad 1, a PS4 controller)
 *   Before START:
 *     CIRCLE ............ we are RED alliance   (light bar turns red)
 *     SQUARE ............ we are BLUE alliance  (light bar turns blue)
 *   During the match:
 *     Left stick ........ drive forward/back and slide sideways (strafe)
 *     Right stick ....... turn left/right
 *     CROSS (X), hold ... AUTO-AIM: the robot turns itself to face our goal
 *     Right trigger ..... intake IN        Left trigger ..... intake OUT (reverse)
 *     TRIANGLE .......... STRAIGHT shot: launcher AUTO speed (picks a speed based on distance)
 *     SQUARE ............ CORNER shot: AUTO speed + a little extra, and auto-aim turns a bit
 *                         farther (left or right, depending on which tag it sees: see
 *                         CORNER_TURN_FOR_TAG in SETTINGS). Stays in corner mode until
 *                         you press TRIANGLE or CIRCLE.
 *     CIRCLE ............ launcher OFF (and back to straight-shot aiming)
 *     Either bumper ..... FIRE (only works once the launcher is up to speed)
 *     D-pad UP .......... RAISE the flower arm
 *     D-pad DOWN ........ LOWER the flower arm (to pull pollen out of a FLOWER)
 *     D-pad LEFT/RIGHT .. nudge the flower arm a little (for tuning its positions)
 *   Light bar turns GREEN when the robot is aimed at the goal.
 *
 * WHERE TO CHANGE THINGS
 *   Almost every number you might want to tune is in the "SETTINGS" section right below.
 *   Change ONE number at a time, test it on the robot, and write down what happened.
 */

@TeleOp(name = "Mec BioBuzz StarterBot Teleop", group = "StarterBot")
public class BioBuzzStarterbotTeleopMecanum extends OpMode {

    // =============================================================================================
    //  SETTINGS - numbers you can tune
    //  "final" means the number can't change while the program runs. To change one, edit it here,
    //  then rebuild and send the code to the robot again.
    // =============================================================================================

    // ---------- AUTO-AIM (hold CROSS) ----------
    // The camera tells us how many degrees the goal is to the left or right ("Tx").
    // We turn that into a turning speed:   turn speed = degrees off / AIM_DIVISOR
    //   Example with 40:  10 degrees off -> 10 / 40 = 0.25 turn speed.
    //   SMALLER divisor = turns harder (can overshoot and wobble).
    //   BIGGER divisor  = turns gentler (can be slow).
    final double AIM_DIVISOR = 40.0;

    // If the goal is within this many degrees of center, we call it "aimed":
    // the robot stops turning and the light bar turns green.
    final double AIM_TOLERANCE = 5.0;

    // The fastest auto-aim is ever allowed to turn. 1.0 = full speed, 0.4 = 40% speed.
    final double AIM_MAX_POWER = 0.4;

    // ---------- CORNER SHOT (press SQUARE) ----------
    // From the corner, the shot needs the robot turned a little MORE than "pointing right at
    // the tag". So in corner mode, auto-aim stops this many degrees PAST the tag.
    // Which WAY it turns (left or right) depends on which tag the camera sees: see the
    // CORNER_TURN_FOR_TAG table just below.
    // TUNE IT: corner shots miss on the side you're NOT turning toward -> make this BIGGER.
    //          Corner shots overshoot past the side you ARE turning toward -> make it SMALLER.
    // (Keep this number about the same size as AIM_TOLERANCE or bigger, or you won't see much
    //  difference: the robot already stops anywhere within AIM_TOLERANCE of its target.)
    final double CORNER_AIM_OFFSET_DEG = 4.0;

    // Which way to turn for a corner shot, for each AprilTag our camera looks for.
    // Each HIVE has a cell on each end, and the extra turn goes opposite ways for the two ends.
    //   Red tags:  32 (cell on the far side, away from the audience), 35 (audience side)
    //   Blue tags: 40 (cell on the audience side), 43 (far side)
    // Each row means: { tag number, which way to turn }.
    // If a corner shot from one cell turns the WRONG way, swap TURN_RIGHT and TURN_LEFT on
    // that tag's row. Keep the commas!
    // An "int" is a whole number (no decimals). Here TURN_RIGHT and TURN_LEFT are just
    // easy-to-read names for 1 and -1.
    final int TURN_RIGHT = 1;
    final int TURN_LEFT = -1;
    final int[][] CORNER_TURN_FOR_TAG = {
            // tag, which way
            {  35,  TURN_RIGHT },   // red, tested on the field 12/11
            {  32,  TURN_LEFT  },   // red, the opposite of tag 35
            {  40,  TURN_LEFT  },   // blue, mirror image of red tag 35 - NOT TESTED YET
            {  43,  TURN_RIGHT },   // blue, the opposite of tag 40 - NOT TESTED YET
    };

    // Corner shots also need the launcher a little faster than a straight shot from the
    // same distance. SQUARE uses the SHOOTER_TABLE speed PLUS this much.
    final double CORNER_SPEED_BONUS = 50;

    // ---------- LAUNCHER SPEEDS ----------
    // Launcher speeds are measured in "ticks per second". The motor has a sensor (an "encoder")
    // that counts 28 ticks every time the motor shaft goes around once.
    //   So 1275 ticks/sec = about 45 spins per second.
    final double LAUNCHER_STRAIGHT_VELOCITY = 1275;  // tuned this season for the straight shot
    final double LAUNCHER_CORNER_VELOCITY = 1350;    // tuned this season for the corner shot
                                                     // (SQUARE uses this only if it can't see the tag)

    // The launcher counts as "READY" when it's spinning within this many ticks/sec of the speed
    // we asked for. Firing before it's ready makes shots fall short.
    final double LAUNCHER_READY_MARGIN = 50;

    // ---------- FLOWER ARM (D-pad UP / DOWN) ----------
    // The flower arm is moved by two regular servos, one on each side. A regular servo (not a
    // "CR" one) doesn't spin around and around. Instead, you give it a POSITION from 0 to 1
    // and it turns to that spot and HOLDS it there.
    //   0 = one end of the servo's travel, 1 = the other end, 0.5 = halfway.
    //
    // TODO - TUNE THESE: these two numbers are a first guess.
    // HOW TO FIND THE RIGHT NUMBERS:
    //   1. Run the TeleOp and press START.
    //   2. Tap D-pad RIGHT or LEFT to nudge the arm a little each tap (FLOWER_ARM_NUDGE).
    //   3. When the arm is where you want it UP, read "Flower arm ... position" on the
    //      Driver Station screen and type that number into FLOWER_ARM_UP_POSITION.
    //   4. Do the same for DOWN.
    // Watch both servos. If they buzz or strain (pushing against the frame, the floor, or each
    // other), nudge back the other way or press STOP, or the servo gears can strip.
    final double FLOWER_ARM_UP_POSITION = 0.16;     // arm raised, out of the way (start of match)
    final double FLOWER_ARM_DOWN_POSITION = 0.98;   // arm lowered into the FLOWER

    // How far ONE tap of D-pad LEFT or RIGHT moves the arm (for finding the numbers above).
    final double FLOWER_ARM_NUDGE = 0.02;

    // ---------- SHOOTER TABLE (used by TRIANGLE) ----------
    // Farther shots need a faster launcher. This table says what speed to use at each distance.
    // Each row means: "if the goal is UP TO this many cm away, use this speed."
    // The computer checks the rows from top to bottom and uses the FIRST row that fits.
    //   Example: goal is 85 cm away -> not up to 60, 70, or 80 -> up to 90? YES -> use that speed.
    // If the goal is farther than every row, it uses the last row's speed.
    //
    // RULES: keep the rows in order from closest to farthest, and keep the commas!
    //
    // To tune: park the robot so "Goal distance" on the screen is in the middle of a row's range,
    // find the speed that scores every time, and type it into that row.
    // The "TRIANGLE would use" line on the screen shows which speed the table is picking.
    final double[][] SHOOTER_TABLE = {
            // up to cm,  speed
            {  60,        1200 },   // closer than 60 cm
            {  70,        1250 },   // 60 - 70 cm
            {  80,        1250 },   // 70 - 80 cm
            {  90,        1300 },   // 80 - 90 cm
            {  100,        1350 },   // 90 - 100 cm
            {  110,        1350 },   // 100 - 110 cm
    };

    // ---------- LIMELIGHT CAMERA POSITION ----------
    // We MEASURED these on the robot. They must match "LL Up" and "LL Pitch" in the Limelight's
    // web page (the web page uses meters; here we use centimeters).
    final double CAMERA_TILT_DEG = 52.0;    // the camera is tilted UP 52 degrees
    final double CAMERA_HEIGHT_CM = 33.8;   // floor to the middle of the camera lens

    // Floor to the MIDDLE of the AprilTags under the goal. We measured it on the field.
    final double TAG_HEIGHT_CM = 126.0;

    // ---------- CONTROL HUB MOUNTING (for the IMU) ----------
    // The IMU needs to know how the Control Hub is mounted, or it gets confused about which way
    // is "turning". Our hub sits on a SLOPED plate: the logo faces up and toward the front,
    // and the USB ports point toward the back.
    // We describe that as turns from "lying flat, logo up, USB ports facing forward":
    //   HUB_SPIN_DEG = 180 -> spin it around so the USB ports face the back
    //   HUB_TILT_DEG = -32 -> tip the front edge down 32 degrees
    // (We measured 36 degrees, but -32 gave better readings on 12/7.)
    // HOW TO CHECK: put the robot on a flat floor. Pitch and roll on the screen should be near 0.
    // If pitch reads about 70 instead, flip the sign of HUB_TILT_DEG.
    final double HUB_TILT_DEG = -32.0;
    final double HUB_ROLL_DEG = 0.0;
    final double HUB_SPIN_DEG = 180.0;

    // =============================================================================================
    //  HARDWARE - the motors, servos and sensors on the robot
    //  These are like name tags. They start empty (null) and get connected to the real hardware
    //  in init().
    // =============================================================================================
    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx launcher = null;     // "Ex" = a motor that can hold an exact speed
    private DcMotor intake = null;
    // CORNER-WHEELS: private CRServo leftIntakeServo = null;   // "CR" = Continuous Rotation: spins like a wheel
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
    private CRServo windmillServo = null;     // feeds game pieces into the launcher
    private IMU imu = null;                   // motion sensor inside the Control Hub
    private Limelight3A limelight = null;     // the camera
    private Servo leftFlowerArm = null;       // regular servos: turn to a POSITION and hold it
    private Servo rightFlowerArm = null;

    // =============================================================================================
    //  MEMORY - variables the program uses to remember things from one loop to the next
    // =============================================================================================

    // Which alliance we're on. Chosen before START with CIRCLE (red) or SQUARE (blue).
    private boolean isRedAlliance = true;

    // The speed we've asked the launcher to spin at. 0 = launcher off.
    private double launcherTargetVelocity = 0;

    // Are we lined up for a CORNER shot? SQUARE sets this to true, TRIANGLE and CIRCLE set it
    // back to false. A "boolean" is a variable that can only be true or false.
    private boolean cornerShot = false;

    // The position we're sending to the flower arm servos right now (0 to 1).
    // D-pad UP/DOWN jump it to the UP/DOWN settings. D-pad LEFT/RIGHT nudge it a little.
    private double flowerArmPosition = 0;

    // Was D-pad LEFT/RIGHT already pressed last time through loop()? We need to remember this
    // so ONE tap = ONE nudge. Without it, holding the button for half a second would nudge
    // about 25 times (loop() runs about 50 times a second).
    private boolean dpadLeftWasPressed = false;
    private boolean dpadRightWasPressed = false;

    // The newest information from the camera. "null" means the camera can't see our tag.
    private LLResult cameraResult = null;

    // What color the controller light bar is showing right now ("" = nothing yet).
    // We remember it so we only send a new color when it actually changes.
    private String lightBarColor = "";

    // How hard each wheel and the intake are being driven right now (-1 to 1).
    // We keep these up here so we can show them on the Driver Station screen.
    private double leftFrontPower;
    private double rightFrontPower;
    private double leftBackPower;
    private double rightBackPower;
    private double intakePower;

    private boolean wasReadyToShoot = false;

    // =============================================================================================
    //  init() - runs ONE time when the driver presses INIT
    // =============================================================================================
    @Override
    public void init() {

        // ---- Connect each name tag to the real hardware ----
        // The names in quotes MUST match the names in the robot configuration on the
        // Driver Station EXACTLY (same spelling, same capital letters). If they don't match,
        // the program crashes with "unable to find a hardware device with name ...".
        leftFrontDrive = hardwareMap.get(DcMotor.class, "frontleft");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "frontright");
        leftBackDrive = hardwareMap.get(DcMotor.class, "backleft");
        rightBackDrive = hardwareMap.get(DcMotor.class, "backright");
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "shooter");
        windmillServo = hardwareMap.get(CRServo.class, "intakeshooter");
        // CORNER-WHEELS: leftIntakeServo = hardwareMap.get(CRServo.class, "frontintakeleft");
        // CORNER-WHEELS: rightIntakeServo = hardwareMap.get(CRServo.class, "frontintakeright");
        leftFlowerArm = hardwareMap.get(Servo.class, "leftflowerarm");
        rightFlowerArm = hardwareMap.get(Servo.class, "rightflowerarm");

        // The two flower arm servos face each other (one on each side of the arm), so to lift
        // the arm, they have to turn OPPOSITE ways. Reversing one of them means we can send
        // both the SAME position number and they'll work together.
        // If the two servos fight each other, a mentor should check these lines first.
        // (We tested on 12/11: the LEFT one is the one that needs to be reversed.)
        leftFlowerArm.setDirection(Servo.Direction.FORWARD);
        rightFlowerArm.setDirection(Servo.Direction.REVERSE);

        // ---- Make the wheels spin the right way ----
        // The motors on the left and right sides face opposite directions, so one side has to
        // be "reversed" or the robot would spin in a circle instead of driving forward.
        // TEST: push the left stick forward. If the robot doesn't go forward, swap these.
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        // ---- Brakes ----
        // BRAKE makes the motors stop quickly when the driver lets go of the stick,
        // instead of coasting. That makes the robot much easier to control.
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        // The launcher brakes too, so CIRCLE stops the flywheel quickly instead of letting it
        // spin down for several seconds. (See setLauncherSpeed() for how "off" works.)
        launcher.setZeroPowerBehavior(BRAKE);

        // ---- Launcher: hold an exact speed ----
        // RUN_USING_ENCODER means: "keep checking the speed sensor and adjust the power to stay
        // at the speed we asked for." Without this, the launcher would slow down every time a
        // game piece goes through it, and shots would be inconsistent.
        // The PIDF numbers tell the motor HOW to adjust (how hard to push when it's too slow).
        // These numbers work well for flywheels. Don't change them unless a mentor helps.
        // If the launcher jumps to full speed and ignores the speed we set, check that the
        // encoder cable is plugged into the port right next to the launcher motor's power cable.
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        // ---- Servos ----
        // Start all the servos stopped.
        // CORNER-WHEELS: leftIntakeServo.setPower(0);
        // CORNER-WHEELS: rightIntakeServo.setPower(0);
        windmillServo.setPower(0);

        // CORNER-WHEELS: // The two intake servos face each other, so one has to spin backward for both to pull
        // CORNER-WHEELS: // game pieces IN. Same idea as the drive motors above.
        // CORNER-WHEELS: rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        windmillServo.setDirection(DcMotorSimple.Direction.REVERSE);

        // ---- IMU (motion sensor) ----
        // Tell the IMU how the Control Hub is mounted (see HUB_TILT_DEG etc. in SETTINGS),
        // then set "which way we're facing right now" to 0 degrees.
        imu = hardwareMap.get(IMU.class, "imu");
        Orientation hubMounting = xyzOrientation(HUB_TILT_DEG, HUB_ROLL_DEG, HUB_SPIN_DEG);
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(hubMounting)));
        imu.resetYaw();

        // ---- Limelight camera ----
        // Look for the camera named "limelight". The Driver Station sometimes names it
        // "Ethernet Device" instead, so if we can't find "limelight", we use any Limelight
        // that's plugged in. If there's NO Limelight at all, stop with a helpful message.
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
        limelight.start();   // start the camera so it begins looking for tags

        telemetry.addData("Status", "Initialized");
    }

    // =============================================================================================
    //  init_loop() - runs OVER AND OVER after INIT, until the driver presses START
    //  This is where the driver picks our alliance color.
    // =============================================================================================
    @Override
    public void init_loop() {
        if (gamepad1.circle) {
            isRedAlliance = true;
        } else if (gamepad1.square) {
            isRedAlliance = false;
        }

        // Light the controller's light bar in our alliance color so the driver can double-check.
        // "isRedAlliance ? A : B" is a shortcut for: if isRedAlliance is true use A, otherwise use B.
        setLightBar(isRedAlliance ? "red" : "blue");

        telemetry.addData("Press CIRCLE", "for RED");
        telemetry.addData("Press SQUARE", "for BLUE");
        telemetry.addData("Selected Alliance", isRedAlliance ? "RED (camera pipeline 0)" : "BLUE (camera pipeline 1)");
    }

    // =============================================================================================
    //  start() - runs ONE time when the driver presses START
    // =============================================================================================
    @Override
    public void start() {
        // The Limelight has different "pipelines" (settings) saved in its web page.
        // Pipeline 0 only looks for the RED goal's tags, pipeline 1 only for the BLUE goal's tags.
        // Which tag numbers each pipeline looks for is set in the Limelight web page, not here.
        if (isRedAlliance) {
            limelight.pipelineSwitch(0);
        } else {
            limelight.pipelineSwitch(1);
        }

        // Put the flower arm UP at the start of the match and hold it there.
        // We do this in start(), not init(), so the arm doesn't move while the robot is
        // sitting on the field waiting for the match to begin.
        flowerArmPosition = FLOWER_ARM_UP_POSITION;
        moveFlowerArm();
    }

    // =============================================================================================
    //  loop() - runs OVER AND OVER (about 50 times a second) until the driver presses STOP
    //  Each trip through here does these steps in order. Each step is its own method (a named
    //  block of code) further down in this file, so you can find and read each one by itself.
    // =============================================================================================
    @Override
    public void loop() {
        // STEP 1: Get the newest picture info from the camera. We do this ONCE per loop, so every
        // step below uses the same information.
        readCamera();

        // STEP 2: Drive the robot (with auto-aim if CROSS is held).
        drive();

        // STEP 3: Light bar green if we're aimed, alliance color if not.
        updateLightBar();

        // STEP 4: Launcher. Pick a speed from the buttons, then fire if a bumper is pressed.
        // The intake starts from the triggers, but firing can change it, so we decide the
        // intake power first and only send it to the motors AFTER firing has had its say.
        intakePower = gamepad1.right_trigger - gamepad1.left_trigger;
        setLauncherSpeed();
        fireIfReady();

        // STEP 5: Send the final intake power to the intake motor.
        runIntake();

        // STEP 6: Flower arm. D-pad UP raises it, D-pad DOWN lowers it,
        // D-pad LEFT/RIGHT nudge it (for tuning).
        flowerArmButtons();
        moveFlowerArm();

        // Rumble the driver controller if ready to shoot
        boolean readyToShoot = isAimed()
                && launcherTargetVelocity > 0
                && Math.abs(launcher.getVelocity() - launcherTargetVelocity) < LAUNCHER_READY_MARGIN;
        if (readyToShoot && !wasReadyToShoot) {
            gamepad1.rumble(300);
        }
        wasReadyToShoot = readyToShoot;

        // STEP 7: Show information on the Driver Station screen.
        showTelemetry();
    }

    // =============================================================================================
    //  stop() - runs ONE time when the driver presses STOP
    //  The FTC system turns off all motors for us, so we don't need anything here.
    // =============================================================================================
    @Override
    public void stop() {
    }

    // =============================================================================================
    //  DRIVING
    // =============================================================================================

    /*
     * Reads the joysticks and drives the robot.
     * If the driver is holding CROSS and the camera can see our goal, the camera takes over
     * TURNING (the driver can still drive forward/back and sideways with the left stick).
     */
    void drive() {
        // Pushing a joystick UP gives a NEGATIVE number (that's just how gamepads work),
        // so we put a minus sign in front to make "up" mean "forward".
        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;

        if (gamepad1.cross && canSeeGoal()) {
            rotate = autoAimTurnPower();
        }

        mecanumDrive(forward, strafe, rotate);
    }

    /*
     * Mecanum wheels have little rollers at an angle. By spinning each wheel a different
     * amount, the robot can go forward, slide sideways, turn, or all three at once.
     * These four lines mix "forward", "strafe" and "rotate" into a power for each wheel.
     */
    void mecanumDrive(double forward, double strafe, double rotate) {
        leftFrontPower = forward + strafe + rotate;
        rightFrontPower = forward - strafe - rotate;
        leftBackPower = forward - strafe + rotate;
        rightBackPower = forward + strafe - rotate;

        // A motor's power can only go from -1 to 1. If mixing made any wheel bigger than 1,
        // shrink ALL the wheels by the same amount, so the robot still moves in the right direction.
        double biggest = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        biggest = Math.max(biggest, Math.abs(leftBackPower));
        biggest = Math.max(biggest, Math.abs(rightBackPower));

        if (biggest > 1.0) {
            leftFrontPower /= biggest;
            rightFrontPower /= biggest;
            leftBackPower /= biggest;
            rightBackPower /= biggest;
        }

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }

    // =============================================================================================
    //  AUTO-AIM
    // =============================================================================================

    /*
     * WHERE we want the tag to show up in the camera picture (as a Tx number) when we're aimed.
     *   Straight shot: 0, meaning the tag is dead center.
     *   Corner shot:   a little to one side, so the robot ends up turned a bit farther.
     *
     * Why the MINUS sign below? When the robot turns RIGHT, everything in the camera picture
     * slides LEFT, including the tag. Left in the picture = negative Tx.
     * So "turn a bit farther RIGHT" means "stop when the tag is a bit LEFT of center".
     *   TURN_RIGHT (1):  -(1)  x 5 = -5  -> tag 5 degrees left of center -> robot turned right
     *   TURN_LEFT (-1):  -(-1) x 5 = +5  -> tag 5 degrees right of center -> robot turned left
     */
    double aimTargetTx() {
        if (!cornerShot) {          // "!" means NOT. So this reads: "if NOT a corner shot"
            return 0.0;
        }
        int whichWay = cornerTurnForTag(getTagId());
        return -whichWay * CORNER_AIM_OFFSET_DEG;
    }

    /*
     * Looks up which way to turn for a tag, using CORNER_TURN_FOR_TAG (in SETTINGS).
     * Returns TURN_RIGHT (1) or TURN_LEFT (-1). If the tag isn't in the table, it returns 0,
     * which means "no extra turn" (aim straight at the tag).
     */
    int cornerTurnForTag(int tagId) {
        for (int[] row : CORNER_TURN_FOR_TAG) {
            if (row[0] == tagId) {     // "==" means "is equal to" (one "=" would mean "set to")
                return row[1];
            }
        }
        return 0;
    }

    /*
     * Turns "how many degrees off target" into a turn power.
     * Positive = turn right, negative = turn left.
     * degreesOff = where the tag IS minus where we WANT it.
     * If the tag is to the RIGHT of where we want it, degreesOff is positive and we turn RIGHT,
     * so the signs match.
     *   Straight-shot example: tag at Tx 8, target 0  -> 8 - 0 = 8      -> turn right.
     *   Red corner example:    tag at Tx 0, target -5 -> 0 - (-5) = 5   -> turn right a bit more.
     */
    double autoAimTurnPower() {
        double degreesOff = getTx() - aimTargetTx();

        // Close enough? Stop turning. This stops the robot from wobbling back and forth.
        if (isAimed()) {
            return 0.0;
        }

        double power = degreesOff / AIM_DIVISOR;

        // Never turn faster than AIM_MAX_POWER (in either direction), even when far off target.
        return Range.clip(power, -AIM_MAX_POWER, AIM_MAX_POWER);
    }

    // True if the camera sees our goal AND the tag is within AIM_TOLERANCE degrees of where we
    // want it (center for a straight shot, a bit off to the side for a corner shot).
    // Math.abs() means "ignore the minus sign", so -3 and 3 both count as 3 degrees off.
    boolean isAimed() {
        return canSeeGoal() && Math.abs(getTx() - aimTargetTx()) < AIM_TOLERANCE;
    }

    // The light bar shows GREEN when we're aimed at the goal, or our alliance color if not.
    void updateLightBar() {
        if (isAimed()) {
            setLightBar("green");
        } else if (isRedAlliance) {
            setLightBar("red");
        } else {
            setLightBar("blue");
        }
    }

    /*
     * Changes the PS4 controller's light bar to "red", "green" or "blue".
     * We only send the color when it's DIFFERENT from what's already showing. Sending it
     * 50 times a second would flood the controller with messages.
     * setLedColor's three numbers are (red, green, blue), each from 0 to 1.
     */
    void setLightBar(String color) {
        if (color.equals(lightBarColor)) {
            return;   // already showing this color, nothing to do
        }
        if (color.equals("green")) {
            gamepad1.setLedColor(0, 1, 0, Gamepad.LED_DURATION_CONTINUOUS);
        } else if (color.equals("red")) {
            gamepad1.setLedColor(1, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
        } else {
            gamepad1.setLedColor(0, 0, 1, Gamepad.LED_DURATION_CONTINUOUS);
        }
        lightBarColor = color;
    }

    // =============================================================================================
    //  LIMELIGHT CAMERA
    //  The AprilTags (black-and-white square codes) are stuck UNDER the goal, facing down at the
    //  floor. That's why our camera is tilted up 52 degrees.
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

    // True if the camera can see our goal's tag right now.
    boolean canSeeGoal() {
        return cameraResult != null;
    }

    // Tx: how many degrees the goal is LEFT (negative) or RIGHT (positive) of the camera's center.
    // Only call this after checking canSeeGoal().
    double getTx() {
        return cameraResult.getTx();
    }

    /*
     * Which AprilTag number the camera is looking at (for example 32 or 35 on red).
     * Returns -1 if it can't tell.
     *
     * The camera gives us a LIST of every tag it can see (usually just one). If it sees more
     * than one, we pick the BIGGEST one in the picture, because that's the closest, and it's
     * the one the camera aims with.
     * "LLResultTypes.FiducialResult" is the camera's name for "one tag it found"
     * ("fiducial" is a fancy word for a marker you can measure from).
     */
    int getTagId() {
        if (!canSeeGoal()) {
            return -1;
        }
        List<LLResultTypes.FiducialResult> tags = cameraResult.getFiducialResults();
        if (tags == null || tags.isEmpty()) {      // "||" means OR
            return -1;
        }
        LLResultTypes.FiducialResult biggest = tags.get(0);   // start with the first tag
        for (LLResultTypes.FiducialResult tag : tags) {
            if (tag.getTargetArea() > biggest.getTargetArea()) {
                biggest = tag;
            }
        }
        return biggest.getFiducialId();
    }

    // Ty: how many degrees the goal is ABOVE (positive) or BELOW (negative) the camera's center.
    // Only call this after checking canSeeGoal().
    double getTy() {
        return cameraResult.getTy();
    }

    /*
     * How far away the goal is, along the floor, in centimeters (measured from the camera).
     * Only call this after checking canSeeGoal().
     *
     * It's a right-triangle problem! (Picture it from the side.)
     *
     *                          * tag
     *                         /|
     *                        / |
     *                       /  |  height difference = TAG_HEIGHT_CM - CAMERA_HEIGHT_CM
     *                      /   |
     *      camera lens -> *----+
     *                     distance along the floor  <- what we want
     *
     *   The angle UP from the camera to the tag = how much the camera is tilted + Ty.
     *   In a right triangle:  tan(angle) = opposite / adjacent = height difference / distance
     *   Flip that around:     distance = height difference / tan(angle)
     *
     * Math.tan() needs the angle in "radians" (another way to measure angles),
     * so Math.toRadians() converts our degrees first.
     */
    double getDistanceToGoalCm() {
        double heightDifference = TAG_HEIGHT_CM - CAMERA_HEIGHT_CM;
        double angleUpToTag = CAMERA_TILT_DEG + getTy();
        return heightDifference / Math.tan(Math.toRadians(angleUpToTag));
    }

    // =============================================================================================
    //  LAUNCHER
    // =============================================================================================

    /*
     * Picks the launcher's speed from the buttons. The launcher KEEPS the last speed picked
     * until the driver picks another one.
     *
     * IMPORTANT: never put a "while" loop in here (or anywhere in loop()). A while loop freezes
     * the whole program until it finishes. The drive motors keep their last power, so the robot
     * could keep driving and the driver can't stop it!
     */
    void setLauncherSpeed() {
        if (gamepad1.triangle) {
            // STRAIGHT shot, AUTO speed: if we can see the goal, look up the speed for this
            // distance. If we can't see it, use our normal straight-shot speed.
            cornerShot = false;
            if (canSeeGoal()) {
                launcherTargetVelocity = speedForDistance(getDistanceToGoalCm());
            } else {
                launcherTargetVelocity = LAUNCHER_STRAIGHT_VELOCITY;
            }
        } else if (gamepad1.square) {
            // CORNER shot: same as TRIANGLE, plus CORNER_SPEED_BONUS. Also switches auto-aim
            // to corner aiming (see aimTargetTx()). If we can't see the goal, use our tuned
            // corner speed instead.
            cornerShot = true;
            if (canSeeGoal()) {
                launcherTargetVelocity = speedForDistance(getDistanceToGoalCm()) + CORNER_SPEED_BONUS;
            } else {
                launcherTargetVelocity = LAUNCHER_CORNER_VELOCITY;
            }
        } else if (gamepad1.circle) {
            cornerShot = false;
            launcherTargetVelocity = 0;   // off
        }

        // Two different ways to talk to the launcher motor:
        //   ON  -> setVelocity(): "hold exactly this speed."
        //   OFF -> setPower(0):   "no power", which makes the BRAKE setting from init() kick in.
        // Why not just setVelocity(0)? That asks the speed controller to SLOW DOWN to 0, and it
        // does that gently, so the flywheel coasts for a while. setPower(0) brakes right away.
        if (launcherTargetVelocity > 0) {
            launcher.setVelocity(launcherTargetVelocity);
        } else {
            launcher.setPower(0);
        }
    }

    /*
     * Looks up the right launcher speed for a distance, using SHOOTER_TABLE (in SETTINGS).
     * It checks each row from top to bottom and returns the speed from the FIRST row whose
     * "up to" distance is at least as far as our distance.
     */
    double speedForDistance(double distanceCm) {
        for (double[] row : SHOOTER_TABLE) {
            double upToCm = row[0];   // first number in the row
            double speed = row[1];    // second number in the row
            if (distanceCm <= upToCm) {
                return speed;
            }
        }
        // Farther than every row: use the LAST row's speed.
        return SHOOTER_TABLE[SHOOTER_TABLE.length - 1][1];
    }

    // True when the launcher is ON and spinning close enough to its target speed to shoot well.
    boolean launcherReady() {
        return launcherTargetVelocity > 0
                && launcher.getVelocity() >= launcherTargetVelocity - LAUNCHER_READY_MARGIN;
    }

    /*
     * FIRE: if the driver presses either bumper AND the launcher is up to speed, spin the
     * windmill servo to push game pieces into the launcher.
     * While firing, we also run the intake forward (at least half speed) to push the next
     * game piece along, even if the driver was holding reverse, because pieces can't feed
     * into the launcher while the intake spits them out.
     */
    void fireIfReady() {
        boolean fireButtonPressed = gamepad1.right_bumper || gamepad1.left_bumper;

        if (fireButtonPressed && launcherReady()) {
            windmillServo.setPower(1);
            intakePower = Math.max(intakePower, 0.0) + 0.5;
        } else {
            windmillServo.setPower(0);
        }
    }

    // =============================================================================================
    //  INTAKE
    // =============================================================================================

    /*
     * Sends intakePower to the intake motor. (The two corner-wheel servos are turned off for now,
     * see "CORNER WHEELS REMOVED" near the top.)
     * Right trigger = in, left trigger = out. Pulling a trigger farther = faster.
     * Power has to stay between -1 and 1, so Range.clip() trims anything outside that range
     * (firing can add 0.5, which could push it above 1).
     */
    void runIntake() {
        intakePower = Range.clip(intakePower, -1.0, 1.0);
        intake.setPower(intakePower);
        // CORNER-WHEELS: leftIntakeServo.setPower(intakePower);
        // CORNER-WHEELS: rightIntakeServo.setPower(intakePower);
    }

    // =============================================================================================
    //  FLOWER ARM
    // =============================================================================================

    /*
     * Reads the D-pad and decides where the flower arm should go.
     *   UP / DOWN    -> jump to the UP / DOWN position from SETTINGS.
     *   RIGHT / LEFT -> nudge the position up / down by FLOWER_ARM_NUDGE, once per TAP.
     *
     * "Once per tap": we only nudge at the MOMENT the button goes from not-pressed to pressed.
     * "dpad_right && !dpadRightWasPressed" reads: "pressed now AND was NOT pressed last time".
     */
    void flowerArmButtons() {
        if (gamepad1.dpad_up) {
            flowerArmPosition = FLOWER_ARM_UP_POSITION;
        } else if (gamepad1.dpad_down) {
            flowerArmPosition = FLOWER_ARM_DOWN_POSITION;
        }

        if (gamepad1.dpad_right && !dpadRightWasPressed) {
            flowerArmPosition = flowerArmPosition + FLOWER_ARM_NUDGE;
        }
        if (gamepad1.dpad_left && !dpadLeftWasPressed) {
            flowerArmPosition = flowerArmPosition - FLOWER_ARM_NUDGE;
        }

        // A servo position has to stay between 0 and 1. Range.clip() trims anything outside.
        flowerArmPosition = Range.clip(flowerArmPosition, 0.0, 1.0);

        // Remember the buttons for next time through loop().
        dpadRightWasPressed = gamepad1.dpad_right;
        dpadLeftWasPressed = gamepad1.dpad_left;
    }

    /*
     * Sends the arm position to BOTH servos. They get the same number, and because one of
     * them is reversed (see init()), they turn opposite ways and lift the arm together.
     * setPosition() just tells each servo where to go. The servo moves there on its own,
     * so there's no waiting (and no while loop!) here.
     */
    void moveFlowerArm() {
        leftFlowerArm.setPosition(flowerArmPosition);
        rightFlowerArm.setPosition(flowerArmPosition);
    }

    // =============================================================================================
    //  DRIVER STATION SCREEN ("telemetry")
    //  Each telemetry.addData() line shows up as one line on the Driver Station.
    //  "%.0f" means "show this number with 0 decimal places", "%.1f" means 1 decimal place.
    // =============================================================================================
    void showTelemetry() {
        telemetry.addData("Motors", "left (%.2f), right (%.2f)", leftFrontPower, rightFrontPower);
        telemetry.addData("Triggers", "left (%.2f), right (%.2f)", gamepad1.left_trigger, gamepad1.right_trigger);

        // Launcher: the speed we asked for, the speed it's really spinning, and READY when close.
        telemetry.addData("Launcher", "target %.0f, actual %.0f%s", launcherTargetVelocity,
                launcher.getVelocity(), launcherReady() ? " - READY" : "");

        if (canSeeGoal()) {
            double distanceCm = getDistanceToGoalCm();

            // What speed TRIANGLE would pick right now (without spinning up the launcher).
            telemetry.addData("TRIANGLE would use", "%.0f (from table, %.0f cm)",
                    speedForDistance(distanceCm), distanceCm);
            telemetry.addData("SQUARE would use", "%.0f (table + %.0f)",
                    speedForDistance(distanceCm) + CORNER_SPEED_BONUS, CORNER_SPEED_BONUS);
            telemetry.addData("Target", "tag %d, Tx %.1f (want %.1f), Ty %.1f deg%s",
                    getTagId(), getTx(), aimTargetTx(), getTy(), isAimed() ? " - AIMED" : "");
            telemetry.addData("Goal distance", "%.0f cm (%.1f in)", distanceCm, distanceCm / 2.54);
        } else {
            telemetry.addData("TRIANGLE would use", "%.0f (no tag - straight speed)", LAUNCHER_STRAIGHT_VELOCITY);
            telemetry.addData("SQUARE would use", "%.0f (no tag - corner speed)", LAUNCHER_CORNER_VELOCITY);
            telemetry.addData("Target", "not visible");
            telemetry.addData("Goal distance", "not visible");
        }

        telemetry.addData("Shot type", cornerShot ? "CORNER (SQUARE)" : "STRAIGHT (TRIANGLE)");
        telemetry.addData("Flower arm", "position %.2f  (UP = %.2f, DOWN = %.2f)",
                flowerArmPosition, FLOWER_ARM_UP_POSITION, FLOWER_ARM_DOWN_POSITION);
        telemetry.addData("Auto-aim (hold X)", gamepad1.cross ? "ON" : "off");

        // IMU: yaw = which way we're facing (0 = the way we faced at INIT, turning LEFT goes UP).
        // Pitch = nose up/down, roll = tipped sideways. On a flat floor both should be near 0.
        YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
        telemetry.addData("IMU", "yaw %.1f, pitch %.1f, roll %.1f",
                angles.getYaw(AngleUnit.DEGREES),
                angles.getPitch(AngleUnit.DEGREES),
                angles.getRoll(AngleUnit.DEGREES));
    }
}
