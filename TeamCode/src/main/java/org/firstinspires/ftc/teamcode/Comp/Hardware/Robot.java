package org.firstinspires.ftc.teamcode.Comp.Hardware;


import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.ivy.Command;

/**
 * Holds all of Team 8492's hardware and passes each OpMode step
 * (init, init_loop, start, loop, stop) down to every part.
 * <p>
 * CHANGED: removed the duplicate "telemetry" and "hardwareMap" fields.
 * Robot extends BaseHardware, which already has both, so declaring them
 * again here created a second, confusing copy. Telop's
 * "robot.hardwareMap = hardwareMap;" still works exactly the same.
 */
public class Robot extends BaseHardware {

    public DriveTrain driveTrain = new DriveTrain();
    public Intake intake = new Intake();
    public Launcher launcher = new Launcher();
    // CHANGED: the Comp bot has no TransitionR servo.
    //public TransitionR transitionR = new TransitionR();
    public PollenBlocker pollenBlocker = new PollenBlocker();
    public Feeder feeder = new Feeder();
    //public Flower_Ramp Ramp = new flower_Ramp();   // MJD: duplicate of flower_ramp below, both drove the same servo
    // CHANGED: runs the launch sequence. Declared AFTER the parts it uses.
    public TripleThreat tripleThreat = new TripleThreat(launcher, feeder, pollenBlocker, intake);
    public Lighting lighting = new Lighting();
    public Limelight limelight = new Limelight();
    public AutoAlign autoAlign = new AutoAlign(); // MJD: turns the launcher toward the closest positive AprilTag
    public Flower_Ramp flower_ramp = new Flower_Ramp();
    public ShotBlocker shotBlocker = new ShotBlocker();
  //  public Sensors sensors = new Sensors();
    public Sensors sensors = new Sensors(); // MJD: pollen sensors (feeder top and inside the intake)
    // MJD: intake stop when both sensors see pollen
    private boolean fullHandled = false;   // MJD: already dealt with the current "full"
    private boolean stoppedByFull = false; // MJD: the intake was stopped because it was full
    public boolean autoRpmEnabled = false; // MJD: launcher RPM from the distance to the hive tag (Telop toggles it with gamepad 2 back)
    private double autoDistanceIn = 0; // MJD: robot to the aim point (telemetry)
    public boolean autoRestartIntake = true; // MJD: true = the intake restarts by itself when the sensors clear (autons). Telop sets this false: after a full stop the driver turns it on (gamepad 2 B)
    public PollenPusher pollenPusher = new PollenPusher();


    /**
     * Called once when the INIT button is pressed.
     */
    @Override
    public void init() {
//checking to make sure running the right code for this robot markerDevice is a device that is unique in each robot
        // CHANGED: "TransS" is the Scrimmage servo and doesn't exist on the Comp bot.
        // TODO: put a device name that only the Comp bot has here.
        //CommonLogic.WhichRobotCheck(this.hardwareMap,"TransS","Competition");
        // OPTIONAL: once CommonLogic has the NotRobotCheck method, this fails if the Scrimmage
        // servo is present (wrong robot). Uncomment it then.
        //CommonLogic.NotRobotCheck(this.hardwareMap, "TransS", "Competition");
        // drivetrain
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        driveTrain.hardwareMap = this.hardwareMap;
        driveTrain.telemetry = this.telemetry;
        driveTrain.init();

        // Intake
        intake.hardwareMap = this.hardwareMap;
        intake.telemetry = this.telemetry;
        intake.init();

        //Launcher
        launcher.hardwareMap = this.hardwareMap;
        launcher.telemetry = this.telemetry;
        launcher.init();

        //Transition Roller
        //transitionR.hardwareMap = this.hardwareMap;
        //transitionR.telemetry = this.telemetry;
        //transitionR.init();

        //launcher blocker
        pollenBlocker.hardwareMap = this.hardwareMap;
        pollenBlocker.telemetry = this.telemetry;
        pollenBlocker.init();

        //Feeder
        feeder.hardwareMap = this.hardwareMap;
        feeder.telemetry = this.telemetry;
        feeder.init();

        //Ramp
        //Ramp.hardwareMap = this.hardwareMap;   // MJD: duplicate removed, flower_ramp is used instead
        //Ramp.telemetry = this.telemetry;
        //Ramp.init();

        //TripleThreat (launch sequence)
        tripleThreat.hardwareMap = this.hardwareMap;
        tripleThreat.telemetry = this.telemetry;
        tripleThreat.init();

        //Lighting
        lighting.hardwareMap = this.hardwareMap;
        lighting.telemetry = this.telemetry;
        lighting.init();

        //Limelight
        limelight.hardwareMap = this.hardwareMap;
        limelight.telemetry = this.telemetry;
        limelight.init();

        //Flower_ramp
        flower_ramp.hardwareMap = this.hardwareMap;
        flower_ramp.telemetry = this.telemetry;
        flower_ramp.init();

       /* //Sensors
        sensors.hardwareMap = this.hardwareMap;
        sensors.telemetry = this.telemetry;
        sensors.init();

        */
        sensors.hardwareMap = this.hardwareMap; // MJD
        sensors.telemetry = this.telemetry; // MJD
        sensors.init(); // MJD

        shotBlocker.hardwareMap = this.hardwareMap;
        shotBlocker.telemetry = this.telemetry;
        shotBlocker.init();


        pollenPusher.hardwareMap = this.hardwareMap;
        pollenPusher.telemetry = this.telemetry;
        pollenPusher.init();

    }

    @Override
    public void init_loop() {
        driveTrain.init_loop();
        intake.init_loop();
        launcher.init_loop();
        //Ramp.init_loop();   // MJD
        //transitionR.init_loop();
        pollenBlocker.init_loop();
        feeder.init_loop();
        tripleThreat.init_loop();
        lighting.init_loop();
        limelight.init_loop();
        flower_ramp.init_loop();
        //sensors.init_loop();
        shotBlocker.init_loop();
        pollenPusher.init_loop();

    }

    @Override
    public void start() {
        driveTrain.start();
        intake.start();
        launcher.start();
        //Ramp.start();   // MJD
        //transitionR.start();
        pollenBlocker.start();
        feeder.start();
        tripleThreat.start();
        lighting.start();
        limelight.start();
        flower_ramp.start();
        //sensors.start();
        shotBlocker.start();
        pollenPusher.start();
    }

    @Override
    public void loop() {
        driveTrain.loop();
        intake.loop();
        //Ramp.loop();   // MJD
        // CHANGED: TripleThreat runs before the parts it commands, so its commands take effect this loop.
        tripleThreat.loop();
        launcher.loop();
        //transitionR.loop();
        pollenBlocker.loop();
        feeder.loop();
        lighting.loop();
        //lighting.cmdIntakeSpinning(!intake.isIntakeOff()); // MJD: old, red only came after the intake coasted below 50 RPM
        //lighting.cmdIntakeSpinning(intake.isCommandedOn()); // MJD: old, no reverse color
        lighting.cmdIntakeLight(intake.isCommandedOn(), intake.isCommandedReverse()); // MJD: second light, yellow = forward, purple = reverse, red = stopped
        telemetry.addData("Intake commanded on / reverse / state", "%b / %b / %s", intake.isCommandedOn(), intake.isCommandedReverse(), intake.getIntakeState()); // MJD
        limelight.setRobotPose(driveTrain.getPose()); // MJD: so the hive tag can be placed on the field
        limelight.loop();
        // MJD: auto RPM. Only while TripleThreat is idle, so the speed never changes in the middle of a volley.
        if (autoRpmEnabled && tripleThreat.isIdle() && limelight.hasClosestTag()) { // MJD
            double[] aim = limelight.getClosestTagField(); // MJD
            autoDistanceIn = Math.hypot(aim[0] - driveTrain.getPose().x(), aim[1] - driveTrain.getPose().y()); // MJD
            launcher.setAutoRpm(launcher.rpmForDistance(autoDistanceIn)); // MJD
        } // MJD
        telemetry.addData("Auto RPM on / dist (in) / rpm", "%b / %.1f / %.0f", autoRpmEnabled, autoDistanceIn, launcher.getAutoRpm()); // MJD
        telemetry.addData("Auto RPM gates: enabled / TripleThreat idle / tag known", "%b / %b / %b", autoRpmEnabled, tripleThreat.isIdle(), limelight.hasClosestTag()); // MJD
        flower_ramp.loop();
        //sensors.loop();
        sensors.loop(); // MJD
        handleIntakeFull(); // MJD
        shotBlocker.loop();
        pollenPusher.loop();
    }

    /**
     * Called once when STOP is pressed.
     * CHANGED: added "public" (was just "void stop()").
     * CHANGED: mechanisms stop first and driveTrain last (it saves the pose), so a failure in
     * driveTrain.stop() can't leave the launcher or feeder running.
     */
    @Override
    public void stop() {
        tripleThreat.stop();
        //Ramp.stop();   // MJD
        launcher.stop();
        feeder.stop();
        intake.stop();
        //transitionR.stop();
        pollenBlocker.stop();
        driveTrain.stop();
        lighting.stop();
        limelight.stop();
        flower_ramp.stop();
       // sensors.stop();
        sensors.stop(); // MJD
        shotBlocker.stop();
        pollenPusher.stop();
    }

    // ---------------- INTAKE FULL (MJD) ----------------

    /**
     * MJD: both sensors see pollen -> stop the intake once (only when TripleThreat is idle).
     * When either sensor clears again, the intake restarts if it was stopped by this.
     * TripleThreat runs the intake itself during a volley, so this stays out of its way.
     */
    private void handleIntakeFull() {
        if (!tripleThreat.isIdle()) {
            stoppedByFull = false;   // a volley is running the intake now
            return;
        }
        if (!sensors.isFull()) {
            //if (stoppedByFull) {
            //    intake.cmdIntakeForward();   // pollen has left, pick up more   // MJD: old, always restarted
            //}
            //if (stoppedByFull && autoRestartIntake) { // MJD  /naj autoRestartIntake is activated by gamepad we want it to auto restart after a reverse switching to original
                if (stoppedByFull || autoRestartIntake) { // MJD  /naj autoRestartIntake is activated by gamepad we want it to auto restart after a reverse switching to original
                    intake.cmdIntakeForward();   // MJD: pollen has left, pick up more (autons only)
            } // MJD
            stoppedByFull = false;
            fullHandled = false;
            return;
        }
        if (!fullHandled) {
            fullHandled = true;
            intake.cmdIntakeStop();
            stoppedByFull = true;
        }
    }

    /** MJD: the driver asked for the intake while full (gamepad 2 B): do not stop it or restart it for this "full". */
    /** MJD: called every loop while the auto align button is held. Sets the launcher RPM from the distance to the hive tag, so the
     *  launcher is already at speed when you shoot. Small changes are ignored (Launcher.AUTO_RPM_MIN_CHANGE). */
    public void updateAutoRpmFromAim() { // MJD
        if (!Launcher.AUTO_RPM_ON_SHOT || !tripleThreat.isIdle() || !limelight.hasClosestTag()) { // MJD
            return; // MJD
        } // MJD
        double[] aim = limelight.getClosestTagField(); // MJD
        autoDistanceIn = Math.hypot(aim[0] - driveTrain.getPose().x(), aim[1] - driveTrain.getPose().y()); // MJD
        launcher.setAutoRpm(launcher.rpmForDistance(autoDistanceIn)); // MJD
    } // MJD

    /** MJD: called when the shoot trigger is pressed. Sets the launcher RPM from the distance to the hive tag right now, then the volley spins up to it.
     *  Does nothing if a volley is already running, no tag has been seen, or Launcher.AUTO_RPM_ON_SHOT is false. */
    public void applyAutoRpmForShot() { // MJD
        if (!Launcher.AUTO_RPM_ON_SHOT || !tripleThreat.isIdle() || !limelight.hasClosestTag()) { // MJD
            return; // MJD
        } // MJD
        if (launcher.getAutoRpm() > 0) { // MJD: the auto align button already set the RPM, don't change the target at the trigger press
            return; // MJD
        } // MJD
        double[] aim = limelight.getClosestTagField(); // MJD
        autoDistanceIn = Math.hypot(aim[0] - driveTrain.getPose().x(), aim[1] - driveTrain.getPose().y()); // MJD
        launcher.setAutoRpmNow(launcher.rpmForDistance(autoDistanceIn)); // MJD
    } // MJD

    /** MJD: turn the distance-based launcher RPM on or off. Off goes back to the normal / pose speed. */
    public void setAutoRpmEnabled(boolean on) { // MJD
        autoRpmEnabled = on; // MJD
        if (!on) { launcher.clearAutoRpm(); } // MJD
    } // MJD

    public void overrideIntakeFull() {
        fullHandled = true;
        stoppedByFull = false;
    }

    // ---------------- IVY COMMANDS (for Pedro auto paths) ----------------

    /**
     * Start the launch sequence and finish once TripleThreat is FIRING (or the shot aborted).
     * It keeps firing until cmdCeaseFireSequence() runs.
     * Auto must call robot.loop() every cycle, since that is what advances the states.
     */
    public Command cmdShootSequence() {
        return sequential(
                instant(() -> tripleThreat.cmdShoot()),
                waitUntil(() -> tripleThreat.isFiring() || tripleThreat.isIdle())
        ).requiring(this);
    }

    /** End the volley: stop the feeder and close the blocker (the launcher keeps spinning). */
    public Command cmdCeaseFireSequence() {
        return instant(() -> tripleThreat.cmdCeaseFire()).requiring(this);
    }
    public Command cmdIntakeatSpeed() { //also feeder
        return sequential(
                instant(() -> intake.cmdIntakeForward()),
               instant(()  -> feeder.cmdFeederForward()),
               waitMs(4000),instant(() -> intake.cmdIntakeStop()),
               instant(()  -> feeder.cmdFeederStop()));
    }

    /** Spin up -> feed -> unblock, fire for ms, then feeder off and blocker closed.
     *  Finishes only after the volley. Launcher and intake are left running. */
    public Command cmdLaunchVolley(double ms) {
        return sequential(
                instant(() -> tripleThreat.cmdShoot()),
                instant(() -> tripleThreat.cmdShoot()), //need a double tap
                waitUntil(() -> tripleThreat.isFiring() || tripleThreat.isIdle()),
                waitMs(ms),                                   // timer starts once FIRING
                instant(() -> tripleThreat.cmdCeaseFire())
        );
    }
    /** Same as cmdLaunchVolley, but wraps it in a custom RPM for this one launch, then back to normal. */
    public Command cmdLaunchVolleyAtRPM(double rpm, double ms) {
        return sequential(
                instant(() -> launcher.cmdsetRpmOverride(rpm)),
                cmdLaunchVolley(ms),
                instant(() -> launcher.cmdclearRpmOverride())
        );
    }

    // spinup launcher
     public Command cmdLaunchSpinup() {
         return sequential(
                 instant(() -> launcher.cmdLauncherForward()));
     }

    //stops intake and launcher
    public Command cmdTripleThreatStop(){
        return sequential(
              // instant(() -> launcher.cmdLauncherStop()),
               instant(() -> feeder.cmdFeederStop()),
               instant(() -> pollenBlocker.cmdBlock())
              // instant(() -> intake.cmdIntakeStop())
        );
    }
    public Command cmdStopIntakeFeeder(){
        return sequential(
                instant(() -> feeder.cmdFeederStop()),
                instant(() -> intake.cmdIntakeStop())
        );


    }
    public Command cmdDown(){
        return sequential(
                instant(() -> flower_ramp.cmdDown()));
    }
    public Command cmdUp(){
            return sequential(
                    instant(() -> flower_ramp.cmdUp()));
    }


    public Command cmdIntakeReverse(){
        return sequential(
                instant(() -> intake.cmdIntakeReverse())
        );
    }

    public Command cmdIntakefoward(){
        return sequential(
                instant(() -> intake.cmdIntakeForward())
        );
    }




}