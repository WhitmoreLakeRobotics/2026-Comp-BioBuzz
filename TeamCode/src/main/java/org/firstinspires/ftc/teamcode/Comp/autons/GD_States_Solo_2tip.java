package org.firstinspires.ftc.teamcode.Comp.autons;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant; // MJD
import static com.pedropathing.ivy.commands.Commands.lazy; // MJD
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil; // MJD
import static com.pedropathing.ivy.groups.Groups.sequential;


import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime; // MJD

import org.firstinspires.ftc.teamcode.Comp.Hardware.Robot;
import org.firstinspires.ftc.teamcode.Comp.Hardware.ScorePoses;
import org.firstinspires.ftc.teamcode.Comp.pedro.Constants;

@Autonomous(name = "GD_States_Solo_2tip", group = "")
public class GD_States_Solo_2tip extends OpMode {


    Robot robot = new Robot();
    private TelemetryManager telemetryM;
    private final ElapsedTime spinTimer = new ElapsedTime(); // MJD
    private static final double HIVE_VERIFY_MAX_SEC = 0.5; // naj changed 1.5 > 0.5 MJD: longest we wait to see the hive tip before going on anyway
    //private static final double PICKUP_DWELL_MAX_MS = 1500.0; // MJD: after ARRIVING at the garden, wait at most this long for the intake to fill
    //private static final double PICKUP_ARRIVE_IN = 3.0; // MJD: the garden drive counts as done when the robot is this close (inches) to the pickup pose
    //private static final double PICKUP_TOTAL_MAX_MS = 5000.0; // MJD: safety cap for the whole pickup (drive + wait) so a stuck path can't eat the auto
    private static final double PICKUP_DRIVE_MAX_MS = 3000.0; // MJD: the drive to the garden counts as arrived when the path ends, or after this long
    //private static final double PICKUP_WAIT_MAX_MS = 3000.0; // MJD: old
    private static final double PICKUP_WAIT_MAX_MS = 1500.0; // MJD: shorter wait at the garden
    private static final double SIDE_TAG_WAIT_MAX_SEC = 1.0; // MJD: after turning to the hive at LT, wait at most this long to see a tag
    private static final double FLOWER_CYCLE_MIN_SEC = 6.0; // MJD: only start the flower cycle if more than this is left after the first LT volley
    // MJD: after arriving, wait at most this long for the sensors to stop the intake
    private static final double ALIGN_AUTO_TOL_DEG = 2.0; // MJD: the LT aim is done when the launcher is within this many degrees of the tag
    private static final double ALIGN_AUTO_MAX_MS = 1000.0; // MJD: never spend longer than this turning to the tag
    private static final double SPINUP_WAIT_MAX_SEC = 2.0; // MJD: longest we wait for the launcher before firing anyway
    private static final double AUTO_LENGTH_SEC = 30.0; // MJD: length of the autonomous period
    private static final double PARK_TIME_LEFT_SEC = 3.0; // MJD: with this much time left we stop waiting and go park
    private final ElapsedTime autoTimer = new ElapsedTime(); // MJD: reset in start()
    // ---------------- TUNABLE CONSTANTS ----------------
    //public static double ONE_SHOT_RPM = 1500;   // lower launch speed for a single launch (tune in Panels)
    /**
     * MJD: seconds left in the autonomous period.
     */
    private double timeLeftSec() { // MJD
        return AUTO_LENGTH_SEC - autoTimer.seconds(); // MJD
    } // MJD

    public static final PoseFactory pf = PoseFactory.degrees();

    public static Pose CPparkpath = pf.of(24, 39, 0);
    public static Pose GDcp = pf.of(11.71, 50.27, 270);
    public static Pose Backup = pf.of(14, 25.3, 270);
    public static Pose park = pf.of(14.2, 115, 225);
    public static Pose flowerpickup = pf.of(49.7, 130, 90); //naj y: 129 -> 130 as it didn't go deep enough
    public static Pose ToTopSidePose = pf.of(32, 90, 270); //naj renamed and adjusted y 83 to 90 as it was clipping the corner of the hive structure
    public static Pose flowerBack = pf.of(50, 115, 90);
    public static Pose AfterFlowerp = pf.of(40, 119, 45);
    public static Pose CPpark = pf.of(33, 84, 23);
    public static Pose ScoreLZFlowerPose = pf.of(52, 124, 100);
    public static Pose GD_flower_prePickup = pf.of(24, 51, 180);
    public static Pose GD_flower_pickup = pf.of(14, 51, 180);  //x was 15
    public static Pose GDFlowerPosepickup= pf.of(15, 35, 160);
    public static Pose CPTop2Bottom = pf.of(26, 100, 0);


    public Path pth1Score() {
        return Paths.line(AutonBase.GDstartPose, AutonBase.GDscoreCenterPose).constant(AutonBase.GDscoreCenterPose);
    }

    /*  public Path pthPark() {
          return Paths.curve(AutonBase.GDscorePose, CPparkpath, AutonBase.GDparkPose).constant(AutonBase.GDparkPose);
      }

     */
    public Path GrdnpickupPth() {
        return Paths.curve(AutonBase.GDscoreCenterPose, GDcp, AutonBase.GDpickupPose).linear(AutonBase.GDscoreCenterPose, AutonBase.GDpickupPose);
    }

    public Path backupPth() {
        return Paths.line(AutonBase.GDpickupPose, Backup).linear(AutonBase.GDpickupPose, Backup);
    }

    public Path limecheck() {
        return Paths.line(Backup, ScorePoses.ScorePoseLB()).linear(Backup, ScorePoses.ScorePoseLB());
    }

    public Path limebackontrack() {
        return Paths.line(ScorePoses.ScorePoseLB(), ToTopSidePose).constant(ToTopSidePose);
    }

    public Path toscore() {
        return Paths.line(Backup, ToTopSidePose).linear(Backup, ToTopSidePose);
    }

    public Path ToLaunch() {
        return Paths.line(ToTopSidePose, AutonBase.LZscoreCenterPose).linear(ToTopSidePose, AutonBase.LZscoreCenterPose);
    }
    public Path TopsideToscoreFromFlower(){
        return Paths.line(ToTopSidePose, ScoreLZFlowerPose).linear(ToTopSidePose, ScoreLZFlowerPose);

}
    public Path flowerback() {
        return Paths.line(AutonBase.LZscoreCenterPose, flowerBack).linear(AutonBase.LZscoreCenterPose, flowerBack);
    }

    public Path flower() {  // naj path adjusted to change the speed of this backup you do this by overriding the maxpower in pp constants
        return Paths.line(ScoreLZFlowerPose, flowerpickup).linear(ScoreLZFlowerPose, flowerpickup).with(Constants.foresightConfig.maxPathSpeed.at(0.5));   // 50% speed on this path only;
    }

    public Path flowerback2() {
        return Paths.line(flowerpickup, ScoreLZFlowerPose).linear(flowerpickup, ScoreLZFlowerPose);
    }

    public Path Toscore2() {
        // naj changed to launch from flower return Paths.line(flowerBack, AutonBase.LZscoreCenterPose).linear(flowerBack, AutonBase.LZscoreCenterPose);
        return Paths.line(flowerBack, ScoreLZFlowerPose).linear(flowerBack, ScoreLZFlowerPose);
    }

    public Path Scoretopark() {
        return Paths.line(AutonBase.LZscoreCenterPose, AfterFlowerp).linear(AutonBase.LZscoreCenterPose, AfterFlowerp);
    }

    public Path Path2Prk() {
      //  return Paths.curve(AfterFlowerp, CPpark, AutonBase.GDparkPose).linear(AutonBase.LZparkPose, AutonBase.GDparkPose); //naj
        return Paths.curve(ScoreLZFlowerPose, CPpark, AutonBase.GDparkPose).linear(AutonBase.LZparkPose, AutonBase.GDparkPose); //naj we should be going from score to front of flower to park
    }
    public Path pthflowerpickup2(){
        return Paths.curve(ScoreLZFlowerPose, CPTop2Bottom, GD_flower_prePickup).linear(ScoreLZFlowerPose,GD_flower_prePickup);
    }
    public Path pthflowerpickup(){
        return Paths.line(GD_flower_prePickup,GD_flower_pickup).linear(GD_flower_prePickup,GD_flower_pickup);
    }
    public Path pthflowerback(){
        return Paths.line(GD_flower_pickup,GD_flower_prePickup).linear(GD_flower_pickup,GD_flower_prePickup);
    }
    public Path pthpark3(){
        return Paths.line(GD_flower_prePickup, AutonBase.GDparkPose).linear(GD_flower_prePickup, AutonBase.GDparkPose);
    }
 /*   public Path prkPth(){
        return Paths.line(ScorePoses.ScorePoseLT(), AutonBase.GDparkPose).linear(ScorePoses.ScorePoseLT(), AutonBase.GDparkPose);
    }

     */
// naj this is for dynamic paths
    public Command cmdTempDrive(Pose from, Pose to) {
        if (from == null) {
            return lazy(() -> robot.driveTrain.cmdAtFollow(
                    Paths.line(robot.driveTrain.getPose(), to).linear(robot.driveTrain.getPose(), to)));
        }
        return robot.driveTrain.cmdAtFollow(Paths.line(from, to).linear(from, to));
    }

    // MJD: turn in place at the LT score pose so the launcher points at the closest hive tag, then fire.
    // Uses the last tag position the Limelight saw. If no tag has been seen yet it does nothing. Ends as soon as the
    // aim is within ALIGN_AUTO_TOL_DEG (so it costs nothing when the path heading is already right) or after ALIGN_AUTO_MAX_MS.
    //private boolean nearPickup() { // MJD: is the robot at the garden pickup pose
    //Pose p = robot.driveTrain.getPose(); // MJD
    //return Math.hypot(p.x() - AutonBase.GDpickupPose.x(), p.y() - AutonBase.GDpickupPose.y()) <= PICKUP_ARRIVE_IN; // MJD
    //} // MJD

    protected Command cmdAimAtTag() { // MJD
        return lazy(() -> { // MJD
            if (!robot.limelight.hasClosestTag()) { // MJD
                return instant(() -> {
                }); // MJD: no tag seen, keep the path heading
            } // MJD
            final double[] tag = robot.limelight.getClosestTagField(); // MJD
            Pose cur = robot.driveTrain.getPose(); // MJD
            Pose aimed = new Pose(cur.x(), cur.y(), robot.autoAlign.desiredHeading(cur, tag)); // MJD: same spot, new heading
            //return robot.driveTrain.cmdHoldPos(aimed).raceWith(waitUntil(...)).raceWith(waitMs(...));   // MJD: old. hold() finishes instantly, so the race ended at once and the volley started before the robot had turned
            return sequential( // MJD: start the hold, THEN wait for the turn
                    robot.driveTrain.cmdHoldPos(aimed), // MJD
                    waitUntil(() -> Math.abs(robot.autoAlign.headingErrorDeg(robot.driveTrain.getPose(), tag)) <= ALIGN_AUTO_TOL_DEG) // MJD
            ).raceWith(waitMs(ALIGN_AUTO_MAX_MS)); // MJD
        }); // MJD
    } // MJD

    protected Command cmdScorePark() {
        // MJD: the score path is only ~2 in long, so the volley used to start right after PLAY, before the
        // launcher was up to speed. TripleThreat then timed out (1.5 s), aborted, and nothing fired.
        // Now we wait here (up to SPINUP_WAIT_MAX_SEC) for the launcher to reach speed first.
        //return sequential(
        //        robot.driveTrain.cmdAtFollow(pth1Score()),
        //        robot.cmdLaunchVolley(4000),  // tune ms to finish all 4 pollen
        //        robot.driveTrain.cmdAtFollow(pthPark())
        //);
        return sequential( // MJD
                robot.driveTrain.cmdAtFollow(pth1Score()), // MJD
                instant(() -> spinTimer.reset()), // MJD
                waitUntil(() -> robot.launcher.isLauncherAtSpeed() || spinTimer.seconds() > SPINUP_WAIT_MAX_SEC), // MJD
                instant(() -> robot.limelight.armHiveBaseline()), // MJD: remember where the hive is at the first launch
                robot.cmdLaunchVolley(AutonBase.LAUNCH_TIMER),  // tune ms to finish all 4 pollen
                robot.cmdCeaseFireSequence(),
                // MJD: drive to the garden. "Arrived" = the path reached its end (PICKUP_DRIVE_MAX_MS is only a safety cap).
                // Then HOLD the pickup pose so the robot does not back away or fight the wall, and wait up to PICKUP_WAIT_MAX_MS
                // or until the sensors stop the intake (it is full).
                robot.driveTrain.cmdAtFollow(GrdnpickupPth()).raceWith(waitMs(PICKUP_DRIVE_MAX_MS)), // MJD
                lazy(() -> robot.driveTrain.cmdHoldPos(robot.driveTrain.getPose())), // MJD: hold wherever the robot actually stopped
                instant(() -> spinTimer.reset()), // MJD
                //   waitUntil(() -> !robot.intake.isCommandedOn() || robot.sensors.isFull() || spinTimer.seconds() * 1000.0 >= PICKUP_WAIT_MAX_MS), // MJD
                robot.driveTrain.cmdAtFollow(backupPth()),


                // MJD: version 3. The camera is on the launcher side, so the hive is only in view from the LB score pose
                // (the launcher faces it there), not from the backup pose. Drive to LB first, check the hive there,
                // launch if it is still upright launch the GD pollen, then go on to ToTopSidePose and launch from LB either way.
                robot.driveTrain.cmdAtFollow(limecheck()), // MJD: Backup -> LB
                instant(() -> spinTimer.reset()), // MJD
                waitUntil(() -> robot.limelight.isSideTagSeen() || spinTimer.seconds() > HIVE_VERIFY_MAX_SEC),  //NAJ Tag Exp // MJD: wait up to 2 s to see the hive tag where it was
                conditional( // MJD
                        () -> robot.limelight.isSideTagSeen(),  //NAJ Tag Exp // MJD: upright = the hive did not tip
                        robot.cmdLaunchVolley(AutonBase.LAUNCH_TIMER_Ext), // MJD: launch what we picked up, from LB
                        instant(() -> {
                        }) // MJD: tipped or tag not seen, skip the launch
                ), // MJD
                conditional( // naj if intake empty make detour PU Gd Flower
                        () -> !robot.sensors.isFull() && timeLeftSec() > PARK_TIME_LEFT_SEC,
                        sequential(
                                robot.cmdDown(),
                                cmdTempDrive(ScorePoses.ScorePoseLB(), AutonBase.GDflowerbackPose),
                                instant(() -> robot.intake.cmdIntakeForward()),
                                //robot.cmdIntakeatSpeed(),   // MJD: old, intake forward + a 4000 ms wait + stop. That wait ran before the Ramp_TIMER wait below, so the robot sat ~5.25 s at the flower
                                cmdTempDrive(AutonBase.GDflowerbackPose, AutonBase.GDflowerpickPose),
                                waitMs(AutonBase.Ramp_TIMER), // MJD: the intake runs during this wait, ~1.25 s at the flower instead of ~5.25 s
                                instant(() -> robot.intake.cmdIntakeStop()), // MJD: stop the intake, as cmdIntakeatSpeed used to
                                cmdTempDrive(AutonBase.GDflowerpickPose, AutonBase.GDflowerbackPose),
                                robot.cmdUp(),
                                cmdTempDrive(AutonBase.GDflowerbackPose, ToTopSidePose)),
                        robot.driveTrain.cmdAtFollow(limebackontrack())
                ), //naj end detour for flower pickup
                // MJD: LB -> ToTopSidePose, same for both outcomes{

               // go from the topside pose to front of topside flower and launch from there then PU and launch this flower's pollen
                robot.cmdDown(),
                robot.driveTrain.cmdAtFollow(TopsideToscoreFromFlower()), // go to the front of flower pose in front of top hive
                //naj waiting until either the hive is upright or the time is up This is on the 'top' side
                 instant(() -> spinTimer.reset()), // MJD
                waitUntil(() -> robot.limelight.isSideTagSeen() || timeLeftSec() <= PARK_TIME_LEFT_SEC), //|| spinTimer.seconds() > SIDE_TAG_WAIT_MAX_SEC), // MJD
                cmdAimAtTag(),
                conditional(  //NAJ Tag Exp launching gd pu to top hive then process flower
                        () -> robot.limelight.isSideTagSeen() && timeLeftSec() >= PARK_TIME_LEFT_SEC, //NAJ Tag Exp // MJD
                        sequential( //NAJ Tag Exp  Standard launch sequence
                                robot.cmdLaunchVolley(AutonBase.LAUNCH_TIMER), // MJD
                                conditional( // MJD: only start the flower cycle if there is time to finish it and park
                                        () -> timeLeftSec() > FLOWER_CYCLE_MIN_SEC, // MJD
                                        sequential( // MJD
                                                //  robot.driveTrain.cmdAtFollow(flowerback()),
                                                robot.cmdDown(),
                                                instant(() -> robot.intake.cmdIntakeForward()), // MJD: intake is already at speed when we get to the flower
                                                robot.driveTrain.cmdAtFollow(flower()),
                                                //robot.cmdIntakeatSpeed(),   // MJD: old, intake forward + a 4000 ms wait + stop. That wait ran before the Ramp_TIMER wait below, so the robot sat ~5.25 s at the flower
                                                waitMs(AutonBase.Ramp_TIMER), // MJD: the intake runs during this wait, ~1.25 s at the flower instead of ~5.25 s
                                                instant(() -> robot.intake.cmdIntakeStop()), // MJD: stop the intake, as cmdIntakeatSpeed used to
                                                robot.driveTrain.cmdAtFollow(flowerback2()),
                                                robot.cmdUp(),
                                               // robot.driveTrain.cmdAtFollow(Toscore2()),
                                                conditional( // naj
                                                        () -> robot.limelight.isSideTagSeen(), // naj check if hive tipped
                                                        sequential( // naj
                                                              //  cmdAimAtTag(), // MJD: turn the launcher onto the hive tag at LT
                                                                        robot.cmdLaunchVolley(AutonBase.LAUNCH_TIMER)), //naj
                                                               // robot.cmdLaunchVolleyAtRPM(AutonBase.ONE_SHOT_RPM, AutonBase.LAUNCH_TIMER)), // MJD: end of the flower cycle
                                                        instant(() -> {

                                                        })
                                                )), //naj ends conditional after flower pu
                                        instant(() -> {
                                        }) // MJD: not enough time, skip the flower cycle
                                )), // MJD: ends the inner conditional and the launch sequence
                        instant(() -> {})),
                // end topside flower launch sequence
                // if we have enough time pickup the flower near the garden
                conditional(  () -> !robot.sensors.isFull() && timeLeftSec() > FLOWER_CYCLE_MIN_SEC,
                      sequential(
                              robot.driveTrain.cmdAtFollow(pthflowerpickup2()),
                             // cmdTempDrive(null, AutonBase.GDflowerbackPose),
                              robot.cmdDown(),
                              instant(() -> robot.intake.cmdIntakeForward()),
                              robot.driveTrain.cmdAtFollow(pthflowerpickup()),
                              waitMs(AutonBase.Ramp_TIMER),
                              robot.driveTrain.cmdAtFollow(pthflowerback()),
                              robot.cmdUp(),
                              robot.driveTrain.cmdAtFollow(pthpark3())),

                robot.driveTrain.cmdAtFollow(Path2Prk())),
                robot.cmdTripleThreatStop(),
                // robot.driveTrain.cmdHoldPos(park),
                robot.cmdStopIntakeFeeder()
        );

    }

    private Command auto;


    @Override
    public void init() {
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
        robot.hardwareMap = hardwareMap;
        robot.telemetry = telemetry;
        robot.init();
        Scheduler.reset();
        robot.driveTrain.cmdOpmodestartPose(AutonBase.GDstartPose);

    }


    @Override
    public void init_loop() {
        robot.init_loop();

    }


    @Override
    public void start() {
        autoTimer.reset(); //naj
        robot.start();
        robot.setAutoRpmEnabled(AutonBase.AUTON_AUTO_RPM); // MJD: distance-based launcher RPM
        robot.launcher.cmdLauncherForward();
        robot.intake.cmdIntakeForward();
        auto = cmdScorePark();
        schedule(auto);


    }

    @Override
    public void loop() {
        robot.loop();
        Scheduler.execute();
        telemetryM.addData("pose", robot.driveTrain.getPose());
        telemetryM.addData("auto running", auto.isScheduled());
        telemetryM.addData("hive state", robot.limelight.getHiveState()); // MJD
        telemetryM.addData("auto time left", timeLeftSec()); // naj
        telemetryM.update();   // sends to Panels only

        // Driver Station: only the few things the drive team needs
        telemetry.addData("auto running", auto.isScheduled());
        telemetry.update();
    }


    @Override
    public void stop() {
        robot.stop();


    }


}


