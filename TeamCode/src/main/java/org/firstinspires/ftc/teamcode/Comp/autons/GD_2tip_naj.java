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

import java.util.AbstractSequentialList;

@Autonomous(name = "GD_2tip_naj", group = "naj")
public class GD_2tip_naj extends OpMode {


    Robot robot = new Robot();
    private TelemetryManager telemetryM;
    private final ElapsedTime spinTimer = new ElapsedTime(); // MJD
    private static final double HIVE_VERIFY_MAX_SEC = 1.5; // MJD: longest we wait to see the hive tip before going on anyway
    //private static final double PICKUP_DWELL_MAX_MS = 1500.0; // MJD: after ARRIVING at the garden, wait at most this long for the intake to fill
    //private static final double PICKUP_ARRIVE_IN = 3.0; // MJD: the garden drive counts as done when the robot is this close (inches) to the pickup pose
    //private static final double PICKUP_TOTAL_MAX_MS = 5000.0; // MJD: safety cap for the whole pickup (drive + wait) so a stuck path can't eat the auto
    private static final double PICKUP_DRIVE_MAX_MS = 4000.0; // MJD: the drive to the garden counts as arrived when the path ends, or after this long
    //private static final double PICKUP_WAIT_MAX_MS = 3000.0; // MJD: old
    private static final double PICKUP_WAIT_MAX_MS = 1500.0; // MJD: shorter wait at the garden
    private static final double SIDE_TAG_WAIT_MAX_SEC = 1.0; // MJD: after turning to the hive at LT, wait at most this long to see a tag
    private static final double FLOWER_CYCLE_MIN_SEC = 10.0; // MJD: only start the flower cycle if more than this is left after the first LT volley
 // MJD: after arriving, wait at most this long for the sensors to stop the intake
    private static final double ALIGN_AUTO_TOL_DEG = 2.0; // MJD: the LT aim is done when the launcher is within this many degrees of the tag
    private static final double ALIGN_AUTO_MAX_MS = 1000.0; // MJD: never spend longer than this turning to the tag
    private static final double SPINUP_WAIT_MAX_SEC = 2.0; // MJD: longest we wait for the launcher before firing anyway
    private static final double AUTO_LENGTH_SEC = 30.0; // MJD: length of the autonomous period
    private static final double PARK_TIME_LEFT_SEC = 3.0; // MJD: with this much time left we stop waiting and go park
    private final ElapsedTime autoTimer = new ElapsedTime(); // MJD: reset in start()

    /**
     * MJD: seconds left in the autonomous period.
     */
    private double timeLeftSec() { // MJD
        return AUTO_LENGTH_SEC - autoTimer.seconds(); // MJD
    } // MJD

    public static final PoseFactory pf = PoseFactory.degrees();

    /*  Replaced these with calls to AutonBase poses

        public static Pose startpose = pf.of(56, 8, 90);
        public static Pose scorePose = pf.of(56, 25, 90);
        public static Pose parkpose = pf.of(10, 90, 90);
    */
    public static Pose CPparkpath = pf.of(24, 39, 0);
    //  public static Pose GDpickup = pf.of(10.6,7.7,180);
    public static Pose GDcp = pf.of(11.71, 50.27, 270);
    public static Pose Backup = pf.of(14, 25.3, 270);
    public static Pose park = pf.of(14.2, 115, 225);
    public static Pose flowerpickup = pf.of(49.7, 129, 90);
    public static Pose toscore = pf.of(32, 83, 270);
    public static Pose flowerBack = pf.of(47, 119, 90);
    public static Pose AfterFlowerp = pf.of(40, 119, 45);
    public static Pose CPpark = pf.of(33, 84, 23);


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
        return Paths.line(ScorePoses.ScorePoseLB(), toscore).linear(ScorePoses.ScorePoseLB(), toscore);
    }

    public Path toscore() {
        return Paths.line(Backup, toscore).linear(Backup, toscore);
    }

    public Path ToLaunch() {
        return Paths.line(toscore, AutonBase.LZscoreCenterPose).linear(toscore, AutonBase.LZscoreCenterPose);
    }

    public Path flowerback() {
        return Paths.line(AutonBase.LZscoreCenterPose, flowerBack).linear(AutonBase.LZscoreCenterPose, flowerBack);
    }

    public Path flower() {  // naj path adjusted to change the speed of this backup you do this by overriding the maxpower in pp constants
        return Paths.line(flowerBack, flowerpickup).linear(flowerBack, flowerpickup).with(Constants.foresightConfig.maxPathSpeed.at(0.5));   // 50% speed on this path only;
    }

    public Path flowerback2() {
        return Paths.line(flowerpickup, flowerBack).linear(flowerpickup, flowerBack);
    }

    public Path Toscore2() {
        return Paths.line(flowerBack, AutonBase.LZscoreCenterPose).linear(flowerBack, AutonBase.LZscoreCenterPose);
    }

    public Path Scoretopark() {
        return Paths.line(AutonBase.LZscoreCenterPose, AfterFlowerp).linear(AutonBase.LZscoreCenterPose, AfterFlowerp);
    }

    public Path Path2Prk() {
        return Paths.curve(AfterFlowerp, CPpark, AutonBase.GDparkPose).linear(AutonBase.LZparkPose, AutonBase.GDparkPose);
    }
 /*   public Path prkPth(){
        return Paths.line(ScorePoses.ScorePoseLT(), AutonBase.GDparkPose).linear(ScorePoses.ScorePoseLT(), AutonBase.GDparkPose);
    }

  */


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
                // robot.driveTrain.cmdAtFollow(Grdnpickup()),
                //robot.driveTrain.cmdAtFollow(GrdnpickupPth()).raceWith(waitMs(AutonBase.PICKUP_MAX_MS)),   // MJD: old. The 2 s timer started with the drive, and the arc to the garden uses most of it, so the robot left before the pollen were in
                //// MJD: drive to the garden, THEN wait there for the intake to fill (or the dwell limit).
                //// The drive ends when the robot is within PICKUP_ARRIVE_IN of the pickup pose. The path itself may never report "finished"
                //// at the corner (the robot is against the wall), which kept it fighting at the corner until the 5 s cap.
                //sequential( // MJD
                //robot.driveTrain.cmdAtFollow(GrdnpickupPth()) // MJD
                //.raceWith(waitUntil(() -> nearPickup())), // MJD
                //instant(() -> spinTimer.reset()), // MJD
                //waitUntil(() -> robot.sensors.isFull() || spinTimer.seconds() * 1000.0 >= PICKUP_DWELL_MAX_MS) // MJD
                //).raceWith(waitMs(PICKUP_TOTAL_MAX_MS)), // MJD
                // MJD: drive to the garden. "Arrived" = the path reached its end (PICKUP_DRIVE_MAX_MS is only a safety cap).
                // Then HOLD the pickup pose so the robot does not back away or fight the wall, and wait up to PICKUP_WAIT_MAX_MS
                // or until the sensors stop the intake (it is full).
                robot.driveTrain.cmdAtFollow(GrdnpickupPth()).raceWith(waitMs(PICKUP_DRIVE_MAX_MS)), // MJD
                //robot.driveTrain.cmdHoldPos(AutonBase.GDpickupPose), // MJD: old, held the fixed pose, which can push into the wall
                lazy(() -> robot.driveTrain.cmdHoldPos(robot.driveTrain.getPose())), // MJD: hold wherever the robot actually stopped
                instant(() -> spinTimer.reset()), // MJD
                waitUntil(() -> !robot.intake.isCommandedOn() || robot.sensors.isFull() || spinTimer.seconds() * 1000.0 >= PICKUP_WAIT_MAX_MS), // MJD
                robot.driveTrain.cmdAtFollow(backupPth()),
                //waitUntil(() -> robot.limelight.isHiveUpright() || spinTimer.seconds() > SPINUP_WAIT_MAX_SEC),
                //conditional(// MJD
                ////() -> robot.limelight.isHiveTipped(),   // MJD: old, a hive that was NOT seen counted as "not tipped" and we launched right away
                //() -> !robot.limelight.isHiveUpright(), // MJD: tipped = the tag is not back in its original spot (moved OR not visible)
                //instant(() -> { }),
                //sequential(
                //waitUntil(() -> robot.limelight.isHiveUpright()), // MJD
                //conditional(
                //() -> robot.limelight.isHiveUpright(),
                //sequential(
                //robot.driveTrain.cmdAtFollow(limecheck()),
                //robot.cmdLaunchVolley(AutonBase.LAUNCH_TIMER),
                //robot.driveTrain.cmdAtFollow(limebackontrack())
                //),
                //instant(() -> { })
                //),
                //instant(() -> { })
                //)
                //),
                //instant(() -> spinTimer.reset()), // MJD: verify the hive tipped (or give up after HIVE_VERIFY_MAX_SEC)
                ////   waitUntil(() -> robot.limelight.isHiveTipped() || spinTimer.seconds() > HIVE_VERIFY_MAX_SEC), // MJD
                //robot.driveTrain.cmdAtFollow(toscore()),
                // MJD: hive check. The old block above had these problems: spinTimer was not reset, so the 4 s wait was already over and the
                // check ended instantly; it had an unlimited waitUntil that could hang the auto; and after launching at LB it still ran toscore(),
                // which starts from Backup, so the robot would drive back toward Backup.
                // Now: wait up to HIVE_VERIFY_MAX_SEC to see the hive tag where it was at the first launch.
                //   upright (the hive did not tip) -> go to LB, launch what we picked up, then drive on to toscore
                //   tipped / tag not seen          -> skip the launch and drive straight to toscore
                //instant(() -> spinTimer.reset()), // MJD
                //waitUntil(() -> robot.limelight.isHiveUpright() || spinTimer.seconds() > HIVE_VERIFY_MAX_SEC), // MJD
                //conditional( // MJD
                //() -> robot.limelight.isHiveUpright(), // MJD
                //sequential( // MJD
                //robot.driveTrain.cmdAtFollow(limecheck()), // MJD: Backup -> LB
                //robot.cmdLaunchVolley(AutonBase.LAUNCH_TIMER), // MJD
                //robot.driveTrain.cmdAtFollow(limebackontrack()) // MJD: LB -> toscore (already there after this)
                //), // MJD
                //robot.driveTrain.cmdAtFollow(toscore()) // MJD: Backup -> toscore
                //), // MJD
                // MJD: version 3. The camera is on the launcher side, so the hive is only in view from the LB score pose
                // (the launcher faces it there), not from the backup pose. Drive to LB first, check the hive there,
                // launch if it is still upright, then go on to toscore from LB either way.
                robot.driveTrain.cmdAtFollow(limecheck()), // MJD: Backup -> LB
                instant(() -> spinTimer.reset()), // MJD
                waitUntil(() -> robot.limelight.isSideTagSeen() || spinTimer.seconds() > HIVE_VERIFY_MAX_SEC),  //NAJ Tag Exp // MJD: wait up to 2 s to see the hive tag where it was
                conditional( // MJD
                        () -> robot.limelight.isSideTagSeen(),  //NAJ Tag Exp // MJD: upright = the hive did not tip
                        robot.cmdLaunchVolley(AutonBase.LAUNCH_TIMER), // MJD: launch what we picked up, from LB
                        instant(() -> {}) // MJD: tipped or tag not seen, skip the launch
                ), // MJD
                robot.driveTrain.cmdAtFollow(limebackontrack()), // MJD: LB -> toscore, same for both outcomes
                robot.driveTrain.cmdAtFollow(ToLaunch()), //naj Want to put in a check if the hive is upright or not?
                //naj waiting until either the hive is upright or the time is up This is on the 'top' side
                //waitUntil(() -> robot.limelight.isSideTagSeen() || timeLeftSec() <= PARK_TIME_LEFT_SEC), //NAJ Tag Exp // MJD: old, waited for a tag BEFORE turning to the hive, so it could wait until 3 s were left
                cmdAimAtTag(), // MJD: turn the launcher onto the hive FIRST so the camera can see it
                instant(() -> spinTimer.reset()), // MJD
                waitUntil(() -> robot.limelight.isSideTagSeen() || timeLeftSec() <= PARK_TIME_LEFT_SEC || spinTimer.seconds() > SIDE_TAG_WAIT_MAX_SEC), // MJD
                conditional(  //NAJ Tag Exp
                        () -> robot.limelight.isSideTagSeen() && timeLeftSec() > PARK_TIME_LEFT_SEC, //NAJ Tag Exp // MJD
                        sequential( //NAJ Tag Exp  Standard launch sequence
                                robot.cmdLaunchVolley(AutonBase.LAUNCH_TIMER), // MJD
                                conditional( // MJD: only start the flower cycle if there is time to finish it and park
                                        () -> timeLeftSec() > FLOWER_CYCLE_MIN_SEC, // MJD
                                        sequential( // MJD
                                robot.cmdDown(),
                                robot.driveTrain.cmdAtFollow(flowerback()),
                                instant(() -> robot.intake.cmdIntakeForward()), // MJD: intake is already at speed when we get to the flower
                                robot.driveTrain.cmdAtFollow(flower()),
                                //robot.cmdIntakeatSpeed(),   // MJD: old, intake forward + a 4000 ms wait + stop. That wait ran before the Ramp_TIMER wait below, so the robot sat ~5.25 s at the flower
                                waitMs(AutonBase.Ramp_TIMER), // MJD: the intake runs during this wait, ~1.25 s at the flower instead of ~5.25 s
                                instant(() -> robot.intake.cmdIntakeStop()), // MJD: stop the intake, as cmdIntakeatSpeed used to
                                robot.driveTrain.cmdAtFollow(flowerback2()),
                                robot.cmdUp(),
                                robot.driveTrain.cmdAtFollow(Toscore2()),
                                cmdAimAtTag(), // MJD: turn the launcher onto the hive tag at LT
                                robot.cmdLaunchVolley(AutonBase.LAUNCH_TIMER)), // MJD: end of the flower cycle
                                        instant(() -> { }) // MJD: not enough time, skip the flower cycle
                                )), // MJD: ends the inner conditional and the launch sequence
                        instant(() -> {
                        })),
                // robot.driveTrain.cmdAtFollow(prkPth()),
                robot.driveTrain.cmdAtFollow(Path2Prk()),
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


