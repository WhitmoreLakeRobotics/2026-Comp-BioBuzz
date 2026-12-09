package org.firstinspires.ftc.teamcode.Comp.autons;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant; // MJD
import static com.pedropathing.ivy.commands.Commands.lazy; // MJD
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil; // MJD
import static com.pedropathing.ivy.groups.Groups.parallel;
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
import com.qualcomm.robotcore.util.ElapsedTime; // MJD

import org.firstinspires.ftc.teamcode.Comp.Hardware.Robot;

@Autonomous(name = "LZ_1tip_combo", group = "")
public class LZ_1tip_combo extends OpMode {

    Robot robot = new Robot();
    private TelemetryManager telemetryM;
    public static final PoseFactory pf = PoseFactory.degrees();
    private final ElapsedTime spinTimer = new ElapsedTime(); // MJD
    private static final double HIVE_VERIFY_MAX_SEC = 1.5;
    private static final double SPINUP_WAIT_MAX_SEC = 2.0; // MJD: longest we wait for the launcher before the first volley
    private static final double AUTO_LENGTH_SEC = 30.0; // MJD: length of the autonomous period
    private static final double TIP_WAIT_MAX_SEC = 15.0; // MJD: wait at most this long (from the start) for the partner to tip the hive, then score and park anyway
    //private static final double TIP_WAIT_CUTOFF_SEC = 8.0; // MJD: stop waiting for the partner to tip the hive with this much time left, then score and park
    private static final double FLOWER_CYCLE_MIN_SEC = 12.0; // MJD: only do the flower cycle if more than this is left after the first volley
    private final ElapsedTime autoTimer = new ElapsedTime(); // MJD: reset in start()

    private double timeLeftSec() { // MJD
        return AUTO_LENGTH_SEC - autoTimer.seconds(); // MJD
    } // MJD

    private static final double ALIGN_AUTO_TOL_DEG = 2.0; // MJD: the LT aim is done when the launcher is within this many degrees of the tag
    private static final double ALIGN_AUTO_MAX_MS = 1000.0; // MJD: never spend longer than this turning to the tag

    private static final Pose CP_Avoid_FlowerPose = pf.of(56, 112, 90);  //naj control point to get around flower
    public static final Pose flwrpickup = pf.of(46, 129, 90);

//<<<<<<< Updated upstream
/* naj changing to autonbase poses
=======

>>>>>>> Stashed changes
    public Path Score1(){
        return Paths.line(AutonBase.LZstartPose,AutonBase.LZscoreCenterPose).linear(AutonBase.LZstartPose,AutonBase.LZscoreCenterPose);
    }

   public Path Flower2pickup(){
       return Paths.line(AutonBase.LZscoreCenterPose,flowerBack).linear(AutonBase.LZscoreCenterPose,flowerBack);
   }

   public Path flwrpickup1(){
        return Paths.line(flowerBack,flwrpickup).constant(flowerBack);
   }

   public Path backup(){
        return Paths.line(flwrpickup,flowerBack).constant(flowerBack);
   }

   public Path Score2(){
        return Paths.line(flowerBack,ScorePoses.ScorePoseLT()).linear(flowerBack,ScorePoses.ScorePoseLT());
   }
 end naj old poses
  */

    public Path Score1() {
        return Paths.line(AutonBase.LZstartPose, AutonBase.LZscoreCenterPose).linear(AutonBase.LZstartPose, AutonBase.LZscoreCenterPose);
    }
    public Path shake1() {
        return Paths.line(AutonBase.LZscoreCenterPose,AutonBase.LZstartPose).linear(AutonBase.LZscoreCenterPose,AutonBase.LZstartPose);
    }

    public Path Flower2pickup() {
        return Paths.curve(AutonBase.LZscoreCenterPose, CP_Avoid_FlowerPose, AutonBase.TopFrontFlowerPose).linear(AutonBase.LZscoreCenterPose, AutonBase.TopFrontFlowerPose);
    }

    public Path flwrpickup1() {
        return Paths.line(AutonBase.TopFrontFlowerPose, AutonBase.TopflowerpickupPose).constant(AutonBase.TopflowerpickupPose);
    }

    public Path backup() {
        return Paths.line(AutonBase.TopflowerpickupPose, AutonBase.TopFrontFlowerPose).constant(AutonBase.TopFrontFlowerPose);
    }

    public Path Score2() {
        return Paths.line(AutonBase.TopflowerBackPose, AutonBase.LZscoreCenterPose).linear(AutonBase.TopflowerBackPose, AutonBase.LZscoreCenterPose);
    }

    public Path parkFromScore() { // MJD: park straight from the first score pose when there is no time for the flower cycle
        return Paths.line(AutonBase.LZscoreCenterPose, AutonBase.LZparkPose).linear(AutonBase.LZscoreCenterPose, AutonBase.LZparkPose); // MJD
    } // MJD

    public Path park() {
        return Paths.curve(AutonBase.LZscoreCenterPose, CP_Avoid_FlowerPose, AutonBase.LZparkPose).linear(AutonBase.LZscoreCenterPose, AutonBase.LZparkPose);
    }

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

    // MJD: old version, kept for reference
    //protected Command cmdRunComb(){
    //    return sequential(
    //            waitUntil(() -> robot.limelight.isHiveTipped()),
    //            robot.driveTrain.cmdAtFollow(Score1()),
    //            robot.cmdLaunchVolley(AutonBase.LAUNCH_TIMER),
    //            robot.cmdCeaseFireSequence(),
    //            robot.driveTrain.cmdAtFollow(Flower2pickup()),
    //            robot.driveTrain.cmdAtFollow(flwrpickup1()),
    //            robot.driveTrain.cmdAtFollow(backup()),
    //            robot.driveTrain.cmdAtFollow(Score2()),
    //            waitUntil(()-> robot.limelight.isSideTagSeen() || spinTimer.seconds() > HIVE_VERIFY_MAX_SEC),
    //            conditional(
    //                    () -> robot.limelight.isSideTagSeen(),
    //                    robot.cmdLaunchVolley(AutonBase.LAUNCH_TIMER),
    //                    instant(()-> {

    //                    })
    //            ),
    //            robot.cmdCeaseFireSequence(),
    //            robot.driveTrain.cmdAtFollow(park())
    //    );

    //}

    protected Command cmdRunComb() {
        return sequential( // MJD
                // MJD: wait for our alliance partner to tip the hive (the baseline is armed in start()). Gives up with TIP_WAIT_CUTOFF_SEC left so we can still score and park.
                //waitUntil(() -> robot.limelight.isHiveTipped() || timeLeftSec() <= TIP_WAIT_CUTOFF_SEC), // MJD: old, gave up with 8 s left
                waitUntil(() -> robot.limelight.isSideTagSeen() || autoTimer.seconds() >= TIP_WAIT_MAX_SEC), // MJD: gives up after 15 s  naj changed to use isSideTagSeen vs isHiveTipped
                robot.driveTrain.cmdAtFollow(Score1()),
                robot.driveTrain.cmdAtFollow(shake1()),
                robot.driveTrain.cmdAtFollow(Score1()),
                instant(() -> spinTimer.reset()), // MJD
                waitUntil(() -> robot.launcher.isLauncherAtSpeed() || spinTimer.seconds() > SPINUP_WAIT_MAX_SEC), // MJD: the score path is short, let the launcher get up to speed
               // robot.cmdLaunchVolley(AutonBase.LAUNCH_TIMER_Ext), //naj first launch

                robot.cmdLaunchVolleyAtRPM(AutonBase.ONE_SHOT_RPM, AutonBase.LAUNCH_TIMER), // MJD: end of the flower cycle

        robot.cmdCeaseFireSequence(),
                conditional( // MJD: only do the flower cycle if there is time to finish it and park
                        () -> timeLeftSec() > FLOWER_CYCLE_MIN_SEC, // MJD
                        sequential( // MJD
                               parallel( //run both at the same time
                                        robot.driveTrain.cmdAtFollow(Flower2pickup()),
                                       robot.cmdDown() // MJD: ramp down for the flower
                               ),
                                robot.driveTrain.cmdAtFollow(flwrpickup1()),
                                waitMs(AutonBase.Ramp_TIMER), // MJD: the intake runs while we sit at the flower
                                instant(() -> robot.intake.cmdIntakeStop()), // MJD
                                robot.driveTrain.cmdAtFollow(backup()),
                                robot.cmdUp(), // MJD: ramp back up
                                robot.driveTrain.cmdAtFollow(Score2()),
                                //cmdAimAtTag(), // MJD: turn to the hive FIRST so the camera can see it
                                instant(() -> spinTimer.reset()), // MJD: was never reset, so the wait below ended at once
                                waitUntil(() -> robot.limelight.isSideTagSeen() || spinTimer.seconds() > HIVE_VERIFY_MAX_SEC),
                                conditional(
                                        () -> robot.limelight.isSideTagSeen(),
                                        robot.cmdLaunchVolley(AutonBase.LAUNCH_TIMER),
                                        instant(() -> {
                                        })
                                ),
                                robot.cmdCeaseFireSequence()
                        ),
                        // robot.driveTrain.cmdAtFollow(parkFromScore()) // MJD: no time for the flower, park from here - naj the paths are now the same
                        robot.driveTrain.cmdAtFollow(park())

                ),
                robot.driveTrain.cmdAtFollow(park()), // MJD: park from the score pose
                robot.cmdTripleThreatStop(), // MJD
                robot.cmdStopIntakeFeeder() // MJD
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
        robot.driveTrain.cmdOpmodestartPose(AutonBase.LZstartPose);

    }

    @Override
    public void init_loop() {
        robot.init_loop();

    }


    @Override
    public void start() {
        robot.start();
        robot.setAutoRpmEnabled(AutonBase.AUTON_AUTO_RPM); // MJD: distance-based launcher RPM
        autoTimer.reset(); // MJD
        robot.limelight.armHiveBaseline(); // MJD: remember the hive now, so a tip by our partner can be seen
        robot.launcher.cmdLauncherForward();
       // robot.intake.cmdIntakeForward();
        auto = cmdRunComb();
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
