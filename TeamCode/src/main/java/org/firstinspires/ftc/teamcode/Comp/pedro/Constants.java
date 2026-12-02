package org.firstinspires.ftc.teamcode.Comp.pedro;

import com.pedropathing.algorithm.Foresight;             // ADDED
import com.pedropathing.algorithm.ForesightConfig;       // ADDED
import com.pedropathing.controllers.Controller;          // ADDED
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;                     // ADDED
import com.pedropathing.math.Vector2D;                   // ADDED
import com.pedropathing.revhub.drivetrains.Mecanum;      // ADDED
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer; // ADDED
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

    // ---------------------------------------------------------------
    // DRIVETRAIN: which motors are which, and which way they spin.
    // The names ("LDM1", etc.) MUST match the names in the robot
    // configuration on your Driver Hub EXACTLY (capital letters count).
    // ---------------------------------------------------------------
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("LDM1");
        c.frontRightName.set("RDM1");
        c.backLeftName.set("LDM2");
        c.backRightName.set("RDM2");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    // ---------------------------------------------------------------
    // LOCALIZER: the Pinpoint odometry computer that tracks where the
    // robot is on the field. "pinpoint" must match the Driver Hub config.
    //
    // CHECK THESE OFFSETS: 0.19" and 0.50" means both pods are almost
    // exactly in the center of the robot. If that's not true, re-run the
    // Pinpoint AutoTuner. Wrong offsets make field-centric drive feel wrong.
    // ---------------------------------------------------------------

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-1.3966823187400037);
        c.yPodOffset.set(0.11193760736720769);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    // ---------------------------------------------------------------
    // ADDED: FORESIGHT is Pedro's path-following "brain". The Follower
    // cannot be built without it, even if you only drive manually.
    //
    // !!! TEMPORARY VALUES !!! These numbers are the example values from
    // the Pedro Pathing docs, NOT your robot. They are only here so the
    // code runs for TeleOp testing. Run the Foresight AutoTuner and paste
    // your own values here before you use Pedro for autonomous paths.
    // ---------------------------------------------------------------


    //12/2/2026
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.29191362270655313);
                Controller secondaryTranslationalForward = Controller.proportional(0.10785428351441659);
                Controller primaryTranslationalLateral = Controller.proportional(0.5440627809620913);
                Controller secondaryTranslationalLateral = Controller.proportional(0.20101665994024212);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.016460302117625163));
                c.brake.set(Controller.proportionalFeedforward(0.013991256799981387));

                c.headingFeedback.set(Controller.proportional(5.533204746694675));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04952764026375821, 0.0049109219197691414));

                c.linearBrakeCoefficients.set(Matrix.diag(0.06531666476818622, 0.07175453864877537));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0018377218706526269, 0.0013620982635964825));

                c.maxAchievableForwardVelocity.set(63.56509668715628);
                c.maxAchievableStrafeVelocity.set(50.59231830650648);
                c.naturalForwardDeceleration.set(29.200244393779716);
                c.naturalStrafeDeceleration.set(70.74542438262245);
            }
    );


    /*
    //11/23/26
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.29282400970124145);
                Controller secondaryTranslationalForward = Controller.proportional(0.10819064718296544);
                Controller primaryTranslationalLateral = Controller.proportional(0.47531650726036057);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1756167487417173);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.017043930952650322));
                c.brake.set(Controller.proportionalFeedforward(0.014487341309752773));

                c.headingFeedback.set(Controller.proportional(5.772270494561238));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.049370807313646826, 0.005384887486562722));

                c.linearBrakeCoefficients.set(Matrix.diag(0.07701780963750846, 0.03849567877096081));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0015249737774371051, 0.002327965071485615));

                c.maxAchievableForwardVelocity.set(60.63467049399228);
                c.maxAchievableStrafeVelocity.set(50.00667740885984);
                c.naturalForwardDeceleration.set(29.372534325116828);
                c.naturalStrafeDeceleration.set(63.82342149386804);
            }
    );*/

    /*// 11/17/26
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.40711248556091667);
                Controller secondaryTranslationalForward = Controller.proportional(0.15041718516879699);
                Controller primaryTranslationalLateral = Controller.proportional(0.7685788744305029);
                Controller secondaryTranslationalLateral = Controller.proportional(0.2839693572963143);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.012922332208848083));
                c.brake.set(Controller.proportionalFeedforward(0.01098398237752087));

                c.headingFeedback.set(Controller.proportional(7.416499058655343));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.060650595949239404, 0.005522696352125739));

                c.linearBrakeCoefficients.set(Matrix.diag(0.12218341722985604, 0.1074975425181319));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0013629796157710308, 0.0011610403458823858));

                c.maxAchievableForwardVelocity.set(74.48219689872923);
                c.maxAchievableStrafeVelocity.set(60.99791959437759);
                c.naturalForwardDeceleration.set(27.34310266414546);
                c.naturalStrafeDeceleration.set(67.60336083934062);
            }
    );

     */


 /*   public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3756106647117264);
                Controller secondaryTranslationalForward = Controller.proportional(0.1387781041091769);
                Controller primaryTranslationalLateral = Controller.proportional(0.7082725041248348);
                 Controller secondaryTranslationalLateral = Controller.proportional(0.2616877648842624);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.014056781295862273));
                c.brake.set(Controller.proportionalFeedforward(0.011948264101482932));

                c.headingFeedback.set(Controller.proportional(6.8145338806730456));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(-0.012989764307967082, 0.022951060334438885));

                c.linearBrakeCoefficients.set(Matrix.diag(0.110871617833743, 0.07003593470018442));
                c.quadraticBrakeCoefficients.set(Matrix.diag(9.806866373336875E-4, 0.0015279170050780109));

                c.maxAchievableForwardVelocity.set(71.56738972977463);
                c.maxAchievableStrafeVelocity.set(54.3746260863919);
                c.naturalForwardDeceleration.set(33.63473758632306);
                c.naturalStrafeDeceleration.set(72.24037100782935);
            }
    );
*/
//////  naj from 10/29
/*
public static ForesightConfig foresightConfig = new ForesightConfig(
        c -> {
            Controller primaryTranslationalForward = Controller.proportional(0.3051541976131337);
            Controller secondaryTranslationalForward = Controller.proportional(0.11274632214772072);
            Controller primaryTranslationalLateral = Controller.proportional(0.46476096690565183);
            Controller secondaryTranslationalLateral = Controller.proportional(0.17171675862988522);

            c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

            c.coast.set(Controller.proportionalFeedforward(0.012227854414205914));
            c.brake.set(Controller.proportionalFeedforward(0.010393676252075027));

            c.headingFeedback.set(Controller.proportional(5.028143121674134));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.058336749956452105, 0.0038868903601254803));

            c.linearBrakeCoefficients.set(Matrix.diag(0.10459033388205961, 0.06768489463840364));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014367864007595898, 0.0017226240743270648));

            c.maxAchievableForwardVelocity.set(77.3408269054468);
            c.maxAchievableStrafeVelocity.set(63.43234552962648);
            c.naturalForwardDeceleration.set(31.02603253611347);
            c.naturalStrafeDeceleration.set(67.80320275730931);
        }
);

 */
/*public static ForesightConfig foresightConfig = new ForesightConfig(
        c -> {
            Controller primaryTranslationalForward = Controller.proportional(0.33497783433471384);
            Controller secondaryTranslationalForward = Controller.proportional(0.1237653590140946);
            Controller primaryTranslationalLateral = Controller.proportional(0.5738974846492764);
            Controller secondaryTranslationalLateral = Controller.proportional(0.2120397857546923);

            c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

            c.coast.set(Controller.proportionalFeedforward(0.012477375636193796));
            c.brake.set(Controller.proportionalFeedforward(0.010605769290764726));

            c.headingFeedback.set(Controller.proportional(5.815915375856701));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05728413235957931, 0.004220116710965998));

            c.linearBrakeCoefficients.set(Matrix.diag(0.1023671540766805, 0.07683271765316348));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014760221728094165, 0.0015491233298338403));

            c.maxAchievableForwardVelocity.set(79.11042668089407);
            c.maxAchievableStrafeVelocity.set(64.1067534352002);
            c.naturalForwardDeceleration.set(29.455383995809953);
            c.naturalStrafeDeceleration.set(65.4607395955236);
        }
);

 */
      /* from 11/16/26
public static ForesightConfig foresightConfig = new ForesightConfig(
        c -> {
            Controller primaryTranslationalForward = Controller.proportional(0.4834565990950392);
            Controller secondaryTranslationalForward = Controller.proportional(0.17862429516737127);
            Controller primaryTranslationalLateral = Controller.proportional(1.073951720862232);
            Controller secondaryTranslationalLateral = Controller.proportional(0.3967964643401019);

            c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

            c.coast.set(Controller.proportionalFeedforward(0.014443144649164318));
            c.brake.set(Controller.proportionalFeedforward(0.01227667295178967));

            c.headingFeedback.set(Controller.proportional(10.16863454953934));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.058153713307956385, 0.006660268047563476));

            c.linearBrakeCoefficients.set(Matrix.diag(0.12334380429685421, 0.07587539453700272));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.0013225485305728, 0.0016649119808245258));

            c.maxAchievableForwardVelocity.set(65.36296241971955);
            c.maxAchievableStrafeVelocity.set(46.25159119453694);
            c.naturalForwardDeceleration.set(30.208211325954217);
            c.naturalStrafeDeceleration.set(69.48635203426072);
        }
); */

    // ---------------------------------------------------------------
    // CHANGED: this used to "return null", which crashed the robot.
    // Now it actually builds the Follower out of the three parts above.
    // ---------------------------------------------------------------
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }


}
