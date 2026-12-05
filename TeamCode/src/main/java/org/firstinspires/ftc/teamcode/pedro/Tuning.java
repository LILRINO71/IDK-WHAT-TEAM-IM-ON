package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

// tuners on the AutoTune page (http://192.168.43.1:10158), run them in this order
public class Tuning {
    @Tuner
    static Procedure mecanum() {
        return new MecanumTuner();
    }

    @Tuner
    static Procedure pinpoint() {
        return new PinpointTuner();
    }

    @Tuner
    static Procedure foresight() {
        return new ForesightTuner(Constants::localizer, Constants::drivetrain);
    }

    // path tests only work after foresightConfig is filled in
    @Tuner
    static Procedure tests() {
        return new Tests(Constants::drivetrain, Constants::localizer,
                Constants.foresightConfig == null ? null : Constants::algorithm);
    }
}
