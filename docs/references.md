# What the big projects do (and what we took from them)

| Project | What it does | Used here |
| --- | --- | --- |
| ROBOTIS OP3 walking module ([source](https://raw.githubusercontent.com/ROBOTIS-GIT/ROBOTIS-OP3/master/op3_walking_module/src/op3_walking_module.cpp), [params](https://raw.githubusercontent.com/ROBOTIS-GIT/ROBOTIS-OP3/master/op3_walking_module/config/param.yaml)) | Open-loop parametric gait; feedback is **gyro only**, added as joint offsets (about 0.045 s on ankle pitch), no angle term | Gait structure (period, DSP ratio, sway, foot lift), gyro damping gains of the same order |
| rUNSWift Walk2014 ([report](https://cgi.cse.unsw.edu.au/~robocup/2014ChampionTeamPaperReports/20140930-Bernhard.Hengst-Walk2014Report.pdf), [source](https://raw.githubusercontent.com/UNSWComputing/rUNSWift-2014-release/master/robot/motion/generator/Walk2014Generator.cpp)) | Gyro-filtered ankle feedback; balance feedback turned **off** when standing because it oscillated | Small standing gains, deadbands |
| NimbRo-OP / Allgeuer & Behnke, capture steps ([Missura 2014](https://www.ais.uni-bonn.de/papers/RoboCup_2014_Missura_Capture_Steps.pdf), [IJHR 2020](https://www.ais.uni-bonn.de/papers/IJHR_2020_Missura.pdf)) | Smooth deadband feedback, capture-point step timing and placement | `sdz` smooth deadband, capture-point step trigger |
| B-Human ([walk step adjustment](https://b-human.de/downloads/publications/2022/WalkStepAdjustment.pdf), [docs](https://docs.b-human.de/coderelease2024/motion/motion-walking/)) | Step adjustment from torso tilt, stability pause | Stability pause (`walk_stop_tilt`) |
| Rhoban IKWalk ([code](https://github.com/Rhoban/IKWalk), [params](https://raw.githubusercontent.com/Rhoban/IKWalk/master/Docs/parameters.md)) and BAM ([code](https://github.com/Rhoban/bam)) | Simple IK walk for servo kid-size robots; servo backlash and friction identification | IK-based foot trajectories; actuator modelling ideas |
| Bit-Bots quintic walk ([docs](https://docs.bit-bots.de/package/bitbots_quintic_walk/latest/)) | Spline gait with phase reset and IMU stop | Smooth swing profile |
| Open Duck Mini ([sim2real notes](https://github.com/apirrone/Open_Duck_Mini/blob/v2/docs/sim2real.md)) | RL on cheap servos; success depended on identifying the servo (BAM) and modelling backlash | Why V5's sim was not enough; backlash joints |
| Kajita et al., preview control ([paper](https://people.csail.mit.edu/katiebyl/kb/DW2008/papers_of_tangential_interest/kajita03.pdf)) | LIPM / ZMP walking | Capture point = x + ẋ/ω0, ω0 = √(g/h) |

## UBT-12HC servo protocol sources

* [Super169/UBTech](https://github.com/Super169/UBTech) and RobotControl: protocol,
  `0x01` move, `0x02` read (limps the servo), ACK `0xAA+id`.
* [Synthiam UBT-12HC skill](https://synthiam.com/Docs/Skills/Servo/UBTECH-Alpha-Servos-UBT-12HC?id=16022).
* [hackaday.io project 177800](https://hackaday.io/project/177800/log/253337-the-small-ubtech-servo-answers-at-1-mbaud):
  servo reverse engineering (the servo also answers at 1 Mbaud, so a faster bus is
  possible later).

## Why not keep RL?

RL works on hobby servos, as Open Duck Mini shows, but only with an identified actuator
model and a well-identified IMU. A classical controller gets us to a reliable base faster
and is fully explainable. The RL stack is kept in `legacy/rl_v5/` (plus the git tag
`v5.2-pure-rl`). The hardware-faithful simulator built here is the piece RL was missing,
so RL can be revisited on top of it later, for example as a residual on the classical
gait.
