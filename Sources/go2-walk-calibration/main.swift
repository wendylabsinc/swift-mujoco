// Sources/go2-walk-calibration/main.swift
//
// Sweeps walk budgets through the sim and prints what the robot actually
// does, so numbers that end up in code comments, checklists and CLI
// defaults come from measurement rather than arithmetic.
//
// This exists because the interesting quantities here are not things a
// pass/fail test can express. "How far does it get in 2.2s", "how much
// distance does the stop maneuver cost", and "how often does the fold
// topple it" are measurements you read and think about, and their answers
// move whenever the policy, the gains, or the stop sequence change. A
// test asserts a bound; this reports a distribution.
//
// Deliberately NOT a test target: it asserts nothing, and a full sweep
// takes ~35s, which has no business in `swift test`. Regression coverage
// for the properties this establishes lives in
// Go2WalkPolicyLieDownSimTests.
import Foundation
import Go2WalkPolicySim
import RobotKitSim

// 50 Hz control rate -- every budget below is in control steps, and
// steps / 50 = seconds.
let controlRateHz = 50.0

var from = 108
var to = 140
var by = 2
/// Headroom after the walk budget for the deceleration (1.5s) and the
/// lie-down (3.5s), plus slack. 250 steps = 5s.
var tailSteps = 250
var walkOnly = false

let arguments = Array(CommandLine.arguments.dropFirst())
var index = 0
while index < arguments.count {
    switch arguments[index] {
    case "--from": index += 1; if index < arguments.count { from = Int(arguments[index]) ?? from }
    case "--to": index += 1; if index < arguments.count { to = Int(arguments[index]) ?? to }
    case "--by": index += 1; if index < arguments.count { by = Int(arguments[index]) ?? by }
    case "--tail-steps":
        index += 1
        if index < arguments.count { tailSteps = Int(arguments[index]) ?? tailSteps }
    case "--walk-only": walkOnly = true
    case "--help", "-h":
        print("""
            go2-walk-calibration -- measure what the ported walk policy actually does in sim.

              --from <steps>    first walk budget, in 50Hz control steps (default 108)
              --to <steps>      last walk budget, inclusive (default 140)
              --by <steps>      sweep increment (default 2)
              --tail-steps <n>  extra steps allowed for deceleration + lie-down (default 250)
              --walk-only       skip the stop maneuver; report walking distance alone

            Walking distance is repeatable and is what --walk-distance's conversion
            constant comes from. The stop maneuver's displacement is NOT repeatable --
            that spread is the point of measuring it.
            """)
        exit(0)
    default:
        print("[go2-walk-calibration] unknown argument: \(arguments[index])")
        exit(2)
    }
    index += 1
}

let searchDirs = [
    FileManager.default.currentDirectoryPath + "/.cache/mujoco_menagerie",
    NSHomeDirectory() + "/.cache/mujoco_menagerie",
]
guard let scene = Go2SimModel.resolveScene(searchDirs: searchDirs) else {
    print("""
        [go2-walk-calibration] Menagerie Go2 not found in \(searchDirs).
        Fetch it with:
          git clone --depth 1 --filter=blob:none --sparse \\
            https://github.com/google-deepmind/mujoco_menagerie .cache/mujoco_menagerie
          git -C .cache/mujoco_menagerie sparse-checkout add unitree_go2
        """)
    exit(2)
}
let modelXMLPath = try Go2SimModel.writeWrapper(besideScene: scene)

print("[go2-walk-calibration] sweeping budgets \(from)...\(to) by \(by) (50Hz control)")
if walkOnly {
    print("steps  seconds  distance  effective")
} else {
    print("steps  seconds  walk-only  with-stop  stop-cost  height  fell")
}

var falls = 0
var samples = 0
var stopDistances: [Double] = []

for steps in stride(from: from, through: to, by: by) {
    let seconds = Double(steps) / controlRateHz
    let walkResult = try Go2WalkPolicySimRunner(modelXMLPath: modelXMLPath)
        .runEpisode(maxSteps: steps)

    if walkOnly {
        print(
            String(
                format: "%5d  %7.2f  %8.3f  %9.3f m/s",
                steps, seconds, walkResult.forwardDisplacementMeters,
                walkResult.forwardDisplacementMeters / seconds))
        continue
    }

    let stopResult = try Go2WalkPolicySimRunner(modelXMLPath: modelXMLPath)
        .runEpisode(maxSteps: steps + tailSteps, walkSteps: steps)
    samples += 1
    if stopResult.fell { falls += 1 }
    stopDistances.append(stopResult.forwardDisplacementMeters)

    print(
        String(
            format: "%5d  %7.2f  %9.3f  %9.3f  %9.3f  %6.3f  %@",
            steps, seconds, walkResult.forwardDisplacementMeters,
            stopResult.forwardDisplacementMeters,
            walkResult.forwardDisplacementMeters - stopResult.forwardDisplacementMeters,
            stopResult.finalBaseHeightMeters, stopResult.fell ? "YES" : "no"))
}

guard !walkOnly, samples > 0 else { exit(0) }

// The headline numbers: how often the stop maneuver loses the robot, and
// how much the final position actually varies. A low fall rate with a wide
// spread means "safe but not precise" -- which is the honest description of
// open-loop distance without odometry.
let spread = (stopDistances.max() ?? 0) - (stopDistances.min() ?? 0)
print(
    String(
        format: """

            falls: %d/%d (%.0f%%)
            final distance: %.3f - %.3f m (spread %.3f m)
            """,
        falls, samples, Double(falls) / Double(samples) * 100,
        stopDistances.min() ?? 0, stopDistances.max() ?? 0, spread))
