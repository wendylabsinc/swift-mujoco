// Sources/sim/main.swift
//
// Runs declared sim scenarios and reports what the robot actually did.
//
// Replaces go2-walk-calibration, whose numbers (0.68 m/s effective speed,
// the 35% fall rate that motivated Go2WalkPolicyStopRamp) came from a
// hand-written throwaway. Those measurements are now declared, seeded and
// reproducible.
import Foundation
import Go2WalkPolicySim
import RobotKitSim
import SimHarness
import SimHarnessGo2

let arguments = Array(CommandLine.arguments.dropFirst())

func resolveModelPath() -> String {
    let searchDirs = [
        FileManager.default.currentDirectoryPath + "/.cache/mujoco_menagerie",
        NSHomeDirectory() + "/.cache/mujoco_menagerie",
    ]
    guard let scene = Go2SimModel.resolveScene(searchDirs: searchDirs) else {
        print("""
            [sim] Menagerie Go2 not found in \(searchDirs).
            Fetch it with:
              git clone --depth 1 --filter=blob:none --sparse \\
                https://github.com/google-deepmind/mujoco_menagerie .cache/mujoco_menagerie
              git -C .cache/mujoco_menagerie sparse-checkout add unitree_go2
            """)
        exit(2)
    }
    do {
        return try Go2SimModel.writeWrapper(besideScene: scene)
    } catch {
        print("[sim] could not write the model wrapper: \(error)")
        exit(1)
    }
}

func declarations() -> [ScenarioDeclaration] {
    let path = resolveModelPath()
    return [
        ScenarioDeclaration(
            name: "walk-then-stop",
            executor: Go2WalkScenario(modelXMLPath: path),
            axes: ["walkSteps": .range(108...140, by: 2)],
            seeds: 1...5,
            jitter: .default,
            metrics: [.forwardDistance, .fell, .finalBaseHeight, .peakJointVelocity]),
        ScenarioDeclaration(
            name: "walk-only",
            executor: Go2WalkScenario(modelXMLPath: path),
            axes: ["walkSteps": .range(50...500, by: 50)],
            seeds: 1...1,
            jitter: .none,
            metrics: [.forwardDistance, .fell, .episodeDuration]),
    ]
}

guard let command = arguments.first else {
    print("""
        sim -- run declared simulation scenarios and report measured behavior.

          sim list
          sim run --scenario <name> [--seeds <n>] [--from <n> --to <n> --by <n>]

        --seeds overrides the seed count; --from/--to/--by override the
        walkSteps axis. Both exist so a failing episode can be re-run alone.
        """)
    exit(0)
}

switch command {
case "list":
    for declaration in declarations() {
        print("\(declaration.name)  (\(declaration.expand().count) episodes)")
    }

case "run":
    var scenarioName: String?
    var seedCount: UInt64?
    var from: Double?
    var to: Double?
    var by: Double?
    var index = 1
    while index < arguments.count {
        switch arguments[index] {
        case "--scenario": index += 1; if index < arguments.count { scenarioName = arguments[index] }
        case "--seeds":
            index += 1
            if index < arguments.count { seedCount = UInt64(arguments[index]) }
        case "--from": index += 1; if index < arguments.count { from = Double(arguments[index]) }
        case "--to": index += 1; if index < arguments.count { to = Double(arguments[index]) }
        case "--by": index += 1; if index < arguments.count { by = Double(arguments[index]) }
        default:
            print("[sim] unknown argument: \(arguments[index])")
            exit(2)
        }
        index += 1
    }
    guard let scenarioName else {
        print("[sim] --scenario is required")
        exit(2)
    }
    guard var declaration = declarations().first(where: { $0.name == scenarioName }) else {
        print("[sim] no scenario named '\(scenarioName)'")
        exit(2)
    }
    if let seedCount {
        declaration = ScenarioDeclaration(
            name: declaration.name, executor: declaration.executor, axes: declaration.axes,
            seeds: 1...max(1, seedCount), jitter: declaration.jitter,
            metrics: declaration.metrics)
    }
    if let from, let to, let by {
        declaration = ScenarioDeclaration(
            name: declaration.name, executor: declaration.executor,
            axes: ["walkSteps": .range(from...to, by: by)], seeds: declaration.seeds,
            jitter: declaration.jitter, metrics: declaration.metrics)
    }
    print(SweepRunner.run(declaration).renderText())

default:
    print("[sim] unknown command: \(command)")
    exit(2)
}
