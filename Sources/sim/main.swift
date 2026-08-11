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
        // Renamed from "walk-only": every episode here has a walkSteps
        // budget, so it decelerates and folds like walk-then-stop -- it
        // was never actually walk-only. See the real "walk-only" below.
        ScenarioDeclaration(
            name: "walk-budget-sweep",
            executor: Go2WalkScenario(modelXMLPath: path),
            axes: ["walkSteps": .range(50...500, by: 50)],
            seeds: 1...1,
            jitter: .none,
            metrics: [.forwardDistance, .fell, .episodeDuration]),
        // Genuinely axis-free: no "walkSteps" axis means Go2WalkScenario
        // never sets a walk budget, so the stop ramp/lie-down never
        // triggers and the policy walks for the whole episode -- the
        // measurement a walking-speed metric actually needs.
        // `maxStepsWithoutWalkBudget` supplies the step count an
        // axis-free declaration otherwise has no way to reach (see the
        // doc on that parameter): 300 steps is 6s at the 50Hz control
        // rate, comfortably past the policy's ramp-up and long enough to
        // measure a settled walking speed.
        // Sweeps the commanded forward velocity -- the same knob
        // go2-walk-policy-real's --speed turns -- so that flag maps to a
        // measured actual speed rather than a guess. Axis-free of
        // walkSteps on purpose: no stop maneuver, so forwardDistance over
        // episodeDuration is the cruising speed itself.
        ScenarioDeclaration(
            name: "speed-sweep",
            executor: Go2WalkScenario(modelXMLPath: path, maxStepsWithoutWalkBudget: 300),
            axes: ["speed": .values([0, 0.25, 0.5, 0.75, 1.0, 1.25, 1.5])],
            seeds: 1...1,
            jitter: .none,
            metrics: [.forwardDistance, .fell, .episodeDuration, .finalBaseHeight]),
        ScenarioDeclaration(
            name: "walk-only",
            executor: Go2WalkScenario(modelXMLPath: path, maxStepsWithoutWalkBudget: 300),
            axes: [:],
            seeds: 1...1,
            jitter: .none,
            metrics: [.forwardDistance, .fell, .episodeDuration]),
    ]
}

/// A numeric flag whose value fails to parse is an error, never a silent
/// fallback to some default -- a report that looks authoritative while
/// quietly ignoring what was typed is worse than refusing to run.
func parseDoubleOrExit(flag: String, raw: String) -> Double {
    guard let value = Double(raw) else {
        print("[sim] --\(flag) expects a number, got '\(raw)'")
        exit(2)
    }
    return value
}

func parseUInt64OrExit(flag: String, raw: String) -> UInt64 {
    guard let value = UInt64(raw) else {
        print("[sim] --\(flag) expects a whole number, got '\(raw)'")
        exit(2)
    }
    return value
}

guard let command = arguments.first else {
    print("""
        sim -- run declared simulation scenarios and report measured behavior.

          sim list
          sim run --scenario <name> [--seeds <n> | --seed <n>] [--from <n> --to <n> --by <n>]

        --seeds overrides the seed count (a range of 1...n); --seed runs
        exactly that one seed and is what a failed episode's reported seed
        should be re-run with -- the two are mutually exclusive.
        --from/--to/--by override the walkSteps axis and must all be given
        together.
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
    var seedsRaw: String?
    var seedRaw: String?
    var fromRaw: String?
    var toRaw: String?
    var byRaw: String?
    var index = 1
    while index < arguments.count {
        switch arguments[index] {
        case "--scenario": index += 1; if index < arguments.count { scenarioName = arguments[index] }
        case "--seeds": index += 1; if index < arguments.count { seedsRaw = arguments[index] }
        case "--seed": index += 1; if index < arguments.count { seedRaw = arguments[index] }
        case "--from": index += 1; if index < arguments.count { fromRaw = arguments[index] }
        case "--to": index += 1; if index < arguments.count { toRaw = arguments[index] }
        case "--by": index += 1; if index < arguments.count { byRaw = arguments[index] }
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
    guard let declaration = declarations().first(where: { $0.name == scenarioName }) else {
        print("[sim] no scenario named '\(scenarioName)'")
        exit(2)
    }

    // Mutually exclusive: --seeds means "seeds 1...n" (a sweep), --seed
    // means "exactly this one seed" (reproducing a single reported
    // failure). Silently preferring one over the other -- rather than
    // rejecting the ambiguity -- is exactly the "--seeds 4242 expands to
    // 4242 episodes" trap this flag exists to close off.
    guard seedsRaw == nil || seedRaw == nil else {
        print("[sim] --seeds and --seed are mutually exclusive")
        exit(2)
    }

    // --seeds/--seed are independent of the --from/--to/--by trio:
    // overriding one must not discard the other, so each is resolved into
    // its own optional and only `overriding` combines them.
    var seedOverride: ClosedRange<UInt64>?
    if let seedsRaw {
        let seedCount = parseUInt64OrExit(flag: "seeds", raw: seedsRaw)
        seedOverride = 1...max(1, seedCount)
    } else if let seedRaw {
        let seed = parseUInt64OrExit(flag: "seed", raw: seedRaw)
        seedOverride = seed...seed
    }

    // The trio is all-or-nothing: partial presence (as when a caller
    // typos one of the three) must not be silently treated as "no
    // override" -- that is exactly the bug this replaced.
    let trioRaws = [fromRaw, toRaw, byRaw]
    let trioPresentCount = trioRaws.filter { $0 != nil }.count
    var axisOverride: (name: String, range: AxisRange)?
    if trioPresentCount > 0 {
        guard trioPresentCount == 3, let fromRaw, let toRaw, let byRaw else {
            print(
                "[sim] --from/--to/--by must all be given together (got \(trioPresentCount) of 3)")
            exit(2)
        }
        let from = parseDoubleOrExit(flag: "from", raw: fromRaw)
        let to = parseDoubleOrExit(flag: "to", raw: toRaw)
        let by = parseDoubleOrExit(flag: "by", raw: byRaw)
        // A non-finite bound (`--to inf`) parses as a Double and passes
        // every guard above it, then loops forever inside AxisRange.range
        // allocating -- caught here too (AxisRange.range also guards this
        // independently) so the CLI reports a clean error instead of
        // hanging.
        guard from.isFinite, to.isFinite, by.isFinite else {
            print("[sim] --from/--to/--by must all be finite, got \(from)...\(to) by \(by)")
            exit(2)
        }
        guard by > 0 else {
            print("[sim] --by must be positive, got '\(byRaw)'")
            exit(2)
        }
        guard from <= to else {
            print("[sim] --from ('\(fromRaw)') must not be greater than --to ('\(toRaw)')")
            exit(2)
        }
        axisOverride = (name: "walkSteps", range: .range(from...to, by: by))
    }

    let effective = declaration.overriding(seeds: seedOverride, axis: axisOverride)
    print(await SweepRunner.run(effective).renderText())

default:
    print("[sim] unknown command: \(command)")
    exit(2)
}
