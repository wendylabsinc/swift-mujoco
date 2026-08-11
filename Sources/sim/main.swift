// Sources/sim/main.swift
//
// Runs declared sim scenarios and reports what the robot actually did.
//
// Replaces go2-walk-calibration, whose numbers (0.68 m/s effective speed,
// the 35% fall rate that motivated Go2WalkPolicyStopRamp) came from a
// hand-written throwaway. Those measurements are now declared, seeded and
// reproducible.
//
// CLI surface owned by swift-argument-parser rather than hand-rolled flag
// parsing: the two Important defects the previous version shipped
// (`--seeds 1 --from 50` silently discarding `--from`; `--seeds notanumber`
// quietly falling back to the default) both came from `Double(raw) ??
// default` treating "present but unparsable" the same as "absent".
// ArgumentParser makes an unparsable numeric flag a parse error before
// `run()` ever sees it, and `validate()` below closes the remaining two
// gaps -- the seed/seeds and from/to/by exclusivity rules -- that
// per-flag parsing alone can't express.
import ArgumentParser
import Foundation
import RobotKitSim
import SimHarness
import SimHarnessGo2

/// Locates the Menagerie Go2 model this process needs, or fails loudly with
/// fetch instructions -- never proceeds without it. Thrown as a
/// `ValidationError` (rather than printed-then-`exit`) so it goes through
/// ArgumentParser's own error path like every other "can't proceed with the
/// given input" failure in this file, with a consistent exit code.
func resolveModelPath() throws -> String {
    let searchDirs = [
        FileManager.default.currentDirectoryPath + "/.cache/mujoco_menagerie",
        NSHomeDirectory() + "/.cache/mujoco_menagerie",
    ]
    guard let scene = Go2SimModel.resolveScene(searchDirs: searchDirs) else {
        throw ValidationError(
            """
            Menagerie Go2 not found in \(searchDirs).
            Fetch it with:
              git clone --depth 1 --filter=blob:none --sparse \\
                https://github.com/google-deepmind/mujoco_menagerie .cache/mujoco_menagerie
              git -C .cache/mujoco_menagerie sparse-checkout add unitree_go2
            """)
    }
    do {
        return try Go2SimModel.writeWrapper(besideScene: scene)
    } catch {
        throw ValidationError("could not write the model wrapper: \(error)")
    }
}

@main
struct Sim: ParsableCommand {
    static let configuration = CommandConfiguration(
        commandName: "sim",
        abstract: "Run declared simulation scenarios and report measured behavior.",
        subcommands: [ListScenarios.self, Run.self])
}

extension Sim {
    struct ListScenarios: ParsableCommand {
        static let configuration = CommandConfiguration(
            commandName: "list",
            abstract: "List every declared scenario and its episode count.")

        func run() throws {
            let modelPath = try resolveModelPath()
            for declaration in Go2ScenarioCatalog.declarations(modelXMLPath: modelPath) {
                print("\(declaration.name)  (\(declaration.expand().count) episodes)")
            }
        }
    }

    struct Run: ParsableCommand {
        static let configuration = CommandConfiguration(
            commandName: "run",
            abstract: "Run a sweep for one scenario and print its report.",
            discussion: """
                --seeds overrides the seed count to a range of 1...n; --seed runs
                exactly that one seed and is what a failed episode's reported seed
                should be re-run with. The two are mutually exclusive.

                --from/--to/--by override the walkSteps axis and must all be given
                together -- giving only some of the three is rejected rather than
                silently ignored.

                Overriding seeds and overriding the axis are independent: giving
                one never discards the other.
                """)

        @Option(name: .long, help: "Name of the scenario to run (see `sim list`).")
        var scenario: String

        @Option(
            name: .long,
            help: """
                Run exactly this one seed instead of the scenario's declared seed \
                range. Mutually exclusive with --seeds.
                """)
        var seed: UInt64?

        @Option(
            name: .long,
            help: "Override the seed count to a range of 1...n. Mutually exclusive with --seed.")
        var seeds: UInt64?

        @Option(
            name: .long,
            help: "Override the walkSteps axis lower bound. Requires --to and --by.")
        var from: Double?

        @Option(
            name: .long,
            help: "Override the walkSteps axis upper bound. Requires --from and --by.")
        var to: Double?

        @Option(
            name: .long,
            help: "Override the walkSteps axis step size (must be positive). Requires --from and --to.")
        var by: Double?

        // Mutually exclusive: --seeds means "seeds 1...n" (a sweep), --seed
        // means "exactly this one seed" (reproducing a single reported
        // failure). Silently preferring one over the other -- rather than
        // rejecting the ambiguity -- is exactly the "--seeds 4242 expands to
        // 4242 episodes" trap this flag exists to close off.
        //
        // The trio is all-or-nothing: partial presence (as when a caller
        // typos one of the three) must not be silently treated as "no
        // override" -- that is exactly the bug this replaced. Finite-ness,
        // positivity of --by, and --from <= --to are all checked here too,
        // so a rejection happens before any scenario lookup or simulation
        // work, not scattered through `run()`.
        func validate() throws {
            guard seed == nil || seeds == nil else {
                throw ValidationError("--seeds and --seed are mutually exclusive")
            }

            let trioPresentCount = [from, to, by].filter { $0 != nil }.count
            guard trioPresentCount == 0 || trioPresentCount == 3 else {
                throw ValidationError(
                    "--from/--to/--by must all be given together (got \(trioPresentCount) of 3)")
            }
            guard let from, let to, let by else { return }

            // A non-finite bound (`--to inf`) parses as a Double and would
            // otherwise loop forever inside AxisRange.range, allocating --
            // caught here too (AxisRange.range also guards this
            // independently) so the CLI reports a clean error instead of
            // hanging.
            guard from.isFinite, to.isFinite, by.isFinite else {
                throw ValidationError(
                    "--from/--to/--by must all be finite, got \(from)...\(to) by \(by)")
            }
            guard by > 0 else {
                throw ValidationError("--by must be positive, got \(by)")
            }
            guard from <= to else {
                throw ValidationError("--from (\(from)) must not be greater than --to (\(to))")
            }
        }

        func run() throws {
            let modelPath = try resolveModelPath()
            guard
                let declaration = Go2ScenarioCatalog.declarations(modelXMLPath: modelPath)
                    .first(where: { $0.name == scenario })
            else {
                throw ValidationError("no scenario named '\(scenario)'")
            }

            // --seeds/--seed are independent of the --from/--to/--by trio:
            // overriding one must not discard the other, so each is
            // resolved into its own optional and only `overriding` combines
            // them.
            var seedOverride: ClosedRange<UInt64>?
            if let seeds {
                seedOverride = 1...max(1, seeds)
            } else if let seed {
                seedOverride = seed...seed
            }

            var axisOverride: (name: String, range: AxisRange)?
            if let from, let to, let by {
                axisOverride = (name: "walkSteps", range: .range(from...to, by: by))
            }

            let effective = declaration.overriding(seeds: seedOverride, axis: axisOverride)
            print(SweepRunner.run(effective).renderText())
        }
    }
}
