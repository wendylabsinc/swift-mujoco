# swift-mujoco Product Exposure Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make ten existing `swift-mujoco` targets consumable by an external SPM package (the `go2-patrol` template), give the walking policy's command vector a way to be varied instead of hardcoded, and get the `world-sidecar` branch onto `origin` so a `revision:` pin can actually resolve it.

**Architecture:** Task 1 is purely additive — ten `.library(name:, targets:)` entries in `Package.swift`'s `products` array, zero behavior change to any existing target. Task 2 turns `Go2WalkPolicyGaitCommand` from a hardcoded static constant into an injectable struct whose default reproduces today's exact values, so `go2-walk-policy-real`'s existing call site needs no change and the existing test suite is the regression proof. Task 3's push uses an explicit HTTPS remote URL for one command only, because raw `git push` over the configured SSH remote fails in this sandbox (`Permission denied (publickey)`) while `gh`'s HTTPS-based credential helper works.

**Tech Stack:** Swift Package Manager, git, `gh` CLI.

## Global Constraints

- Repo: `/Users/joannisorlandos/git/wendy/swift-mujoco`, worktree at `.worktrees/world-sidecar`, branch `world-sidecar`.
- Do not rename, move, or modify the *behavior* of any existing target. Task 1 only adds product declarations. Task 2 changes `Go2WalkPolicyGaitCommand`'s shape but must produce bit-identical output to today when no override is given — this is verified, not assumed, by the existing test suite passing unchanged.
- Do not change `origin`'s configured URL (stays `git@github.com:wendylabsinc/swift-mujoco.git`) — the HTTPS URL is used inline for one push command, not written to git config.
- The ten targets to expose, with their exact existing names (verified against `Package.swift`, do not respell): `RobotKitGo2`, `RobotKitROS2`, `RobotKitSim`, `Go2WalkPolicy`, `Go2WalkPolicySim`, `WorldModel`, `WorldStoreCore`, `WorldProtos`, `RobotKitWorld`, `WorldServerCore`.
- Only `forwardVelocity`/`lateralVelocity`/`yawVelocity` (raw indices 0/1/2) become variable in Task 2. Every other one of the 15 command dimensions (gait frequency, phase/offset/bound, duty cycle, footswing height, body pitch/roll, stance width/length, body height) stays fixed at its current trotting value — widening the change further is out of scope.

---

### Task 1: Expose the ten products

**Files:**
- Modify: `Package.swift` (the `var products: [Product] = [...]` array)

**Interfaces:**
- Consumes: nothing new — these targets already exist and already build.
- Produces: ten SPM library products, each importable by name from an external consumer once this package is a resolved dependency: `RobotKitGo2`, `RobotKitROS2`, `RobotKitSim`, `Go2WalkPolicy`, `Go2WalkPolicySim`, `WorldModel`, `WorldStoreCore`, `WorldProtos`, `RobotKitWorld`, `WorldServerCore`.

- [ ] **Step 1: Confirm the current products array**

Run: `grep -n 'var products' -A 20 Package.swift`

Expected output (the array as it stands today, for reference — do not alter these existing lines):

```swift
var products: [Product] = [
    .library(name: "MuJoCo", targets: ["MuJoCo"]),
    .executable(name: "mujoco-demo", targets: ["MujocoDemo"]),
    .library(name: "WendyMuJoCo", targets: ["WendyMuJoCo"]),
    .library(name: "WorldSimServerCore", targets: ["WorldSimServerCore"]),
    .executable(name: "wendy-worldsim-server", targets: ["WendyWorldSimServer"]),
    .executable(name: "mujoco-live-demo", targets: ["MujocoLiveDemo"]),
    .executable(name: "go2-scene-demo", targets: ["Go2SceneDemo"]),
    .executable(name: "go2-live-demo", targets: ["Go2LiveDemo"]),
    .library(name: "RobotKit", targets: ["RobotKit"]),
    .executable(name: "go2-demo", targets: ["Go2Demo"]),
    .executable(name: "go2-policy-demo", targets: ["Go2PolicyDemo"]),
    .executable(name: "go2-observe", targets: ["Go2Observe"]),
    .executable(name: "go2-hardware-bringup", targets: ["Go2HardwareBringup"]),
    .executable(name: "go2-network-bridge", targets: ["Go2NetworkBridge"]),
    .executable(name: "go2-walk-policy-demo", targets: ["Go2WalkPolicyDemo"]),
    .executable(name: "go2-walk-policy-real", targets: ["Go2WalkPolicyReal"]),
]
```

- [ ] **Step 2: Add the ten new library products**

Using the Edit tool, replace the closing `]` of the products array (the exact
text `.executable(name: "go2-walk-policy-real", targets: ["Go2WalkPolicyReal"]),\n]`)
with:

```swift
    .executable(name: "go2-walk-policy-real", targets: ["Go2WalkPolicyReal"]),
    // Exposed for external consumers (the go2-patrol template, and any future
    // one) that need the Go2 motion stack or the world sidecar without
    // depending on this package's internal target graph. Each of these
    // already builds today as an internal-only target — this makes no
    // behavior change, only visibility.
    .library(name: "RobotKitGo2", targets: ["RobotKitGo2"]),
    .library(name: "RobotKitROS2", targets: ["RobotKitROS2"]),
    .library(name: "RobotKitSim", targets: ["RobotKitSim"]),
    .library(name: "Go2WalkPolicy", targets: ["Go2WalkPolicy"]),
    .library(name: "Go2WalkPolicySim", targets: ["Go2WalkPolicySim"]),
    .library(name: "WorldModel", targets: ["WorldModel"]),
    .library(name: "WorldStoreCore", targets: ["WorldStoreCore"]),
    .library(name: "WorldProtos", targets: ["WorldProtos"]),
    .library(name: "RobotKitWorld", targets: ["RobotKitWorld"]),
    .library(name: "WorldServerCore", targets: ["WorldServerCore"]),
]
```

- [ ] **Step 3: Verify the manifest still parses and the package still builds**

Run: `swift build 2>&1 | tail -20`
Expected: `Build complete!` (or the same warnings that existed before this
change — no new errors). A `products` array change cannot itself break
compilation of existing targets, but this confirms the manifest is
syntactically valid and nothing was mistyped.

- [ ] **Step 4: Run the full test suite as a regression check**

Run: `swift test 2>&1 | tail -5`
Expected: `Test run with 354 tests in 2 suites passed` (the same count as
before this change — a products-array edit must not change test count or
outcome).

- [ ] **Step 5: Commit**

```bash
git add Package.swift
git commit -m "feat: expose Go2 motion stack and world sidecar as products

Ten targets that already build internally are now importable by an
external SPM consumer: RobotKitGo2, RobotKitROS2, RobotKitSim,
Go2WalkPolicy, Go2WalkPolicySim, WorldModel, WorldStoreCore,
WorldProtos, RobotKitWorld, WorldServerCore. No behavior change — this
only adds product visibility.

Needed by the go2-patrol Swift template, which depends on this package
via a revision pin."
```

---

### Task 2: Parameterize the walking policy's velocity command

**Files:**
- Create: `Sources/Go2WalkPolicy/Go2WalkPolicyVelocityCommand.swift`
- Modify: `Sources/Go2WalkPolicy/Go2WalkPolicyObservationBuilder.swift`
- Modify: `Sources/Go2WalkPolicySim/Go2WalkPolicySimRunner.swift`
- Test: `Tests/Go2WalkPolicyTests/Go2WalkPolicyVelocityCommandTests.swift`
- Test: `Tests/Go2WalkPolicyTests/Go2WalkPolicyObservationBuilderTests.swift` (add a case, existing file)
- Test: `Tests/Go2WalkPolicySimTests/Go2WalkPolicySimRunnerTests.swift` (add a case, existing file)

**Interfaces:**
- Consumes: `Go2WalkPolicyGaitCommand.raw`/`.scale` (existing statics, read but
  not modified — this task does not touch `Go2WalkPolicyGaitCommand.swift` at
  all, which is what keeps `Go2WalkPolicyGaitClock`'s existing reads of
  `.phase`/`.offset`/`.bound`/`.gaitFrequencyHz` completely unaffected).
- Produces: `Go2WalkPolicyVelocityCommand` (`forwardVelocity`,
  `lateralVelocity`, `yawVelocity`, `Float`; static `.trotForward` default);
  `Go2WalkPolicyObservationBuilder.buildStep(..., velocity:
  Go2WalkPolicyVelocityCommand = .trotForward)`;
  `Go2WalkPolicySimRunner.runEpisode(maxSteps:, velocity:
  Go2WalkPolicyVelocityCommand = .trotForward)`. Both new parameters are
  additive with defaults — every existing call site keeps compiling unchanged.

- [ ] **Step 1: Write the failing splice test**

Add to `Tests/Go2WalkPolicyTests/Go2WalkPolicyObservationBuilderTests.swift`
(the existing file already has one test; add this as a second):

```swift
@Test func buildStepSplicesTheVelocityCommandIntoTheFirstThreeCommandSlots() {
    let velocity = Go2WalkPolicyVelocityCommand(
        forwardVelocity: 1.0, lateralVelocity: 0.5, yawVelocity: 0.8)

    let step = Go2WalkPolicyObservationBuilder.buildStep(
        projectedGravity: (0, 0, 0),
        jointPositions: [Float](repeating: 0, count: 12),
        jointVelocities: [Float](repeating: 0, count: 12),
        lastClippedAction: [Float](repeating: 0, count: 12),
        secondToLastClippedAction: [Float](repeating: 0, count: 12),
        elapsedSeconds: 0,
        velocity: velocity)

    // scale[0..3] is [2.0, 2.0, 0.25] -- see Go2WalkPolicyGaitCommand.swift.
    #expect(abs(step[3] - 2.0) < 1e-4)  // 1.0 * 2.0
    #expect(abs(step[4] - 1.0) < 1e-4)  // 0.5 * 2.0
    #expect(abs(step[5] - 0.2) < 1e-4)  // 0.8 * 0.25

    // The remaining 12 command dims (gait shape) are untouched by velocity.
    let expectedTail = Array(Go2WalkPolicyGaitCommand.scaled[3...])
    #expect(Array(step[6..<18]) == expectedTail)
}
```

Also add, in the same file or a new
`Tests/Go2WalkPolicyTests/Go2WalkPolicyVelocityCommandTests.swift`:

```swift
import Testing

@testable import Go2WalkPolicy

@Test func trotForwardMatchesTheOriginalHardcodedValues() {
    // Go2WalkPolicyGaitCommand.raw[0...2] before this change was
    // [1.5, 0.0, 0.0] -- this is the literal cross-check that the new
    // default reproduces it, not an assertion taken on faith.
    #expect(Go2WalkPolicyVelocityCommand.trotForward.forwardVelocity == 1.5)
    #expect(Go2WalkPolicyVelocityCommand.trotForward.lateralVelocity == 0.0)
    #expect(Go2WalkPolicyVelocityCommand.trotForward.yawVelocity == 0.0)
}
```

- [ ] **Step 2: Run and confirm both fail to compile**

Run: `swift test --filter Go2WalkPolicyTests 2>&1 | tail -20`
Expected: FAIL — `cannot find type 'Go2WalkPolicyVelocityCommand' in scope`
and/or `argument 'velocity' ... extraneous`. Failing to compile is the
correct RED here; the type and parameter don't exist yet.

- [ ] **Step 3: Add `Go2WalkPolicyVelocityCommand`**

`Sources/Go2WalkPolicy/Go2WalkPolicyVelocityCommand.swift`:

```swift
/// The three command dimensions callers actually vary: forward/lateral
/// velocity and yaw rate. Everything else in the policy's 15-dim command
/// (gait frequency, phase/offset/bound, duty cycle, footswing height, body
/// pitch/roll, stance width/length, body height) stays fixed at the port's
/// validated trotting values in `Go2WalkPolicyGaitCommand` — this type
/// deliberately does not touch or duplicate those.
public struct Go2WalkPolicyVelocityCommand: Sendable, Equatable {
    public var forwardVelocity: Float
    public var lateralVelocity: Float
    public var yawVelocity: Float

    public init(forwardVelocity: Float = 1.5, lateralVelocity: Float = 0, yawVelocity: Float = 0) {
        self.forwardVelocity = forwardVelocity
        self.lateralVelocity = lateralVelocity
        self.yawVelocity = yawVelocity
    }

    /// Bit-identical to `Go2WalkPolicyGaitCommand.raw[0...2]` before this
    /// type existed -- go2-walk-policy-real's validated forward-only trot.
    public static let trotForward = Go2WalkPolicyVelocityCommand()
}
```

- [ ] **Step 4: Add the `velocity:` parameter to `buildStep`**

In `Sources/Go2WalkPolicy/Go2WalkPolicyObservationBuilder.swift`, change the
signature and the one line that built the command segment:

```swift
    public static func buildStep(
        projectedGravity: (Double, Double, Double), jointPositions: [Float], jointVelocities: [Float],
        lastClippedAction: [Float], secondToLastClippedAction: [Float], elapsedSeconds: Double,
        velocity: Go2WalkPolicyVelocityCommand = .trotForward
    ) -> [Float] {
        precondition(jointPositions.count == 12 && jointVelocities.count == 12)
        precondition(lastClippedAction.count == 12 && secondToLastClippedAction.count == 12)

        // Splice the caller's velocity into the command's first three slots;
        // the remaining 12 (gait shape) come from the fixed trotting
        // defaults, unchanged.
        let commandRaw =
            [velocity.forwardVelocity, velocity.lateralVelocity, velocity.yawVelocity]
            + Array(Go2WalkPolicyGaitCommand.raw.dropFirst(3))
        let commandScaled = zip(commandRaw, Go2WalkPolicyGaitCommand.scale).map(*)

        let jointPosDelta = zip(jointPositions, Go2WalkPolicyAction.defaultJointPositions)
            .map { ($0 - $1) * obsScaleDofPos }
        let jointVelScaled = jointVelocities.map { $0 * obsScaleDofVel }
        let clockInputs = Go2WalkPolicyGaitClock.clockInputs(
            elapsedSeconds: elapsedSeconds, gaitFrequencyHz: Go2WalkPolicyGaitCommand.gaitFrequencyHz)

        var step: [Float] = []
        step.reserveCapacity(Go2WalkPolicyObservationHistory.stepDimension)
        step.append(Float(projectedGravity.0))
        step.append(Float(projectedGravity.1))
        step.append(Float(projectedGravity.2))
        step.append(contentsOf: commandScaled)
        step.append(contentsOf: jointPosDelta)
        step.append(contentsOf: jointVelScaled)
        step.append(contentsOf: lastClippedAction)
        step.append(contentsOf: secondToLastClippedAction)
        step.append(contentsOf: clockInputs)
        precondition(step.count == Go2WalkPolicyObservationHistory.stepDimension)
        return step
    }
```

Only the `velocity:` parameter and the `commandRaw`/`commandScaled` lines are
new; every other line is unchanged from before this task, including the
`Go2WalkPolicyGaitClock.clockInputs` call, which still reads
`Go2WalkPolicyGaitCommand.gaitFrequencyHz` directly.

- [ ] **Step 5: Run and confirm both new tests pass**

Run: `swift test --filter Go2WalkPolicyTests 2>&1 | tail -20`
Expected: PASS, all tests in the target.

- [ ] **Step 6: Run the pre-existing test in the same file and confirm it still passes unchanged**

Run: `swift test --filter buildStepPlacesEverySegmentAtItsDocumentedOffset 2>&1 | tail -10`
Expected: PASS. This test calls `buildStep` with no `velocity` argument, so
it exercises the `.trotForward` default — this is the actual proof that
omitting the parameter reproduces the old behavior exactly, not merely an
assertion in a comment.

- [ ] **Step 7: Thread the parameter through `Go2WalkPolicySimRunner`**

In `Sources/Go2WalkPolicySim/Go2WalkPolicySimRunner.swift`, change
`runEpisode`'s signature and its one `buildStep` call:

```swift
    public func runEpisode(
        maxSteps: Int, velocity: Go2WalkPolicyVelocityCommand = .trotForward
    ) -> Go2WalkPolicySimResult {
```

and inside the loop, change:

```swift
            let observation = Go2WalkPolicyObservationBuilder.buildStep(
                projectedGravity: gravity, jointPositions: mujocoQ, jointVelocities: mujocoDq,
                lastClippedAction: lastClipped, secondToLastClippedAction: secondToLastClipped,
                elapsedSeconds: Double(step) * Self.controlPeriodSeconds, velocity: velocity)
```

(adding only `, velocity: velocity` to the existing call).

- [ ] **Step 8: Write the failing steering test**

Add to `Tests/Go2WalkPolicySimTests/Go2WalkPolicySimRunnerTests.swift`:

```swift
@Test func nonZeroYawVelocityCurvesTheTrajectory() throws {
    let searchDirs = [
        FileManager.default.currentDirectoryPath + "/.cache/mujoco_menagerie",
        NSHomeDirectory() + "/.cache/mujoco_menagerie",
    ]
    guard let scene = Go2SimModel.resolveScene(searchDirs: searchDirs) else {
        Issue.record("Menagerie Go2 model not found in \(searchDirs) — fetch it per README before running this test")
        return
    }
    let modelXMLPath = try Go2SimModel.writeWrapper(besideScene: scene)

    // Two fresh runners, not one runner run twice: reset() alone is not
    // proven equivalent to a freshly constructed simulator, and this test
    // should not depend on that.
    let straight = try Go2WalkPolicySimRunner(modelXMLPath: modelXMLPath)
    let turning = try Go2WalkPolicySimRunner(modelXMLPath: modelXMLPath)

    // 200 steps (4s of sim time at 50Hz) -- short enough to run quickly,
    // long enough for a sustained yaw command to visibly curve the path.
    _ = straight.runEpisode(maxSteps: 200)
    _ = turning.runEpisode(
        maxSteps: 200,
        velocity: Go2WalkPolicyVelocityCommand(forwardVelocity: 1.0, yawVelocity: 0.8))

    // Go2WalkPolicySimResult only reports forward (x) displacement; lateral
    // curving shows up in y, which needs the simulator's own accessor.
    // Both runners started at the same origin (Go2Simulator's own reset
    // pose), so comparing final y positions directly is valid.
    let straightY = abs(straight.simulatorForTesting.baseHorizontalPosition.y)
    let turningY = abs(turning.simulatorForTesting.baseHorizontalPosition.y)

    #expect(
        turningY > straightY + 0.05,
        "yaw command did not measurably curve the path: straight |y|=\(straightY), turning |y|=\(turningY)"
    )
}
```

This test needs a way to read the simulator's final position after
`runEpisode` returns, which `Go2WalkPolicySimResult` does not expose today
(it only has `forwardDisplacementMeters`/`fell`/`stepsRun`). Add a
test-only accessor rather than widening the public result type for one
test's sake:

In `Sources/Go2WalkPolicySim/Go2WalkPolicySimRunner.swift`, add:

```swift
    #if DEBUG
    /// Test-only escape hatch to the underlying simulator's live state.
    /// Not part of the type's real public contract -- callers should use
    /// `Go2WalkPolicySimResult` for anything that isn't a test.
    public var simulatorForTesting: Go2Simulator { simulator }
    #endif
```

- [ ] **Step 9: Run it and confirm it fails for the right reason (or skips)**

Run: `swift test --filter nonZeroYawVelocityCurvesTheTrajectory 2>&1 | tail -20`
Expected: either PASS immediately (if step 7's threading already makes this
correct — plausible, since steps 3/4/7 together should already be
sufficient) or a compile error if `simulatorForTesting` was mistyped. If the
Menagerie model isn't present in this environment, expect the graceful skip
message instead of a failure — that is not this task's problem to fix.

If it compiles but the assertion fails (turning didn't curve more than
straight), do not adjust the assertion's threshold to make it pass — that
would hide a real problem. Instead check with `print` that
`turning`'s velocity argument is actually reaching `buildStep` (a
threading mistake in Step 7 is the likely cause).

- [ ] **Step 10: Run the full existing suite as the final regression check**

Run: `swift test 2>&1 | tail -10`
Expected: every test that existed before this task still passes, plus the
new ones from this task. The exact total will be higher than the 354 baseline
from Task 1 (this task adds tests) — what matters is zero *failures*, not a
specific count.

- [ ] **Step 11: Commit**

```bash
git add Sources/Go2WalkPolicy/Go2WalkPolicyVelocityCommand.swift \
        Sources/Go2WalkPolicy/Go2WalkPolicyObservationBuilder.swift \
        Sources/Go2WalkPolicySim/Go2WalkPolicySimRunner.swift \
        Tests/Go2WalkPolicyTests/Go2WalkPolicyObservationBuilderTests.swift \
        Tests/Go2WalkPolicyTests/Go2WalkPolicyVelocityCommandTests.swift \
        Tests/Go2WalkPolicySimTests/Go2WalkPolicySimRunnerTests.swift
git commit -m "feat: make the walking policy's velocity command injectable

Go2WalkPolicyGaitCommand's velocity dimensions (forward/lateral/yaw)
were a hardcoded static, explicitly marked not exposed. Neither
go2-walk-policy-real nor Go2WalkPolicySimRunner could steer at all.

Go2WalkPolicyVelocityCommand is new and additive; buildStep and
runEpisode both gain a defaulted velocity: parameter whose default
(.trotForward) reproduces the old hardcoded values exactly.
go2-walk-policy-real's call site needs no change and its existing test
(buildStepPlacesEverySegmentAtItsDocumentedOffset) is the regression
proof, unmodified. Go2WalkPolicyGaitCommand itself is untouched, which
is what keeps Go2WalkPolicyGaitClock's existing static reads
unaffected.

nonZeroYawVelocityCurvesTheTrajectory is the actual proof this works,
not just that the numbers changed: two fresh sim runs, one with a yaw
command, confirm the commanded one's path measurably curves relative
to the straight one's."
```

---

### Task 3: Push `world-sidecar` to `origin`

**Files:** none — this task is entirely git operations, no source changes.

**Interfaces:**
- Consumes: the commits produced by Task 1 and Task 2 (this task pushes the
  branch tip including both).
- Produces: the `world-sidecar` branch present on `origin`, at a commit SHA
  that Task 4 (and later, the `go2-patrol` template's `Package.swift`) will
  pin via `revision:`.

- [ ] **Step 1: Confirm why a plain push fails**

Run: `git push origin world-sidecar 2>&1 | tail -5`
Expected: FAIL with `Permission denied (publickey)` — `origin` is configured
as `git@github.com:wendylabsinc/swift-mujoco.git` (SSH), and this sandboxed
environment has no SSH key access. This step exists so the failure is
observed and understood, not assumed.

- [ ] **Step 2: Confirm `gh`'s HTTPS auth is available**

Run: `gh auth status 2>&1 | head -5`
Expected: `Logged in to github.com account ...` with `Git operations
protocol: https`. This is the credential path Step 3 uses.

- [ ] **Step 3: Push over HTTPS explicitly, without changing `origin`**

```bash
git push https://github.com/wendylabsinc/swift-mujoco.git world-sidecar:world-sidecar
```

Expected: succeeds, printing a line like
`* [new branch]      world-sidecar -> world-sidecar` (or a fast-forward
update if the branch already exists remotely from a prior attempt). `gh`'s
git credential helper supplies the token for this HTTPS URL; `origin`
itself is untouched — confirm with `git remote -v` afterward and expect the
unchanged `git@github.com:...` SSH URL.

If this fails with a 403 or permission error rather than an auth prompt,
stop and report it — that means the authenticated account lacks push access
to `wendylabsinc/swift-mujoco`, which is a permissions question for the
human, not something to work around.

- [ ] **Step 4: Verify the branch is present remotely at the right commit**

```bash
git ls-remote https://github.com/wendylabsinc/swift-mujoco.git world-sidecar
```

Expected: prints the same SHA as `git rev-parse world-sidecar` run locally.
Record this SHA — Task 3 and the `go2-patrol` template's `Package.swift`
both pin to it via `revision:`.

---

### Task 4: External resolution smoke test

**Files:**
- Create (scratch, outside this repo): `/tmp/swift-mujoco-resolve-check/Package.swift`

**Interfaces:**
- Consumes: the ten products from Task 1 and the parameterized command from
  Task 2, at the commit pushed in Task 3.
- Produces: a pass/fail answer to the actual question Plan 2 depends on —
  can an external package resolve and import these products at all. Nothing
  from this task is kept; it's thrown away once it passes.

- [ ] **Step 1: Write a throwaway consumer package**

```bash
mkdir -p /tmp/swift-mujoco-resolve-check/Sources/resolve-check
```

`/tmp/swift-mujoco-resolve-check/Package.swift` — replace `<SHA>` with the
exact commit SHA recorded in Task 3, Step 4:

```swift
// swift-tools-version: 6.3
import PackageDescription

let package = Package(
    name: "resolve-check",
    platforms: [.macOS(.v26)],
    dependencies: [
        .package(url: "https://github.com/wendylabsinc/swift-mujoco.git", revision: "<SHA>"),
    ],
    targets: [
        .executableTarget(
            name: "resolve-check",
            dependencies: [
                .product(name: "RobotKitGo2", package: "swift-mujoco"),
                .product(name: "RobotKitROS2", package: "swift-mujoco"),
                .product(name: "RobotKitSim", package: "swift-mujoco"),
                .product(name: "Go2WalkPolicy", package: "swift-mujoco"),
                .product(name: "Go2WalkPolicySim", package: "swift-mujoco"),
                .product(name: "WorldModel", package: "swift-mujoco"),
                .product(name: "WorldStoreCore", package: "swift-mujoco"),
                .product(name: "WorldProtos", package: "swift-mujoco"),
                .product(name: "RobotKitWorld", package: "swift-mujoco"),
                .product(name: "WorldServerCore", package: "swift-mujoco"),
            ]
        ),
    ]
)
```

`/tmp/swift-mujoco-resolve-check/Sources/resolve-check/main.swift`:

```swift
import RobotKitGo2
import RobotKitROS2
import RobotKitSim
import Go2WalkPolicy
import Go2WalkPolicySim
import WorldModel
import WorldStoreCore
import WorldProtos
import RobotKitWorld
import WorldServerCore

print("all ten products imported successfully")
```

- [ ] **Step 2: Run it and confirm it fails before the push (sanity check on the check itself)**

This step only applies if Task 3 has not yet completed when this is run; if
Task 3 already succeeded, skip directly to Step 3 — there is nothing to
observe failing.

- [ ] **Step 3: Resolve and build**

```bash
cd /tmp/swift-mujoco-resolve-check
swift build 2>&1 | tail -30
```

Expected: `Build complete!` and running `.build/debug/resolve-check` prints
`all ten products imported successfully`. If any single product fails to
resolve or import, the error names which one — fix the corresponding
product declaration from Task 1 (most likely cause: a typo in a target name,
or a missing library wrapper for a target that has its own unexposed
internal dependencies) and re-run this step.

- [ ] **Step 4: Clean up the scratch package**

```bash
rm -rf /tmp/swift-mujoco-resolve-check
```

Nothing from this task is committed anywhere — it exists only to prove Tasks
1 and 2 actually unblock Plan 2.

---

## Done when

- `Package.swift` has all ten new `.library(...)` entries, committed.
- `Go2WalkPolicyGaitCommand` is injectable, `go2-walk-policy-real`'s call site
  is unchanged, and the full test suite still passes with the same count as
  before this plan started.
- `swift build` and `swift test` both pass with no new failures.
- `world-sidecar` is present on `origin` (verified via `git ls-remote`).
- The scratch resolution check in Task 4 builds and runs successfully against
  the pushed revision, then is deleted.

## Follow-on

Blocked on this plan: `2026-08-10-go2-patrol-template.md`, which pins
`swift-mujoco` to the SHA recorded in Task 3 and builds `PatrolCore` /
`patrol-sim` / `patrol-real` against it.
