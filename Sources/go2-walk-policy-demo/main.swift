// Sources/go2-walk-policy-demo/main.swift
import Foundation
import Go2WalkPolicySim
import RobotKitSim

// Demo-only: runs the ported policy in sim and prints the outcome. The
// actual pass/fail proof is Go2WalkPolicySimRunnerTests, not this binary --
// this exists for a human to watch/confirm visually.

// Mirrors go2-policy-demo's own model-path resolution
// (Sources/go2-policy-demo/main.swift:54-71) exactly.
let searchDirs = [
    FileManager.default.currentDirectoryPath + "/.cache/mujoco_menagerie",
    NSHomeDirectory() + "/.cache/mujoco_menagerie",
]
guard let scene = Go2SimModel.resolveScene(searchDirs: searchDirs) else {
    print("""
        [go2-walk-policy-demo] Menagerie Go2 not found in \(searchDirs).
        Fetch it with:
          git clone --depth 1 --filter=blob:none --sparse \\
            https://github.com/google-deepmind/mujoco_menagerie .cache/mujoco_menagerie
          git -C .cache/mujoco_menagerie sparse-checkout add unitree_go2
        """)
    exit(2)
}
let modelXMLPath = try Go2SimModel.writeWrapper(besideScene: scene)
print("[go2-walk-policy-demo] model: \(modelXMLPath)")

let runner = try Go2WalkPolicySimRunner(modelXMLPath: modelXMLPath)
let result = await runner.runEpisode(maxSteps: 500)

print("[go2-walk-policy-demo] ran \(result.stepsRun) steps")
print("[go2-walk-policy-demo] forward displacement: \(result.forwardDisplacementMeters)m")
print("[go2-walk-policy-demo] fell: \(result.fell)")
if !result.fell && result.forwardDisplacementMeters >= 1.0 {
    print("[go2-walk-policy-demo] SUCCESS: walked >= 1m without falling")
} else {
    print("[go2-walk-policy-demo] did not reach the 1m target without falling")
}
