// Deploy/mlx-cuda-spark/Sources/mlx-cuda-smoke/main.swift
//
// Proves, on the DGX Spark, that MLX is really running on the GPU through
// mlx-swift's CUDA backend — and then trains a small MLP on it.
// See docs/mlx-cuda-spark-spike.md.
//
// Four phases, in increasing order of what they prove:
//
//  1. Identity. Prints MLX's default device. On a CUDA build that is `gpu`; a
//     CPU-only Linux build of mlx-swift compiles the GPU backend out entirely,
//     so it cannot report `gpu`.
//  2. Correctness. ones(n,n) @ (2*ones(n,n)) is exactly 2n in every cell, and
//     2n is exact in Float32, so a wrong answer is a real bug and not rounding.
//     Run on `.gpu` and on `.cpu` and compared elementwise — agreement rules
//     out "the GPU ran and produced garbage".
//  3. Driver engagement. This is the step that cannot be faked by a silent CPU
//     fallback: after the GPU matmul, the process's own open file descriptors
//     are listed and any `/dev/nvidia*` node is reported. The CUDA driver opens
//     those when a context is created, and nothing else in this program would.
//     A CPU fallback leaves that list empty.
//  4. Training. A small supervised regression: a 3-layer MLP fit to a fixed
//     nonlinear target with Adam on synthetic data. The evidence that it
//     trained is the loss curve, not the exit code, so the loss is printed on a
//     fixed schedule and the first/last values are restated at the end.
import Foundation
import MLX
import MLXNN
import MLXOptimizers

// Not `print` + `fflush(stdout)`. Two reasons, and the second is a hard error:
//
//  - Buffering. This runs as a container entrypoint, so stdout is a pipe, and a
//    pipe is block-buffered. A crash mid-run would lose everything written so
//    far — exactly the output that would tell you where it died.
//  - Swift 6 concurrency. On Linux, glibc's `stdout` is an ordinary mutable
//    global, so touching it does not compile under this package's language mode:
//    "error: reference to var 'stdout' is not concurrency-safe because it
//    involves shared mutable state". It builds fine on Darwin, where `stdout` is
//    imported differently — so this is a Linux-only failure that a macOS build
//    will not catch.
//
// `FileHandle.standardOutput.write` is unbuffered and has neither problem.
func emit(_ message: String) {
    FileHandle.standardOutput.write(Data((message + "\n").utf8))
}

func fail(_ message: String) -> Never {
    emit("mlx-cuda-smoke: FAIL — \(message)")
    exit(1)
}

/// Seconds of wall clock spent producing `body`'s arrays, with the MLX graph
/// forced to materialise before the clock stops. Without the `eval` this would
/// time only the construction of a lazy graph, which is approximately free on
/// any backend and would make the CPU and the GPU look identical.
func timed(_ body: () -> [MLXArray]) -> Double {
    let start = Date()
    let outputs = body()
    eval(outputs)
    return Date().timeIntervalSince(start)
}

// MARK: - Phase 1: identity

emit("mlx-cuda-smoke: starting")
emit("mlx-cuda-smoke: default device = \(Device.defaultDevice())")

// MARK: - Phase 2: correctness

let n = 512
let a = MLXArray.ones([n, n])
let b = MLXArray.ones([n, n]) * 2

let onGPU = matmul(a, b, stream: .gpu)
let onCPU = matmul(a, b, stream: .cpu)
// `MLX.eval` forces MLX's lazy compute graph to be materialised. It is not
// code evaluation — it takes MLXArrays, not source — so it carries none of the
// injection risk the name suggests. Without it the matmuls never dispatch and
// this program would time nothing and prove nothing.
eval(onGPU, onCPU)

let gpuValue = onGPU[0, 0].item(Float.self)
let cpuValue = onCPU[0, 0].item(Float.self)
let expected = Float(2 * n)

emit("mlx-cuda-smoke: gpu matmul[0,0] = \(gpuValue)")
emit("mlx-cuda-smoke: cpu matmul[0,0] = \(cpuValue)")
emit("mlx-cuda-smoke: expected        = \(expected)")

// Compare the whole array, not just one cell: a backend that only writes the
// first row would pass a [0,0] check.
let maxDifference = (onGPU - onCPU).abs().max().item(Float.self)
emit("mlx-cuda-smoke: max |gpu - cpu| = \(maxDifference)")

guard gpuValue == expected, cpuValue == expected, maxDifference == 0 else {
    fail("matmul disagreed with the exact expected value")
}
emit("mlx-cuda-smoke: OK — MLX dispatched a matmul to the GPU and it agreed with the CPU")

// MARK: - Phase 3: driver engagement

// The load-bearing check. `Device.defaultDevice()` reports what MLX was *built*
// with; this reports what the process is actually *holding*. libcuda opens
// /dev/nvidiactl and /dev/nvidia<N> (and /dev/nvidia-uvm for unified memory) as
// a side effect of creating a context, which only happens if work was really
// submitted to the driver. Nothing else in this program opens a device node, so
// an empty list here means the "GPU" matmul above ran on the CPU.
func nvidiaDeviceNodesOpen() -> [String] {
    let fdDirectory = "/proc/self/fd"
    guard let entries = try? FileManager.default.contentsOfDirectory(atPath: fdDirectory) else {
        return []
    }
    var nodes = Set<String>()
    for entry in entries {
        let target = try? FileManager.default.destinationOfSymbolicLink(
            atPath: "\(fdDirectory)/\(entry)")
        if let target, target.hasPrefix("/dev/nvidia") {
            nodes.insert(target)
        }
    }
    return nodes.sorted()
}

let deviceNodes = nvidiaDeviceNodesOpen()
emit("mlx-cuda-smoke: nvidia device nodes open by this process = \(deviceNodes)")

// Same idea one level up: the CUDA user-mode driver has to be mapped into this
// address space. Reported rather than asserted — it is corroboration, whereas
// the device nodes are the proof.
func cudaLibrariesMapped() -> [String] {
    guard let maps = try? String(contentsOfFile: "/proc/self/maps", encoding: .utf8) else {
        return []
    }
    var libraries = Set<String>()
    for line in maps.split(separator: "\n") {
        guard let path = line.split(separator: " ").last, path.hasPrefix("/") else { continue }
        let name = String(path.split(separator: "/").last ?? "")
        if name.hasPrefix("libcuda.") || name.hasPrefix("libcudart.")
            || name.hasPrefix("libcublas.") || name.hasPrefix("libnvrtc.")
        {
            libraries.insert(name)
        }
    }
    return libraries.sorted()
}
emit("mlx-cuda-smoke: cuda libraries mapped = \(cudaLibrariesMapped())")

// A throughput comparison, as a third independent signal. A 4096³ matmul is
// ~137 GFLOP; a CPU doing that in the same wall time as a GB10 would be
// extraordinary, so a speedup near 1.0 is itself a fallback warning.
let big = 4096
let x1 = MLXArray.ones([big, big])
let x2 = MLXArray.ones([big, big])
// Warm-up: the first GPU dispatch pays for context creation and JIT, which
// would otherwise be charged to the measurement.
eval(matmul(x1, x2, stream: .gpu))
let gpuSeconds = timed { [matmul(x1, x2, stream: .gpu)] }
let cpuSeconds = timed { [matmul(x1, x2, stream: .cpu)] }
emit(
    String(
        format: "mlx-cuda-smoke: %d^3 matmul — gpu %.3fs, cpu %.3fs, speedup %.1fx",
        big, gpuSeconds, cpuSeconds, cpuSeconds / max(gpuSeconds, 1e-9)))

guard !deviceNodes.isEmpty else {
    fail("no /dev/nvidia* node is open — MLX did not touch the CUDA driver")
}
emit("mlx-cuda-smoke: OK — the CUDA driver is engaged by this process")

// MARK: - Phase 4: training

// A deliberately small supervised problem, sized to run in seconds to low
// minutes rather than to benchmark anything. The target is a fixed nonlinear
// function of the inputs, so there is a real signal to learn and a
// nonzero-but-decreasing loss is meaningful.
let inputDimensions = 32
let hidden = 1024
let batch = 8192
let steps = 2000
let reportEvery = 100

MLXRandom.seed(0)

let model = Sequential {
    Linear(inputDimensions, hidden)
    ReLU()
    Linear(hidden, hidden)
    ReLU()
    Linear(hidden, 1)
}
eval(model)

// The function the network has to discover. Fixed random projections through a
// sine and a product term: smooth, nonlinear, and not expressible by a linear
// model.
let projectionA = MLXRandom.normal([inputDimensions])
let projectionB = MLXRandom.normal([inputDimensions])

// The projections are passed in rather than captured: top-level `let`s are
// MainActor-isolated, and `MLXArray` is not `Sendable`, so a nonisolated
// function may not reach out and touch them.
func syntheticBatch(_ projectionA: MLXArray, _ projectionB: MLXArray) -> (MLXArray, MLXArray) {
    let inputs = MLXRandom.normal([batch, inputDimensions])
    let u = (inputs * projectionA).sum(axis: 1)
    let v = (inputs * projectionB).sum(axis: 1)
    let targets = (MLX.sin(u) + 0.5 * u * v / Float(inputDimensions)).reshaped([batch, 1])
    return (inputs, targets)
}

func loss(model: Sequential, inputs: MLXArray, targets: MLXArray) -> MLXArray {
    mseLoss(predictions: model(inputs), targets: targets, reduction: .mean)
}

let lossAndGrad = valueAndGrad(model: model, loss)
let optimizer = Adam(learningRate: 1e-3)

emit(
    "mlx-cuda-smoke: training — MLP \(inputDimensions)->\(hidden)->\(hidden)->1, "
        + "Adam(1e-3), batch \(batch), \(steps) steps")

var firstLoss = Float.nan
var lastLoss = Float.nan
let trainingStart = Date()

for step in 1 ... steps {
    let (inputs, targets) = syntheticBatch(projectionA, projectionB)
    let (lossValue, gradients) = lossAndGrad(model, inputs, targets)
    optimizer.update(model: model, gradients: gradients)
    // Materialise the parameters and the optimizer state every step. Without
    // this the lazy graph grows without bound and the whole run would evaluate
    // in one burst at the end, which is both slower and unloggable.
    eval(model, optimizer)

    let value = lossValue.item(Float.self)
    if step == 1 { firstLoss = value }
    lastLoss = value

    guard value.isFinite else {
        fail("loss diverged to \(value) at step \(step)")
    }

    if step == 1 || step % reportEvery == 0 {
        emit(
            String(
                format: "mlx-cuda-smoke: step %5d  loss %.6f  (%.1fs elapsed)",
                step, value, Date().timeIntervalSince(trainingStart)))
    }
}

let trainingSeconds = Date().timeIntervalSince(trainingStart)
emit(
    String(
        format: "mlx-cuda-smoke: training done — %d steps in %.1fs (%.1f steps/s)",
        steps, trainingSeconds, Double(steps) / max(trainingSeconds, 1e-9)))
emit(String(format: "mlx-cuda-smoke: loss %.6f -> %.6f", firstLoss, lastLoss))
emit("mlx-cuda-smoke: mlx memory = \(Memory.snapshot())")

// The loss going down is the claim, so assert it rather than leaving it to the
// reader: a run that trains nothing must exit non-zero.
guard lastLoss < firstLoss else {
    fail("loss did not decrease (\(firstLoss) -> \(lastLoss))")
}

emit("mlx-cuda-smoke: OK — trained an MLP on the Spark's GPU and the loss went down")
