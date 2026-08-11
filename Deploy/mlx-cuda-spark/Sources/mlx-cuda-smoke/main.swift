// Deploy/mlx-cuda-spark/Sources/mlx-cuda-smoke/main.swift
//
// The smallest program that proves MLX is really running on the Spark's GPU
// through the CUDA backend, rather than silently falling back to the CPU or
// linking but never dispatching. See docs/mlx-cuda-spark-spike.md.
//
// It does three things, in order of how much they prove:
//
//  1. Prints the default device. On a CUDA build this is `gpu`; on a CPU-only
//     Linux build of mlx-swift the GPU backend is compiled out entirely.
//  2. Runs a matmul with an exactly-representable answer. ones(n,n) @
//     (2*ones(n,n)) is exactly 2n in every cell, and 2n is small enough to be
//     exact in Float32, so any wrong answer is a real bug and not rounding.
//     It is forced onto `.gpu` explicitly so a CPU fallback cannot pass.
//  3. Runs the same matmul on `.cpu` and compares. Agreement between the two
//     backends is what rules out "the GPU ran and produced garbage".
import Foundation
import MLX

func emit(_ message: String) {
    print(message)
    fflush(stdout)
}

emit("mlx-cuda-smoke: starting")
emit("mlx-cuda-smoke: default device = \(Device.defaultDevice())")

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
    emit("mlx-cuda-smoke: FAIL")
    exit(1)
}

emit("mlx-cuda-smoke: OK — MLX dispatched a matmul to the GPU and it agreed with the CPU")
