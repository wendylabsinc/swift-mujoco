import Testing

@testable import RobotKitTraining

// Grouped in a suite (rather than top-level `@Test func`s) because the
// scaling behavior under test — angular velocity ×0.25, joint velocity
// ×0.05, everything else unscaled — already has same-named top-level
// `@Test func`s in `Go2TrainingObservationTests.swift` (that file predates
// this task and must not change). Top-level Swift Testing functions share
// one namespace per module, so identical names would be an "invalid
// redeclaration" compile error; nesting these as instance methods of a
// suite type scopes them separately with no behavior difference.
struct Go2PolicyScalingTests {
    @Test func angularVelocitySegmentIsScaledByAQuarter() {
        var raw = [Float](repeating: 0, count: 45)
        raw[0] = 4.0
        raw[1] = -4.0
        raw[2] = 8.0
        let scaled = Go2PolicyScaling.scaleObservation(raw)
        #expect(scaled[0] == 1.0)
        #expect(scaled[1] == -1.0)
        #expect(scaled[2] == 2.0)
    }

    @Test func jointVelocitySegmentIsScaledByOneTwentieth() {
        var raw = [Float](repeating: 0, count: 45)
        for i in 21..<33 { raw[i] = 2.0 }
        let scaled = Go2PolicyScaling.scaleObservation(raw)
        for i in 21..<33 {
            #expect(abs(scaled[i] - 0.1) < 1e-6)
        }
    }

    @Test func remainingSegmentsPassThroughUnscaled() {
        var raw = [Float](repeating: 0, count: 45)
        for i in 3..<21 { raw[i] = 7.0 }
        for i in 33..<45 { raw[i] = 7.0 }
        let scaled = Go2PolicyScaling.scaleObservation(raw)
        for i in 3..<21 { #expect(scaled[i] == 7.0) }
        for i in 33..<45 { #expect(scaled[i] == 7.0) }
    }
}
