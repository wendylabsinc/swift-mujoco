import Testing

@testable import Go2WalkPolicy

@Test func trotSyncsDiagonalPairsOppositeTheOtherPair() {
    // At t=0, gaitIndex=0: FL = 0+0.5+0+0=0.5, FR = 0, RL = 0, RR = 0.5.
    let phases = Go2WalkPolicyGaitClock.footPhases(elapsedSeconds: 0, gaitFrequencyHz: 3.0)
    #expect(abs(phases[0] - 0.5) < 1e-5)  // FL
    #expect(abs(phases[1] - 0.0) < 1e-5)  // FR
    #expect(abs(phases[2] - 0.0) < 1e-5)  // RL
    #expect(abs(phases[3] - 0.5) < 1e-5)  // RR
}

@Test func gaitIndexWrapsEveryPeriod() {
    // At gaitFrequencyHz=3, one full period is 1/3 second.
    let atStart = Go2WalkPolicyGaitClock.footPhases(elapsedSeconds: 0, gaitFrequencyHz: 3.0)
    let onePeriodLater = Go2WalkPolicyGaitClock.footPhases(elapsedSeconds: 1.0 / 3.0, gaitFrequencyHz: 3.0)
    for (a, b) in zip(atStart, onePeriodLater) {
        #expect(abs(a - b) < 1e-4)
    }
}
