import Foundation
import Testing

@testable import Go2WalkPolicy

@Test func uprightIsNotFallen() {
    // -projectedGravity.z == 1 -- perfectly upright.
    #expect(!Go2WalkPolicyFallDetector.isFallen(projectedGravity: (0, 0, -1)))
}

@Test func exactlyAtFortyFiveDegreesIsNotFallen() {
    // -projectedGravity.z == cos(45 deg) exactly == uprightThreshold -- the
    // comparison is strict (`<`), so this boundary value itself must not
    // trigger, only values strictly past it.
    let boundary = -Go2WalkPolicyFallDetector.uprightThreshold
    #expect(!Go2WalkPolicyFallDetector.isFallen(projectedGravity: (0, 0, boundary)))
}

@Test func justPastFortyFiveDegreesIsFallen() {
    // Tilted slightly MORE than 45 degrees: -projectedGravity.z drops just
    // below uprightThreshold, i.e. projectedGravity.z rises just above
    // -uprightThreshold.
    let justPast = -Go2WalkPolicyFallDetector.uprightThreshold + 0.01
    #expect(Go2WalkPolicyFallDetector.isFallen(projectedGravity: (0, 0, justPast)))
}

@Test func justShortOfFortyFiveDegreesIsNotFallen() {
    // Tilted slightly LESS than 45 degrees: -projectedGravity.z stays just
    // above uprightThreshold, i.e. projectedGravity.z stays just below
    // -uprightThreshold.
    let justShort = -Go2WalkPolicyFallDetector.uprightThreshold - 0.01
    #expect(!Go2WalkPolicyFallDetector.isFallen(projectedGravity: (0, 0, justShort)))
}

@Test func fullyInvertedIsFallen() {
    // -projectedGravity.z == -1 -- upside down.
    #expect(Go2WalkPolicyFallDetector.isFallen(projectedGravity: (0, 0, 1)))
}
