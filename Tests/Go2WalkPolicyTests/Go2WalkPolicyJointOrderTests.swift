import RobotKitGo2
import Testing

@testable import Go2WalkPolicy

@Test func toUnitreeOrderMatchesTheActualNameArrays() {
    // The strongest possible test for this: permute mujocoOrder's OWN
    // names and check the result equals unitreeOrder's names exactly --
    // not a hand-derived expectation, the source of truth itself.
    let permutedNames = Go2WalkPolicyJointOrder.toUnitreeOrder(Go2JointMap.mujocoOrder.names)
    #expect(permutedNames == Go2JointMap.unitreeOrder.names)
}

@Test func toMujocoOrderMatchesTheActualNameArrays() {
    let permutedNames = Go2WalkPolicyJointOrder.toMujocoOrder(Go2JointMap.unitreeOrder.names)
    #expect(permutedNames == Go2JointMap.mujocoOrder.names)
}

@Test func roundTripsBackToTheOriginal() {
    let original = Go2JointMap.mujocoOrder.names
    let roundTripped = Go2WalkPolicyJointOrder.toMujocoOrder(Go2WalkPolicyJointOrder.toUnitreeOrder(original))
    #expect(roundTripped == original)
}
