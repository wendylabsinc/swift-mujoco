// Tests/RobotKitGo2Tests/StandControllerTests.swift
import RobotKit
import Testing

@testable import RobotKitGo2

@Test func standControllerCommandsTheDefaultPose() {
    var controller = StandController()
    let action = controller.act(observation: [Float](repeating: 0, count: 45))
    #expect(action.count == Go2Adapter.jointCount)
    #expect(action.allSatisfy { $0 == 0 })
}
