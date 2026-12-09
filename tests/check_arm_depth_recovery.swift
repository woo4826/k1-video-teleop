import Foundation
import simd

@main
struct ArmDepthRecoveryChecks {
    static func main() {
        let shoulder = SIMD3<Float>(-0.20, 0, -1.8)
        let elbow = SIMD3<Float>(-0.45, 0, -1.8)
        let bentWrist = SIMD3<Float>(-0.60, 0.18, -1.8)
        let length = simd_distance(elbow, bentWrist)
        let straightWrist = elbow + SIMD3(-length, 0, 0)
        let measured: [SIMD3<Float>?] = [shoulder, elbow, bentWrist]
        let missingWrist: [SIMD3<Float>?] = [shoulder, elbow, nil]
        let ray = CameraRay(origin: .zero, direction: simd_normalize(straightWrist))
        var recovery = ArmDepthRecovery()
        let seeded = recovery.resolve(measured: measured, rays: [nil, nil, nil], timestamp: 1)
        precondition(seeded.estimated == [false, false, false])

        let recovered = recovery.resolve(measured: missingWrist, rays: [nil, nil, ray], timestamp: 1.10)
        precondition(recovered.estimated == [false, false, true])
        let wrist = recovered.positions[2]!
        precondition(abs(simd_distance(elbow, wrist) - length) < 0.001)
        let cosine = simd_dot(simd_normalize(shoulder - elbow), simd_normalize(wrist - elbow))
        precondition(cosine < -0.96, "the recovered wrist should extend the arm")

        let missing2D = recovery.resolve(measured: missingWrist, rays: [nil, nil, nil], timestamp: 1.12)
        precondition(missing2D.positions[2] == nil)
        let expired = recovery.resolve(measured: missingWrist, rays: [nil, nil, ray], timestamp: 1.29)
        precondition(expired.positions[2] == nil, "estimated poses must not refresh the time limit")
        print("Arm depth checks passed: extension, missing 2D, and expiration")
    }
}
