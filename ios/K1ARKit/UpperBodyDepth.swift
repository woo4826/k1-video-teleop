import ARKit
import ImageIO
import Vision

// A capture owns this tracker and calls analyze only on its serial analysis queue.
final class UpperBodyDepth: @unchecked Sendable {
    struct Sample {
        let bodyCount: Int
        let joints: [ArmPacket.Joint?]
        let imagePoints: [CGPoint?]
        let estimated: [Bool]
    }

    private var arms = [ArmDepthRecovery(), ArmDepthRecovery()]

    private static let names: [VNHumanBodyPoseObservation.JointName] = [
        .leftShoulder, .leftElbow, .leftWrist, .rightShoulder, .rightElbow, .rightWrist,
    ]

    func analyze(_ frame: ARFrame, orientation: CGImagePropertyOrientation) -> Sample {
        let missing: [ArmPacket.Joint?] = Array(repeating: nil, count: Self.names.count)
        let noEstimates = Array(repeating: false, count: Self.names.count)
        let request = VNDetectHumanBodyPoseRequest()
        let handler = VNImageRequestHandler(cvPixelBuffer: frame.capturedImage, orientation: orientation)
        let noImagePoints: [CGPoint?] = Array(repeating: nil, count: Self.names.count)
        guard (try? handler.perform([request])) != nil, let bodies = request.results, !bodies.isEmpty else {
            arms = [ArmDepthRecovery(), ArmDepthRecovery()]
            return Sample(bodyCount: 0, joints: missing, imagePoints: noImagePoints, estimated: noEstimates)
        }
        guard bodies.count == 1, let points = try? bodies[0].recognizedPoints(.all) else {
            arms = [ArmDepthRecovery(), ArmDepthRecovery()]
            return Sample(bodyCount: bodies.count, joints: missing, imagePoints: noImagePoints, estimated: noEstimates)
        }
        let imagePoints = Self.names.map { name -> CGPoint? in
            guard let point = points[name], point.confidence >= 0.38 else { return nil }
            return point.location
        }
        guard case .normal = frame.camera.trackingState, let depth = frame.sceneDepth else {
            arms = [ArmDepthRecovery(), ArmDepthRecovery()]
            return Sample(bodyCount: 1, joints: missing, imagePoints: imagePoints, estimated: noEstimates)
        }
        let map = depth.depthMap
        let confidence = depth.confidenceMap
        guard CVPixelBufferGetPixelFormatType(map) == kCVPixelFormatType_DepthFloat32,
              CVPixelBufferLockBaseAddress(map, .readOnly) == kCVReturnSuccess else {
            return Sample(bodyCount: 1, joints: missing, imagePoints: imagePoints, estimated: noEstimates)
        }
        defer { CVPixelBufferUnlockBaseAddress(map, .readOnly) }
        let confidenceLocked = confidence.map {
            CVPixelBufferGetWidth($0) == CVPixelBufferGetWidth(map)
                && CVPixelBufferGetHeight($0) == CVPixelBufferGetHeight(map)
                && CVPixelBufferLockBaseAddress($0, .readOnly) == kCVReturnSuccess
        } ?? false
        defer {
            if let confidence, confidenceLocked { CVPixelBufferUnlockBaseAddress(confidence, .readOnly) }
        }
        let width = CVPixelBufferGetWidth(map)
        let height = CVPixelBufferGetHeight(map)
        guard let values = CVPixelBufferGetBaseAddress(map) else {
            return Sample(bodyCount: 1, joints: missing, imagePoints: imagePoints, estimated: noEstimates)
        }
        let confidenceValues = confidenceLocked ? confidence.flatMap(CVPixelBufferGetBaseAddress) : nil
        let confidenceStride = confidence.map(CVPixelBufferGetBytesPerRow) ?? 0
        let stride = CVPixelBufferGetBytesPerRow(map)
        let intrinsics = frame.camera.intrinsics
        let resolution = frame.camera.imageResolution

        let camera = frame.camera.transform
        let origin = SIMD3(camera.columns.3.x, camera.columns.3.y, camera.columns.3.z)
        func direction(_ pixel: CGPoint) -> SIMD4<Float> {
            let u = Float(pixel.x * resolution.width)
            let v = Float(pixel.y * resolution.height)
            return SIMD4((u - intrinsics[2, 0]) / intrinsics[0, 0],
                         -(v - intrinsics[2, 1]) / intrinsics[1, 1], -1, 0)
        }
        let rays = imagePoints.map { point -> CameraRay? in
            guard let point else { return nil }
            let pixel = Self.sensorPoint(point, orientation: orientation)
            guard (0..<1).contains(pixel.x), (0..<1).contains(pixel.y) else { return nil }
            let vector = camera * direction(pixel)
            return CameraRay(origin: origin, direction: simd_normalize(SIMD3(vector.x, vector.y, vector.z)))
        }
        let positions: [SIMD3<Float>?] = Self.names.map { name in
            guard let point = points[name], point.confidence >= 0.45 else { return nil }
            let pixel = Self.sensorPoint(point.location, orientation: orientation)
            guard (0..<1).contains(pixel.x), (0..<1).contains(pixel.y) else { return nil }
            let x = Int(pixel.x * CGFloat(width))
            let y = Int(pixel.y * CGFloat(height))
            var samples: [Float] = []
            for row in max(0, y - 1)...min(height - 1, y + 1) {
                for col in max(0, x - 1)...min(width - 1, x + 1) {
                    if let confidenceValues,
                       confidenceValues.load(fromByteOffset: row * confidenceStride + col, as: UInt8.self) == 0 {
                        continue
                    }
                    let v = values.load(fromByteOffset: row * stride + col * MemoryLayout<Float>.stride, as: Float.self)
                    if v.isFinite, (0.25...5).contains(v) { samples.append(v) }
                }
            }
            guard samples.count >= 5 else { return nil }
            samples.sort()
            let z = samples[samples.count / 2]
            guard samples[samples.count * 3 / 4] - samples[samples.count / 4] < 0.25 else { return nil }
            let optical = direction(pixel) * z
            let world = camera * SIMD4(optical.x, optical.y, optical.z, 1)
            return SIMD3(world.x, world.y, world.z)
        }

        var joints: [ArmPacket.Joint?] = []
        var estimated: [Bool] = []
        for side in 0..<2 {
            let range = (side * 3)..<(side * 3 + 3)
            let arm = arms[side].resolve(measured: Array(positions[range]), rays: Array(rays[range]),
                                         timestamp: frame.timestamp)
            estimated += arm.estimated
            let shoulder = arm.positions[0]
            let elbow = arm.positions[1]
            let wrist = arm.positions[2]
            let down = SIMD3<Float>(0, -1, 0)
            let upper = shoulder.flatMap { origin in elbow.map { $0 - origin } } ?? down
            let lower = elbow.flatMap { origin in wrist.map { $0 - origin } } ?? upper
            joints += [
                shoulder.map { Self.joint($0, pointing: upper) },
                elbow.map { Self.joint($0, pointing: lower) },
                wrist.map { Self.joint($0, pointing: lower) },
            ]
        }
        return Sample(bodyCount: 1, joints: joints, imagePoints: imagePoints, estimated: estimated)
    }

    private static func sensorPoint(_ vision: CGPoint, orientation: CGImagePropertyOrientation) -> CGPoint {
        let x = vision.x
        let y = 1 - vision.y
        switch orientation {
        case .right: return CGPoint(x: y, y: 1 - x)
        case .left: return CGPoint(x: 1 - y, y: x)
        case .down: return CGPoint(x: 1 - x, y: 1 - y)
        default: return CGPoint(x: x, y: y)
        }
    }

    private static func joint(_ point: SIMD3<Float>, pointing direction: SIMD3<Float>) -> ArmPacket.Joint {
        // This rotation describes the segment direction. Axial wrist rotation is unobserved.
        let q = simd_quatf(from: SIMD3(0, -1, 0), to: simd_normalize(direction)).vector
        return ArmPacket.Joint(p: [point.x, point.y, point.z], q: [q.x, q.y, q.z, q.w])
    }
}
