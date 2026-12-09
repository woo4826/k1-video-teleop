import Foundation
import simd

struct CameraRay {
    let origin: SIMD3<Float>
    let direction: SIMD3<Float>

    func nearest(to point: SIMD3<Float>) -> SIMD3<Float>? {
        let distance = simd_dot(point - origin, direction)
        guard distance.isFinite, (0.25...5).contains(distance) else { return nil }
        return origin + distance * direction
    }

    func limbEnd(from parent: SIMD3<Float>, length: Float, near expected: SIMD3<Float>) -> SIMD3<Float>? {
        guard let onRay = nearest(to: parent) else { return nil }
        let offset = onRay - parent
        let radial = length * length - simd_length_squared(offset)
        if radial >= 0 {
            let step = sqrt(radial) * direction
            let candidate = [onRay + step, onRay - step].filter { nearest(to: $0) != nil }
                .min(by: { simd_distance($0, expected) < simd_distance($1, expected) })
            return candidate
        }
        // At full extension the 2D ray may barely miss the sphere due to pixel noise.
        let radius = simd_length(offset)
        guard radius - length <= 0.045 else { return nil }
        return parent + offset * (length / radius)
    }
}

struct ArmDepthRecovery {
    static let maximumAge: TimeInterval = 0.28

    private struct Reference {
        let shoulder: SIMD3<Float>
        let upper: SIMD3<Float>
        let forearm: SIMD3<Float>
        let timestamp: TimeInterval
    }

    private var reference: Reference?

    mutating func reset() { reference = nil }

    mutating func resolve(
        measured: [SIMD3<Float>?], rays: [CameraRay?], timestamp: TimeInterval
    ) -> (positions: [SIMD3<Float>?], estimated: [Bool]) {
        var positions = measured
        var estimated = [false, false, false]
        let history = reference.flatMap { old in
            (0...Self.maximumAge).contains(timestamp - old.timestamp) ? old : nil
        }

        if positions[0] == nil, positions[1] != nil || positions[2] != nil,
           let old = history, let shoulder = rays[0]?.nearest(to: old.shoulder),
           simd_distance(shoulder, old.shoulder) <= 0.12 {
            positions[0] = shoulder
            estimated[0] = true
        }
        guard let shoulder = positions[0] else { return ([nil, nil, nil], [false, false, false]) }
        if let elbow = positions[1], !validLength(simd_distance(shoulder, elbow), range: 0.10...0.60,
                                                  typical: history.map { simd_length($0.upper) }) {
            positions[1] = nil
        }
        if positions[1] == nil, let old = history {
            positions[1] = rays[1]?.limbEnd(from: shoulder, length: simd_length(old.upper),
                                           near: shoulder + old.upper)
            estimated[1] = positions[1] != nil
        }
        guard let elbow = positions[1] else {
            return ([shoulder, nil, nil], [estimated[0], false, false])
        }
        if let wrist = positions[2], !validLength(simd_distance(elbow, wrist), range: 0.09...0.55,
                                                  typical: history.map { simd_length($0.forearm) }) {
            positions[2] = nil
        }
        if positions[2] == nil, let old = history, !estimated[0] || !estimated[1] {
            positions[2] = rays[2]?.limbEnd(from: elbow, length: simd_length(old.forearm),
                                           near: elbow + old.forearm)
            estimated[2] = positions[2] != nil
        }
        if let wrist = positions[2], !estimated.contains(true) {
            let upper = elbow - shoulder
            let forearm = wrist - elbow
            let weight: Float = history == nil ? 1 : 0.35
            func blend(_ current: SIMD3<Float>, old: SIMD3<Float>?) -> SIMD3<Float> {
                guard let old else { return current }
                let length = simd_length(old) * (1 - weight) + simd_length(current) * weight
                return simd_normalize(current) * length
            }
            reference = Reference(shoulder: shoulder, upper: blend(upper, old: history?.upper),
                                  forearm: blend(forearm, old: history?.forearm), timestamp: timestamp)
        }
        return (positions, estimated)
    }

    private func validLength(_ length: Float, range: ClosedRange<Float>, typical: Float?) -> Bool {
        guard range.contains(length) else { return false }
        guard let typical else { return true }
        return abs(length - typical) <= max(0.08, typical * 0.35)
    }
}
