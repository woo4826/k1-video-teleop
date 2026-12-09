import Foundation

struct ArmPacket: Encodable {
    struct Joint: Encodable {
        let p: [Float]
        let q: [Float]
    }

    let v = 1
    let session: UUID
    let seq: UInt64
    let t: TimeInterval
    let epoch: UInt64
    let anchor: UUID?
    let state: String
    let joints: [Joint?]
    var im: Int? = nil
    var est: Int? = nil
    var people: Int? = nil
}
