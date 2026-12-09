import CoreImage
import ImageIO
import Network

@MainActor
final class PreviewStream {
    private static let port = NWEndpoint.Port(rawValue: 8211)!
    private let queue = DispatchQueue(label: "K1ARKit.video")
    private let context = CIContext()
    private var host: IPv4Address?
    private var connection: NWConnection?
    private var ready = false
    private var sending = false
    private var lastTimestamp: TimeInterval = 0
    private var nextConnection: TimeInterval = 0

    func start(host: IPv4Address) {
        stop()
        self.host = host
    }

    func stop() {
        host = nil
        disconnect()
        lastTimestamp = 0
        nextConnection = 0
    }

    private func disconnect() {
        connection?.cancel()
        connection = nil
        ready = false
        sending = false
    }

    private func connect(_ host: IPv4Address, timestamp: TimeInterval) {
        nextConnection = timestamp + 1
        let socket = NWConnection(host: .ipv4(host), port: Self.port, using: .tcp)
        connection = socket
        socket.stateUpdateHandler = { [weak self, weak socket] state in
            Task { @MainActor in
                guard let self, let socket, self.connection === socket else { return }
                switch state {
                case .ready: self.ready = true
                case .waiting, .failed, .cancelled: self.disconnect()
                default: break
                }
            }
        }
        socket.start(queue: .main)
    }

    func submit(
        _ image: CVPixelBuffer, orientation: CGImagePropertyOrientation, timestamp: TimeInterval,
        points: [CGPoint?] = [], tracked: [Bool] = [], estimated: [Bool] = []
    ) {
        guard let host else { return }
        guard let socket = connection else {
            if timestamp >= nextConnection { connect(host, timestamp: timestamp) }
            return
        }
        guard ready, !sending, timestamp - lastTimestamp >= 0.1 else { return }
        sending = true
        lastTimestamp = timestamp
        let input = CIImage(cvPixelBuffer: image).oriented(orientation)
        queue.async { [weak self, weak socket, context] in
            let scale = 640 / max(input.extent.width, input.extent.height)
            let preview = input.transformed(by: CGAffineTransform(scaleX: scale, y: scale))
            let jpeg = Self.encode(preview, context: context, points: points, tracked: tracked, estimated: estimated)
            Task { @MainActor in
                guard let self, let socket, self.connection === socket else { return }
                guard let jpeg, jpeg.count <= 196_608 else {
                    self.sending = false
                    return
                }
                var length = UInt32(jpeg.count).bigEndian
                var packet = withUnsafeBytes(of: &length) { Data($0) }
                packet.append(jpeg)
                socket.send(content: packet, completion: .contentProcessed { [weak self, weak socket] error in
                    Task { @MainActor in
                        guard let self, let socket, self.connection === socket else { return }
                        self.sending = false
                        if error != nil { self.disconnect() }
                    }
                })
            }
        }
    }
    nonisolated private static func encode(
        _ image: CIImage, context: CIContext, points: [CGPoint?], tracked: [Bool], estimated: [Bool]
    ) -> Data? {
        guard let camera = context.createCGImage(image, from: image.extent.integral),
              let canvas = CGContext(data: nil, width: camera.width, height: camera.height,
                  bitsPerComponent: 8, bytesPerRow: 0, space: CGColorSpaceCreateDeviceRGB(),
                  bitmapInfo: CGImageAlphaInfo.premultipliedLast.rawValue) else { return nil }
        let width = CGFloat(camera.width)
        let height = CGFloat(camera.height)
        canvas.draw(camera, in: CGRect(x: 0, y: 0, width: width, height: height))
        canvas.setLineWidth(3)
        canvas.setLineCap(.round)
        let displayPoints = points.map { $0.map { CGPoint(x: $0.x * width, y: $0.y * height) } }
        let cyan = CGColor(red: 0.08, green: 0.88, blue: 1, alpha: 1)
        let green = CGColor(red: 0.38, green: 1, blue: 0.48, alpha: 1)
        let amber = CGColor(red: 1, green: 0.7, blue: 0.24, alpha: 0.9)
        let violet = CGColor(red: 0.94, green: 0.48, blue: 1, alpha: 1)
        if displayPoints.count == 6, tracked.count == 6, estimated.count == 6 {
            for (first, last) in [(0, 1), (1, 2), (3, 4), (4, 5)] {
                guard let a = displayPoints[first], let b = displayPoints[last] else { continue }
                let inferred = estimated[first] || estimated[last]
                let depth = tracked[first] && tracked[last]
                canvas.setStrokeColor(depth ? (inferred ? violet : (first < 3 ? cyan : green)) : amber)
                canvas.setLineDash(phase: 0, lengths: !depth || inferred ? [5, 4] : [])
                canvas.move(to: a)
                canvas.addLine(to: b)
                canvas.strokePath()
            }
            canvas.setLineDash(phase: 0, lengths: [])
            canvas.setLineWidth(1.5)
            for (index, point) in displayPoints.enumerated() {
                guard let point else { continue }
                canvas.setStrokeColor(amber)
                canvas.strokeEllipse(in: CGRect(x: point.x - 7, y: point.y - 7, width: 14, height: 14))
                guard tracked[index] else { continue }
                if estimated[index] {
                    canvas.setFillColor(violet)
                    canvas.move(to: CGPoint(x: point.x, y: point.y + 5))
                    canvas.addLine(to: CGPoint(x: point.x + 5, y: point.y))
                    canvas.addLine(to: CGPoint(x: point.x, y: point.y - 5))
                    canvas.addLine(to: CGPoint(x: point.x - 5, y: point.y))
                    canvas.closePath()
                    canvas.fillPath()
                } else {
                    canvas.setFillColor(index < 3 ? cyan : green)
                    canvas.fillEllipse(in: CGRect(x: point.x - 4, y: point.y - 4, width: 8, height: 8))
                }
            }
        }
        guard let result = canvas.makeImage() else { return nil }
        let output = NSMutableData()
        guard let writer = CGImageDestinationCreateWithData(output, "public.jpeg" as CFString, 1, nil)
        else { return nil }
        CGImageDestinationAddImage(writer, result, [kCGImageDestinationLossyCompressionQuality: 0.56] as CFDictionary)
        return CGImageDestinationFinalize(writer) ? output as Data : nil
    }
}
