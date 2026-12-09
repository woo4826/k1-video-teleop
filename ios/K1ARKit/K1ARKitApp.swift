import ARKit
import ImageIO
import Network
import RealityKit
import SwiftUI

@main
struct K1ARKitApp: App {
    @StateObject private var capture = BodyCapture()
    @Environment(\.scenePhase) private var scenePhase
    @State private var host = ""
    @State private var port = "8210"
    @State private var sendPreview = false
    @State private var mode: CaptureMode = CaptureMode.upper.isSupported ? .upper : .body

    var body: some SwiftUI.Scene {
        WindowGroup {
            VStack(alignment: .leading, spacing: 12) {
                Text("K1 ARKit").font(.headline)
                HStack {
                    TextField("Ubuntu LAN IP", text: $host)
                        .keyboardType(.numbersAndPunctuation)
                        .accessibilityIdentifier("receiver-host")
                    TextField("Port", text: $port)
                        .keyboardType(.numberPad)
                        .frame(width: 74)
                    if capture.running {
                        Button("Stop") { capture.stop() }
                    } else {
                        Button("Start") { capture.start(host: host, port: port, mode: mode, sendPreview: sendPreview) }
                            .disabled(host.trimmingCharacters(in: .whitespacesAndNewlines).isEmpty)
                    }
                }
                .textFieldStyle(.roundedBorder)
                Picker("Capture", selection: $mode) {
                    ForEach(CaptureMode.allCases, id: \.self) { option in
                        Text(option.rawValue).tag(option)
                    }
                }
                .pickerStyle(.segmented)
                .disabled(capture.running)
                Toggle("Send video preview to Ubuntu", isOn: $sendPreview)
                    .disabled(capture.running)
                Text(capture.status).monospacedDigit()
                if mode.isSupported {
                    CameraPreview(session: capture.session)
                }
            }
            .padding()
            .onAppear {
                #if DEBUG
                let arguments = ProcessInfo.processInfo.arguments
                if let index = arguments.firstIndex(of: "--host"), arguments.indices.contains(index + 1) {
                    host = arguments[index + 1]
                }
                if let index = arguments.firstIndex(of: "--port"), arguments.indices.contains(index + 1) {
                    port = arguments[index + 1]
                }
                if arguments.contains("--body") { mode = .body }
                if arguments.contains("--preview") { sendPreview = true }
                if arguments.contains("--autostart"), !capture.running, !host.isEmpty {
                    capture.start(host: host, port: port, mode: mode, sendPreview: sendPreview)
                }
                #endif
            }
            .onChange(of: scenePhase) { _, phase in
                if phase == .background { capture.stop() }
            }
        }
    }
}

private enum CaptureMode: String, CaseIterable {
    case upper = "Upper Body · LiDAR"
    case body = "Full Body · ARKit"

    var isSupported: Bool {
        switch self {
        case .upper: ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth)
        case .body: ARBodyTrackingConfiguration.isSupported
        }
    }
}

private struct CameraPreview: UIViewRepresentable {
    let session: ARSession

    func makeUIView(context: Context) -> ARView {
        let view = ARView(frame: .zero, cameraMode: .ar, automaticallyConfigureSession: false)
        view.session = session
        return view
    }

    func updateUIView(_ view: ARView, context: Context) {}
}

@MainActor
private final class BodyCapture: NSObject, ObservableObject, @preconcurrency ARSessionDelegate {
    let session = ARSession()
    @Published private(set) var running = false
    @Published private(set) var status = "Ready"

    private let indexes = [
        "left_arm_joint", "left_forearm_joint", "left_hand_joint",
        "right_arm_joint", "right_forearm_joint", "right_hand_joint",
    ].map { ARSkeletonDefinition.defaultBody3D.index(for: ARSkeleton.JointName(rawValue: $0)) }
    private let encoder = JSONEncoder()
    private var connection: NWConnection?
    private var destination: (host: IPv4Address, port: NWEndpoint.Port)?
    private var connectionRetry: Task<Void, Never>?
    private var ready = false
    private var sending = false
    private var captureID = UUID()
    private var anchorID: UUID?
    private var sequence: UInt64 = 0
    private var epoch: UInt64 = 0
    private var lastTime: TimeInterval = 0
    private var lastState = ""
    private var interrupted = false
    private var previousIdleTimerSetting: Bool?
    private var mode = CaptureMode.body
    private let preview = PreviewStream()
    private let analysisQueue = DispatchQueue(label: "K1ARKit.upper-body")
    private var depthTracker = UpperBodyDepth()
    private var analysisInFlight = false
    private var lastAnalysisTime: TimeInterval = 0

    func start(host: String, port: String, mode: CaptureMode, sendPreview: Bool) {
        guard mode.isSupported else {
            status = "\(mode.rawValue) is unavailable on this device."
            return
        }
        guard let number = UInt16(port), number > 0, let destination = NWEndpoint.Port(rawValue: number),
              let address = IPv4Address(host.trimmingCharacters(in: .whitespacesAndNewlines)) else {
            status = "Enter an IPv4 address and a port from 1 to 65535."
            return
        }
        stop()
        self.mode = mode
        self.destination = (address, destination)
        if sendPreview { preview.start(host: address) }
        previousIdleTimerSetting = UIApplication.shared.isIdleTimerDisabled
        UIApplication.shared.isIdleTimerDisabled = true
        running = true
        openTransport()
        session.delegateQueue = .main
        session.delegate = self
        let configuration: ARConfiguration
        if mode == .upper {
            let world = ARWorldTrackingConfiguration()
            world.frameSemantics = .sceneDepth
            world.isAutoFocusEnabled = true
            configuration = world
        } else {
            let body = ARBodyTrackingConfiguration()
            body.isAutoFocusEnabled = true
            configuration = body
        }
        configuration.worldAlignment = .gravity
        session.run(configuration, options: [.resetTracking, .removeExistingAnchors])
    }

    private func openTransport() {
        guard running, let destination else { return }
        lastAnalysisTime = 0
        depthTracker = UpperBodyDepth()
        let transport = NWConnection(host: .ipv4(destination.host), port: destination.port, using: .udp)
        connection = transport
        captureID = UUID()
        anchorID = nil
        sequence = 0
        epoch = 0
        lastTime = 0
        lastState = ""
        transport.stateUpdateHandler = { [weak self, weak transport] state in
            Task { @MainActor in
                guard let self, let transport, self.connection === transport else { return }
                switch state {
                case .ready:
                    self.ready = true
                    self.status = "Camera starting"
                case .waiting(let error), .failed(let error):
                    self.retryTransport(after: error)
                default:
                    break
                }
            }
        }
        status = "Connecting"
        transport.start(queue: .main)
    }

    private func retryTransport(after error: NWError) {
        guard running, connectionRetry == nil else { return }
        let failed = connection
        connection = nil
        failed?.cancel()
        ready = false
        sending = false
        status = "Reconnecting (\(error))"
        connectionRetry = Task { [weak self] in
            try? await Task.sleep(for: .seconds(1))
            guard !Task.isCancelled, let self else { return }
            self.connectionRetry = nil
            self.openTransport()
        }
    }

    func stop() {
        connectionRetry?.cancel()
        connectionRetry = nil
        destination = nil
        preview.stop()
        session.pause()
        session.delegate = nil
        connection?.cancel()
        connection = nil
        ready = false
        sending = false
        running = false
        interrupted = false
        if let previousIdleTimerSetting {
            UIApplication.shared.isIdleTimerDisabled = previousIdleTimerSetting
            self.previousIdleTimerSetting = nil
        }
        status = "Stopped"
    }

    func session(_ session: ARSession, didFailWithError error: Error) {
        stop()
        status = "ARKit failed (\(error.localizedDescription))"
    }

    func sessionWasInterrupted(_ session: ARSession) {
        interrupted = true
        depthTracker = UpperBodyDepth()
        epoch += 1
        status = "ARKit interrupted"
    }

    func sessionInterruptionEnded(_ session: ARSession) {
        interrupted = false
    }

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        guard running, !interrupted, frame.timestamp > lastTime else { return }
        let orientation = sensorOrientation(frame)
        if mode == .upper {
            analyzeUpperBody(frame, orientation: orientation)
            return
        }
        preview.submit(frame.capturedImage, orientation: orientation, timestamp: frame.timestamp)
        let body = frame.anchors.compactMap { $0 as? ARBodyAnchor }.first
        let joints = body.map(readJoints) ?? Array(repeating: nil, count: indexes.count)
        publish(frame, anchor: body?.identifier, joints: joints)
    }

    private func sensorOrientation(_ frame: ARFrame) -> CGImagePropertyOrientation {
        let interfaceOrientation = UIApplication.shared.connectedScenes
            .compactMap { $0 as? UIWindowScene }.first?.interfaceOrientation ?? .portrait
        let transform = frame.displayTransform(for: interfaceOrientation, viewportSize: CGSize(width: 1, height: 1))
        if abs(transform.a) > abs(transform.b) {
            return transform.a > 0 ? .up : .down
        }
        return transform.b > 0 ? .right : .left
    }

    private func analyzeUpperBody(_ frame: ARFrame, orientation: CGImagePropertyOrientation) {
        guard ready, !analysisInFlight, frame.timestamp - lastAnalysisTime >= 0.032 else { return }
        let currentCapture = captureID
        let currentEpoch = epoch
        lastAnalysisTime = frame.timestamp
        analysisInFlight = true
        analysisQueue.async { [weak self, depthTracker] in
            let sample = depthTracker.analyze(frame, orientation: orientation)
            Task { @MainActor in
                guard let self else { return }
                self.analysisInFlight = false
                guard self.running, !self.interrupted, self.captureID == currentCapture,
                      self.epoch == currentEpoch else { return }
                let upperAnchor = sample.bodyCount == 1 ? (self.anchorID ?? UUID()) : nil
                let tracked: [Bool]
                if case .normal = frame.camera.trackingState {
                    tracked = sample.joints.map { $0 != nil }
                } else {
                    tracked = Array(repeating: false, count: sample.joints.count)
                }
                self.preview.submit(frame.capturedImage, orientation: orientation, timestamp: frame.timestamp,
                                    points: sample.imagePoints, tracked: tracked, estimated: sample.estimated)
                let imageMask = sample.imagePoints.enumerated().reduce(0) {
                    $1.element == nil ? $0 : $0 | (1 << $1.offset)
                }
                let estimatedMask = sample.estimated.enumerated().reduce(0) {
                    !$1.element || !tracked[$1.offset] ? $0 : $0 | (1 << $1.offset)
                }
                self.publish(frame, anchor: upperAnchor, joints: sample.joints,
                             imageMask: imageMask, estimatedMask: estimatedMask, bodyCount: sample.bodyCount)
            }
        }
    }

    private func publish(
        _ frame: ARFrame, anchor: UUID?, joints detected: [ArmPacket.Joint?],
        imageMask: Int? = nil, estimatedMask: Int? = nil, bodyCount: Int? = nil
    ) {
        let joints: [ArmPacket.Joint?]
        if case .normal = frame.camera.trackingState {
            joints = detected
        } else {
            joints = Array(repeating: nil, count: detected.count)
        }
        let anchorChanged = anchor.map { $0 != anchorID } ?? false
        if let anchor { anchorID = anchor }
        let state: String
        if anchor == nil {
            state = "searching"
        } else if case .normal = frame.camera.trackingState, joints.allSatisfy({ $0 != nil }) {
            state = "tracking"
        } else {
            state = "limited"
        }
        let displayState = if let bodyCount, bodyCount > 1 { "Multiple people" } else { state.capitalized }
        let stateChanged = state != lastState
        if anchorChanged || (lastState == "tracking" && stateChanged) { epoch += 1 }
        lastState = state
        guard let connection, ready, !sending,
              stateChanged || anchorChanged || frame.timestamp - lastTime >= 0.033 else { return }

        let packet = ArmPacket(
            session: captureID, seq: sequence, t: frame.timestamp, epoch: epoch,
            anchor: anchorID, state: state, joints: joints, im: imageMask, est: estimatedMask, people: bodyCount
        )
        guard let data = try? encoder.encode(packet), data.count <= 1200 else { return }
        sequence += 1
        lastTime = frame.timestamp
        sending = true
        if stateChanged || sequence % 15 == 1 {
            let tracked = joints.compactMap { $0 }.count
            status = "\(displayState) · \(tracked)/6 joints · \(sequence) sent"
        }
        connection.send(content: data, completion: .contentProcessed { [weak self, weak connection] error in
            Task { @MainActor in
                guard let self, let connection, self.connection === connection else { return }
                self.sending = false
                if let error { self.retryTransport(after: error) }
            }
        })
    }

    private func readJoints(_ body: ARBodyAnchor) -> [ArmPacket.Joint?] {
        let skeleton = body.skeleton
        let transforms = skeleton.jointModelTransforms
        return indexes.map { index in
            guard body.isTracked, transforms.indices.contains(index), skeleton.isJointTracked(index) else {
                return nil
            }
            let world = body.transform * transforms[index]
            let position = world.columns.3
            let rotation = simd_normalize(simd_quatf(world)).vector
            let p = [position.x, position.y, position.z]
            let q = [rotation.x, rotation.y, rotation.z, rotation.w]
            guard p.allSatisfy(\.isFinite), q.allSatisfy(\.isFinite) else { return nil }
            return ArmPacket.Joint(p: p, q: q)
        }
    }
}
