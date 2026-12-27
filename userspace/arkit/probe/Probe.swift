// What an app gets from ARKit on the puck: support, permission, session, hands. Shown in its window, so that a picture of the screen tells.
import ARKit
import RealityKit
import SwiftUI

@MainActor @Observable final class Probe {
    var lines: [String] = []
    var hands = "no hand yet"
    var head = "no head yet"
    // One session each: running a session again with other providers would end the first.
    @ObservationIgnored let session = ARKitSession()
    @ObservationIgnored let other = ARKitSession()
    @ObservationIgnored let hand = HandTrackingProvider()
    @ObservationIgnored let world = WorldTrackingProvider()
    @ObservationIgnored var updates = 0
    func say(_ text: String) {lines.append(text)}

    func run() async {
        say("hands supported \(HandTrackingProvider.isSupported), world \(WorldTrackingProvider.isSupported)")
        let gestalt = dlopen("/usr/lib/libMobileGestalt.dylib", RTLD_NOW)
        if let at = dlsym(gestalt, "MGGetBoolAnswer") {
            let ask = unsafeBitCast(at, to: (@convention(c) (CFString) -> Bool).self)
            say("device can arkit: \(ask("arkit" as CFString)), test environment: \(getenv("AR_TEST_ENVIRONMENT") != nil), variables: \(ProcessInfo.processInfo.environment.count)")
        }
        Task {for await event in session.events {say("event: \(event)")}}
        let permission = await session.requestAuthorization(for: [.handTracking])
        say("permission: \(permission)")
        Task {
            for await update in hand.anchorUpdates {
                updates += 1
                let at = update.anchor.originFromAnchorTransform.columns.3
                let tip = update.anchor.handSkeleton?.joint(.indexFingerTip)
                hands = "\(updates) updates, \(update.anchor.chirality) tracked \(update.anchor.isTracked) wrist " +
                    String(format: "%.2f %.2f %.2f", at.x, at.y, at.z) + " tip tracked \(tip?.isTracked ?? false)"
            }
            say("hand updates ended")
        }
        for (name, provider, session, supported) in [("hands", hand as any DataProvider, session, HandTrackingProvider.isSupported), ("world", world, other, WorldTrackingProvider.isSupported)] where supported {
            do {
                try await session.run([provider])
                say("\(name): running, state \(provider.state)")
            } catch {say("\(name): \(error)")}
        }
        while true {
            if let pose = world.queryDeviceAnchor(atTimestamp: CACurrentMediaTime()) {
                let at = pose.originFromAnchorTransform.columns.3
                head = "tracked \(pose.isTracked) at " + String(format: "%.2f %.2f %.2f", at.x, at.y, at.z)
            }
            try? await Task.sleep(for: .milliseconds(100))
        }
    }
}
struct Panel: View {
    @State private var probe = Probe()
    @Environment(\.openImmersiveSpace) private var open
    var body: some View {
        VStack(alignment: .leading, spacing: 14) {
            ForEach(Array(probe.lines.suffix(12).enumerated()), id: \.offset) {Text($0.element)}
            Text("head: \(probe.head)")
            Text("hands: \(probe.hands)")
        }
        .font(.title2).padding(40).frame(maxWidth: .infinity, maxHeight: .infinity, alignment: .topLeading)
        .task {     // ARKit gives an app its data only while it has a space of its own open
            probe.say("space: \(await open(id: "space"))")
            await probe.run()
        }
    }
}
@main struct ProbeApp: App {
    var body: some SwiftUI.Scene {
        WindowGroup {Panel()}
        ImmersiveSpace(id: "space") {
            RealityView {content in         // where is the space's origin? One ball every half meter up from it, 1 m ahead (small) and 2 m ahead (large)
                for (step, color) in [UIColor.red, .green, .blue, .yellow, .white].enumerated() {
                    for (z, r) in [(Float(-1), Float(0.015)), (-2, 0.05)] {
                        let ball = ModelEntity(mesh: .generateSphere(radius: r), materials: [UnlitMaterial(color: color)])
                        ball.position = [z < -1 ? 0.2 : -0.2, Float(step) * 0.5, z]
                        content.add(ball)
                    }
                }
            }
        }
    }
}
