// glassesd starts this with "track": then it is the hand program (../main.cpp). Opened from the menu it shows the joints that program finds:
// in the window as the wearer sees them, and, if asked, in the room over the real hands. The latter come from ARKit, as in any app (the
// stand-in for its service is ../../arkit): it has them in the room's space, so they stay where they are when only the head turns.
import ARKit
import RealityKit
import SwiftUI
@_silgen_name("handsRun") func handsRun(_ threads: Int32) -> Int32
@_silgen_name("handsLook") func handsLook(_ out: UnsafeMutablePointer<Float>) -> Int32

let joints = 26
let thumbTip = 5, indexTip = 10
let bones = [[1, 2, 3, 4, 5], [1, 6, 7, 8, 9, 10], [1, 11, 12, 13, 14, 15], [1, 16, 17, 18, 19, 20], [1, 21, 22, 23, 24, 25]]
let colors: [Color] = [.green, .cyan]

struct OneHand {
    var tracked = false, pinched = false
    var pinches = 0
    var confidence: Float = 0, gap: Float = 1
    var joint = [SIMD3<Float>](repeating: .zero, count: joints)
}
@MainActor @Observable final class Tracker {
    var hands = [OneHand(), OneHand()]
    var pictures = 0
    var ms: Float = 0
    var age: Float = 0
    var heard = Date.distantPast
    var room = ""                       // why there are no joints in the room
    @ObservationIgnored let root = Entity()
    @ObservationIgnored let session = ARKitSession()
    @ObservationIgnored let provider = HandTrackingProvider()
    @ObservationIgnored var dots = [[ModelEntity]]()
    @ObservationIgnored var raw = [Float](repeating: 0, count: 3 + 2 * (4 + 4 * joints))
    init() {
        for color in [UIColor.green, .cyan] {
            dots.append(HandSkeleton.JointName.allCases.map { name in
                let tip = name == .thumbTip || name == .indexFingerTip
                let dot = ModelEntity(mesh: .generateSphere(radius: tip ? 0.007 : 0.005), materials: [UnlitMaterial(color: tip ? .yellow : color)])
                dot.isEnabled = false
                root.addChild(dot)
                return dot
            })
        }
        Timer.scheduledTimer(withTimeInterval: 1.0 / 60, repeats: true) { _ in MainActor.assumeIsolated {self.look()} }
    }
    func look() {
        guard handsLook(&raw) == 1 else {
            if Date().timeIntervalSince(heard) > 1 && hands.contains(where: \.tracked) {for h in 0..<2 {hands[h].tracked = false}}
            return
        }
        heard = Date()
        pictures = Int(raw[0]); ms = raw[1]; age = raw[2]
        for h in 0..<2 {
            let at = 3 + h * (4 + 4 * joints)
            var hand = hands[h]
            hand.tracked = raw[at] != 0
            hand.confidence = raw[at + 1]
            for j in 0..<joints {let k = at + 4 + 4 * j; hand.joint[j] = [raw[k], raw[k + 1], raw[k + 2]]}
            hand.gap = raw[at + 2]
            let pinched = raw[at + 3] != 0
            if pinched && !hand.pinched {hand.pinches += 1}
            hand.pinched = pinched
            hands[h] = hand
        }
    }
    func follow() async {
        guard HandTrackingProvider.isSupported else {room = "ARKit offers no hands here."; return}
        do {try await session.run([provider])} catch {room = "ARKit: \(error.localizedDescription)"; return}
        room = ""
        for await update in provider.anchorUpdates {
            let anchor = update.anchor, h = anchor.chirality == .left ? 0 : 1
            for (j, name) in HandSkeleton.JointName.allCases.enumerated() {
                let dot = dots[h][j], joint = anchor.handSkeleton?.joint(name)
                dot.isEnabled = anchor.isTracked && joint?.isTracked == true
                guard let joint, dot.isEnabled else {continue}
                dot.position = (anchor.originFromAnchorTransform * joint.anchorFromJointTransform.columns.3).xyz
            }
        }
        room = "ARKit ended the hands."
    }
}
extension SIMD4<Float> {var xyz: SIMD3<Float> {[x, y, z]}}
struct Panel: View {
    let tracker: Tracker
    @State private var shown = false
    @Environment(\.openImmersiveSpace) private var open
    @Environment(\.dismissImmersiveSpace) private var close
    func line(_ h: Int) -> String {
        let hand = tracker.hands[h], name = h == 0 ? "Left" : "Right"
        guard hand.tracked else {return "\(name): not found, \(hand.pinches) pinches"}
        return "\(name): thumb to index \(Int(hand.gap * 1000)) mm\(hand.pinched ? ", PINCH" : ""), \(hand.pinches) pinches"
    }
    var body: some View {
        VStack(spacing: 14) {
            Canvas { context, size in
                // As the eyes see it, 100 degrees across; the middle of the picture is straight ahead.
                let scale = size.width / 2 / 1.19
                func point(_ p: SIMD3<Float>) -> CGPoint {
                    let z = CGFloat(max(-p.z, 0.05))
                    return CGPoint(x: size.width / 2 + CGFloat(p.x) / z * scale, y: size.height * 0.35 - CGFloat(p.y) / z * scale)
                }
                context.stroke(Path {$0.addEllipse(in: CGRect(x: size.width / 2 - 5, y: size.height * 0.35 - 5, width: 10, height: 10))}, with: .color(.gray), lineWidth: 2)
                for h in 0..<2 where tracker.hands[h].tracked {
                    let hand = tracker.hands[h]
                    for bone in bones {context.stroke(Path {$0.addLines(bone.map {point(hand.joint[$0])})}, with: .color(colors[h]), lineWidth: 5)}
                    for j in 0..<joints {
                        let p = point(hand.joint[j]), r: CGFloat = j == thumbTip || j == indexTip ? 9 : 6
                        context.fill(Path(ellipseIn: CGRect(x: p.x - r, y: p.y - r, width: 2 * r, height: 2 * r)), with: .color(r > 6 ? (hand.pinched ? .red : .yellow) : .white))
                    }
                }
            }.background(.black.opacity(0.4), in: .rect(cornerRadius: 24))
            HStack {
                Text(line(0)).foregroundStyle(colors[0]).frame(maxWidth: .infinity)
                Text(line(1)).foregroundStyle(colors[1]).frame(maxWidth: .infinity)
            }.font(.title3).monospacedDigit()
            Text(Date().timeIntervalSince(tracker.heard) < 1 ? "\(tracker.pictures) pictures, \(Int(tracker.ms)) ms each, \(Int(tracker.age)) ms old" : "The tracker is silent: it runs while the glasses' cameras are on.")
                .font(.callout).foregroundStyle(.secondary).monospacedDigit()
            if !tracker.room.isEmpty {Text(tracker.room).font(.callout).foregroundStyle(.orange)}
            Button(shown ? "Hide the joints on my hands" : "Show the joints on my hands") {
                Task {
                    if shown {await close(); shown = false} else if case .opened = await open(id: "room") {shown = true}
                }
            }
        }.padding(30).task {await tracker.follow()}
    }
}
struct Hands: App {
    @State private var tracker = Tracker()
    var body: some SwiftUI.Scene {
        WindowGroup {Panel(tracker: tracker)}.defaultSize(width: 1000, height: 800)
        ImmersiveSpace(id: "room") {RealityView {$0.add(tracker.root)}}
    }
}
if CommandLine.arguments.dropFirst().first == "track" || getuid() == 0 {exit(handsRun(2))}
Hands.main()
