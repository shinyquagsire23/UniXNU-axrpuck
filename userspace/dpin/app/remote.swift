// Mouse and keyboard for the computer whose screen is shown: what the hands, the trackpad and the keyboards do on the picture goes back over the
// same cable as reports of a USB mouse and keyboard (kern.axrpuck_dpin, AxrpuckDpInView.h).
import GameController
import SwiftUI
import UIKit

// The reports in order, until the kernel takes them. Movements that wait are replaced by the newest one.
@MainActor final class Remote {
    private var waiting: [[UInt8]] = []
    private var buttons: UInt8 = 0, x: UInt16 = 0, y: UInt16 = 0
    private var modifiers: UInt8 = 0, keys: [UInt8] = []
    var side = 0.0                                     // the part of the picture's width that is a black bar, on either side
    var takes = false {didSet {if !takes {waiting = []; buttons = 0; modifiers = 0; keys = []}}}

    let console = ConsolePad()                         // instead, when a console shows its screen
    private var plays: Bool {console.kind != .off}
    private var at: CGPoint?

    func flush() {
        console.send()
        while let first = waiting.first {
            var bytes = first
            if sysctlbyname("kern.axrpuck_dpin", nil, nil, &bytes, bytes.count) != 0 {
                if errno != ENOBUFS {say("reports refused: \(errno)"); waiting = []}
                return
            }
            waiting.removeFirst()
        }
    }
    private func add(_ report: [UInt8]) {
        guard takes else {return}
        waiting.append(report)
        flush()
    }
    private func point(wheel: Int = 0, pan: Int = 0) {
        let r = [UInt8(AXRPUCK_DPIN_POINT), buttons, UInt8(x & 255), UInt8(x >> 8), UInt8(y & 255), UInt8(y >> 8),
                 UInt8(bitPattern: Int8(max(-127, min(127, wheel)))), UInt8(bitPattern: Int8(max(-127, min(127, pan))))]
        if wheel == 0, pan == 0, let last = waiting.last, last[0] == r[0], last[1] == r[1], last[6] == 0, last[7] == 0 {waiting.removeLast()}
        add(r)
    }
    func move(_ p: CGPoint, jump: Bool = false) {      // 0 to 1 across the picture. jump: the pointer appears there
        if plays {                                     // its mouse knows only ways, not places
            if let at, !jump {console.nudge((p.x - at.x) * 1920, (p.y - at.y) * 1080)}
            at = p
            return
        }
        x = UInt16(max(0, min(1, (p.x - side) / (1 - 2 * side))) * 32767)
        y = UInt16(max(0, min(1, p.y)) * 32767)
        point()
    }
    func press(_ mask: UInt8, _ down: Bool) {
        if plays {                                     // a Joy-Con on its edge: R is the left button, ZR the right one
            if mask & 1 != 0 {console.hold(.r, down)}
            if mask & 2 != 0 {console.hold(.zr, down)}
            return
        }
        buttons = down ? buttons | mask : buttons & ~mask
        point()
    }
    func click(_ mask: UInt8) {press(mask, true); press(mask, false)}
    func wheel(_ up: Int, _ right: Int) {if plays {if up != 0 || right != 0 {console.wheel(up, right)}} else if up != 0 || right != 0 {point(wheel: up, pan: right)}}

    func key(_ usage: Int, _ down: Bool) {
        guard usage > 3, usage < 0xe8 else {return}
        if plays {return console.key(usage, down)}
        if usage >= 0xe0 {
            let bit = UInt8(1) << (usage - 0xe0)
            modifiers = down ? modifiers | bit : modifiers & ~bit
        } else {
            keys.removeAll {$0 == UInt8(usage)}
            if down {keys.append(UInt8(usage))}
        }
        sendKeys()
    }
    private func sendKeys() {
        let k = Array(keys.suffix(6))
        add([UInt8(AXRPUCK_DPIN_KEYS), modifiers, 0] + k + [UInt8](repeating: 0, count: 6 - k.count))
    }
    func tap(_ usage: Int, with: UInt8 = 0) {
        let before = modifiers
        modifiers |= with
        key(usage, true)
        modifiers = before
        key(usage, false)
    }
    func release() {
        at = nil
        if plays {return console.clear()}
        if buttons != 0 {buttons = 0; point()}
        if modifiers != 0 || !keys.isEmpty {modifiers = 0; keys = []; sendKeys()}
    }
    // As on a US keyboard: USB sends keys, not letters. What it does not have is left out.
    func type(_ text: String) {
        for c in text {
            if let k = Self.usages[c] {tap(Int(k.0), with: k.1 ? 2 : 0)}
        }
    }
    private static let usages: [Character: (UInt8, Bool)] = {
        var t: [Character: (UInt8, Bool)] = ["\n": (0x28, false), "\t": (0x2b, false), " ": (0x2c, false)]
        for (i, c) in "abcdefghijklmnopqrstuvwxyz".enumerated() {
            t[c] = (UInt8(4 + i), false)
            t[Character(c.uppercased())] = (UInt8(4 + i), true)
        }
        for (i, c) in "1234567890".enumerated() {t[c] = (UInt8(0x1e + i), false)}
        for (i, c) in "!@#$%^&*()".enumerated() {t[c] = (UInt8(0x1e + i), true)}
        let rest: [(UInt8, Character, Character)] = [(0x2d, "-", "_"), (0x2e, "=", "+"), (0x2f, "[", "{"), (0x30, "]", "}"), (0x31, "\\", "|"),
                                                     (0x33, ";", ":"), (0x34, "'", "\""), (0x35, "`", "~"), (0x36, ",", "<"), (0x37, ".", ">"), (0x38, "/", "?")]
        for (k, plain, shifted) in rest {t[plain] = (k, false); t[shifted] = (k, true)}
        for (c, plain) in ["\u{2019}": "'", "\u{2018}": "'", "\u{201c}": "\"", "\u{201d}": "\"", "\u{2013}": "-", "\u{2014}": "-"] as [Character: Character] {t[c] = t[plain]}
        return t
    }()
}

// A keyboard with keys of its own: they go on as they are. visionOS's Full Keyboard Access keeps Space and Tab for itself, to press buttons and to go
// from one to the next, unless one types into a text field. So this is one, with nothing to put up in place of the keys.
class KeyView: UIView, UIKeyInput {
    var remote: Remote?
    override var canBecomeFirstResponder: Bool {true}
    private let nothing = UIView(frame: .zero)
    override var inputView: UIView? {nothing}
    var hasText: Bool {true}
    func insertText(_ text: String) {}                 // the keys have gone already
    func deleteBackward() {}
    override var isAccessibilityElement: Bool {get {true} set {}}
    override var accessibilityTraits: UIAccessibilityTraits {get {UIAccessibilityTraits(rawValue: 0x40000 | 0x200000)} set {}}     // a text field, edited
    private func pass(_ presses: Set<UIPress>, _ down: Bool) -> Bool {
        let keys = presses.compactMap {$0.key?.keyCode.rawValue}
        for k in keys {remote?.key(k, down)}
        return !keys.isEmpty
    }
    override func pressesBegan(_ presses: Set<UIPress>, with event: UIPressesEvent?) {if !pass(presses, true) {super.pressesBegan(presses, with: event)}}
    override func pressesEnded(_ presses: Set<UIPress>, with event: UIPressesEvent?) {if !pass(presses, false) {super.pressesEnded(presses, with: event)}}
    override func pressesCancelled(_ presses: Set<UIPress>, with event: UIPressesEvent?) {if !pass(presses, false) {super.pressesCancelled(presses, with: event)}}
}
// visionOS's own keyboard: it gives letters.
final class TextView: KeyView {
    var ended: (() -> Void)?
    override var inputView: UIView? {nil}
    var autocorrectionType: UITextAutocorrectionType = .no
    var autocapitalizationType: UITextAutocapitalizationType = .none
    var spellCheckingType: UITextSpellCheckingType = .no
    var smartQuotesType: UITextSmartQuotesType = .no
    var smartDashesType: UITextSmartDashesType = .no
    override func insertText(_ text: String) {remote?.type(text)}
    override func deleteBackward() {remote?.tap(0x2a)}
    override func resignFirstResponder() -> Bool {
        let done = super.resignFirstResponder()
        if done {ended?()}
        return done
    }
}

// Over the picture. A pinch: short is a click, held still and let go a right click, moved at once it scrolls, held still and then moved it drags.
// A pointer (trackpad, mouse) moves the computer's pointer, and its buttons and wheel are the computer's.
final class PadView: KeyView {
    var place: (CGPoint) -> CGPoint = {$0}             // from the view, 0 to 1, to the picture
    let text = TextView()
    private enum Pinch {case none, still, held, scrolls, drags, pointer}
    private var pinch = Pinch.none, start = CGPoint.zero, last = CGPoint.zero, rest = CGPoint.zero
    private var hold: Timer?
    private let slack: CGFloat = 14, notch: CGFloat = 12
    var natural = true                                 // the computer turns the wheel round, as a Mac does unless told otherwise

    override init(frame: CGRect) {
        super.init(frame: frame)
        backgroundColor = UIColor.black.withAlphaComponent(0.01)       // a clear view gets no pointer
        isMultipleTouchEnabled = false
        addSubview(text)
        addGestureRecognizer(UIHoverGestureRecognizer(target: self, action: #selector(hover)))
        let pan = UIPanGestureRecognizer(target: self, action: #selector(scroll))
        pan.allowedScrollTypesMask = .all
        pan.allowedTouchTypes = []                     // the wheel alone
        addGestureRecognizer(pan)
    }
    required init?(coder: NSCoder) {nil}
    // visionOS asks the view that is looked at who gets a gamepad's events, and that is this one.
    private let gamepad = GCEventInteraction()
    func claim(_ on: Bool) {
        gamepad.handledEventTypes = on ? .gamepad : []
        if on, gamepad.view == nil {addInteraction(gamepad)} else if !on, gamepad.view != nil {removeInteraction(gamepad)}
    }
    override func didMoveToWindow() {if window != nil {becomeFirstResponder()} else {finish()}}

    private func to(_ p: CGPoint) -> CGPoint {
        place(CGPoint(x: p.x / max(1, bounds.width), y: p.y / max(1, bounds.height)))
    }
    @objc private func hover(_ g: UIHoverGestureRecognizer) {
        if pinch == .none, g.state == .began || g.state == .changed {remote?.move(to(g.location(in: self)), jump: g.state == .began)}
    }
    @objc private func scroll(_ g: UIPanGestureRecognizer) {
        if g.state == .began {rest = .zero}
        let t = g.translation(in: self)
        g.setTranslation(.zero, in: self)
        turn(t)
    }
    // Points the content should move by, as notches of a wheel.
    private func turn(_ d: CGPoint) {
        rest.x += d.x; rest.y += d.y
        let nx = (rest.x / notch).rounded(.towardZero), ny = (rest.y / notch).rounded(.towardZero)
        rest.x -= nx * notch; rest.y -= ny * notch
        remote?.wheel(Int(natural ? -ny : ny), Int(natural ? nx : -nx))
    }
    func finish() {
        hold?.invalidate()
        pinch = .none
        remote?.release()
    }
    override func touchesBegan(_ touches: Set<UITouch>, with event: UIEvent?) {
        guard let t = touches.first else {return}
        if !text.isFirstResponder {becomeFirstResponder()}
        start = t.location(in: self); last = start; rest = .zero
        remote?.move(to(start), jump: t.type != .indirectPointer)
        if t.type == .indirectPointer {
            pinch = .pointer
            remote?.press(event?.buttonMask.contains(.secondary) == true ? 2 : 1, true)
            return
        }
        pinch = .still
        hold = Timer.scheduledTimer(withTimeInterval: 0.45, repeats: false) {[weak self] _ in
            MainActor.assumeIsolated {if self?.pinch == .still {self?.pinch = .held}}
        }
    }
    override func touchesMoved(_ touches: Set<UITouch>, with event: UIEvent?) {
        guard let p = touches.first?.location(in: self) else {return}
        if pinch == .still || pinch == .held, hypot(p.x - start.x, p.y - start.y) > slack {
            if pinch == .held {remote?.press(1, true)}
            pinch = pinch == .held ? .drags : .scrolls
            last = p
        }
        // A console's pointer is moved, as on a trackpad; there is no place to click.
        if pinch == .scrolls, remote?.console.kind == .off {turn(CGPoint(x: p.x - last.x, y: p.y - last.y))}
        else if pinch == .scrolls || pinch == .drags || pinch == .pointer {remote?.move(to(p))}
        last = p
    }
    override func touchesEnded(_ touches: Set<UITouch>, with event: UIEvent?) {
        if pinch == .still {remote?.click(1)}
        if pinch == .held {remote?.click(2)}
        finishTouch()
    }
    override func touchesCancelled(_ touches: Set<UITouch>, with event: UIEvent?) {finishTouch()}
    private func finishTouch() {
        hold?.invalidate()
        if pinch == .drags || pinch == .pointer {remote?.press(3, false)}
        pinch = .none
    }
}

struct Pad: UIViewRepresentable {
    let remote: Remote
    let curved: Bool
    let shape: Shape
    let plays: Bool                                    // a console's controller
    @Binding var typing: Bool
    func makeUIView(context: Context) -> PadView {
        let v = PadView()
        v.remote = remote
        v.text.remote = remote
        v.natural = UserDefaults.standard.object(forKey: "natural") as? Bool ?? true
        return v
    }
    func updateUIView(_ v: PadView, context: Context) {
        v.place = {[shape, curved] in shape.inPicture(curved ? flatToBent($0) : $0)}
        v.claim(plays)
        let typing = $typing
        v.text.ended = {DispatchQueue.main.async {typing.wrappedValue = false}}
        if self.typing != v.text.isFirstResponder {
            DispatchQueue.main.async {_ = self.typing ? v.text.becomeFirstResponder() : v.becomeFirstResponder()}
        }
    }
    static func dismantleUIView(_ v: PadView, coordinator: ()) {v.finish()}
}

// The bent picture lies behind the plane that takes the taps: which point of it the eye sees through a place in that plane. The eye is taken to be
// 1.3 window widths in front of the middle, as at the distance windows open at.
func flatToBent(_ p: CGPoint) -> CGPoint {
    let b = Double(bend), r = 1 / b, eye = 1.3
    let behind = {(a: Double) in r * (cos(a) - cos(b / 2))}
    var low = -b / 2, high = b / 2
    let x = Double(p.x) - 0.5
    for _ in 0..<16 {
        let a = (low + high) / 2
        if r * sin(a) * eye / (eye + behind(a)) < x {low = a} else {high = a}
    }
    let a = (low + high) / 2
    return CGPoint(x: a / b + 0.5, y: 0.5 + (Double(p.y) - 0.5) * (eye + behind(a)) / eye)
}

// Whether a keyboard or a mouse of the user's own is connected to the puck.
@MainActor @Observable final class Hardware {
    private(set) var keyboard = false
    private(set) var mouse = false
    private(set) var gamepad = false
    @ObservationIgnored private var watches: [NSObjectProtocol] = []
    init() {
        for name in [Notification.Name.GCKeyboardDidConnect, .GCKeyboardDidDisconnect, .GCMouseDidConnect, .GCMouseDidDisconnect,
                     .GCControllerDidConnect, .GCControllerDidDisconnect] {
            watches.append(NotificationCenter.default.addObserver(forName: name, object: nil, queue: .main) {[weak self] _ in
                MainActor.assumeIsolated {self?.look()}
            })
        }
        look()
    }
    private func look() {
        let k = GCKeyboard.coalesced != nil, m = GCMouse.mice().count, g = GCController.controllers().contains {$0.extendedGamepad != nil}
        if k != keyboard || (m > 0) != mouse || g != gamepad {say("connected: keyboard \(k), mice \(m), gamepad \(g)")}
        if k != keyboard {keyboard = k}
        if (m > 0) != mouse {mouse = m > 0}
        if g != gamepad {gamepad = g}
    }
}
