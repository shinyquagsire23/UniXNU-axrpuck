// A controller for the console whose screen is shown: the right Joy-Con 2, which is a mouse as well, the Pro Controller 2 or the GameCube
// controller, whose triggers are analog. The kernel makes the
// port that device for as long as these reports come (AXRPUCK_DPIN_PAD, AxrpuckDpInView.h; drivers/QcomXnuUsbDebug/usb/Pad2.h has the bits).
import GameController

enum Pad2: Int {case off = 0, joycon = 1, pro = 2, gamecube = 3}

// The bits of the three bytes of buttons, as one number.
struct Buttons: OptionSet {
    let rawValue: UInt32
    static let b = Buttons(rawValue: 1), a = Buttons(rawValue: 2), y = Buttons(rawValue: 4), x = Buttons(rawValue: 8)
    static let r = Buttons(rawValue: 0x10), zr = Buttons(rawValue: 0x20), plus = Buttons(rawValue: 0x40), rightStick = Buttons(rawValue: 0x80)
    static let down = Buttons(rawValue: 0x100), right = Buttons(rawValue: 0x200), left = Buttons(rawValue: 0x400), up = Buttons(rawValue: 0x800)
    static let l = Buttons(rawValue: 0x1000), zl = Buttons(rawValue: 0x2000), minus = Buttons(rawValue: 0x4000), leftStick = Buttons(rawValue: 0x8000)
    static let home = Buttons(rawValue: 0x1_0000), capture = Buttons(rawValue: 0x2_0000), c = Buttons(rawValue: 0x10_0000)
    static let sr = Buttons(rawValue: 0x40_0000), sl = Buttons(rawValue: 0x80_0000)
}

@MainActor final class ConsolePad {
    var kind = Pad2.off {didSet {if kind != oldValue {clear()}}}
    // What is held, by keys and by the pointer's buttons. A change lasts 60 ms at least: games look 30 or 60 times a second.
    private var held: Buttons = [], keys: Set<Int> = []
    private var steps: [Buttons] = [], shown: Buttons = [], changed = 0.0
    private var dx = 0.0, dy = 0.0, scroll = CGPoint.zero, scrolled = 0.0, sent = 0.0, last: [UInt8] = []
    private let gain = UserDefaults.standard.object(forKey: "padgain") as? Double ?? 1.5      // counts of the mouse per pixel of the picture

    func clear() {held = []; keys = []; steps = []; shown = []; dx = 0; dy = 0; scroll = .zero; last = []}
    private func step() {if steps.last ?? shown != held {steps.append(held)}}
    func hold(_ b: Buttons, _ down: Bool) {
        if down {held.insert(b)} else {held.remove(b)}
        step()
    }
    func tap(_ b: Buttons) {hold(b, true); hold(b, false)}
    func nudge(_ x: Double, _ y: Double) {dx += x * gain; dy += y * gain}         // pixels of the picture
    func wheel(_ up: Int, _ right: Int) {
        scroll = CGPoint(x: Double(max(-1, min(1, right))), y: Double(max(-1, min(1, up))))
        scrolled = CACurrentMediaTime() + 0.08
    }
    func key(_ usage: Int, _ down: Bool) {
        if down {keys.insert(usage)} else {keys.remove(usage)}
        if let b = Self.map[usage] ?? (kind == .joycon ? nil : Self.arrows[usage]) {hold(b, down)}
    }
    // Return and space A; escape and backspace B; X, Y; H Home; C; P Capture; [ ] L R; 1 2 ZL ZR; 3 4 SL SR; - and = Minus and Plus.
    private static let map: [Int: Buttons] = [0x28: .a, 0x2c: .a, 0x29: .b, 0x2a: .b, 0x1b: .x, 0x1c: .y, 0x0b: .home, 0x4a: .home, 0x06: .c, 0x13: .capture,
                                              0x2f: .l, 0x30: .r, 0x1e: .zl, 0x1f: .zr, 0x20: .sl, 0x21: .sr, 0x2d: .minus, 0x2e: .plus]
    private static let arrows: [Int: Buttons] = [0x4f: .right, 0x50: .left, 0x51: .down, 0x52: .up]
    // A stick of keys: right, left, down, up.
    private func stick(_ k: [Int]) -> CGPoint {
        CGPoint(x: Double((keys.contains(k[0]) ? 1 : 0) - (keys.contains(k[1]) ? 1 : 0)), y: Double((keys.contains(k[3]) ? 1 : 0) - (keys.contains(k[2]) ? 1 : 0)))
    }

    // The bits by place, not by name: the lower button is B on Nintendo's controllers, and the large A in the middle on the GameCube's.
    private func buttons(_ g: GCExtendedGamepad) -> Buttons {
        let faces: [Buttons] = kind == .gamecube ? [.a, .x, .b, .y] : [.b, .a, .y, .x]
        var bits: [(GCControllerButtonInput?, Buttons)] = [
            (g.buttonA, faces[0]), (g.buttonB, faces[1]), (g.buttonX, faces[2]), (g.buttonY, faces[3]), (g.buttonMenu, .plus), (g.buttonOptions, .minus),
            (g.buttonHome, .home), (g.dpad.down, .down), (g.dpad.right, .right), (g.dpad.left, .left), (g.dpad.up, .up)]
        switch kind {
        case .joycon: bits += [(g.leftShoulder, .sl), (g.rightShoulder, .r), (g.rightThumbstickButton, .rightStick), (g.leftThumbstickButton, .rightStick)]
        case .gamecube: bits += [(g.leftShoulder, .zl), (g.rightShoulder, .zr)]
        default: bits += [(g.leftShoulder, .l), (g.rightShoulder, .r), (g.rightThumbstickButton, .rightStick), (g.leftThumbstickButton, .leftStick)]
        }
        var all: Buttons = []
        for (button, bit) in bits where button?.isPressed == true {all.insert(bit)}
        let deep: Float = kind == .gamecube ? 0.95 : 0.2                       // the GameCube's click at the end of the way
        if g.leftTrigger.value > deep {all.insert(kind == .gamecube ? .l : kind == .joycon ? .sr : .zl)}
        if g.rightTrigger.value > deep {all.insert(kind == .gamecube ? .r : .zr)}
        return all
    }
    // What arrives, for the log: the first changes only.
    private var told = 0, before: Set<String> = []
    private func tell(_ g: GCExtendedGamepad) {
        guard told < 80 else {return}
        let now = Set(g.allButtons.filter(\.isPressed).map {$0.localizedName ?? $0.sfSymbolsName ?? "?"})
        if now != before {
            before = now; told += 1
            say("gamepad \(g.controller?.productCategory ?? "?"): \(now.sorted().joined(separator: ", "))")
        }
    }
    // The trackpad of a DualSense or DualShock 4 moves the Joy-Con's pointer. Its click is R, with two fingers ZR; on the others Capture.
    private var finger: CGPoint?
    private func trackpad(_ g: GCExtendedGamepad) -> Buttons {
        let one, two: GCControllerDirectionPad, click: GCControllerButtonInput
        if let d = g as? GCDualSenseGamepad {(one, two, click) = (d.touchpadPrimary, d.touchpadSecondary, d.touchpadButton)}
        else if let d = g as? GCDualShockGamepad {(one, two, click) = (d.touchpadPrimary, d.touchpadSecondary, d.touchpadButton)}
        else {return []}
        let at = CGPoint(x: Double(one.xAxis.value), y: Double(one.yAxis.value))
        if at == .zero {finger = nil} else {                                   // exactly the middle: no finger
            if let was = finger, kind == .joycon {nudge((at.x - was.x) * 1000, (was.y - at.y) * 560)}
            finger = at
        }
        guard click.isPressed else {return []}
        return kind != .joycon ? .capture : two.xAxis.value != 0 || two.yAxis.value != 0 ? .zr : .r
    }

    // Once for every picture; the port stays a controller for three seconds after the last one.
    func send() {
        guard kind != .off else {return}
        let now = CACurrentMediaTime()
        if !steps.isEmpty, now - changed >= 0.06 {shown = steps.removeFirst(); changed = now}
        var buttons = shown, left = CGPoint.zero, right = now < scrolled ? scroll : .zero
        if kind != .joycon {
            left = stick([0x07, 0x04, 0x16, 0x1a])                             // D A S W
            if right == .zero {right = stick([0x0f, 0x0d, 0x0e, 0x0c])}        // L J K I
        } else if right == .zero {right = stick([0x4f, 0x50, 0x51, 0x52])}
        // The keys and buttons that stand for a trigger press it all the way.
        var triggers = [shown.contains(.l) ? 1.0 : 0, shown.contains(.r) ? 1.0 : 0]
        if let g = GCController.current?.extendedGamepad ?? GCController.controllers().lazy.compactMap({$0.extendedGamepad}).first {
            tell(g)
            buttons.formUnion(self.buttons(g))
            buttons.formUnion(trackpad(g))
            triggers = [max(triggers[0], Double(g.leftTrigger.value)), max(triggers[1], Double(g.rightTrigger.value))]
            let l = g.leftThumbstick, r = g.rightThumbstick
            // The Joy-Con has one stick: either of the gamepad's.
            if kind == .joycon, right == .zero, hypot(l.xAxis.value, l.yAxis.value) > hypot(r.xAxis.value, r.yAxis.value) {
                right = CGPoint(x: Double(l.xAxis.value), y: Double(l.yAxis.value))
            }
            if left == .zero {left = CGPoint(x: Double(l.xAxis.value), y: Double(l.yAxis.value))}
            if right == .zero {right = CGPoint(x: Double(r.xAxis.value), y: Double(r.yAxis.value))}
        }
        let mx = Int(max(-32000, min(32000, dx.rounded(.towardZero)))), my = Int(max(-32000, min(32000, dy.rounded(.towardZero))))
        var report = [UInt8(AXRPUCK_DPIN_PAD), UInt8(kind.rawValue), UInt8(buttons.rawValue & 255), UInt8(buttons.rawValue >> 8 & 255), UInt8(buttons.rawValue >> 16 & 255)]
        for v in [left.x, left.y, right.x, right.y] {
            let n = UInt16(max(0, min(4095, 2048 + v * 1536)))                 // as far as the calibration in Pad2.h says
            report += [UInt8(n & 255), UInt8(n >> 8)]
        }
        for v in [mx, my] {let n = UInt16(bitPattern: Int16(v)); report += [UInt8(n & 255), UInt8(n >> 8)]}
        report += triggers.map {UInt8(max(0, min(255, $0 * 255)))}
        if report == last, mx == 0, my == 0, now - sent < 0.25 {return}
        if sysctlbyname("kern.axrpuck_dpin", nil, nil, &report, report.count) == 0 {dx -= Double(mx); dy -= Double(my)}
        last = report
        sent = now
    }
}
