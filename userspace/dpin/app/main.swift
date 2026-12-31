// Display Input: the screen of a computer on the puck's data port, as a window. The kernel's half is package/AxrpuckDpIn.cpp; it keeps the
// DisplayPort input on for as long as this app asks for pictures (kern.axrpuck_dpin), so that the cable is USB 3 again when the app is closed.
import GameController
import Metal
import QuartzCore
import RealityKit
import SwiftUI
import os

// Smaller copies of the picture for the window, which shows fewer dots than the picture has: `defaults`' "levels", for comparisons.
let levels = max(1, min(4, UserDefaults.standard.object(forKey: "levels") as? Int ?? 1))
let width = 1920, height = 1080, rowBytes = width * 2

func say(_ text: String) {
    NSLog("puck_dpin: %@", text)
#if LISTEN                                                  // the log cannot leave the puck while a controller has the cable
    guard let d = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask).first else {return}
    let file = d.appending(path: "listen.txt"), line = Data("\(Date.now) \(text)\n".utf8)
    if let f = try? FileHandle(forWritingTo: file) {_ = try? f.seekToEnd(); try? f.write(contentsOf: line); try? f.close()} else {try? line.write(to: file)}
#endif
}

@MainActor @Observable final class Feed: NSObject {
    enum State: Equatable {case unavailable(Int32), waiting, connected, runs, unfit(Int, Int)}
    private(set) var state = State.waiting
    private(set) var takes = false                        // the computer has taken our mouse and keyboard
    private(set) var console = false                      // it is a console
    private(set) var played = false                       // which reads our controller
    enum Voice {case none, off, asks, on, refused, failed}
    private(set) var voice = Voice.none                   // the microphone: there is none for the other side, or what ours does
    private(set) var recorded = false                     // the computer records it
    @ObservationIgnored private var mic: Mic?
    @ObservationIgnored let remote = Remote()
    @ObservationIgnored let texture: LowLevelTexture?
    @ObservationIgnored private let queue: MTLCommandQueue?
    @ObservationIgnored private let unpack: MTLRenderPipelineState?
    @ObservationIgnored private var uploads: [MTLBuffer] = []
    @ObservationIgnored private let free = DispatchSemaphore(value: 3)
    @ObservationIgnored private var link: CADisplayLink?
    @ObservationIgnored private var last: UInt32 = 0
    @ObservationIgnored private var count = Count()
    @ObservationIgnored private var sound: Sound?
    @ObservationIgnored private var soundAgain = 0.0      // when to look after the sound next: an interruption stops the engine
    private struct Count {var shown = 0, missed = 0, busy = 0, since = CACurrentMediaTime(), copying = 0.0}

    override init() {
        let device = MTLCreateSystemDefaultDevice()
        queue = device?.makeCommandQueue()
        var pipeline: MTLRenderPipelineState?
        if let device, let url = Bundle.main.url(forResource: "unpack", withExtension: "metallib") {
            do {
                let library = try device.makeLibrary(URL: url)
                let d = MTLRenderPipelineDescriptor()
                d.vertexFunction = library.makeFunction(name: "whole")
                d.fragmentFunction = library.makeFunction(name: "unpack")
                d.colorAttachments[0].pixelFormat = .bgra8Unorm_srgb
                pipeline = try device.makeRenderPipelineState(descriptor: d)
            } catch {say("no pipeline: \(error)")}
            uploads = (0..<3).compactMap {_ in device.makeBuffer(length: rowBytes * height, options: .storageModeShared)}
        }
        unpack = pipeline
        var d = LowLevelTexture.Descriptor()
        d.textureType = .type2D
        d.pixelFormat = .bgra8Unorm_srgb
        d.width = width
        d.height = height
        d.mipmapLevelCount = levels
        d.textureUsage = [.shaderRead, .renderTarget]
        do {texture = try LowLevelTexture(descriptor: d)} catch {say("no texture: \(error)"); texture = nil}
        super.init()
        watch()
    }

    // The driver switches the input off three seconds after the last question. The display's ticks alone do not keep it on: they stop with the whole
    // interface when that stands still for some seconds (8 on v643, with a screenshot), and the computer lost its display. So a clock of its own asks too.
    private struct Beat {var asks = false, ticked = 0.0, quiet = false}
    @ObservationIgnored private let beat = OSAllocatedUnfairLock(initialState: Beat())
    @ObservationIgnored private var clock: DispatchSourceTimer?
    private func watch() {
        for name in [UIScene.didEnterBackgroundNotification, UIScene.willEnterForegroundNotification, UIScene.didDisconnectNotification] {
            NotificationCenter.default.addObserver(forName: name, object: nil, queue: nil) {say("\($0.name.rawValue)")}
        }
        let t = DispatchSource.makeTimerSource(queue: .global(qos: .userInitiated)), beat = beat
        t.schedule(deadline: .now(), repeating: 0.5)
        t.setEventHandler {
            let now = CACurrentMediaTime(), (asks, gap, told) = beat.withLock {(b: inout Beat) -> (Bool, Double, Bool) in
                let gap = now - b.ticked, quiet = b.asks && gap > 1, told = quiet != b.quiet
                b.quiet = quiet
                return (b.asks, gap, told)
            }
            if told {say(gap > 1 ? "no display tick for \(String(format: "%.1f", gap)) s, asks all the same" : "the display ticks again")}
            guard asks else {return}
            var view = AxrpuckDpInView(), size = MemoryLayout<AxrpuckDpInView>.size
            _ = sysctlbyname("kern.axrpuck_dpin", &view, &size, nil, 0)
        }
        t.resume()
        clock = t
    }

    // In the background, which can be another app's doing, the input stays on for a while without pictures being drawn. A window that is closed for
    // good says so itself (onDisappear), and an app that is stopped asks no more.
    @ObservationIgnored private var leaving: Task<Void, Never>?
    @ObservationIgnored private var permit = UIBackgroundTaskIdentifier.invalid
    func background() {
        guard link != nil, leaving == nil else {return}
        say("in the background; the input stays on for now")
        permit = UIApplication.shared.beginBackgroundTask {[weak self] in self?.run(false)}
        leaving = Task {[weak self] in
            if (try? await Task.sleep(for: .seconds(25))) != nil {self?.run(false)}
        }
    }
    private func stay() {
        leaving?.cancel()
        leaving = nil
        if permit != .invalid {UIApplication.shared.endBackgroundTask(permit); permit = .invalid}
    }

    func run(_ on: Bool) {
        defer {stay()}
        if on == (link != nil) {return}
        beat.withLock {$0.asks = on; $0.ticked = CACurrentMediaTime(); $0.quiet = false}
        say(on ? "asks for pictures" : "asks no more")
        if on {
            let l = CADisplayLink(target: self, selector: #selector(tick))
            l.add(to: .main, forMode: .common)
            link = l
        } else {
            link?.invalidate()
            link = nil
            last = 0
            state = .waiting
            take(0)
            hears(0)
            sound?.stop()
            sound = nil
        }
    }

    private func take(_ what: Int) {
        let on = what == AXRPUCK_DPIN_TAKES_HID, c = what == AXRPUCK_DPIN_TAKES_PAD || what == AXRPUCK_DPIN_HAS_PAD, p = what == AXRPUCK_DPIN_HAS_PAD
        if c != console {console = c; say(c ? "a console" : "no console")}
        if p != played {played = p; say(p ? "the console reads the controller" : "the console reads no controller")}
        if on != takes {takes = on; remote.takes = on; say(on ? "the computer takes the mouse and keyboard" : "no mouse and keyboard")}
    }
    // Off until the button is pressed, each time the app opens.
    func speak(_ on: Bool) {
        if !on {
            mic?.stop()
            mic = nil
            if voice != .none {voice = .off}
            return
        }
        guard voice != .none, voice != .on, voice != .asks else {return}
        voice = .asks
        Task {
            let may = await Mic.allowed()
            guard voice == .asks else {return}                 // the computer went meanwhile, or the button
            guard may else {voice = .refused; say("the microphone is refused"); return}
            mic = Mic()
            voice = mic == nil ? .failed : .on
        }
    }
    private func hears(_ what: Int) {
        if what == 0 {
            if voice != .none {speak(false); voice = .none}
        } else if voice == .none {
            voice = .off
            say("the other side has our microphone")
#if LISTEN                                                  // after the sound, as by hand
            Task {try? await Task.sleep(for: .seconds(15)); speak(true); try? await Task.sleep(for: .seconds(60)); sound?.stop(); exit(0)}
#endif
        }
        if recorded != (what == 2) {recorded = what == 2; say(recorded ? "the other side records" : "the other side records no more")}
        if voice == .on, mic?.runs == false {speak(false); speak(true)}      // another route, or an interruption
    }
    private func set(_ new: State) {
        if new != state {state = new; say("\(new)")}
    }

    @objc private func tick() {
        beat.withLock {$0.ticked = CACurrentMediaTime()}
        var view = AxrpuckDpInView(), size = MemoryLayout<AxrpuckDpInView>.size
        if sysctlbyname("kern.axrpuck_dpin", &view, &size, nil, 0) != 0 {return set(.unavailable(errno))}
        guard view.magic == UInt32(AXRPUCK_DPIN_MAGIC), Int(view.bytes) == size, size >= Int(AXRPUCK_DPIN_VIEW_OLD), Int(view.row_bytes) == rowBytes else {return set(.unavailable(0))}
        switch Int(view.state) {
        case Int(AXRPUCK_DPIN_RUNS): set(.runs)
        case Int(AXRPUCK_DPIN_UNFIT): set(.unfit(Int(view.width), Int(view.height)))
        case Int(AXRPUCK_DPIN_CONNECTED): set(.connected)
        default: set(.waiting)
        }
        take(Int(view.takes))
        hears(state == .runs ? Int(view.mic) : 0)
        remote.flush()
        let number = view.latest >> 2
        if view.latest != 0, view.address != 0, view.latest != last {
            if last != 0, number > last >> 2 {count.missed += Int(number - (last >> 2)) - 1}
            last = view.latest
            draw(UnsafeRawPointer(bitPattern: UInt(view.address))! + Int(view.latest & 3) * Int(view.slot_bytes))
        }
        let now = CACurrentMediaTime()
        if view.sound != 0, state == .runs, now >= soundAgain, sound?.runs != true {
            soundAgain = now + 2
            if sound == nil {sound = Sound(view.sound)}
            _ = sound?.start()
        }
        if now - count.since >= 10 {
            let c = count
            if c.shown > 0 {
                say(String(format: "%.1f pictures a second, %d missed, %d busy, %.2f ms a copy", Double(c.shown) / (now - c.since), c.missed, c.busy,
                           c.copying * 1000 / Double(c.shown)) + (sound.map {"; sound: " + $0.words} ?? ""))
            }
            count = Count()
        }
    }

    // A computer that shows the same as on its own, narrower screen leaves black bars at both sides, and counts the pointer's places without them.
    // The narrowest pair of the last four seconds counts; one that is as wide as a 4:3 film's is not taken for a screen's.
    @ObservationIgnored private var barsAgain = 0.0
    @ObservationIgnored private var barsSeen: [Int] = []
    private func bars(_ picture: UnsafeRawPointer) {
        var left = width, right = width
        for y in stride(from: 4, to: height, by: 9) {
            let row = picture + y * rowBytes
            let black = {(x: Int) in row.load(fromByteOffset: 2 * x + 1, as: UInt8.self) <= 20}
            var n = 0
            while n < left, black(n) {n += 1}
            if n == width {continue}
            left = min(left, n)
            n = 0
            while n < right, black(width - 1 - n) {n += 1}
            right = min(right, n)
        }
        if left == width {return}                          // all black
        barsSeen = barsSeen.suffix(7) + [abs(left - right) <= 4 && left >= 48 && left <= 200 ? (left + right) / 2 : 0]
        let now = Double(barsSeen.min() ?? 0) / Double(width)
        if now != remote.side {remote.side = now; say("bars of \(Int(now * Double(width))) at the sides")}
    }

    // The next picture as it comes, for Photos.
    enum Shot {case none, saving, saved, refused, failed}
    private(set) var shot = Shot.none
    @ObservationIgnored private var wanted = false
    func take() {if shot != .saving {shot = .saving; wanted = true}}
    private func keep(_ picture: UnsafeRawPointer) {
        wanted = false
        let copy = Data(bytes: picture, count: rowBytes * height)
        Task {
            do {try await Task.detached(priority: .userInitiated) {try await save(copy, width, height)}.value; shot = .saved}
            catch ShotError.refused {shot = .refused}
            catch {shot = .failed; say("no screenshot: \(error)")}
            say("screenshot: \(shot)")
            try? await Task.sleep(for: .seconds(2.5))
            if shot != .saving {shot = .none}
        }
    }

    private func draw(_ picture: UnsafeRawPointer) {
        guard let texture, let unpack, let queue, uploads.count == 3 else {return}
        guard free.wait(timeout: .now()) == .success else {count.busy += 1; return}
        guard let commands = queue.makeCommandBuffer() else {free.signal(); return}
        let start = CACurrentMediaTime()
        let buffer = uploads.removeFirst()
        uploads.append(buffer)
        memcpy(buffer.contents(), picture, rowBytes * height)
        if wanted {keep(buffer.contents())}
        if start >= barsAgain {barsAgain = start + 0.5; bars(buffer.contents())}
        count.copying += CACurrentMediaTime() - start
        let target = texture.replace(using: commands)
        let pass = MTLRenderPassDescriptor()
        pass.colorAttachments[0].texture = target
        pass.colorAttachments[0].loadAction = .dontCare
        pass.colorAttachments[0].storeAction = .store
        if let e = commands.makeRenderCommandEncoder(descriptor: pass) {
            e.setRenderPipelineState(unpack)
            e.setFragmentBuffer(buffer, offset: 0, index: 0)
            e.drawPrimitives(type: .triangle, vertexStart: 0, vertexCount: 3)
            e.endEncoding()
        }
        if levels > 1, let e = commands.makeBlitCommandEncoder() {
            e.generateMipmaps(for: target)
            e.endEncoding()
        }
        let free = free
        commands.addCompletedHandler {_ in free.signal()}
        commands.commit()
        count.shown += 1
    }
}

let bend: Float = 0.7
// A screen `w` metres wide with a part of the picture, bent around an upright axis in front of it; `bend` is the angle it covers, 0 flat.
func screen(_ w: Float, _ shape: Shape, bend: Float) throws -> MeshResource {
    let h = w / Float(shape.aspect), steps = bend > 0 ? 48 : 1, part = shape.part
    // Half a dot in from the edge, where the other eye's picture or a bar begins.
    let inX = part.width < 1 ? 0.5 / Double(width) : 0, inY = part.height < 1 ? 0.5 / Double(height) : 0
    let left = Float(part.minX + inX), wide = Float(part.width - 2 * inX), low = Float(1 - part.maxY + inY), high = Float(1 - part.minY - inY)
    var m = MeshDescriptor(name: "screen")
    var positions: [SIMD3<Float>] = [], places: [SIMD2<Float>] = [], triangles: [UInt32] = []
    for i in 0...steps {
        let u = Float(i) / Float(steps)
        let a = (u - 0.5) * bend, r = bend > 0 ? w / bend : 0
        let x = bend > 0 ? r * sin(a) : (u - 0.5) * w, z = bend > 0 ? r * (1 - cos(a)) : 0
        positions += [SIMD3(x, -h / 2, z), SIMD3(x, h / 2, z)]
        places += [SIMD2(left + u * wide, low), SIMD2(left + u * wide, high)]
        if i < steps {
            let n = UInt32(2 * i)
            triangles += [n, n + 2, n + 1, n + 1, n + 2, n + 3]
        }
    }
    m.positions = MeshBuffer(positions)
    m.textureCoordinates = MeshBuffer(places)
    m.primitives = .triangles(triangles)
    return try MeshResource.generate(from: [m])
}

struct ScreenView: View {
    let feed: Feed
    let curved: Bool
    let shape: Shape
    @State private var panel = ModelEntity()
    @State private var flat: UnlitMaterial?
    @State private var deep: ShaderGraphMaterial?          // for 3D

    var body: some View {
        GeometryReader3D {space in
            RealityView {content in
                if let texture = feed.texture, let resource = try? await TextureResource(from: texture) {
                    var material = UnlitMaterial(applyPostProcessToneMap: false)
                    let sampler = MTLSamplerDescriptor()
                    sampler.minFilter = .linear; sampler.magFilter = .linear; sampler.mipFilter = .linear
                    sampler.maxAnisotropy = 4
                    material.color = .init(tint: .white, texture: .init(resource, sampler: .init(sampler)))
                    panel.model = ModelComponent(mesh: .generatePlane(width: 0.1, height: 0.1), materials: [material])
                    flat = material
                    say("the screen has its texture")
                    do {deep = try await stereoMaterial(resource, shift: Shape.half.shift)} catch {say("no 3D: \(error)")}
                }
                content.add(panel)
            } update: {content in
                let box = content.convert(space.frame(in: .local), from: .local, to: .scene)
                let w = min(box.extents.x, box.extents.y * Float(shape.aspect))
                if w > 0, let mesh = try? screen(w, shape, bend: curved ? bend : 0) {
                    panel.model?.mesh = mesh
                    if shape.stereo, let deep {panel.model?.materials = [deep]} else if let flat {panel.model?.materials = [flat]}
                    // The bent screen's sides stay in the window's plane and its middle lies behind: what takes the taps is in front of all of it.
                    panel.position = SIMD3(box.center.x, box.center.y, curved ? -w / bend * (1 - cos(bend / 2)) : 0)
                }
            }
        }
        .frame(depth: 0)
    }
}

struct ContentView: View {
    @State private var feed = Feed()
    @AppStorage("curved") private var curved = false
    @State private var shape = Shape.whole
    @Environment(\.scenePhase) private var phase
    @State private var controls = true            // the button and the window's bar; a tap on the screen shows and hides them, as with a film
    @AppStorage("control") private var control = false     // the hands and keyboards are the computer's; then the buttons stay
    @State private var typing = false
    @State private var hardware = Hardware()
    @AppStorage("controller") private var controller = 0   // for a console: none, a Joy-Con, a Pro Controller, a GameCube controller. None at first: it takes a player's place
    private var kind: Pad2 {feed.console && feed.state == .runs ? Pad2(rawValue: controller) ?? .off : .off}
#if CYCLE                                                   // build.sh cycle: one shape after the other, and nothing goes to the computer
    private var controlling: Bool {false}
#else
    private var controlling: Bool {feed.state == .runs && (feed.console ? kind != .off : control && feed.takes)}
#endif

    private var words: (String, String, String)? {
        switch feed.state {
        case .runs: nil
        case .waiting: ("cable.connector", "Waiting for a Picture", "Plug a computer or a Switch 2 into the puck's data port. A console is powered from the puck's battery.")
        case .connected: ("display", "Connected", "Waiting for the first picture.")
        case .unfit(let w, let h): ("aspectratio", "This Picture Does Not Fit", "The computer sends \(w) by \(h). Set the display to 1920 by 1080.")
        case .unavailable(let error): ("exclamationmark.triangle", "No Display Input", "This system image has no DisplayPort input (\(error)).")
        }
    }

    var body: some View {
        ZStack {
            ScreenView(feed: feed, curved: curved, shape: shape).handlesGameControllerEvents(matching: kind == .off ? [] : .gamepad).opacity(feed.state == .runs ? 1 : 0)
            if controlling {
                Pad(remote: feed.remote, curved: curved, shape: shape, plays: kind != .off, typing: $typing).offset(z: 6)
            } else if feed.state == .runs {
                // Takes the taps and carries the pointer, which visionOS draws neither over an entity nor over a clear view.
                Rectangle().fill(.black.opacity(0.01)).contentShape(.rect).onTapGesture {withAnimation {controls.toggle()}}.offset(z: 6)
            }
            if let (symbol, title, text) = words {
                ContentUnavailableView(title, systemImage: symbol, description: Text(text))
                    .frame(maxWidth: .infinity, maxHeight: .infinity)
                    .glassBackgroundEffect()
            }
        }
        // Otherwise visionOS makes pinches and directions of a gamepad, and only what it has no use for gets here.
        .handlesGameControllerEvents(matching: kind == .off ? [] : .gamepad)
        .ornament(visibility: controls || feed.state != .runs ? .visible : .hidden, attachmentAnchor: .scene(.bottom), contentAlignment: .top) {
            HStack(spacing: 10) {
                Toggle(isOn: $curved) {Label("Curved", systemImage: "pano")}
                Menu {
                    Picker("Picture", selection: $shape) {ForEach(Shape.allCases) {Label($0.name, systemImage: $0.symbol).tag($0)}}
                } label: {Label("Picture", systemImage: shape.symbol)}
                if feed.state == .runs {
                    Button {feed.take()} label: {
                        switch feed.shot {
                        case .none, .saving: Label("Save a Screenshot", systemImage: "camera")
                        case .saved: Label("Saved in Photos", systemImage: "checkmark")
                        case .refused: Label("Photos Refused: See Settings", systemImage: "hand.raised")
                        case .failed: Label("Not Saved", systemImage: "exclamationmark.triangle")
                        }
                    }
                }
                if feed.voice != .none {
                    Toggle(isOn: Binding(get: {feed.voice == .on || feed.voice == .asks}, set: {feed.speak($0)})) {
                        switch feed.voice {
                        case .refused: Label("Microphone Refused: See Settings", systemImage: "hand.raised")
                        case .failed: Label("No Microphone", systemImage: "exclamationmark.triangle")
                        case .on: Label(feed.recorded ? "Microphone: the Computer Listens" : "Microphone", systemImage: feed.recorded ? "mic.fill" : "mic")
                        default: Label("Microphone", systemImage: "mic.slash")
                        }
                    }
                }
                if feed.console, feed.state == .runs {
                    Menu {
                        Picker("Controller", selection: $controller) {
                            Label("None", systemImage: "nosign").tag(0)
                            Label("Joy-Con 2 as a Mouse", systemImage: "computermouse").tag(1)
                            Label("Pro Controller", systemImage: "gamecontroller").tag(2)
                            Label("GameCube Controller", systemImage: "gamecontroller").tag(3)
                        }
                    } label: {Label("Controller", systemImage: feed.played ? "gamecontroller.fill" : "gamecontroller")}
                    if kind != .off {
                        let pad = feed.remote.console
                        Button {pad.tap(.home)} label: {Label("Home", systemImage: "house")}
                        Button {pad.tap(.capture)} label: {Label("Screenshot on the Console", systemImage: "camera.viewfinder")}
                        Button {pad.tap(.c)} label: {Label("C", systemImage: "c.circle")}
                    }
                }
                if feed.takes, feed.state == .runs {
                    Toggle(isOn: $control) {Label("Control the Computer", systemImage: "cursorarrow.rays")}
                    if control {
                        if !hardware.keyboard {Toggle(isOn: $typing) {Label("Keyboard", systemImage: "keyboard")}}
                        Button {feed.remote.tap(0x29)} label: {Label("Escape", systemImage: "escape")}
                    }
                }
            }
                .toggleStyle(.button).labelStyle(.iconOnly)
                .padding(10).glassBackgroundEffect().padding(.top, 12)
        }
        .onChange(of: controlling) {_, now in if now {controls = true} else {typing = false}}
        // Whoever connects a keyboard has it for the computer; visionOS's own then stays away. The button takes the hands off again.
        .onChange(of: hardware.keyboard && feed.takes, initial: true) {_, now in if now {typing = false; control = true}}
        .onChange(of: kind, initial: true) {_, now in feed.remote.console.kind = now}
        .persistentSystemOverlays(controls || feed.state != .runs ? .automatic : .hidden)
        .task(id: [controls, feed.state == .runs, curved, controlling]) {
            guard controls, !controlling, feed.state == .runs, (try? await Task.sleep(for: .seconds(8))) != nil else {return}
            withAnimation {controls = false}
        }
        .onChange(of: phase, initial: true) {_, now in if now == .background {feed.background()} else {feed.run(true)}}
        .onDisappear {feed.run(false)}
        .onChange(of: shape) {_, now in say("shape \(now.rawValue)")}
#if CYCLE
        .task {
            while (try? await Task.sleep(for: .seconds(12))) != nil {
                if feed.voice == .off {feed.speak(true)}
                shape = Shape.allCases[(Shape.allCases.firstIndex(of: shape)! + 1) % Shape.allCases.count]
                if shape == .whole {curved.toggle()}
            }
        }
#endif
        .frame(minWidth: 360 * shape.aspect, maxWidth: 2560, minHeight: 360, maxHeight: 2560 / shape.aspect)
        .aspectRatio(shape.aspect, contentMode: .fit)
    }
}

@main struct DisplayInput: App {
    var body: some SwiftUI.Scene {
        WindowGroup {ContentView()}
            .windowStyle(.plain)
            .windowResizability(.contentSize)
            .defaultSize(width: 1280, height: 720)
    }
}
