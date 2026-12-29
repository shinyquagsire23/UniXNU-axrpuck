// Display Input: the screen of a computer on the puck's data port, as a window. The kernel's half is package/AxrpuckDpIn.cpp; it keeps the
// DisplayPort input on for as long as this app asks for pictures (kern.axrpuck_dpin), so that the cable is USB 3 again when the app is closed.
import Metal
import QuartzCore
import RealityKit
import SwiftUI

// Smaller copies of the picture for the window, which shows fewer dots than the picture has: `defaults`' "levels", for comparisons.
let levels = max(1, min(4, UserDefaults.standard.object(forKey: "levels") as? Int ?? 1))
let width = 1920, height = 1080, rowBytes = width * 2

func say(_ text: String) {NSLog("puck_dpin: %@", text)}

@MainActor @Observable final class Feed: NSObject {
    enum State: Equatable {case unavailable(Int32), waiting, connected, runs, unfit(Int, Int)}
    private(set) var state = State.waiting
    @ObservationIgnored var source: UInt32 = 0          // what the port shall be ready for: Source
    @ObservationIgnored let texture: LowLevelTexture?
    @ObservationIgnored private let queue: MTLCommandQueue?
    @ObservationIgnored private let unpack: MTLRenderPipelineState?
    @ObservationIgnored private var uploads: [MTLBuffer] = []
    @ObservationIgnored private let free = DispatchSemaphore(value: 3)
    @ObservationIgnored private var link: CADisplayLink?
    @ObservationIgnored private var last: UInt32 = 0
    @ObservationIgnored private var count = Count()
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
    }

    func run(_ on: Bool) {
        if on == (link != nil) {return}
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
        }
    }

    private func set(_ new: State) {
        if new != state {state = new; say("\(new)")}
    }

    @objc private func tick() {
        var view = AxrpuckDpInView(), size = MemoryLayout<AxrpuckDpInView>.size
        if sysctlbyname("kern.axrpuck_dpin", &view, &size, &source, MemoryLayout<UInt32>.size) != 0 {return set(.unavailable(errno))}
        guard view.magic == UInt32(AXRPUCK_DPIN_MAGIC), Int(view.bytes) == size, Int(view.row_bytes) == rowBytes else {return set(.unavailable(0))}
        switch Int(view.state) {
        case Int(AXRPUCK_DPIN_RUNS): set(.runs)
        case Int(AXRPUCK_DPIN_UNFIT): set(.unfit(Int(view.width), Int(view.height)))
        case Int(AXRPUCK_DPIN_CONNECTED): set(.connected)
        default: set(.waiting)
        }
        let number = view.latest >> 2
        if view.latest != 0, view.address != 0, view.latest != last {
            if last != 0, number > last >> 2 {count.missed += Int(number - (last >> 2)) - 1}
            last = view.latest
            draw(UnsafeRawPointer(bitPattern: UInt(view.address))! + Int(view.latest & 3) * Int(view.slot_bytes))
        }
        let now = CACurrentMediaTime()
        if now - count.since >= 10 {
            let c = count
            if c.shown > 0 {
                say(String(format: "%.1f pictures a second, %d missed, %d busy, %.2f ms a copy", Double(c.shown) / (now - c.since), c.missed, c.busy,
                           c.copying * 1000 / Double(c.shown)))
            }
            count = Count()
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
// A screen `w` metres wide, bent around an upright axis in front of it; `bend` is the angle it covers, 0 flat.
func screen(_ w: Float, bend: Float) throws -> MeshResource {
    let h = w * Float(height) / Float(width), steps = bend > 0 ? 48 : 1
    var m = MeshDescriptor(name: "screen")
    var positions: [SIMD3<Float>] = [], places: [SIMD2<Float>] = [], triangles: [UInt32] = []
    for i in 0...steps {
        let u = Float(i) / Float(steps)
        let a = (u - 0.5) * bend, r = bend > 0 ? w / bend : 0
        let x = bend > 0 ? r * sin(a) : (u - 0.5) * w, z = bend > 0 ? r * (1 - cos(a)) : 0
        positions += [SIMD3(x, -h / 2, z), SIMD3(x, h / 2, z)]
        places += [SIMD2(u, 0), SIMD2(u, 1)]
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
    @State private var panel = ModelEntity()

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
                    say("the screen has its texture")
                }
                content.add(panel)
            } update: {content in
                let box = content.convert(space.frame(in: .local), from: .local, to: .scene)
                let w = min(box.extents.x, box.extents.y * Float(width) / Float(height))
                if w > 0, let mesh = try? screen(w, bend: curved ? bend : 0) {
                    panel.model?.mesh = mesh
                    // The bent screen's sides stay in the window's plane and its middle lies behind: what takes the taps is in front of all of it.
                    panel.position = SIMD3(box.center.x, box.center.y, curved ? -w / bend * (1 - cos(bend / 2)) : 0)
                }
            }
        }
        .frame(depth: 0)
    }
}

enum Source: Int, CaseIterable, Identifiable {
    case computer = 0, switch2 = 2
    var id: Int {rawValue}
    var name: String {self == .computer ? "Computer" : "Switch 2"}
    var symbol: String {self == .computer ? "laptopcomputer" : "gamecontroller"}
}

struct ContentView: View {
    @State private var feed = Feed()
    @AppStorage("source") private var source = Source.computer
    @AppStorage("curved") private var curved = false
    @Environment(\.scenePhase) private var phase
    @State private var controls = true            // the button and the window's bar; a tap on the screen shows and hides them, as with a film

    private var words: (String, String, String)? {
        switch feed.state {
        case .runs: nil
        case .waiting where source == .switch2:
            ("gamecontroller", "Waiting for a Switch 2", "Plug it into the puck's data port. The puck acts as its dock and powers it from the battery.")
        case .waiting: ("cable.connector", "Waiting for a Computer", "Plug it into the puck's data port. It sees a display named AXR Puck.")
        case .connected: ("display", "Connected", "Waiting for the first picture.")
        case .unfit(let w, let h): ("aspectratio", "This Picture Does Not Fit", "The computer sends \(w) by \(h). Set the display to 1920 by 1080.")
        case .unavailable(let error): ("exclamationmark.triangle", "No Display Input", "This system image has no DisplayPort input (\(error)).")
        }
    }

    var body: some View {
        ZStack {
            ScreenView(feed: feed, curved: curved).opacity(feed.state == .runs ? 1 : 0)
            if feed.state == .runs {
                // Takes the taps and carries the pointer, which visionOS draws neither over an entity nor over a clear view.
                Rectangle().fill(.black.opacity(0.01)).contentShape(.rect).onTapGesture {withAnimation {controls.toggle()}}.offset(z: 6)
            }
            if let (symbol, title, text) = words {
                ContentUnavailableView(title, systemImage: symbol, description: Text(text))
                    .frame(maxWidth: .infinity, maxHeight: .infinity)
                    .glassBackgroundEffect()
            }
        }
        .ornament(visibility: controls || feed.state != .runs ? .visible : .hidden, attachmentAnchor: .scene(.bottom), contentAlignment: .top) {
            HStack(spacing: 12) {
                Picker("Source", selection: $source) {ForEach(Source.allCases) {Label($0.name, systemImage: $0.symbol).tag($0)}}
                    .pickerStyle(.segmented).frame(width: 260)
                Toggle(isOn: $curved) {Label("Curved", systemImage: "pano")}.toggleStyle(.button).labelStyle(.iconOnly)
            }
                .padding(10).glassBackgroundEffect().padding(.top, 12)
        }
        .persistentSystemOverlays(controls || feed.state != .runs ? .automatic : .hidden)
        .task(id: [controls, feed.state == .runs, curved]) {
            guard controls, feed.state == .runs, (try? await Task.sleep(for: .seconds(8))) != nil else {return}
            withAnimation {controls = false}
        }
        .onChange(of: source, initial: true) {_, now in feed.source = UInt32(now.rawValue)}
        .onChange(of: phase, initial: true) {_, now in feed.run(now != .background)}
        .onDisappear {feed.run(false)}
    }
}

@main struct DisplayInput: App {
    var body: some SwiftUI.Scene {
        WindowGroup {ContentView().frame(minWidth: 640, maxWidth: 2560, minHeight: 360, maxHeight: 1440).aspectRatio(16 / 9, contentMode: .fit)}
            .windowStyle(.plain)
            .windowResizability(.contentSize)
            .defaultSize(width: 1280, height: 720)
    }
}
