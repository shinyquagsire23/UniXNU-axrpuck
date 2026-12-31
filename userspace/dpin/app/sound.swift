// The computer's sound: the kernel records it from the bridge into a ring of 48 kHz stereo (package/AxrpuckDpInSound.cpp), and this plays it as the
// app's own, so that volume and place in the room are visionOS's business. The ring's reader keeps 40 ms of distance and evens out the two clocks.
import AVFAudio

final class Sound: Sendable {
    // What the audio thread needs; only that thread touches it while the engine runs.
    private final class Reader: @unchecked Sendable {
        let ring: UnsafePointer<AxRing>, samples: UnsafePointer<Int16>
        var state = AxRingReader()
        let period = UnsafeMutablePointer<Int16>.allocate(capacity: Int(AX_RING_PERIOD * AX_RING_CHANNELS))
        var used = Int(AX_RING_PERIOD)
        init(_ address: UInt64) {
            let base = UnsafeRawPointer(bitPattern: UInt(address))!
            ring = base.assumingMemoryBound(to: AxRing.self)
            samples = (base + Int(AX_RING_DATA_OFFSET)).assumingMemoryBound(to: Int16.self)
        }
        deinit {period.deallocate()}
        func fill(_ frames: Int, _ left: UnsafeMutablePointer<Float>, _ right: UnsafeMutablePointer<Float>) {
            for i in 0..<frames {
                if used == Int(AX_RING_PERIOD) {_ = axRingTake(&state, ring, samples, period); used = 0}
                left[i] = Float(period[2 * used]) / 32768
                right[i] = Float(period[2 * used + 1]) / 32768
                used += 1
            }
        }
    }
    private let engine = AVAudioEngine()
    private let reader: Reader

    @MainActor init?(_ address: UInt64) {
        guard address != 0, let format = AVAudioFormat(standardFormatWithSampleRate: 48000, channels: 2) else {return nil}
        let reader = Reader(address)
        guard reader.ring.pointee.magic == AX_RING_MAGIC, reader.ring.pointee.channels == AX_RING_CHANNELS else {return nil}
        self.reader = reader
        let source = AVAudioSourceNode(format: format) {_, _, frames, list in
            let buffers = UnsafeMutableAudioBufferListPointer(list)
            guard buffers.count == 2, let l = buffers[0].mData, let r = buffers[1].mData else {return kAudio_ParamError}
            reader.fill(Int(frames), l.assumingMemoryBound(to: Float.self), r.assumingMemoryBound(to: Float.self))
            return noErr
        }
        engine.attach(source)
        engine.connect(source, to: engine.mainMixerNode, format: format)
    }
    // One session for both directions; the microphone (mic.swift) changes it, and the player starts again by itself.
    @MainActor private(set) static var records = false
    @MainActor static func session(records now: Bool) throws {
        let s = AVAudioSession.sharedInstance()
        records = now
        if now {try s.setCategory(.playAndRecord, mode: .default, options: [.defaultToSpeaker, .allowBluetoothA2DP])}
        else {try s.setCategory(.playback, mode: .moviePlayback)}
        try s.setPreferredIOBufferDuration(0.01)
        try s.setActive(true)
    }
    @MainActor func start() -> Bool {
        do {
            try Sound.session(records: Sound.records)
            try engine.start()
            let out = engine.outputNode.outputFormat(forBus: 0), s = AVAudioSession.sharedInstance()
            say("sound on: \(Int(out.sampleRate)) Hz, \(out.channelCount) channels, session \(Int(s.sampleRate)) Hz, pieces of \(Int(1000 * s.ioBufferDuration)) ms")
            return true
        } catch {say("no sound: \(error)"); return false}
    }
    @MainActor func stop() {engine.stop(); say("sound off: \(words)")}
    @MainActor var runs: Bool {engine.isRunning}
    @MainActor var words: String {
        let s = reader.state
        return "starts \(s.starts), ran dry \(s.dry), jumps \(s.jumps), evened \(s.slewed), distance \(s.average / 256)"
    }
}
