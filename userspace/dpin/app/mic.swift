// The microphone for the computer: what visionOS gives this app from the glasses' microphones, after its own question whether it may, goes over the
// cable as the sound of a USB microphone (kern.axrpuck_dpin). As it is: a computer takes the echo of its own sound out itself, as with any microphone.
import AVFAudio
import Synchronization

final class Mic: Sendable {
    // From the audio thread to the one that sends: samples of one channel at the input's rate.
    private final class Pipe: @unchecked Sendable {
        static let room = 32768
        let data = UnsafeMutablePointer<Float>.allocate(capacity: room)
        let written = Atomic<Int>(0)
        var read = 0, part = 0.0                       // the sending thread's
        var loud: Float = 0, sent = 0
        let news = DispatchSemaphore(value: 0)
        let ended = Atomic<Bool>(false), oldest = Atomic<Int>(0), pieces = Atomic<Int>(0)     // microseconds from the microphone to here, the most of them
        deinit {data.deallocate()}
        func put(_ p: UnsafePointer<Float>, _ n: Int) {
            let at = written.load(ordering: .relaxed)
            for i in 0..<n {data[(at + i) % Pipe.room] = p[i]}
            written.store(at + n, ordering: .releasing)
        }
        // Everything there is, at 48 kHz, in reports of 1 to 10 ms.
        func send(_ rate: Double) {
            let end = written.load(ordering: .acquiring)
            if end - read > Pipe.room / 2 {read = end}
            let step = rate / 48000
            while true {
                let count = min(480, Int((Double(end - 1 - read) - part - 1) / step))
                guard count >= 48 else {break}
                var report = [Int16](repeating: 0, count: count + 1)
                report[0] = Int16(AXRPUCK_DPIN_SOUND)
                for i in 1...count {
                    let a = data[read % Pipe.room], b = data[(read + 1) % Pipe.room], v = a + (b - a) * Float(part)
                    loud = max(loud, abs(v))
                    report[i] = Int16(max(-1, min(1, v)) * 32767)
                    part += step
                    let whole = Int(part)
                    read += whole
                    part -= Double(whole)
                }
                _ = sysctlbyname("kern.axrpuck_dpin", nil, nil, &report, report.count * 2)
                sent += 1
            }
        }
    }
    private let engine = AVAudioEngine()
    private let pipe = Pipe()
#if CYCLE
    private let timer: DispatchSourceTimer
#endif

    // Asks visionOS, which asks the user the first time.
#if CYCLE                                                   // build.sh cycle: a tone in place of the room, 440 Hz at a quarter of full scale
    static func allowed() async -> Bool {true}
    private final class Tone: @unchecked Sendable {var made = 0; let since = DispatchTime.now().uptimeNanoseconds}
    @MainActor init?() {
        timer = DispatchSource.makeTimerSource(queue: .global(qos: .userInteractive))
        let pipe = pipe, tone = Tone()
        timer.schedule(deadline: .now(), repeating: 0.01, leeway: .milliseconds(1))
        timer.setEventHandler {
            let due = Int((DispatchTime.now().uptimeNanoseconds - tone.since) / 1000 * 48 / 1000)
            let piece = (tone.made..<max(due, tone.made)).prefix(4800).map {Float(0.25 * sin(2 * Double.pi * 440 * Double($0 % 1200) / 48000))}
            tone.made += piece.count
            piece.withUnsafeBufferPointer {if let p = $0.baseAddress {pipe.put(p, $0.count)}}
            pipe.send(48000)
        }
        timer.resume()
        say("tone on")
    }
    @MainActor var runs: Bool {true}
#else
    static func allowed() async -> Bool {await AVAudioApplication.requestRecordPermission()}

    @MainActor init?() {
        do {
            try Sound.session(records: true)
            let format = engine.inputNode.outputFormat(forBus: 0)
            guard format.sampleRate > 0, format.channelCount > 0 else {say("no microphone"); throw CocoaError(.featureUnsupported)}
            let pipe = pipe, rate = format.sampleRate
            let sink = AVAudioSinkNode {time, frames, list in
                let buffers = UnsafeMutableAudioBufferListPointer(UnsafeMutablePointer(mutating: list))
                if let first = buffers.first, first.mNumberChannels == 1, let p = first.mData {pipe.put(p.assumingMemoryBound(to: Float.self), Int(frames))}
                let now = AVAudioTime.seconds(forHostTime: mach_absolute_time()), then = AVAudioTime.seconds(forHostTime: time.pointee.mHostTime)
                pipe.oldest.max(Int(1e6 * (now - then)), ordering: .relaxed)
                pipe.pieces.add(1, ordering: .relaxed)
                pipe.news.signal()
                return noErr
            }
            engine.attach(sink)
            engine.connect(engine.inputNode, to: sink, format: format)
            try engine.start()
            let sender = Thread {
                while true {
                    pipe.news.wait()
                    if pipe.ended.load(ordering: .acquiring) {break}
                    pipe.send(rate)
                    if pipe.pieces.load(ordering: .relaxed) == 500 {
                        say("microphone: up to \(pipe.oldest.load(ordering: .relaxed) / 1000) ms old, \(pipe.sent) reports")
                        pipe.pieces.add(1, ordering: .relaxed)
                    }
                }
            }
            sender.qualityOfService = .userInteractive
            sender.start()
            let s = AVAudioSession.sharedInstance()
            say("microphone on: \(Int(rate)) Hz, \(format.channelCount) channels, pieces of \(Int(1000 * s.ioBufferDuration)) ms, input latency \(Int(1000 * s.inputLatency)) ms")
        } catch {
            say("no microphone: \(error)")
            try? Sound.session(records: false)
            return nil
        }
    }
    @MainActor var runs: Bool {engine.isRunning}
#endif
    @MainActor func stop() {
#if CYCLE
        timer.cancel()
#endif
        pipe.ended.store(true, ordering: .releasing)
        pipe.news.signal()
        engine.stop()
        try? Sound.session(records: false)
        say("microphone off: \(pipe.sent) reports, peak \(pipe.loud)")
    }
}
