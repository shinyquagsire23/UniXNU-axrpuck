// Checks that a second is a second. Apple's libraries take it that the processor's clock runs at 24 MHz; the puck's runs at 19.2 MHz.
// Swift's Task.sleep(for:) converts a time since the start, so there the error grows with the time the puck has been on.
import AVFoundation
import SwiftUI

@MainActor @Observable final class Checks {
    var lines: [String] = []
    private func say(_ line: String) { lines.append(line); NSLog("puck_clock: %@", line) }
    private func now() -> Double { Double(clock_gettime_nsec_np(CLOCK_UPTIME_RAW)) / 1e9 }
    private func took(_ name: String, _ start: Double, _ right: Double = 1) {
        let s = now() - start
        say(String(format: "%@ %@: %.3f s instead of %.3f", abs(s - right) < 0.12 * right ? "ok " : "BAD", name, s, right))
    }
    private func timer(_ s: Double) async {
        await withCheckedContinuation { c in DispatchQueue.global().asyncAfter(deadline: .now() + s) { c.resume() } }
    }
    /// One second's sleep, given up after eight.
    private func sleep(_ name: String, _ body: @escaping @Sendable () async -> Void) async {
        let start = now()
        var back = false
        let sleeper = Task { await body(); if !Task.isCancelled { back = true; took(name, start) } }
        for _ in 0..<32 where !back { await timer(0.25) }
        if !back { say(String(format: "BAD %@: not back after %.1f s", name, now() - start)); sleeper.cancel() }
    }
    func run() async {
        var base = mach_timebase_info_data_t()
        mach_timebase_info(&base)
        say(String(format: "%.0f s since the start, a tick is %d/%d ns", now(), base.numer, base.denom))
        let start = now()
        await timer(1); took("DispatchQueue.asyncAfter", start)
        async let one: Void = sleep("Task.sleep(nanoseconds:)") { try? await Task.sleep(nanoseconds: 1_000_000_000) }
        async let two: Void = sleep("Task.sleep(for:), continuous clock") { try? await Task.sleep(for: .seconds(1), clock: .continuous) }
        async let three: Void = sleep("Task.sleep(for:), suspending clock") { try? await Task.sleep(for: .seconds(1), clock: .suspending) }
        _ = await (one, two, three)
        let ticks = AVAudioTime.hostTime(forSeconds: 1)
        say(String(format: "%@ AVAudioTime: a second is %llu ticks", ticks * UInt64(base.numer) / UInt64(base.denom) / 1_000_000 == 1000 ? "ok " : "BAD", ticks))
        let host = AVAudioTime.seconds(forHostTime: mach_absolute_time())
        say(String(format: "%@ AVAudioTime: %.1f s since the start", abs(host - now()) < 1 ? "ok " : "BAD", host))
        // The sound clock a video follows, against the host clock.
        try? AVAudioSession.sharedInstance().setCategory(.playback)
        let engine = AVAudioEngine(), player = AVAudioPlayerNode()
        engine.attach(player); engine.connect(player, to: engine.mainMixerNode, format: nil)
        do {
            try engine.start(); player.play(); await timer(1)
            if let a = player.lastRenderTime { await timer(4)
                if let b = player.lastRenderTime {
                    let host = AVAudioTime.seconds(forHostTime: b.hostTime) - AVAudioTime.seconds(forHostTime: a.hostTime)
                    let sound = Double(b.sampleTime - a.sampleTime) / b.sampleRate
                    say(String(format: "%@ sound clock: %.3f s in %.3f s", abs(sound / host - 1) < 0.02 && abs(host - 4) < 0.5 ? "ok " : "BAD", sound, host))
                }
            }
            engine.stop()
        } catch { say("the sound did not start: \(error.localizedDescription)") }
        say("done")
    }
}

@main struct Clock: App {
    @State private var checks = Checks()
    var body: some Scene {
        WindowGroup {
            VStack(alignment: .leading, spacing: 12) { ForEach(checks.lines, id: \.self) { Text($0).font(.title3.monospaced()) } }
                .padding(40).task { await checks.run() }
        }
    }
}
