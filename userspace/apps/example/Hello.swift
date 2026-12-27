// A window that shows it runs: a colour, a counter driven by a timer, a button, and whether the app can keep a file.
import Combine
import SwiftUI

@main struct Hello: App {
    var body: some Scene {WindowGroup {Page()}.defaultSize(width: 700, height: 500)}
}

struct Page: View {
    @State private var seconds = 0
    @State private var presses = 0
    @State private var starts = 0
    private let clock = Timer.publish(every: 1, on: .main, in: .common).autoconnect()
    var body: some View {
        VStack(spacing: 24) {
            Text("Hello from our own app").font(.largeTitle)
            Text("running for \(seconds) s, started \(starts) times").monospacedDigit()
            Button("Pressed \(presses) times") {presses += 1}
        }
        .frame(maxWidth: .infinity, maxHeight: .infinity)
        .background(Color.teal.opacity(0.4))
        .onReceive(clock) {_ in seconds += 1}
        .onAppear {
            starts = UserDefaults.standard.integer(forKey: "starts") + 1
            UserDefaults.standard.set(starts, forKey: "starts")
            print("puck hello: started \(starts) times, home \(NSHomeDirectory())")
        }
    }
}
