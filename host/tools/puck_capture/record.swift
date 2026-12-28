// record DEVICE SECONDS OUT: raw Float32 samples of one capture device, chosen by its exact name (never the default input).
// Prints "RATE CHANNELS". ffmpeg's avfoundation input drops about half of the card's audio buffers; this keeps them all.
import AVFoundation

final class Sink: NSObject, AVCaptureAudioDataOutputSampleBufferDelegate {
    let file: FileHandle
    var format: AudioStreamBasicDescription?
    init(_ file: FileHandle) { self.file = file }
    func captureOutput(_ output: AVCaptureOutput, didOutput buffer: CMSampleBuffer, from connection: AVCaptureConnection) {
        if format == nil, let d = CMSampleBufferGetFormatDescription(buffer) {
            format = CMAudioFormatDescriptionGetStreamBasicDescription(d)?.pointee
        }
        guard let block = CMSampleBufferGetDataBuffer(buffer) else { return }
        var data = Data(count: CMBlockBufferGetDataLength(block))
        let length = data.count
        _ = data.withUnsafeMutableBytes { CMBlockBufferCopyDataBytes(block, atOffset: 0, dataLength: length, destination: $0.baseAddress!) }
        file.write(data)
    }
}
func fail(_ text: String) -> Never { FileHandle.standardError.write((text + "\n").data(using: .utf8)!); exit(1) }

let a = CommandLine.arguments
guard a.count == 4, let seconds = Double(a[2]) else { fail("usage: record DEVICE SECONDS OUT") }
if AVCaptureDevice.authorizationStatus(for: .audio) != .authorized { fail("macOS does not let this terminal use audio inputs (Privacy & Security > Microphone)") }
let found = AVCaptureDevice.DiscoverySession(deviceTypes: [.microphone, .external], mediaType: .audio, position: .unspecified).devices
guard let device = found.first(where: { $0.localizedName == a[1] }) else { fail("no audio device \"\(a[1])\"") }
FileManager.default.createFile(atPath: a[3], contents: nil)
guard let file = FileHandle(forWritingAtPath: a[3]), let input = try? AVCaptureDeviceInput(device: device) else { fail("cannot open") }
let session = AVCaptureSession(), output = AVCaptureAudioDataOutput(), sink = Sink(file), queue = DispatchQueue(label: "audio")
output.audioSettings = [AVFormatIDKey: kAudioFormatLinearPCM, AVLinearPCMBitDepthKey: 32, AVLinearPCMIsFloatKey: true,
                        AVLinearPCMIsBigEndianKey: false, AVLinearPCMIsNonInterleaved: false]
output.setSampleBufferDelegate(sink, queue: queue)
session.addInput(input)
session.addOutput(output)
session.startRunning()
Thread.sleep(forTimeInterval: seconds)
session.stopRunning()
queue.sync {}
guard let f = sink.format else { fail("the device sent nothing") }
print(Int(f.mSampleRate), f.mChannelsPerFrame)
