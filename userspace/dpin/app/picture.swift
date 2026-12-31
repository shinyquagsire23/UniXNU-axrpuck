// A picture of the other screen as it was sent, dot for dot, for Photos.
import ImageIO
import Photos
import UniformTypeIdentifiers

enum ShotError: Error {case picture, refused}

// U Y V Y, BT.709 in video range, as app/unpack.metal does it.
func png(_ from: Data, _ width: Int, _ height: Int) -> Data? {
    var rgb = [UInt8](repeating: 0, count: width * height * 4)
    from.withUnsafeBytes {(s: UnsafeRawBufferPointer) in
        rgb.withUnsafeMutableBufferPointer {d in
            for y in 0..<height {
                let row = y * width * 2
                for x in 0..<width {
                    let pair = row + (x & ~1) * 2
                    var u = Float(s[pair]), v = Float(s[pair + 2])
                    if x & 1 == 1, x < width - 1 {u = (u + Float(s[pair + 4])) / 2; v = (v + Float(s[pair + 6])) / 2}
                    let l = (Float(s[row + x * 2 + 1]) - 16) / 219, b = (u - 128) / 224, r = (v - 128) / 224, at = (y * width + x) * 4
                    d[at] = UInt8(max(0, min(1, l + 1.5748 * r)) * 255 + 0.5)
                    d[at + 1] = UInt8(max(0, min(1, l - 0.1873 * b - 0.4681 * r)) * 255 + 0.5)
                    d[at + 2] = UInt8(max(0, min(1, l + 1.8556 * b)) * 255 + 0.5)
                    d[at + 3] = 255
                }
            }
        }
    }
    let out = NSMutableData()
    guard let provider = CGDataProvider(data: Data(rgb) as CFData), let space = CGColorSpace(name: CGColorSpace.sRGB),
          let image = CGImage(width: width, height: height, bitsPerComponent: 8, bitsPerPixel: 32, bytesPerRow: width * 4, space: space,
                              bitmapInfo: CGBitmapInfo(rawValue: CGImageAlphaInfo.noneSkipLast.rawValue), provider: provider, decode: nil,
                              shouldInterpolate: false, intent: .defaultIntent),
          let to = CGImageDestinationCreateWithData(out, UTType.png.identifier as CFString, 1, nil) else {return nil}
    CGImageDestinationAddImage(to, image, nil)
    return CGImageDestinationFinalize(to) ? out as Data : nil
}

func save(_ picture: Data, _ width: Int, _ height: Int) async throws {
    guard let file = png(picture, width, height) else {throw ShotError.picture}
    let may = await PHPhotoLibrary.requestAuthorization(for: .addOnly)
    guard may == .authorized || may == .limited else {throw ShotError.refused}
    try await PHPhotoLibrary.shared().performChanges {
        PHAssetCreationRequest.forAsset().addResource(with: .photo, data: file, options: nil)
    }
}
