// Contact sheet of video frames: swift sheet.swift <video> <out.jpg> <start_s> <step_s> <count>
// 4 columns of 480x360 tiles (4:3 video), each labelled with its time.
import AVFoundation
import AppKit
let a = CommandLine.arguments
let asset = AVURLAsset(url: URL(fileURLWithPath: a[1]))
let start = Double(a[3])!, step = Double(a[4])!, n = Int(a[5])!, cols = 4
let gen = AVAssetImageGenerator(asset: asset)
gen.appliesPreferredTrackTransform = true
gen.requestedTimeToleranceBefore = .zero; gen.requestedTimeToleranceAfter = .zero
gen.maximumSize = CGSize(width: 480, height: 480)
let cw = 480, ch = 360, rows = (n + cols - 1) / cols
let ctx = CGContext(data: nil, width: cw*cols, height: ch*rows, bitsPerComponent: 8, bytesPerRow: 0, space: CGColorSpaceCreateDeviceRGB(), bitmapInfo: CGImageAlphaInfo.premultipliedLast.rawValue)!
for i in 0..<n {
  let t = start + Double(i)*step
  guard let img = try? gen.copyCGImage(at: CMTime(seconds: t, preferredTimescale: 600), actualTime: nil) else { continue }
  let x = (i % cols)*cw, y = (rows - 1 - i/cols)*ch
  ctx.draw(img, in: CGRect(x: x, y: y, width: cw, height: ch))
  let s = NSAttributedString(string: String(format: "%.2fs", t), attributes: [.font: NSFont.boldSystemFont(ofSize: 26), .foregroundColor: NSColor.red])
  NSGraphicsContext.current = NSGraphicsContext(cgContext: ctx, flipped: false)
  s.draw(at: NSPoint(x: x+8, y: y+ch-34))
}
let rep = NSBitmapImageRep(cgImage: ctx.makeImage()!)
try! rep.representation(using: .jpeg, properties: [.compressionFactor: 0.7])!.write(to: URL(fileURLWithPath: a[2]))
