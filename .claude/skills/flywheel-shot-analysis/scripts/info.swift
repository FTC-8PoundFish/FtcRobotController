// Video duration, size, fps: swift info.swift <video>
import AVFoundation
let a = AVURLAsset(url: URL(fileURLWithPath: CommandLine.arguments[1]))
let t = a.tracks(withMediaType: .video)[0]
print("duration", CMTimeGetSeconds(a.duration), "size", t.naturalSize, "fps", t.nominalFrameRate, "transform", t.preferredTransform)
