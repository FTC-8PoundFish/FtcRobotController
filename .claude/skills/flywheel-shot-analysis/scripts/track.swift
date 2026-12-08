// Ball tracker: finds moving yellow balls, tracks them, and renders their trajectories.
//   swift -O track.swift analyze <in.mov> <tracks.txt>
//   swift -O track.swift render  <in.mov> <tracks.txt> <out.mp4>
import AVFoundation
import AppKit
import CoreVideo

let S = 4  // detection downscale

func reader(_ path: String) -> (AVAssetReader, AVAssetReaderTrackOutput, AVAssetTrack) {
    let asset = AVURLAsset(url: URL(fileURLWithPath: path))
    let track = asset.tracks(withMediaType: .video)[0]
    let r = try! AVAssetReader(asset: asset)
    let out = AVAssetReaderTrackOutput(track: track, outputSettings:
        [kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_32BGRA])
    out.alwaysCopiesSampleData = false
    r.add(out)
    r.startReading()
    return (r, out, track)
}

struct Det { var x: Double; var y: Double; var area: Int }
struct Pt { var f: Int; var x: Double; var y: Double }
final class Track { var pts: [Pt] = []; var misses = 0
    func predict(_ f: Int) -> (Double, Double) {
        let n = pts.count, last = pts[n-1]
        if n < 2 { return (last.x, last.y) }
        let p = pts[n-2], dt = Double(last.f - p.f)
        let vx = (last.x - p.x)/dt, vy = (last.y - p.y)/dt, k = Double(f - last.f)
        return (last.x + vx*k, last.y + vy*k)
    }
}

let args = CommandLine.arguments
let mode = args[1], inPath = args[2], trackPath = args[3]

if mode == "analyze" {
    let (r, out, _) = reader(inPath)
    var frames: [[UInt8]] = []; var times: [Double] = []
    var W = 0, H = 0
    // Optional time window (seconds): T0..T1. Frame indices stay absolute (base + index).
    let env = ProcessInfo.processInfo.environment
    let T0 = Double(env["T0"] ?? "0")!, T1 = Double(env["T1"] ?? "1e9")!
    var fi = -1, base = -1
    while let sb = out.copyNextSampleBuffer(), let pb = CMSampleBufferGetImageBuffer(sb) {
        fi += 1
        let tsec = CMTimeGetSeconds(CMSampleBufferGetPresentationTimeStamp(sb))
        if tsec < T0 || tsec > T1 { continue }
        if base < 0 { base = fi }
        CVPixelBufferLockBaseAddress(pb, .readOnly)
        let w = CVPixelBufferGetWidth(pb), h = CVPixelBufferGetHeight(pb), bpr = CVPixelBufferGetBytesPerRow(pb)
        let base = CVPixelBufferGetBaseAddress(pb)!.assumingMemoryBound(to: UInt8.self)
        W = w / S; H = h / S
        var small = [UInt8](repeating: 0, count: W*H*3)
        for y in 0..<H { for x in 0..<W {
            // average a 2x2 patch in the middle of each SxS cell
            var b = 0, g = 0, rr = 0
            for dy in 1...2 { for dx in 1...2 {
                let o = (y*S+dy)*bpr + (x*S+dx)*4
                b += Int(base[o]); g += Int(base[o+1]); rr += Int(base[o+2]) } }
            let i = (y*W+x)*3
            small[i] = UInt8(rr/4); small[i+1] = UInt8(g/4); small[i+2] = UInt8(b/4)
        } }
        CVPixelBufferUnlockBaseAddress(pb, .readOnly)
        frames.append(small); times.append(CMTimeGetSeconds(CMSampleBufferGetPresentationTimeStamp(sb)))
    }
    _ = r
    let N = frames.count
    print("frames \(N), small \(W)x\(H), fps ~\(Double(N-1)/(times[N-1]-times[0]))")

    // Background: per-pixel median over every 3rd frame.
    var bg = [UInt8](repeating: 0, count: W*H*3)
    let sample = stride(from: 0, to: N, by: 3).map { $0 }
    var buf = [UInt8](repeating: 0, count: sample.count)
    for i in 0..<(W*H*3) {
        for (k, f) in sample.enumerated() { buf[k] = frames[f][i] }
        buf.sort(); bg[i] = buf[buf.count/2]
    }

    // Detect moving yellow blobs.
    var dets: [[Det]] = []
    var mask = [Bool](repeating: false, count: W*H)
    var seen = [Bool](repeating: false, count: W*H)
    var stack: [Int] = []
    for f in 0..<N {
        let fr = frames[f]
        for p in 0..<(W*H) {
            let r0 = Int(fr[p*3]), g0 = Int(fr[p*3+1]), b0 = Int(fr[p*3+2])
            let yellow = r0 > 140 && g0 > 115 && b0 < 120 && r0 - b0 > 70 && g0 - b0 > 45
            let diff = abs(r0 - Int(bg[p*3])) + abs(g0 - Int(bg[p*3+1])) + abs(b0 - Int(bg[p*3+2]))
            mask[p] = yellow && diff > 70
            seen[p] = false
        }
        var list: [Det] = []
        for p in 0..<(W*H) where mask[p] && !seen[p] {
            seen[p] = true; stack = [p]; var sx = 0, sy = 0, n = 0
            while let q = stack.popLast() {
                let qx = q % W, qy = q / W; sx += qx; sy += qy; n += 1
                for (dx, dy) in [(1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,-1),(1,-1),(-1,1)] {
                    let nx = qx+dx, ny = qy+dy
                    if nx >= 0 && ny >= 0 && nx < W && ny < H { let nq = ny*W+nx
                        if mask[nq] && !seen[nq] { seen[nq] = true; stack.append(nq) } }
                }
            }
            if n >= 3 && n <= 500 { list.append(Det(x: Double(sx)/Double(n), y: Double(sy)/Double(n), area: n)) }
        }
        dets.append(list)
    }

    // Greedy nearest-neighbour tracking with constant-velocity prediction.
    var active: [Track] = [], done: [Track] = []
    for f in 0..<N {
        var pairs: [(Double, Int, Int)] = []
        for (ti, t) in active.enumerated() {
            let (px, py) = t.predict(f)
            for (di, d) in dets[f].enumerated() {
                let dist = hypot(d.x - px, d.y - py)
                if dist < 22 + 4*Double(t.misses) { pairs.append((dist, ti, di)) }
            }
        }
        pairs.sort { $0.0 < $1.0 }
        var usedT = Set<Int>(), usedD = Set<Int>()
        for (_, ti, di) in pairs where !usedT.contains(ti) && !usedD.contains(di) {
            usedT.insert(ti); usedD.insert(di)
            active[ti].pts.append(Pt(f: f, x: dets[f][di].x, y: dets[f][di].y)); active[ti].misses = 0
        }
        for (ti, t) in active.enumerated() where !usedT.contains(ti) { t.misses += 1 }
        for (di, d) in dets[f].enumerated() where !usedD.contains(di) {
            let t = Track(); t.pts = [Pt(f: f, x: d.x, y: d.y)]; active.append(t)
        }
        done += active.filter { $0.misses > 6 }
        active = active.filter { $0.misses <= 6 }
    }
    done += active
    func span(_ t: Track) -> Double {
        let xs = t.pts.map { $0.x }, ys = t.pts.map { $0.y }
        return hypot(xs.max()! - xs.min()!, ys.max()! - ys.min()!)
    }
    let good = done.filter { $0.pts.count >= 6 && span($0) >= 25 }.sorted { $0.pts[0].f < $1.pts[0].f }
    var txt = "fps \(Double(N-1)/(times[N-1]-times[0]))\n"
    for (i, t) in good.enumerated() {
        let a = t.pts.first!, b = t.pts.last!
        print(String(format: "track %d: frames %d-%d (%.2f-%.2fs) n=%d  (%.0f,%.0f)->(%.0f,%.0f) span %.0f",
                     i, a.f + base, b.f + base, times[a.f], times[b.f], t.pts.count, a.x*Double(S), a.y*Double(S), b.x*Double(S), b.y*Double(S), span(t)*Double(S)))
        txt += "T " + t.pts.map { String(format: "%d:%.1f:%.1f", $0.f + base, $0.x*Double(S)+Double(S)/2, $0.y*Double(S)+Double(S)/2) }.joined(separator: " ") + "\n"
    }
    try! txt.write(toFile: trackPath, atomically: true, encoding: .utf8)
}

if mode == "render" {
    let outPath = args[4]
    let lines = try! String(contentsOfFile: trackPath, encoding: .utf8).split(separator: "\n")
    var tracks: [[Pt]] = []
    for l in lines where l.hasPrefix("T ") {
        tracks.append(l.dropFirst(2).split(separator: " ").map {
            let p = $0.split(separator: ":"); return Pt(f: Int(p[0])!, x: Double(p[1])!, y: Double(p[2])!) })
    }
    let names = args.count > 5 ? args[5].split(separator: ",").map(String.init) : tracks.indices.map { "Ball \($0+1)" }
    let colors: [NSColor] = [.systemRed, .systemGreen, .systemBlue, .systemPurple, .systemOrange, .systemPink]
    let (r, out, track) = reader(inPath)
    try? FileManager.default.removeItem(atPath: outPath)
    let w = Int(track.naturalSize.width), h = Int(track.naturalSize.height)
    // Optional crop ("zoom"): CROP="x,y,w,h" in source pixels, top-left origin.
    let cr = (ProcessInfo.processInfo.environment["CROP"] ?? "0,0,\(w),\(h)").split(separator: ",").map { Int($0)! }
    let (cx, cy, ow, oh) = (cr[0], cr[1], cr[2], cr[3])
    let writer = try! AVAssetWriter(outputURL: URL(fileURLWithPath: outPath), fileType: .mp4)
    let input = AVAssetWriterInput(mediaType: .video, outputSettings: [
        AVVideoCodecKey: AVVideoCodecType.h264, AVVideoWidthKey: ow, AVVideoHeightKey: oh,
        AVVideoCompressionPropertiesKey: [AVVideoAverageBitRateKey: 12_000_000]])
    input.transform = track.preferredTransform
    input.expectsMediaDataInRealTime = false
    let adaptor = AVAssetWriterInputPixelBufferAdaptor(assetWriterInput: input, sourcePixelBufferAttributes: [
        kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_32BGRA,
        kCVPixelBufferWidthKey as String: ow, kCVPixelBufferHeightKey as String: oh])
    writer.add(input); writer.startWriting(); writer.startSession(atSourceTime: .zero)
    let env = ProcessInfo.processInfo.environment
    // Optional render window R0..R1 (s): only those frames are written, starting at 0.
    let R0 = Double(env["R0"] ?? "0")!, R1 = Double(env["R1"] ?? "1e9")!
    // Optional telemetry graph: TELEM=csv (video_s,target,velocity,amps,feeding), OFFSET s added to its times,
    // graph covers R0..R1.
    var tel: [(t: Double, target: Double, vel: Double, amps: Double, feed: Bool)] = []
    if let tp = env["TELEM"] {
        let off = Double(env["OFFSET"] ?? "0")!
        for l in try! String(contentsOfFile: tp, encoding: .utf8).split(separator: "\n").dropFirst() {
            let c = l.split(separator: ",")
            let t = Double(c[0])! + off
            if t >= R0 && t <= R1 { tel.append((t, Double(c[1])!, Double(c[2])!, Double(c[3])!, c[4] == "yes")) }
        }
    }
    let VMIN = 1000.0, VMAX = 1450.0
    func drawGraph(_ g: CGContext, now: Double) {
        guard !tel.isEmpty else { return }
        let gx = 20.0, gy = 20.0, gw = Double(ow) - 40, gh = 230.0
        g.setFillColor(NSColor.black.withAlphaComponent(0.6).cgColor)
        g.fill(CGRect(x: gx, y: gy, width: gw, height: gh))
        func X(_ t: Double) -> Double { gx + 60 + (t - R0) / (R1 - R0) * (gw - 80) }
        func Y(_ v: Double) -> Double { gy + 20 + (min(max(v, VMIN), VMAX) - VMIN) / (VMAX - VMIN) * (gh - 50) }
        // feeding shading
        g.setFillColor(NSColor.systemYellow.withAlphaComponent(0.18).cgColor)
        for (i, p) in tel.enumerated() where p.feed && i + 1 < tel.count {
            g.fill(CGRect(x: X(p.t), y: gy + 20, width: X(tel[i+1].t) - X(p.t), height: gh - 50))
        }
        // grid + labels
        let small: [NSAttributedString.Key: Any] = [.font: NSFont.monospacedDigitSystemFont(ofSize: 18, weight: .regular),
                                                     .foregroundColor: NSColor.white.withAlphaComponent(0.8)]
        g.setLineWidth(1)
        for v in stride(from: 1100.0, through: 1400.0, by: 100.0) {
            g.setStrokeColor(NSColor.white.withAlphaComponent(0.2).cgColor)
            g.move(to: CGPoint(x: X(R0), y: Y(v))); g.addLine(to: CGPoint(x: X(R1), y: Y(v))); g.strokePath()
            NSAttributedString(string: String(format: "%.0f", v), attributes: small).draw(at: NSPoint(x: gx + 8, y: Y(v) - 10))
        }
        // target (dashed) and velocity up to now
        g.setStrokeColor(NSColor.white.withAlphaComponent(0.7).cgColor); g.setLineWidth(2); g.setLineDash(phase: 0, lengths: [8, 6])
        g.move(to: CGPoint(x: X(tel[0].t), y: Y(tel[0].target)))
        for p in tel { g.addLine(to: CGPoint(x: X(p.t), y: Y(p.target))) }
        g.strokePath(); g.setLineDash(phase: 0, lengths: [])
        let past = tel.filter { $0.t <= now }
        if let f0 = past.first {
            g.setStrokeColor(NSColor.systemCyan.cgColor); g.setLineWidth(4)
            g.move(to: CGPoint(x: X(f0.t), y: Y(f0.vel))); for p in past.dropFirst() { g.addLine(to: CGPoint(x: X(p.t), y: Y(p.vel))) }
            g.strokePath()
        }
        // cursor
        g.setStrokeColor(NSColor.white.cgColor); g.setLineWidth(2)
        g.move(to: CGPoint(x: X(now), y: gy + 15)); g.addLine(to: CGPoint(x: X(now), y: gy + gh - 25)); g.strokePath()
        let cur = past.last
        let title = String(format: "flywheel velocity  %@   target %.0f   (yellow = feeding)",
                           cur.map { String(format: "%.0f", $0.vel) } ?? "-", cur?.target ?? 0)
        NSAttributedString(string: title, attributes: [.font: NSFont.boldSystemFont(ofSize: 22), .foregroundColor: NSColor.white])
            .draw(at: NSPoint(x: gx + 60, y: gy + gh - 30))
    }
    var f = -1
    while let sb = out.copyNextSampleBuffer(), let pb = CMSampleBufferGetImageBuffer(sb) {
        f += 1
        let src = CMTimeGetSeconds(CMSampleBufferGetPresentationTimeStamp(sb))
        if src < R0 || src > R1 { continue }
        let ts = CMTime(seconds: src - R0, preferredTimescale: 600)
        CVPixelBufferLockBaseAddress(pb, [])
        let ctx = CGContext(data: CVPixelBufferGetBaseAddress(pb), width: w, height: h, bitsPerComponent: 8,
                            bytesPerRow: CVPixelBufferGetBytesPerRow(pb), space: CGColorSpaceCreateDeviceRGB(),
                            bitmapInfo: CGImageAlphaInfo.premultipliedFirst.rawValue | CGBitmapInfo.byteOrder32Little.rawValue)!
        NSGraphicsContext.current = NSGraphicsContext(cgContext: ctx, flipped: false)
        func P(_ p: Pt) -> CGPoint { CGPoint(x: p.x, y: Double(h) - p.y) }
        for (i, t) in tracks.enumerated() {
            let shown = t.filter { $0.f <= f }
            guard let first = shown.first else { continue }
            let c = colors[i % colors.count]
            ctx.setStrokeColor(c.cgColor); ctx.setLineWidth(6); ctx.setLineCap(.round); ctx.setLineJoin(.round)
            ctx.move(to: P(first)); for p in shown.dropFirst() { ctx.addLine(to: P(p)) }; ctx.strokePath()
            let cur = shown.last!
            if f - cur.f <= 2 {
                ctx.setLineWidth(4)
                ctx.strokeEllipse(in: CGRect(x: P(cur).x - 18, y: P(cur).y - 18, width: 36, height: 36))
            }
            let label = NSAttributedString(string: names[i], attributes: [
                .font: NSFont.boldSystemFont(ofSize: 34), .foregroundColor: c,
                .strokeColor: NSColor.white, .strokeWidth: -3])
            label.draw(at: NSPoint(x: P(cur).x + 22, y: P(cur).y + 10))
        }
        let time = NSAttributedString(string: String(format: "t = %.2f s", src), attributes: [
            .font: NSFont.monospacedDigitSystemFont(ofSize: 40, weight: .bold), .foregroundColor: NSColor.white,
            .strokeColor: NSColor.black, .strokeWidth: -3])
        time.draw(at: NSPoint(x: Double(cx) + 30, y: Double(h - cy) - 70))
        let cropped = ctx.makeImage()!.cropping(to: CGRect(x: cx, y: cy, width: ow, height: oh))!
        CVPixelBufferUnlockBaseAddress(pb, [])
        var ob: CVPixelBuffer?
        CVPixelBufferPoolCreatePixelBuffer(nil, adaptor.pixelBufferPool!, &ob)
        CVPixelBufferLockBaseAddress(ob!, [])
        let octx = CGContext(data: CVPixelBufferGetBaseAddress(ob!), width: ow, height: oh, bitsPerComponent: 8,
                             bytesPerRow: CVPixelBufferGetBytesPerRow(ob!), space: CGColorSpaceCreateDeviceRGB(),
                             bitmapInfo: CGImageAlphaInfo.premultipliedFirst.rawValue | CGBitmapInfo.byteOrder32Little.rawValue)!
        octx.draw(cropped, in: CGRect(x: 0, y: 0, width: ow, height: oh))
        NSGraphicsContext.current = NSGraphicsContext(cgContext: octx, flipped: false)
        drawGraph(octx, now: src)
        CVPixelBufferUnlockBaseAddress(ob!, [])
        while !input.isReadyForMoreMediaData { usleep(2000) }
        adaptor.append(ob!, withPresentationTime: ts)
    }
    _ = r
    input.markAsFinished()
    let sem = DispatchSemaphore(value: 0)
    writer.finishWriting { sem.signal() }
    sem.wait()
    print("wrote \(f) frames to \(outPath), status \(writer.status.rawValue) \(writer.error?.localizedDescription ?? "")")
}
