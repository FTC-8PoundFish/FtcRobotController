// Records the iPhone (Continuity Camera) video and FTC Dashboard telemetry together, on the Mac clock.
//   swift record.swift <outDir> [maxSeconds]
// Stop early by creating <outDir>/stop. Writes:
//   <outDir>/video.mov        camera video
//   <outDir>/sync.txt         Mac wall-clock ms when recording started/stopped
//   <outDir>/telemetry.jsonl  one line per dashboard message: {"mac_ms":..., "msg":<raw json>}
import AVFoundation
import Foundation

let outDir = CommandLine.arguments[1]
let maxSeconds = CommandLine.arguments.count > 2 ? Double(CommandLine.arguments[2])! : 120
try? FileManager.default.createDirectory(atPath: outDir, withIntermediateDirectories: true)
try? FileManager.default.removeItem(atPath: outDir + "/stop")
func nowMs() -> Int64 { Int64(Date().timeIntervalSince1970 * 1000) }
func log(_ s: String) { print(s); fflush(stdout) }

// --- Telemetry over the dashboard websocket (reconnects if the robot drops) ---
FileManager.default.createFile(atPath: outDir + "/telemetry.jsonl", contents: nil)
let telem = FileHandle(forWritingAtPath: outDir + "/telemetry.jsonl")!
var telemCount = 0
var ws: URLSessionWebSocketTask?
func connect() {
    let t = URLSession.shared.webSocketTask(with: URL(string: "ws://192.168.43.1:8000")!)
    ws = t; t.resume()
    func recv() {
        t.receive { r in
            switch r {
            case .success(.string(let s)):
                telem.write(("{\"mac_ms\":\(nowMs()),\"msg\":" + s + "}\n").data(using: .utf8)!)
                if s.contains("RECEIVE_TELEMETRY") { telemCount += 1 }
                recv()
            case .success: recv()
            case .failure(let e):
                log("telemetry: \(e.localizedDescription) - retrying in 1 s")
                DispatchQueue.main.asyncAfter(deadline: .now() + 1) { connect() }
            }
        }
    }
    recv()
}
connect()
Timer.scheduledTimer(withTimeInterval: 0.5, repeats: true) { _ in
    ws?.send(.string("{\"type\":\"GET_ROBOT_STATUS\"}")) { _ in }
}

// --- iPhone camera ---
final class Rec: NSObject, AVCaptureFileOutputRecordingDelegate {
    func fileOutput(_ o: AVCaptureFileOutput, didStartRecordingTo u: URL, from c: [AVCaptureConnection]) {
        let s = "start_ms \(nowMs())\n"
        try? s.write(toFile: outDir + "/sync.txt", atomically: true, encoding: .utf8)
        log("RECORDING " + s)
    }
    func fileOutput(_ o: AVCaptureFileOutput, didFinishRecordingTo u: URL, from c: [AVCaptureConnection], error: Error?) {
        if let h = FileHandle(forWritingAtPath: outDir + "/sync.txt") { h.seekToEndOfFile(); h.write("stop_ms \(nowMs())\n".data(using: .utf8)!) }
        log("STOPPED \(error?.localizedDescription ?? "ok"), telemetry packets: \(telemCount)")
        exit(0)
    }
}
let rec = Rec()
let session = AVCaptureSession()
let output = AVCaptureMovieFileOutput()

func startCamera() {
    let devices = AVCaptureDevice.DiscoverySession(deviceTypes: [.continuityCamera, .external],
                                                   mediaType: .video, position: .unspecified).devices
    guard let cam = devices.first(where: { $0.localizedName.contains("iPhone") && !$0.localizedName.contains("Desk View") }) else {
        log("no iPhone camera found"); exit(2)
    }
    session.beginConfiguration()
    // (no sessionPreset: setting activeFormat below selects the format on macOS)
    session.addInput(try! AVCaptureDeviceInput(device: cam))
    session.addOutput(output)
    session.commitConfiguration()
    session.startRunning()
    // 1920x1440 (4:3, the full sensor view) at 60 fps: taller view to crop from, smoother ball tracking.
    // Set after startRunning: on macOS the session resets the format when it starts.
    if let fmt = cam.formats.first(where: {
        let d = CMVideoFormatDescriptionGetDimensions($0.formatDescription)
        return d.width == 1920 && d.height == 1440 && $0.videoSupportedFrameRateRanges.contains { $0.maxFrameRate >= 60 }
    }) {
        try! cam.lockForConfiguration()
        cam.activeFormat = fmt
        cam.activeVideoMinFrameDuration = CMTime(value: 1, timescale: 60)
        cam.activeVideoMaxFrameDuration = CMTime(value: 1, timescale: 60)
        cam.unlockForConfiguration()
    }
    let d = CMVideoFormatDescriptionGetDimensions(cam.activeFormat.formatDescription)
    log("camera: \(cam.localizedName) \(d.width)x\(d.height) @ \(1 / CMTimeGetSeconds(cam.activeVideoMinFrameDuration)) fps, waiting for its video stream")
    waitAndRecord(tries: 0)
}
// Continuity Camera takes a moment to start streaming; recording before that fails.
func waitAndRecord(tries: Int) {
    let active = output.connection(with: .video).map { $0.isActive && $0.isEnabled } ?? false
    if (active && session.isRunning && tries >= 10) || tries > 100 {
        let url = URL(fileURLWithPath: outDir + "/video.mov")
        try? FileManager.default.removeItem(at: url)
        output.startRecording(to: url, recordingDelegate: rec)
        return
    }
    DispatchQueue.main.asyncAfter(deadline: .now() + 0.1) { waitAndRecord(tries: tries + 1) }
}
func stop() { if output.isRecording { output.stopRecording() } else { exit(0) } }

AVCaptureDevice.requestAccess(for: .video) { ok in
    DispatchQueue.main.async {
        if !ok { log("camera permission denied"); exit(3) }
        startCamera()
    }
}
Timer.scheduledTimer(withTimeInterval: 0.2, repeats: true) { _ in
    if FileManager.default.fileExists(atPath: outDir + "/stop") { stop() }
}
DispatchQueue.main.asyncAfter(deadline: .now() + maxSeconds) { stop() }
signal(SIGINT) { _ in DispatchQueue.main.async { stop() } }
RunLoop.main.run()
