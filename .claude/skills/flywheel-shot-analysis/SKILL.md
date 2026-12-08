---
name: flywheel-shot-analysis
description: Record a launcher shot test with the iPhone camera (Continuity Camera) and FTC Dashboard telemetry at the same time, track each ball in the video, and render a zoomed video with per-ball trails and a live flywheel-speed graph. Use when the user wants to record, film, or analyze a flywheel / launcher burst (e.g. "record the next 4 balls", "check the shot video", "draw the ball paths").
---

# Flywheel shot recording and analysis

Records the iPhone camera and the FTC Dashboard telemetry together on the Mac clock, then
tracks the balls and renders `~/Downloads/<name>_tracked.mp4` with:
- one coloured trail + label per ball (launch to bin / floor),
- a live graph of flywheel velocity (cyan), target (dashed) and feeding (yellow shading),
- a 1.4x "zoom" crop on the bins and the robot.

Scripts are in `.claude/skills/flywheel-shot-analysis/scripts/` (call it `$K`). Put each run's
output in the session scratchpad, e.g. `$RUN=<scratchpad>/run1`.

## Requirements / gotchas (learned the hard way)

- **Run Swift as `swift -O script.swift ...`**. Compiled binaries in the scratchpad can't
  be executed (exit 126). The `-O` matters for `track.swift` (pixel loops).
- No ffmpeg, numpy or OpenCV here: everything uses AVFoundation (Swift) and plain Python.
- **iPhone camera**: shows up as "…iPhone… Camera" (`swift $K/cams.swift`). Keep the phone
  unlocked or on its stand near the Mac, camera pointed at the field. The first recording
  asks for camera permission (the user clicks Allow).
  - macOS has no zoom API for it; formats are 1080p or 1920x1440 (4:3). `record.swift` picks
    1920x1440 and must set the format *after* `session.startRunning()` (otherwise macOS resets
    it to 1080p). Continuity Camera delivers 30 fps even when 60 is requested.
  - Recording right after `startRunning()` fails with "Cannot Record": `record.swift` waits
    for the video connection first.
- **Telemetry**: websocket `ws://192.168.43.1:8000` (FTC Dashboard). Much better than scraping
  the dashboard page in Chrome (page reloads lose the data). The Mac must be on the robot's
  Wi-Fi; check with `curl -s -o /dev/null -w "%{http_code}" http://192.168.43.1:8080/dash`.
  The OpMode must send telemetry to the dashboard (`MultipleTelemetry`, interval 25 ms) with
  the numeric fields `target`, `velocity`, `current (A)` and a `Feeding: yes/no` line
  (FlywheelTuner and TRUE_DRIVE do). `telem.py` reads exactly those keys.
- **Battery**: check `batteryVoltage` in the robot status before a run. Under ~12 V the
  launcher can't hold its target and results are misleading (Dec 2026: 11.9 V ran ~40 under
  target, recovered in 0.95 s, scored 2/4; 13.6 V held target, 0.5 s, 4/4).

## 1. Before the run

Check the robot is reachable, what's running, the battery and the tuner config (reads a few
websocket messages):
```bash
cat > <scratchpad>/ws.swift <<'EOF'
import Foundation
let t = URLSession.shared.webSocketTask(with: URL(string: "ws://192.168.43.1:8000")!)
t.resume(); var n = 0
func recv() { t.receive { r in if case .success(.string(let s)) = r { n += 1; print(s.prefix(400)) }; if n < 8 { recv() } else { exit(0) } } }
recv(); t.send(.string("{\"type\":\"GET_ROBOT_STATUS\"}")) { _ in }
DispatchQueue.main.asyncAfter(deadline: .now() + 4) { exit(0) }; dispatchMain()
EOF
swift <scratchpad>/ws.swift 2>&1 | grep -o -E '"activeOpMode":"[^"]*"|"batteryVoltage":[0-9.]+|"TARGET_VELOCITY":\{[^}]*\}|"GATE_FEED":\{[^}]*\}|"FEED_POWER":\{[^}]*\}' | sort -u
```
Tell the user the battery voltage and the target; warn if under 12 V.

## 2. Record (background)

```bash
rm -rf $RUN; swift $K/record.swift $RUN 180 2>&1 | grep -v -E "warning:|^ *[0-9]* \||^\s*\||note:|^\s*$|deprecat"
```
Run it with `run_in_background: true`. After ~7 s confirm: `cat $RUN/sync.txt` has
`start_ms`, `grep -c RECEIVE_TELEMETRY $RUN/telemetry.jsonl` is > 0, `video.mov` is growing.
Then tell the user to shoot (FlywheelTuner: A = spin up, hold RB = feed) and say "done".

Stop when they say done (it also stops itself after the max seconds):
```bash
touch $RUN/stop; sleep 3; cat $RUN/sync.txt
```
Outputs: `video.mov`, `sync.txt` (Mac ms at start/stop), `telemetry.jsonl`.

## 3. Telemetry

```bash
python3 -I $K/telem.py $RUN
```
Writes `$RUN/telemetry.csv` (`video_s,target,velocity,amps,feeding`, times relative to the
video start) and prints when the launcher turned on and when feeding started/stopped, plus
FlywheelTuner's own Shots line. Then look at the trace around feeding:
```bash
awk -F, 'NR>1 && $1>=A && $1<=B && (k++%2==0) {printf "%.2f %s %s%s | ", $1,$3,$4,($5=="yes"?"F":""); n++; if(n%10==0) print ""}' $RUN/telemetry.csv
```
Report: speed before feeding (average vs target), lowest speed, time back to ~target, dips.
Velocity is reported in steps of 20 ticks/s, so average a window for the idle speed.

## 4. Track the balls

```bash
cd $K && T0=<feed_start-0.3> T1=<feed_start+4> swift -O track.swift analyze $RUN/video.mov $RUN/tracks.txt 2>&1 | grep -E "^frames|^track"
awk 'NR>1{n=split($0,a," "); printf "track %d:", NR-2; for(i=2;i<=n;i+=3){if(i>45)break; printf " %s", a[i]}; print ""}' $RUN/tracks.txt
```
How it works: background = per-pixel median, mask = yellow AND different from background,
blobs, then greedy nearest-neighbour tracking. Frame numbers are absolute (time = f / 30).
Points are `frame:x:y` in source pixels.

Reading the tracks (robot launch point was about (1450, 950) in the 1920x1440 view):
- Real shots start near the launch point and draw a smooth arc (x falls steadily, y goes
  up then down). Record each ball's launch frame and its peak (smallest y): a lower peak
  (larger y) means a slower ball.
- When a ball reaches the bin it often jumps ~40 px or splits into a short fragment (it goes
  behind the clear plastic). A track that later heads down to y > 1000 is a ball that bounced
  off the rim onto the floor: a **miss**. A ball sitting at one spot for a while then
  dropping = landed on the rim and rolled off.
- Short tracks that start mid-air near another ball are duplicates; drop them.
- If unsure, make a contact sheet and look: `swift $K/sheet.swift $RUN/video.mov $RUN/sheet.jpg <start> 0.1 16`.

Build `$RUN/balls.txt` (first line copied from tracks.txt, then one `T ...` line per ball in
launch order) with awk, joining continuation fragments (`f >` the ball's last frame) and
cutting a ball where it jumps to a different ball (`f <=` cutoff). Example:
```bash
awk 'NR==1{print; next}
{ t=NR-2; n=split($0,a," "); s="";
  for(i=2;i<=n;i++){ split(a[i],p,":"); f=p[1]+0;
    if(t==0||t==1) s=s" "a[i];
    else if(t==2 && f<=907) s=s" "a[i];       # cut ball 3 when it hits the floor
    else if(t==5) s=s" "a[i];                 # its floor bounce
    else if(t==3 && f<=940) s=s" "a[i]; }
  b[t]=s }
END{ print "T"b[0]; print "T"b[1]; print "T"b[2]b[5]; print "T"b[3] }' $RUN/tracks.txt > $RUN/balls.txt
```

## 5. Render

```bash
cd $K && CROP=320,180,1400,1050 R0=<feed_start-0.15> R1=<last landing+0.5> \
  TELEM=$RUN/telemetry.csv OFFSET=<s> \
  swift -O track.swift render $RUN/video.mov $RUN/balls.txt ~/Downloads/<name>_tracked.mp4 \
  "Ball 1,Ball 2,Ball 3 (miss),Ball 4" 2>&1 | grep -E "^wrote|error:"
```
- `CROP=x,y,w,h` in source pixels: 320,180,1400,1050 framed the bins + robot (1.4x). Check a
  new camera position with `swift $K/crop.swift $RUN/video.mov <out.jpg> <t> 320 180 1400 1050`.
- `OFFSET` shifts telemetry time onto video time: the speed starts dropping when the first ball
  hits the flywheel, a little before it shows up on video. Use
  `OFFSET = (first launch frame / 30) - (time the speed first drops)`; it was 0.15-0.35 s.
  Say in the report that the graph timing is approximate (about ±0.05 s).
- Ball names are optional (4th argument); colours are red, green, blue, purple.
- Verify by extracting a frame of the output (`crop.swift` with the full 1400x1050 rect, at a
  time after the last ball lands) and looking at it before reporting.

## 6. Report

A short table per ball: launch time, peak (px from top, lower = higher), result (in / rim /
floor). Plus idle speed vs target, lowest speed, recovery time, battery voltage, and the
output video path. Compare with previous runs when there are any.
