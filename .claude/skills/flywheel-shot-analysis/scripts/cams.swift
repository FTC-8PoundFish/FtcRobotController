// Lists cameras the Mac can see (the iPhone shows up via Continuity Camera): swift cams.swift
import AVFoundation
print("auth:", AVCaptureDevice.authorizationStatus(for: .video).rawValue)
let s = AVCaptureDevice.DiscoverySession(deviceTypes: [.continuityCamera, .external, .builtInWideAngleCamera, .deskViewCamera], mediaType: .video, position: .unspecified)
for d in s.devices { print(d.deviceType.rawValue, "|", d.localizedName, "|", d.uniqueID, "| formats:", d.formats.count) }
