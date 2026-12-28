import AVFoundation
import MetalKit
import RCPhysics

final class Capture {
  let renderer = Renderer(), game = Session()
  lazy var hud = HUD(game)
  let w = 1280, h = 800
  var pass = MTLRenderPassDescriptor()
  var result: MTLTexture!
  init() {
    hud.renderer = renderer
    func texture(_ format: MTLPixelFormat, _ aa: Bool) -> MTLTexture {
      let d = MTLTextureDescriptor.texture2DDescriptor(
        pixelFormat: format, width: w, height: h, mipmapped: false)
      d.usage = .renderTarget
      if aa {
        d.textureType = .type2DMultisample
        d.sampleCount = renderer.samples
        d.storageMode = .private
      }
      return renderer.device.makeTexture(descriptor: d)!
    }
    result = texture(.bgra8Unorm, false)
    pass.colorAttachments[0].texture = texture(.bgra8Unorm, true)
    pass.colorAttachments[0].resolveTexture = result
    pass.colorAttachments[0].loadAction = .clear
    pass.colorAttachments[0].storeAction = .multisampleResolve
    pass.depthAttachment.texture = texture(.depth32Float, true)
    pass.depthAttachment.loadAction = .clear
    pass.depthAttachment.storeAction = .dontCare
  }
  func draw() -> CGContext {
    let size = CGSize(width: w, height: h)
    renderer.render(game, pass, size)
    let ctx = CGContext(
      data: nil, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w * 4,
      space: CGColorSpace(name: CGColorSpace.sRGB)!,
      bitmapInfo: CGImageAlphaInfo.premultipliedFirst.rawValue
        | CGBitmapInfo.byteOrder32Little.rawValue)!
    result.getBytes(
      ctx.data!, bytesPerRow: w * 4, from: MTLRegionMake2D(0, 0, w, h), mipmapLevel: 0)
    ctx.translateBy(x: 0, y: CGFloat(h))
    ctx.scaleBy(x: 1, y: -1)
    NSGraphicsContext.saveGraphicsState()
    NSGraphicsContext.current = NSGraphicsContext(cgContext: ctx, flipped: true)
    hud.draw(size)
    NSGraphicsContext.restoreGraphicsState()
    return ctx
  }
  func png(_ path: URL) {
    let bitmap = NSBitmapImageRep(cgImage: draw().makeImage()!)
    try! bitmap.representation(using: .png, properties: [:])!.write(to: path)
  }
}
func exportReview(path: String, movies: Bool) {
  let url = URL(fileURLWithPath: path, isDirectory: true)
  try! FileManager.default.createDirectory(at: url, withIntermediateDirectories: true)
  let capture = Capture()
  let g = capture.game
  capture.png(url.appendingPathComponent("Garage.png"))
  g.setup = true
  g.bodyOff = true
  g.elevation = 0.83
  g.revision += 1
  capture.png(url.appendingPathComponent("Workbench.png"))
  var notes =
    "# Tenfold • Automated race review\n\nThree laps per car, ten cars per grid. Replay time includes the three-second countdown. Incident position is measured along the course centreline from the layout origin, three metres before the timing stripe. Car contact speed is relative speed along the impact normal. Other incident speeds are vehicle speeds. Top speeds are sampled at 600 Hz. Flight times count continuous intervals with all four tires unloaded. A contact records a fresh tire/tire, tire/body or body/body interaction for a pair. The same two wheels or sprung assemblies are grouped until a gap of more than 55 ms. Simultaneous strikes on different wheels are recorded separately. FL and FR indicate front left and right. RL and RR indicate rear left and right. Impulse is for the recorded initial contact. Rail and recovery entries have no measured collision impulse.\n"
  if CommandLine.arguments.contains("--catalog") {
    g.setup = false
    g.elevation = 0.25
    g.bodyOff = false
    for j in 0..<12 {
      g.car = j
      g.prepare()
      capture.png(url.appendingPathComponent("Build-\(j).png"))
    }
    g.car = 0
  }
  let benchOnly = CommandLine.arguments.contains("--bench")
  capture.wheelBench(
    url, movieEnabled: movies || benchOnly || CommandLine.arguments.contains("--highlights"))
  if benchOnly { return }
  for i in 0..<3 {
    g.region = i
    g.enter(true)
    g.seek([3.99, 5.54, 4.16][i])
    let area = name(g.info.country)
    capture.png(url.appendingPathComponent(area + ".png"))
    g.camera = 3
    g.revision += 1
    capture.png(url.appendingPathComponent(area + "-close.png"))
    g.camera = 4
    g.revision += 1
    g.seek([3.48, 5.98, 3.64][i])
    g.focus = [4, 2, 4][i]
    capture.png(url.appendingPathComponent(area + "-field.png"))
    g.camera = 2
    g.revision += 1
    capture.png(url.appendingPathComponent(area + "-overview.png"))
    if let hit = (0..<rc_incident_count(g.sim)).map({ rc_incident(g.sim, $0) }).filter({
      $0.wheelPair
    }).max(by: { $0.impulse < $1.impulse }) {
      g.selectImpact(hit)
      g.seek(Double(hit.time) + 3.0)
      capture.png(url.appendingPathComponent(area + "-impact.png"))
    }
    notes += capture.report(area)
    if i == 1 && CommandLine.arguments.contains("--highlights") {
      try! capture.movie(url.appendingPathComponent("Wheel-contacts.mp4"), highlights: true)
    }
    if movies {
      if i == 1 {
        try! capture.movie(url.appendingPathComponent("Wheel-contacts.mp4"), highlights: true)
      }
      try! capture.movie(url.appendingPathComponent(area + ".mp4"))
    }
  }
  try! notes.write(
    to: url.appendingPathComponent("Race-report.md"), atomically: true, encoding: .utf8)
}

extension Capture {
  // Keep the recording independent of the window and the GPU's frame rate.
  // The movie uses every twentieth 600 Hz replay sample and holds the result card.
  func movie(_ path: URL, highlights: Bool = false) throws {
    game.impact = nil
    game.camera = 3
    game.revision += 1
    var nextCut = 0.0
    var clips = [RCIncident]()
    let events = (0..<rc_incident_count(game.sim)).map { rc_incident(game.sim, $0) }
    for hit in events.filter({ $0.wheelPair }).sorted(by: { $0.impulse > $1.impulse }) {
      if clips.allSatisfy({ abs($0.time - hit.time) > 0.5 }) { clips.append(hit) }
      if clips.count == 4 { break }
    }
    clips.sort { $0.time < $1.time }
    let frames =
      game.bench ? 180 : highlights ? clips.count * 180 : Int(ceil((game.duration + 3) * 30))
    try encode(path, frames: frames) { frame in
      if game.bench {
        game.impact = events[0]
        game.focus = 0
        game.speed = 0.05
        game.seek(3 + Double(max(0, frame - 20)) / 600)
      } else if highlights {
        let event = clips[frame / 180]
        game.impact = event
        game.focus = Int(event.first)
        game.camera = 4
        let k = frame % 180
        let delta =
          k < 42
          ? Double(k - 42) / 120 - 0.05
          : k < 102 ? Double(k - 72) / 600 : Double(k - 102) / 120 + 0.05
        game.speed = (42..<102).contains(k) ? 0.05 : 0.25
        game.seek(Double(event.time) + 3 + delta)
      } else {
        let t = Double(frame) / 30
        game.speed = 1
        game.seek(t)
        let f = game.frame!
        if t >= nextCut || !f.field[game.focus].s.onTrack && f.event.phase != 2 {
          let current = game.camera
          game.camera = t < 3 ? 4 : [4, 4, 0, 1, 4, 3, 2, 0, 4, 1][Int(t / 4) % 10]
          if (current == 2) != (game.camera == 2) { game.revision += 1 }
          let active = f.field.indices.filter { f.field[$0].s.onTrack }
          game.focus = active.min(by: { f.field[$0].s.rank < f.field[$1].s.rank }) ?? 0
          if t >= 3,
            let marker = game.markers.firstIndex(where: {
              Double($0.0) > t && Double($0.0) < t + 3.4
            })
          {
            let hit = rc_incident(game.sim, Int32(marker))
            game.focus = Int(hit.first)
            if hit.second >= 0 && game.camera == 0 {
              let a = f.field[game.focus].s.rank
              let b = f.field[Int(hit.second)].s.rank
              if a < b { game.focus = Int(hit.second) }
            }
          }
          if t < 3 { game.focus = 4 }
          nextCut = Double(Int(t / 4) + 1) * 4
        }
      }
      return self.draw()
    }
  }

  func encode(_ path: URL, frames: Int, render: (Int) throws -> CGContext) throws {
    let scratch = path.deletingLastPathComponent().appendingPathComponent(
      UUID().uuidString + ".mp4")
    let writer = try AVAssetWriter(url: scratch, fileType: .mp4)
    let options: [String: Any] = [
      AVVideoCodecKey: AVVideoCodecType.h264, AVVideoWidthKey: w, AVVideoHeightKey: h,
      AVVideoCompressionPropertiesKey: [
        AVVideoAverageBitRateKey: 4_500_000, AVVideoMaxKeyFrameIntervalKey: 30,
      ],
    ]
    let video = AVAssetWriterInput(mediaType: .video, outputSettings: options)
    let source = AVAssetWriterInputPixelBufferAdaptor(
      assetWriterInput: video,
      sourcePixelBufferAttributes: [
        kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_32BGRA,
        kCVPixelBufferWidthKey as String: w, kCVPixelBufferHeightKey as String: h,
        kCVPixelBufferIOSurfacePropertiesKey as String: [:] as [String: Any],
      ])
    writer.add(video)
    guard writer.startWriting() else { throw writer.error! }
    writer.startSession(atSourceTime: .zero)
    hud.isExport = true
    for frame in 0..<frames {
      while !video.isReadyForMoreMediaData {
        if let error = writer.error { throw error }
        Thread.sleep(forTimeInterval: 0.002)
      }
      try autoreleasepool {
        var buffer: CVPixelBuffer?
        guard
          CVPixelBufferPoolCreatePixelBuffer(nil, source.pixelBufferPool!, &buffer)
            == kCVReturnSuccess, let buffer
        else { throw CocoaError(.fileWriteUnknown) }
        let ctx = try render(frame)
        CVPixelBufferLockBaseAddress(buffer, [])
        for row in 0..<h {
          memcpy(
            CVPixelBufferGetBaseAddress(buffer)! + row * CVPixelBufferGetBytesPerRow(buffer),
            ctx.data! + row * 4 * w, 4 * w)
        }
        CVPixelBufferUnlockBaseAddress(buffer, [])
        guard
          source.append(buffer, withPresentationTime: CMTime(value: Int64(frame), timescale: 30))
        else { throw writer.error ?? CocoaError(.fileWriteUnknown) }
      }
    }
    video.markAsFinished()
    let finished = DispatchSemaphore(value: 0)
    writer.finishWriting { finished.signal() }
    finished.wait()
    if let e = writer.error { throw e }
    if FileManager.default.fileExists(atPath: path.path) {
      _ = try FileManager.default.replaceItemAt(path, withItemAt: scratch)
    } else {
      try FileManager.default.moveItem(at: scratch, to: path)
    }
    hud.isExport = false
  }
  func report(_ area: String) -> String {
    let g = game
    let f = g.tape.last!
    let e = f.event
    func label(_ i: Int32) -> String { name(rc_car(g.sim, i).name) }
    let total = f.field.reduce(0) { $0 + $1.s.recoveries }
    var notes = """

      ## \(area) • \(name(g.info.name))

      \(name(g.info.surface)), \(String(format:"%.2f",g.info.length)) m per lap. \(e.collisions) car contacts, \(e.barriers) rail contacts and \(total) \(total == 1 ? "recovery" : "recoveries").

      | Place | Vehicle | Laps | Best lap | Finish | Top speed | Longest flight | Recoveries | Repairs |
      |---|---|---|---|---|---|---|---|---|

      """
    for i in f.field.indices.sorted(by: { f.field[$0].s.rank < f.field[$1].s.rank }) {
      let s = f.field[i].s
      let peak = g.tape.lazy.map { $0.field[i].s.speed }.max()!
      notes +=
        "| \(s.rank) | \(label(Int32(i))) | \(s.lap) | \(timeText(s.best)) | \(timeText(s.finish)) | "
        + String(
          format: "%.1f km/h | %.2f s | %d | %d |\n", peak * 3.6, s.maxAir, s.recoveries, s.repairs)
    }
    if !g.failures.isEmpty {
      notes +=
        "\n| Replay tick | Vehicle | Corner | Part | Material | Failure |\n|---|---|---|---|---|---|\n"
      for (tick, id, j) in g.failures {
        let after = g.tape[tick].field[id].wheels[j].damage.failed
        let before = g.tape[tick - 1].field[id].wheels[j].damage.failed
        for k in componentNames.indices where (after & ~before & (1 << k)) != 0 {
          let alloy = rc_material(rc_car(g.sim, Int32(id)), Int32(j)) & (1 << k) != 0
          notes += "| \(tick) | \(label(Int32(id))) | \(parts[j]) | \(componentNames[k]) | "
          notes += alloy ? "Aluminum | Bent |\n" : "Nylon | Split |\n"
        }
      }
    }
    notes +=
      "\n| Replay time | Event | Vehicles | At | Speed | Parts | Impulse |\n|---|---|---|---|---|---|---|\n"
    for (i, m) in g.markers.enumerated() {
      let hit = rc_incident(g.sim, Int32(i))
      let who = label(hit.first) + (hit.second < 0 ? "" : " / " + label(hit.second))
      notes +=
        "| \(timeText(m.0)) | \(m.1) | \(who) | "
        + String(
          format: "%.2f m | %.2f m/s | %@ | %.3f N·s |\n", hit.distance, hit.speed, hit.label,
          hit.impulse)
    }
    return notes
  }
}
