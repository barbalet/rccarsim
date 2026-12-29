import AppKit
import RCPhysics
import simd

// Keep only the lead-in and follow-through of the strongest pair impulse.
// A full 600 Hz tape of 100 cars would occupy several GB.
private struct PeakContact {
  var shot: InspectionShot?
  var clip = [Frame]()
  private var ring = [Frame]()
  private var next = 0

  mutating func sample(_ sim: OpaquePointer, frame: Frame, tick: Int) {
    for i in 0..<rc_step_impulse_count(sim) {
      let h = rc_step_impulse(sim, i)
      if h.impulse > (shot?.impulse ?? 0) {
        shot = .contact(sim, region: 0, tick: tick, index: i, hit: h)
        clip = Array(ring[next...]) + Array(ring[..<next])
        shot?.peakFrame = clip.count
      }
    }
    if shot != nil && clip.count < 180 { clip.append(frame) }
    if ring.count < 48 {
      ring.append(frame)
    } else {
      ring[next] = frame
      next = (next + 1) % 48
    }
  }
}

extension Capture {
  private func saveStill(_ image: CGContext, _ url: URL) throws {
    let bitmap = NSBitmapImageRep(cgImage: image.makeImage()!)
    try bitmap.representation(using: .png, properties: [:])!.write(to: url)
  }

  private func setupHundred() {
    let g = game
    g.garage = false
    g.hud = false
    g.region = 0
    g.camera = 2
    g.mode = 3
    g.revision += 1
    rc_start_hundred(g.sim)
    g.frame = Frame(g.sim)
  }

  func hundredRace(_ out: URL, movies: Bool) throws -> Bool {
    try FileManager.default.createDirectory(at: out, withIntermediateDirectories: true)
    setupHundred()
    let g = game
    let count = g.frame.field.count
    precondition(count == 100)
    var audit = RaceMeshAudit(g)
    var faults = [MeshFault]()
    var peak = PeakContact()
    var movie = [Frame]()
    var top = [Float](repeating: 0, count: count)
    var released = [0, 0, 0]
    var steps = 0
    let hz = Int(RC_HZ)
    func still(_ image: CGContext, _ file: String) throws {
      try saveStill(image, out.appendingPathComponent(file))
    }
    print("Sierra Downs   /   100 entries   /   3 laps   /   600 Hz")
    for tick in 0...(303 * hz) {
      if tick > 0 { rc_tick(g.sim, RCInput()) }
      let frame = Frame(g.sim)
      let e = frame.event
      steps += 1
      let previous = faults.count
      audit.inspect(frame, tick: tick, faults: &faults)
      for f in faults[previous...] {
        func local(_ i: Int, _ part: Int) -> String {
          let spec = rc_car(g.sim, Int32(i))
          let m = CarGeometry.matrices(spec, frame.field[i])[part]
          let p = transform(m.inverse, f.point)
          return "#\(i+1) \(name(spec.name)) \(auditLabels[part]) \(p)"
        }
        print("Tick \(tick)  \(f.cuts) cuts  \(local(f.a,f.partA)) × \(local(f.b,f.partB))")
      }
      for (i, car) in frame.field.enumerated() { top[i] = max(top[i], car.s.speed) }
      for p in frame.loose where p.age == 0 { released[Int(p.kind)] += 1 }
      peak.sample(g.sim, frame: frame, tick: tick)
      let t = tick - 3 * hz
      if tick == 0 { try still(hundredView(frame), "Grid.png") }
      if t == 2 * hz { try still(hundredView(frame), "Launch.png") }
      if t == 6 * hz { try still(hundredView(frame), "Pack.png") }
      if t == 20 * hz { try still(hundredView(frame), "Circuit.png") }
      // Decimate only the movie, never the physics or the geometric checks.
      if movies && t >= 0 && (t % (20 * replayRate(e.clock)) == 0 || e.phase == 2) {
        movie.append(frame)
      }
      if movies && t == 6 * hz {
        try encode(out.appendingPathComponent("Start.mp4"), frames: movie.count + 30) { k in
          self.hundredView(movie[max(0, k - 30)])
        }
      }
      if t % (5 * hz) == 0 || e.phase == 2 {
        let done = frame.field.filter { $0.s.done != 0 }.count
        print(
          "\(e.clock) s   \(done) finished   \(e.collisions) contacts   \(faults.count) car and \(audit.total.looseCuts) loose mesh failures"
        )
        fflush(stdout)
      }
      if e.phase == 2 { break }
    }
    let finish = Frame(g.sim)
    let e = finish.event
    let order = finish.field.indices.sorted { finish.field[$0].s.rank < finish.field[$1].s.rank }
    var results = "rank,number,model,laps,finish_s,best_lap_s,top_m_s,repairs,recoveries\n"
    for i in order {
      let s = finish.field[i].s
      results +=
        "\(s.rank),\(i+1),\(name(rc_car(g.sim, Int32(i)).name)),\(s.lap),\(s.finish),\(s.best),\(top[i]),\(s.repairs),\(s.recoveries)\n"
    }
    var contacts = "time_s,number,other,parts,closing_m_s,impulse_Ns\n"
    var wheels = 0
    for k in 0..<rc_incident_count(g.sim) {
      let h = rc_incident(g.sim, k)
      if h.kind != 0 { continue }
      if h.wheelPair { wheels += 1 }
      contacts += "\(h.time),\(h.first+1),\(h.second+1),\(h.label),\(h.speed),\(h.impulse)\n"
    }
    let t = audit.total
    let finished = finish.field.filter { $0.s.done != 0 && $0.s.lap == 3 }.count
    let valid =
      e.phase == 2 && finished == count && t.slots == steps * count * (count - 1) / 2
      && t.triangles > 0 && faults.isEmpty && t.looseCuts == 0 && wheels > 0
    let summary = """
      Sierra Downs  /  \(name(g.info.surface))  /  \(g.info.length) m  /  3 laps
      \(finished) of \(count) finished. Winner #\(e.winner+1) in \(finish.field[order[0]].s.finish) s. Last clock \(e.clock) s.
      \(e.collisions) car contacts, \(e.wheelHits) involving a wheel, \(wheels) wheel to wheel. \(e.barriers) barrier strikes.
      \(released[0]) wheels, \(released[1]) fragments and \(released[2]) panels released.
      \(finish.field.reduce(0) { $0 + $1.s.repairs }) repairs and \(finish.field.reduce(0) { $0 + $1.s.recoveries }) marshal recoveries.
      \(steps) poses per driver at 600 Hz including initial grid and 3 s countdown.
      \(t.slots) pair slots, \(t.visible) visible, \(t.slots - t.visible) hidden after finishing or during service.
      \(t.candidates) overlapping car bounds, \(t.partPairs) candidate mesh pairs, \(t.triangles) triangle pairs tested.
      \(t.pairTicks) crossing pair-steps, \(t.meshTicks) crossing mesh-steps, \(t.triangleCuts) triangle crossings.
      \(t.loosePairs) loose part / other car checks, \(t.looseCuts) crossing mesh-steps.
      \(valid ? "PASS" : "FAIL")
      """
    print(summary)
    for (file, body) in [
      ("Standings.csv", results), ("Contacts.csv", contacts), ("Audit.txt", summary),
    ] {
      try body.write(to: out.appendingPathComponent(file), atomically: true, encoding: .utf8)
    }
    try audit.looseReport.write(
      to: out.appendingPathComponent("Loose-crossings.csv"), atomically: true, encoding: .utf8)
    try JSONEncoder().encode(faults).write(to: out.appendingPathComponent("Crossings.json"))
    try still(hundredView(finish), "Finish.png")
    if movies && !movie.isEmpty {
      try encode(out.appendingPathComponent("Hundred.mp4"), frames: movie.count + 120) { k in
        self.hundredView(movie[min(movie.count - 1, max(0, k - 30))])
      }
      try exportPeak(peak, out)
    }
    return valid
  }

  private func exportPeak(_ peak: PeakContact, _ out: URL) throws {
    let g = game
    if let shot = peak.shot, let index = shot.peakFrame {
      g.tape = peak.clip
      renderer.crashCamera = nil
      renderer.inspection = shot
      let probe = InspectionProbe(g, shot)
      try encode(out.appendingPathComponent("Peak.mp4"), frames: peak.clip.count) { k in
        g.frame = peak.clip[k]
        let image = self.inspectionFrame(
          shot, clip: 0, count: 1, relative: k - index, points: probe.points(g.frame, shot),
          reference: false)
        if k == index { try self.saveStill(image, out.appendingPathComponent("Peak.png")) }
        return image
      }
      print(
        "Peak at tick \(shot.tick)  #\(shot.a+1) × #\(shot.b+1)  \(shot.label)  \(shot.impulse) N·s"
      )
    }
  }

  private func replayRate(_ time: Float) -> Int {
    time < 8 ? 1 : time < 68 ? 4 : 8
  }

  private func hundredView(_ frame: Frame) -> CGContext {
    game.frame = frame
    let e = frame.event
    let cars = frame.field
    let leader = cars.firstIndex { $0.s.rank == 1 }!
    let running = cars.filter { $0.s.onTrack }.count
    let finished = cars.filter { $0.s.done != 0 }.count
    let time = e.clock
    if time < 2.75 {
      // Align the long axis with the grid as it unwinds around the
      // final corner. Fit the first and last rows inside the timing bars.
      let dx = v(cars[2].s.position) - v(cars[97].s.position)
      let right = normalize(V(dx.x, 0, dx.z))
      let up = cross(Y, right)
      var lo = V(repeating: .infinity)
      var hi = -lo
      for car in cars {
        let p = v(car.s.position)
        let q = V(simd_dot(right, p), 0, simd_dot(up, p))
        lo = simd_min(lo, q)
        hi = simd_max(hi, q)
      }
      let center = (lo + hi) * 0.5
      let p = right * center.x + up * center.z
      let span = hi - lo
      let altitude =
        max((span.x + 1.3) / 1.6, (span.z + 1.0) / 0.83) / (2 * tan(Float(0.385))) + 0.5
      renderer.crashCamera = (p + Y * altitude, p, up, 0.77)
    } else if time < 8 {
      let a = rc_road(game.sim, cars[30].s.distance)
      let p = v(a.center)
      renderer.crashCamera = (p + v(a.right) * 3 + Y * 4.6 - v(a.forward) * 0.9, p, Y, 0.76)
    } else {
      renderer.crashCamera = (Y * 35, .zero, -Z, 0.78)
    }
    let ctx = draw()
    NSGraphicsContext.saveGraphicsState()
    NSGraphicsContext.current = NSGraphicsContext(cgContext: ctx, flipped: true)
    defer { NSGraphicsContext.restoreGraphicsState() }
    if time >= 8 {
      let order = cars.indices.sorted { cars[$0].s.rank < cars[$1].s.rank }
      if e.phase == 2 {
        hud.box(hud.rect(357, 218, 566, 350), black, 10, 0.96)
        hud.text("Final standings", 389, 241, 29, white, .bold)
        hud.text("\(finished) FINISHERS", 887, 251, 15, lime, .bold, true, 1)
        hud.tag("RANK     CAR", 389, 302)
        hud.tag("BEST LAP", 670, 302)
        hud.tag("FINISH", 803, 302)
        for (k, i) in order.prefix(5).enumerated() {
          let s = cars[i].s
          let y = 332 + 43 * CGFloat(k)
          hud.text("\(k+1)", 389, y, 19, lime, .bold, true)
          hud.text("#\(i+1)   \(name(rc_car(game.sim,Int32(i)).name))", 449, y, 18, white, .bold)
          hud.text(timeText(s.best), 670, y, 17, sub, .medium, true)
          hud.text(timeText(s.finish), 803, y, 17, white, .bold, true)
        }
      } else if let i = order.first(where: { cars[$0].s.onTrack }) {
        let s = cars[i].s
        let clip = renderer.inspectionVP * SIMD4(v(s.position), 1)
        let x = CGFloat(1 + clip.x / clip.w) * 640
        let y = CGFloat(1 - clip.y / clip.w) * 400
        ctx.setLineWidth(2)
        ctx.setStrokeColor(hex(black).cgColor)
        ctx.strokeEllipse(in: hud.rect(x - 15, y - 15, 30, 30))
        ctx.setStrokeColor(hex(lime).cgColor)
        ctx.strokeEllipse(in: hud.rect(x - 13, y - 13, 26, 26))
        hud.box(hud.rect(23, 305, 106, 143), black, 7, 0.91)
        hud.tag("ON TRACK", 35, 319)
        hud.text("#\(i+1)", 35, 342, 24, lime, .bold, true)
        hud.text("P\(s.rank)", 35, 379, 16, white, .bold, true)
        hud.text("LAP \(s.lap+1)/3", 35, 410, 14, sub, .bold, true)
      }
    }
    hud.box(hud.rect(0, 0, 1280, 55), black)
    hud.mark(22, 18)
    hud.text("SIERRA DOWNS", 206, 16, 18, white, .bold)
    hud.text("100 CARS   /   DIRT   /   3 LAPS", 389, 19, 14, sub, .semibold, true)
    let phase = e.phase == 2 ? "FINISH" : time == 0 ? "START GRID" : "REPLAY   \(replayRate(time))×"
    hud.text(phase, 1034, 18, 15, lime, .bold, true, 1)
    hud.text(timeText(time), 1255, 11, 26, white, .bold, true, 1)
    hud.box(hud.rect(0, 735, 1280, 65), black)
    let title = e.winner >= 0 ? "WINNER" : time == 0 ? "GRID" : "LEADER"
    let label =
      time == 0 ? "20 rows × 5 cars" : "#\(leader+1)   \(name(rc_car(game.sim,Int32(leader)).name))"
    let stats = [
      (title, label), ("RUNNING", "\(running)"), ("IN SERVICE", "\(100-running-finished)"),
      ("FINISHED", "\(finished)"), ("CAR CONTACTS", "\(e.collisions)"),
      ("WHEEL CONTACTS", "\(e.wheelHits)"), ("LOOSE PARTS", "\(frame.loose.count)"),
    ]
    for (k, item) in stats.enumerated() {
      let x = CGFloat(k == 0 ? 23 : 129 + k * 164)
      hud.tag(item.0, x, 745)
      hud.text(item.1, x, 763, 20, k == 0 ? lime : white, .bold, k != 0)
    }
    return ctx
  }
}

extension Capture {
  // Re-run the same grid. Sample every twentieth step for a real-time
  // 30 fps recording. No camera smoothing or interpolation of impacts.
  func onboard(_ out: URL, number: Int) throws {
    try FileManager.default.createDirectory(at: out, withIntermediateDirectories: true)
    setupHundred()
    let g = game
    let id = number - 1
    g.focus = id
    g.camera = 5
    let spec = rc_car(g.sim, Int32(id))
    let hz = Int(RC_HZ)
    var frames = [Frame]()
    var peak = PeakContact()
    func render(_ f: Frame) -> CGContext {
      g.frame = f
      let car = f.field[id].s
      let ctx = self.draw()
      NSGraphicsContext.saveGraphicsState()
      NSGraphicsContext.current = NSGraphicsContext(cgContext: ctx, flipped: true)
      defer { NSGraphicsContext.restoreGraphicsState() }
      self.hud.box(self.hud.rect(0, 0, 1280, 52), black, 0, 0.93)
      self.hud.mark(21, 16)
      self.hud.text("ONBOARD    #\(number)", 199, 16, 16, lime, .bold, true)
      self.hud.text(name(spec.name), 366, 13, 20, white, .bold)
      self.hud.text("P\(car.rank) / 100", 640, 15, 17, white, .bold, true)
      self.hud.text("LAP \(min(3,car.lap+1))/3", 793, 15, 17, white, .bold, true)
      self.hud.text(
        String(format: "%4.1f km/h", car.speed * 3.6), 1056, 13, 20, lime, .bold, true, 1)
      self.hud.text(timeText(f.event.clock), 1256, 10, 24, white, .bold, true, 1)
      if car.service > 0 {
        self.hud.box(self.hud.rect(0, 52, 1280, 748), black, 0, 0.82)
        self.hud.text("In service", 640, 357, 36, white, .bold, false, 0.5)
        self.hud.text(
          String(format: "%.1f s remaining", car.service), 640, 411, 22, lime, .bold, true, 0.5)
      }
      return ctx
    }
    func movie(_ file: String, finish: Bool) throws {
      try self.encode(
        out.appendingPathComponent(file), frames: frames.count + 30 + (finish ? 45 : 0)
      ) { k in
        let i = max(0, k - 30)
        let ctx = render(frames[min(frames.count - 1, i)])
        if i >= frames.count {
          NSGraphicsContext.saveGraphicsState()
          NSGraphicsContext.current = NSGraphicsContext(cgContext: ctx, flipped: true)
          self.hud.box(self.hud.rect(455, 321, 370, 128), black, 8, 0.94)
          self.hud.text("FINISH", 640, 344, 18, lime, .bold, true, 0.5)
          self.hud.text(
            "P\(frames.last!.field[id].s.rank)   /   100", 640, 380, 30, white, .bold, true, 0.5)
          NSGraphicsContext.restoreGraphicsState()
        }
        return ctx
      }
    }
    for tick in 0...(303 * hz) {
      if tick > 0 { rc_tick(g.sim, RCInput()) }
      let frame = Frame(g.sim)
      peak.sample(g.sim, frame: frame, tick: tick)
      let t = tick - 3 * hz
      let car = frame.field[id].s
      if t >= 0 && t % (hz / 30) == 0 && car.done == 0 {
        frames.append(frame)
        if t == 0 || t == 4 * hz || t == 5 * hz || t == 6 * hz {
          try saveStill(render(frame), out.appendingPathComponent("Onboard-\(number)-\(t/hz).png"))
        }
        if t == 6 * hz {
          try movie("Start-\(number).mp4", finish: false)
        }
      }
      if t % (10 * hz) == 0 {
        print(
          "Clock \(frame.event.clock)  #\(number)  P\(car.rank)  lap \(car.lap)  finish \(car.finish)"
        )
        fflush(stdout)
      }
      if frame.event.phase == 2 { break }
    }
    precondition(rc_state(g.sim, Int32(id)).done != 0)
    try movie("Onboard-\(number).mp4", finish: true)
    try exportPeak(peak, out)
  }
}
