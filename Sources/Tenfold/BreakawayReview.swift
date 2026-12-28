import AppKit
import RCPhysics
import simd

// Ticks are indices into the 600 Hz tape, including the standing start.
// A release uses the load that broke the part. A secondary collision uses
// only the vector sum delivered to that receiving car in the current step.
struct BreakEvent {
  var track: Int, tick: Int, part: RCLoose, recipient: Int32?, impulse: Float
  var model: Int32 = 0
  var driver: Int { Int(recipient ?? part.owner) }
  static func scan(_ sim: OpaquePointer, _ region: Int, _ tick: Int, _ loose: [RCLoose])
    -> [BreakEvent]
  {
    var list = loose.filter { $0.age == 0 }.map {
      BreakEvent(track: region, tick: tick, part: $0, recipient: nil, impulse: $0.releaseImpulse)
    }
    for k in 0..<rc_loose_hits(sim) {
      let hit = rc_loose_hit(sim, k)
      if let p = loose.first(where: { $0.id == hit.id }), p.owner != hit.driver {
        list.append(
          BreakEvent(
            track: region, tick: tick, part: p, recipient: hit.driver,
            impulse: length(v(hit.impulseOnCar))))
      }
    }
    return list
  }
  func position(_ frame: Frame) -> V {
    if let p = frame.loose.first(where: { $0.id == part.id }) { return v(p.position) }
    let car = frame.field[Int(part.owner)]

    return v(car.wheels[Int(part.corner)].hub)
  }
}
private func loadGrid(_ g: Session, _ n: Int, _ model: Int32) {
  g.region = n == 3 ? 1 : n
  g.garage = false
  g.mode = 3
  g.hud = false
  g.bodyOff = false
  g.focus = 0
  g.camera = 2
  g.revision += 1
  rc_start(g.sim, rc_factory(model), Int32(g.region), n == 3 ? 1 : 3)
  if n == 3 {
    for _ in 0..<1800 { rc_tick(g.sim, RCInput()) }
    for id: Int32 in 2..<10 { rc_place(g.sim, id, Float(36 + id * 3), 0, 0, 0) }
    rc_place(g.sim, 0, 4.7, 0, 0, 15)
    rc_place(g.sim, 1, 5.38, 0.205, 0, 4)
  }
}

// Each worker owns a C simulation. Merge in model order so ties and the
// CSV are deterministic regardless of task scheduling.
private final class GridSearch {
  var contacts = [BreakEvent]()
  var shellTears = [BreakEvent]()
  var wheels = [BreakEvent]()
  var csv = ""
  func scan(_ model: Int32) {
    let g = Session()
    for n in 0...(model == 0 ? 3 : 2) {
      loadGrid(g, n, model)
      let label = n == 3 ? "Bench" : name(g.info.name)
      var releases = [BreakEvent]()
      for t in 1...(n == 3 ? 240 : 108000) {
        rc_tick(g.sim, RCInput())
        let loose = (0..<rc_loose_count(g.sim)).map { rc_loose(g.sim, $0) }
        if loose.isEmpty {
          if rc_event(g.sim).phase == 2 { break }
          continue
        }
        for var e in BreakEvent.scan(g.sim, n, t, loose) {
          e.model = model
          let p = e.part
          let target = e.recipient.map { name(rc_car(g.sim, $0).name) } ?? ""
          csv +=
            "\(name(rc_factory(model).name)),\(label),\(t),\(p.id),\(p.label),\(name(rc_car(g.sim,p.owner).name)),\(target),\(p.mass),"
          if e.recipient == nil {
            releases.append(e)
            if n < 3 && p.kind == RC_PANEL
              && !loose.contains(where: {
                $0.age == 0 && $0.kind == RC_TIRE && $0.owner == p.owner
              })
            {
              shellTears.append(e)
            }
            csv += "\(e.impulse),\n"
          } else {
            if n < 3 { contacts.append(e) }
            csv += ",\(e.impulse)\n"
          }
        }
        if rc_event(g.sim).phase == 2 { break }
      }
      if let best = releases.filter({ $0.part.kind == RC_TIRE }).max(by: {
        $0.impulse < $1.impulse
      }) {
        wheels.append(best)
      }
    }
  }
}
extension Capture {
  func breakawayReview(_ url: URL, movies: Bool) throws {
    let g = game
    try FileManager.default.createDirectory(at: url, withIntermediateDirectories: true)
    g.setup = true
    g.page = 3
    g.bodyOff = true
    g.elevation = 0.62
    png(url.appendingPathComponent("Spares.png"))
    // Walk the same pit screen as a player. Capture uses an isolated
    // store so previewing the repair cannot change the player's balance.
    g.mode = 1
    g.region = 1
    g.enter(true)
    for _ in 0..<1800 { rc_tick(g.sim, RCInput()) }
    for id: Int32 in 2..<10 { rc_place(g.sim, id, Float(36 + id * 3), 0, 0, 0) }
    rc_place(g.sim, 0, 4.7, 0, 0, 15)
    rc_place(g.sim, 1, 5.38, 0.205, 0, 4)
    for _ in 0..<1400 { rc_tick(g.sim, RCInput()) }
    g.frame = Frame(g.sim)
    g.selectRepair()
    precondition(g.inShop)
    png(url.appendingPathComponent("Pit.png"))
    g.trade(0, true)
    g.enter(false)
    g.setup = true
    g.bodyOff = true
    png(url.appendingPathComponent("Upgrade.png"))
    var csv = "grid_car,course,tick,serial,component,owner,recipient,kg,load_Ns,secondary_Ns\n"
    var clips = [BreakEvent]()

    let grids = (0..<RC_CARS).map { _ in GridSearch() }
    DispatchQueue.concurrentPerform(iterations: grids.count) { i in grids[i].scan(Int32(i)) }
    for grid in grids { csv += grid.csv }
    let wheels = grids.flatMap { $0.wheels }
    let contacts = grids.flatMap { $0.contacts }
    let shellTears = grids.flatMap { $0.shellTears }
    for track in 0...3 {
      if let e = wheels.filter({ $0.track == track }).max(by: { $0.impulse < $1.impulse }) {
        clips.append(e)
      }
    }
    try csv.write(to: url.appendingPathComponent("Impacts.csv"), atomically: true, encoding: .utf8)
    clips.sort { $0.impulse > $1.impulse }
    if let e = shellTears.max(by: { $0.impulse < $1.impulse }) { clips.append(e) }
    for kind in [RC_TIRE, RC_PANEL, RC_SHARD] {
      if let e = contacts.filter({ $0.part.kind == kind }).max(by: { $0.impulse < $1.impulse }) {
        clips.append(e)
      }
    }
    var guide =
      "# Breakaway review at 1/20 speed\n\nOne 600 Hz step per frame. Each circuit with wheel loss contributes its strongest wheel release. The shell tear is the strongest panel release without simultaneous wheel loss. The secondary impacts are the largest single-step impulses to a different car for each type of loose part across all 36 grids (12 starting cars at each of three tracks). The controlled offset strike is separate. Times are clip start times.\n\n"
    var start = 0
    func render(_ index: Int) throws -> CGContext {
      let n = index / 180
      let k = index % 180
      let e = clips[n]
      if k == 0 {
        loadGrid(g, e.track, e.model)
        g.focus = e.driver
        start = max(0, e.tick - (e.recipient == nil ? 36 : 72))
        g.tape.removeAll(keepingCapacity: true)
        for _ in 0..<start { rc_tick(g.sim, RCInput()) }
        for _ in 0..<180 {
          g.tape.append(Frame(g.sim))
          rc_tick(g.sim, RCInput())
        }
        precondition(
          g.tape[e.tick - start].loose.contains(where: {
            $0.id == e.part.id && length(v($0.position) - v(e.part.position)) < 0.00001
          }))
        let p = e.part
        let src = name(rc_car(g.sim, p.owner).name)
        let why = e.recipient.map { "hit " + name(rc_car(g.sim, $0).name) } ?? "released"
        let course = e.track == 3 ? "Controlled 15 vs 4 m/s" : name(g.info.name)
        guide +=
          "* \(n*6) s • \(course) • grid \(name(rc_factory(e.model).name)) • tick \(e.tick) • \(src) • \(p.label) \(why) • \(e.impulse) N·s\n"
      }
      g.frame = g.tape[k]
      let ctx = self.breakFrame(e, n, clips.count, k, start)
      if k == 98 || k == e.tick - start {
        let png = NSBitmapImageRep(cgImage: ctx.makeImage()!)
        let file = "Impact-\(n+1)" + (k == 98 ? "-after" : "") + ".png"
        try png.representation(using: .png, properties: [:])!.write(
          to: url.appendingPathComponent(file))
      }
      return ctx
    }
    if movies {
      try encode(
        url.appendingPathComponent("Breakaway.mp4"), frames: 180 * clips.count, render: render)
    } else {
      for (n, e) in clips.enumerated() {
        for k in [0, e.tick - max(0, e.tick - (e.recipient == nil ? 36 : 72)), 98] {
          _ = try render(180 * n + k)
        }
      }
    }
    try guide.write(
      to: url.appendingPathComponent("Breakaway.md"), atomically: true, encoding: .utf8)
  }

  private func breakFrame(_ e: BreakEvent, _ index: Int, _ count: Int, _ k: Int, _ start: Int)
    -> CGContext
  {
    let g = game
    let p = e.part
    let amber = 0xffb35e
    let hit = e.tick - start
    let relative = k - hit
    let key = g.tape[hit].field[e.driver].s
    let road = rc_road(g.sim, key.distance)
    let up = v(road.normal)
    let right = v(road.right)
    let fwd = v(road.forward)
    let live = g.frame.loose.first(where: { $0.id == p.id })
    var position = e.position(g.frame)
    if p.kind == RC_PANEL && live == nil {
      let car = g.frame.field[Int(p.owner)]
      let pose = CarGeometry.matrices(rc_car(g.sim, p.owner), car)[0]
      position = transform(pose, v(rc_panel_center(rc_car(g.sim, p.owner), p.corner)))
    }
    let side: Float = simd_dot(v(p.position) - v(key.position), right) > 0 ? 1 : -1
    let center = v(g.frame.field[e.driver].s.position)
    let delta = position - center
    let follow = center + delta * 0.42
    let rail = abs(key.offset) > g.info.width * 0.5 - 0.42
    // At an outside barrier look down from the track side, keeping
    // the detached wheel in view as it comes away from the wall.
    let view = rail && e.recipient == nil
      ? normalize(up * 4.0 - right * side - fwd * 0.32)
      : normalize(up * 1.65 + right * side - fwd * 0.32)
    let span = max(0.96, length(delta) * 1.65 + 0.50)
    renderer.crashCamera = (follow + view * span, follow, up, 0.73)
    let overview = draw().makeImage()!
    let vp = renderer.inspectionVP
    let elevation: Float = rail ? 3.0 : 1.1
    let angle = normalize(up * elevation + right * side + fwd * 0.55)
    let macro: Float = p.kind == RC_TIRE ? 0.39 : p.kind == RC_PANEL ? 0.57 : 0.17
    renderer.crashCamera = (position + angle * macro, position, up, 0.67)
    let close = draw().makeImage()!
    let ctx = CGContext(
      data: nil, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w * 4,
      space: CGColorSpace(name: CGColorSpace.sRGB)!,
      bitmapInfo: CGImageAlphaInfo.premultipliedFirst.rawValue
        | CGBitmapInfo.byteOrder32Little.rawValue)!
    ctx.setFillColor(hex(0x10141a).cgColor)
    ctx.fill(CGRect(x: 0, y: 0, width: w, height: h))
    func panel(_ image: CGImage, _ x: CGFloat, _ width: CGFloat) {
      let r = CGRect(x: x, y: 124, width: width, height: 578)
      ctx.saveGState()
      ctx.clip(to: r)
      ctx.draw(image, in: CGRect(x: r.midX - 462.4, y: r.minY, width: 924.8, height: 578))
      ctx.restoreGState()
    }
    panel(overview, 16, 797)
    panel(close, 821, 443)
    ctx.translateBy(x: 0, y: CGFloat(h))
    ctx.scaleBy(x: 1, y: -1)
    NSGraphicsContext.saveGraphicsState()
    NSGraphicsContext.current = NSGraphicsContext(cgContext: ctx, flipped: true)
    defer { NSGraphicsContext.restoreGraphicsState() }
    let q = vp * SIMD4(position, 1)
    let x = 414.5 + 462.4 * CGFloat(q.x / q.w)
    let y = 387 - 289 * CGFloat(q.y / q.w)
    let r = CGFloat(p.kind == RC_TIRE ? 47 : p.kind == RC_PANEL ? 69 : 21) / CGFloat(span)
    if x > 16 + r && x < 813 - r && y > 98 + r && y < 676 - r {
      let ring = NSBezierPath(ovalIn: hud.rect(x - r, y - r, r * 2, r * 2))
      ring.lineWidth = 4
      hex(black, 0.56).setStroke()
      ring.stroke()
      ring.lineWidth = 2
      hex(amber).setStroke()
      ring.stroke()
    }
    hud.tag(
      "TENFOLD     /     IMPACT   0\(index+1)  OF  0\(count)        •        "
        + (e.track == 3
          ? "CONTROLLED STRIKE   /   15 vs 4 m/s"
          : name(g.info.name).uppercased() + "   /   10 CARS"),
      23, 17, lime)
    let source = name(rc_car(g.sim, p.owner).name)
    let title =
      e.recipient.map { source + "   →   " + name(rc_car(g.sim, $0).name) }
      ?? (source + (p.kind == RC_PANEL ? "   /   Shell tear" : "   /   Wheel separation"))
    hud.text(title, 21, 39, 31, white, .bold)
    hud.tag(e.recipient == nil ? "RELEASE LOAD" : "SECONDARY IMPULSE", 827, 17, sub)
    hud.text(String(format: "%.4f N·s", e.impulse), 825, 42, 24, amber, .semibold, true)
    hud.text(
      String(format: "%+.1f ms", Double(relative) / 0.6), 1255, 19, 21, white, .bold, true, 1)
    hud.text("600 Hz    /    1⁄20×", 1255, 54, 14, sub, .medium, true, 1)
    hud.box(hud.rect(16, 686, 1248, 3), stroke)
    hud.box(hud.rect(16, 686, 1248 * CGFloat(k) / 179, 3), lime)
    hud.box(hud.rect(16 + 1248 * CGFloat(hit) / 179, 680, 2, 15), amber)
    let rows = [
      ("TRACKED PART", p.label), ("MASS", String(format: "%.1f g", 1000 * p.mass)),
      ("SPEED", live.map { String(format: "%.2f m/s", length(v($0.velocity))) } ?? "Attached"),
      ("ROTATION", live.map { String(format: "%.0f rad/s", length(v($0.omega))) } ?? "Attached"),
      ("REPLAY TICK", String(start + k)),
    ]
    for (i, row) in rows.enumerated() {
      let x = CGFloat([23, 355, 557, 816, 1097][i])
      hud.tag(row.0, x, 712, sub)
      hud.text(row.1, x, 735, 22, i == 0 ? amber : white, .semibold)
    }
    return ctx
  }
}
