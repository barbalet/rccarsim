import AppKit
import RCPhysics
import simd

private struct FailureClip {
  let tick, driver, corner: Int
  let title, subtitle: String
  let shot: InspectionShot
}

extension Capture {
  // The three bench starts have the same geometry, mass, speed and opponent.
  // Run the C solver again for each build. No keyframed damage or poses.
  private func loadFailure(_ index: Int, model: Int32 = 0) throws -> FailureClip {
    let g = game
    let controlled = index < 3
    g.region = controlled ? 1 : index - 3
    g.garage = false
    g.mode = 3
    g.camera = 2
    g.hud = false
    g.focus = 0
    g.damageCorner = nil
    g.impact = nil
    g.bodyOff = controlled
    g.revision += 1
    var c = rc_factory(model)
    if controlled { c.metal = [0, 1, 9][index] }
    rc_start(g.sim, c, Int32(g.region), controlled ? 1 : 3)
    for _ in 0..<1800 { rc_tick(g.sim, RCInput()) }
    if controlled {
      for id: Int32 in 2..<10 { rc_place(g.sim, id, Float(36 + id * 3), 0, 0, 0) }
      rc_place(g.sim, 0, 4.70, 0, 0, 10)
      rc_place(g.sim, 1, 5.38, 0.205, 0, 4)
    }
    g.tape = [Frame(g.sim)]
    var best: (Int, Int, Int, RCIncident)?
    for tick in 1...(controlled ? 200 : 108000) {
      rc_tick(g.sim, RCInput())
      let next = Frame(g.sim)
      let prev = g.tape.last!
      g.tape.append(next)
      for n in 0..<rc_step_impulse_count(g.sim) {
        let hit = rc_step_impulse(g.sim, n)
        for id in [Int(hit.first), Int(hit.second)] {
          for j in 0..<4 {
            let new = next.field[id].wheels[j].damage.failed
            let prior = prev.field[id].wheels[j].damage.failed
            if controlled {
              guard id == 0, j == 1, hit.first == 0, hit.second == 1, best == nil else { continue }
            } else if new == prior || new == 0 || hit.impulse <= (best?.3.impulse ?? 0) {
              continue
            }
            best = (tick, id, j, hit)
          }
        }
      }
      if next.event.phase == 2 { break }
    }
    guard let (tick, id, corner, hit) = best else {
      // Some grids finish with only barrier or landing failures. Search
      // the next factory grid for a measured two-car strike.
      if !controlled && model + 1 < RC_CARS { return try loadFailure(index, model: model + 1) }
      throw NSError(
        domain: "Tenfold.Review", code: 1,
        userInfo: [NSLocalizedDescriptionKey: "No qualifying damage event at \(name(g.info.name))"])
    }
    let other = id == Int(hit.first) ? Int(hit.second) : Int(hit.first)
    let spec = rc_car(g.sim, Int32(id))
    let label = name(spec.name) + "  /  " + parts[corner]
    let shot = InspectionShot(
      region: g.region, tick: tick, a: id, b: other, partA: 0, partB: 0, point: v(hit.point),
      impulse: hit.impulse, label: label)
    let title =
      controlled
      ? ["Nylon suspension", "Aluminum arms", "Aluminum arms and pivots"][index] : name(g.info.name)
    let subtitle =
      controlled
      ? "10 vs 4 m/s    /    205 mm offset"
      : name(spec.name) + "  ×  " + name(rc_car(g.sim, Int32(other)).name)
    g.focus = id
    return FailureClip(
      tick: tick, driver: id, corner: corner, title: title, subtitle: subtitle, shot: shot)
  }

  func damageReview(_ url: URL, movies: Bool) throws {
    try FileManager.default.createDirectory(at: url, withIntermediateDirectories: true)
    var clip: FailureClip!
    var chapters =
      "# Component damage at 1/20 speed\n\nThree matched bench strikes followed by the strongest car contact coinciding with a new part failure in the first qualifying grid at each venue. Elapsed time is relative to the selected contact. The impulse is the net exchange for the pair in that step. Wear is an estimated fraction of the component failure threshold.\n\n"
    func render(_ frame: Int) throws -> CGContext {
      let index = frame / 180
      let k = frame % 180
      if k == 0 { clip = try self.loadFailure(index) }
      let t = clip.tick + k - 30
      let g = self.game
      g.frame = g.tape[min(g.tape.count - 1, max(0, t))]
      let ctx = self.failureFrame(clip, index: index, relative: k - 30)
      if k == 0 || k == 82 {
        let filename = "Damage-\(index+1)" + (k == 0 ? "-before" : "") + ".png"
        let bitmap = NSBitmapImageRep(cgImage: ctx.makeImage()!)
        try bitmap.representation(using: .png, properties: [:])!.write(
          to: url.appendingPathComponent(filename))
        if k == 82 {
          let faults = g.frame.field[clip.driver].faults
          let state = faults.isEmpty ? "No failed parts" : faults.joined(separator: ", ")
          chapters += "* \(index*6) s • \(clip.title) • \(clip.shot.label) • \(state)\n"
        }
      }
      return ctx
    }
    if movies {
      try encode(url.appendingPathComponent("Damage-review.mp4"), frames: 1080, render: render)
    } else {
      for i in 0..<3 {
        _ = try render(i * 180)
        _ = try render(i * 180 + 82)
      }
    }
    if movies {
      try chapters.write(
        to: url.appendingPathComponent("Damage-review.md"), atomically: true, encoding: .utf8)
    }
  }

  private func failureFrame(_ clip: FailureClip, index: Int, relative: Int) -> CGContext {
    let g = game
    g.damageCorner = nil
    renderer.inspection = clip.shot
    let overview = draw().makeImage()!
    let fieldVP = renderer.inspectionVP
    renderer.inspection = nil
    g.damageCorner = clip.corner
    renderer.comparison = true
    renderer.cutAngle = -0.17 + 0.32 * Float(relative + 30) / 180
    let macro = draw().makeImage()!
    let ctx = CGContext(
      data: nil, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w * 4,
      space: CGColorSpace(name: CGColorSpace.sRGB)!,
      bitmapInfo: CGImageAlphaInfo.premultipliedFirst.rawValue
        | CGBitmapInfo.byteOrder32Little.rawValue)!
    ctx.setFillColor(hex(0x0d1118).cgColor)
    ctx.fill(CGRect(x: 0, y: 0, width: w, height: h))
    func panel(_ image: CGImage, _ x: CGFloat, _ width: CGFloat) {
      let r = CGRect(x: x, y: 222, width: width, height: 468)
      ctx.saveGState()
      ctx.clip(to: r)
      let span = r.height * CGFloat(w) / CGFloat(h)
      ctx.draw(image, in: CGRect(x: r.midX - span / 2, y: r.minY, width: span, height: r.height))
      ctx.restoreGState()
    }
    panel(overview, 18, 626)
    panel(macro, 652, 610)
    ctx.translateBy(x: 0, y: CGFloat(h))
    ctx.scaleBy(x: 1, y: -1)
    NSGraphicsContext.saveGraphicsState()
    NSGraphicsContext.current = NSGraphicsContext(cgContext: ctx, flipped: true)
    defer { NSGraphicsContext.restoreGraphicsState() }
    let car = g.frame.field[clip.driver]
    let spec = rc_car(g.sim, Int32(clip.driver))
    let wheel = car.wheels[clip.corner]
    let d = wheel.damage
    let amber = 0xffac5d
    let blue = 0x68c9ff
    // Project annotations with the exact matrix and cropped viewport of
    // each render. Markers track the hub and split faces through body roll.
    func mark(_ point: V, _ vp: M, _ center: CGFloat, _ radius: CGFloat, _ tint: Int) {
      let p = vp * SIMD4(point, 1)
      if p.w <= 0 { return }
      let x = center + 374.4 * CGFloat(p.x / p.w)
      let y = 344 - 234 * CGFloat(p.y / p.w)
      if abs(x - center) + radius > 302 || abs(y - 344) + radius > 232 { return }
      let ring = NSBezierPath(
        ovalIn: CGRect(x: x - radius, y: y - radius, width: 2 * radius, height: 2 * radius))
      ring.lineWidth = 4
      hex(0x0c1017, 0.55).setStroke()
      ring.stroke()
      ring.lineWidth = 1.8
      hex(tint).setStroke()
      ring.stroke()
    }
    mark(v(wheel.hub), fieldVP, 331, 22, d.failed == 0 ? lime : amber)
    let j = clip.corner
    let side: Float = j % 2 == 0 ? -1 : 1
    let x = spec.base * ((j < 2 ? 1 : 0) - spec.front)
    let hub = V(x, (j < 2 ? spec.frontRadius : spec.radius) - spec.cg, spec.axle * 0.5 * side)
    let a = V(x, spec.ride - spec.cg + 0.007, spec.axle * 0.112 * side)
    let foot = hub - Y * 0.011 - Z * side * 0.015
    let inner = a + Y * 0.018 - X * 0.018
    let outer = hub - X * 0.013 - Z * side * 0.011
    let spots = [
      a + (foot - a) * 0.47 + X * (j < 2 ? 0.010 : -0.010), inner + (outer - inner) * 0.68,
      shockBottom(spec, j < 2, side, 0), a + X * (j < 2 ? 0.019 : -0.019) - Z * side * 0.006,
    ]
    let pose = CarGeometry.matrices(spec, car)[2 + 2 * j]
    for k in 0..<4 where d.failed & (1 << k) != 0 {
      mark(transform(pose, spots[k]), renderer.inspectionVP, 957, k == 3 ? 20 : 33, amber)
    }
    let phase = index < 3 ? "CONTROLLED STRIKE" : "TEN-CAR RACE"
    hud.tag("TENFOLD    /    \(phase)     0\(index+1) / 06", 25, 17, lime)
    hud.text(clip.title, 24, 38, 31, white, .bold)
    hud.text(clip.subtitle, 26, 79, 14, sub, .medium, true)
    hud.tag("SUSPENSION    /    \(clip.shot.label.uppercased())", 659, 19, sub)
    let fault = componentNames.indices.filter { d.failed & (1 << $0) != 0 }
    let outcome = fault.map { j in
      componentNames[j] + (rc_material(spec, Int32(j)) & (1 << j) == 0 ? " split" : " bent")
    }.joined(separator: "  ·  ")
    hud.text(
      fault.isEmpty ? (relative < 0 ? "Approach" : "Still connected") : outcome, 658, 42,
      outcome.count > 33 ? 14 : 23, fault.isEmpty ? white : amber, .bold)
    hud.text(
      String(format: "%+.1f ms", Double(relative) / 0.6), 1254, 15, 21, white, .bold, true, 1)
    hud.text("600 Hz    /    1⁄20×", 1254, 47, 14, sub, .medium, true, 1)
    hud.box(CGRect(x: 20, y: 590, width: 1240, height: 3), stroke)
    hud.box(CGRect(x: 20, y: 590, width: 1240 * CGFloat(relative + 30) / 179, height: 3), lime)
    hud.box(CGRect(x: 227, y: 585, width: 2, height: 13), amber)
    let wear = [d.arm, d.link, d.eye, d.pivot]
    for j in 0..<4 {
      let x = CGFloat(24 + j * 310)
      let metal = rc_material(spec, Int32(j)) & (1 << j) != 0
      let failed = d.failed & (1 << j) != 0
      let color = failed ? amber : metal ? blue : lime
      hud.tag(componentNames[j].uppercased(), x, 613, sub)
      hud.text(metal ? "Aluminum" : "Nylon", x, 632, 19, metal ? blue : white, .semibold)
      hud.text(
        failed ? (metal ? "BENT" : "SPLIT") : String(format: "%.0f%%", wear[j] * 100), x + 276, 634,
        17, color, .bold, true, 1)
      hud.box(CGRect(x: x, y: 665, width: 276, height: 6), stroke, 3)
      hud.box(CGRect(x: x, y: 665, width: 276 * CGFloat(wear[j]), height: 6), color, 3)
    }
    hud.tag("BARS SHOW ACCUMULATED DAMAGE    /    100% = FAILURE", 24, 688, sub)
    let labels = ["PAIR IMPULSE", "SPRING TRAVEL", "WHEEL CAMBER", "WHEEL ANGLE"]
    let values = [
      relative < 0 ? "—" : String(format: "%.3f N·s", clip.shot.impulse),
      String(format: "%+.1f mm", wheel.travel * 1000),
      String(format: "%+.1f°", wheel.camber * 180 / .pi),
      String(format: "%+.1f°", wheel.angle * 180 / .pi),
    ]
    for j in 0..<4 {
      let x = CGFloat(24 + j * 310)
      hud.tag(labels[j], x, 724, sub)
      hud.text(values[j], x, 743, 23, white, .bold, true)
    }
    return ctx
  }
}
