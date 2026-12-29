import AppKit
import RCPhysics
import simd

// A strike can eject the very wheel being inspected. From the release
// tick onward the close camera and mesh probe must follow the loose body.
extension Frame {
  func detachedWheel(_ driver: Int, _ part: Int) -> RCLoose? {
    guard part % 2 == 1, !field[driver].hasWheel(part / 2) else { return nil }
    return loose.first { $0.kind == RC_TIRE && $0.owner == driver && $0.corner == part / 2 }
  }
}

struct InspectionShot {
  var region, tick, a, b, partA, partB: Int
  var point: V
  var axis: V = .zero
  var impulse: Float = 0
  var cuts: Int = 0
  var label: String
  var peakFrame: Int?
  var score: Float { cuts > 0 ? Float(cuts) : impulse }

  static func contact(_ sim: OpaquePointer, region: Int, tick: Int, index: Int32, hit h: RCIncident)
    -> InspectionShot
  {
    func mesh(_ p: Int32, id: Int32) -> Int {
      if p < 4 { return 1 + 2 * Int(p) }
      if p == 15 || p == 16 {
        let s = rc_state(sim, id)
        let side = simd_dot(v(h.point) - v(s.position), v(s.basis.r)) > 0 ? 2 : 0
        return (p == 15 ? 2 : 6) + side
      }
      return 0
    }
    return InspectionShot(
      region: region, tick: tick, a: Int(h.first), b: Int(h.second),
      partA: mesh(h.partA, id: h.first), partB: mesh(h.partB, id: h.second),
      point: v(h.point), axis: v(rc_step_normal(sim, index)), impulse: h.impulse,
      label: h.label)
  }

  // Anchor each camera to the road and the line of centres at the peak.
  // The contact camera follows material near the hit even after separation.
  func camera(_ g: Session, close: Bool) -> (V, V, V, Float) {
    let peak = g.tape[peakFrame ?? tick].field
    let now = g.frame.field
    func position(_ id: Int, _ part: Int) -> V {
      let p = peak[id]
      let q = now[id]
      if part > 0 {
        let index = (part - 1) / 2
        let hub = g.frame.detachedWheel(id, part)?.position ?? q.wheels[index].hub
        return point + (v(hub) - v(p.wheels[index].hub))
      }
      let b = p.s.basis
      let local = transform(xf(v(p.s.position), v(b.f), v(b.u), v(b.r)).inverse, point)
      let t = q.s.basis
      return transform(xf(v(q.s.position), v(t.f), v(t.u), v(t.r)), local)
    }
    let road = rc_road(g.sim, peak[a].s.distance)
    let n = v(road.normal)
    let delta = v(peak[b].s.position) - v(peak[a].s.position)
    let tangent = delta - n * simd_dot(n, delta)
    let right = length(tangent) > 0.01 ? normalize(tangent) : v(road.forward)
    let side = cross(right, n)
    if close {
      let p = position(a, partA)
      let q = position(b, partB)
      let target = (p + q) * 0.5
      // At impact, look along the separating plane so perspective cannot
      // hide a near-side wheel behind its neighbor. Keep the angle fixed.
      var normal = axis
      if length(normal) < 0.5 {
        func anchor(_ id: Int, _ part: Int) -> V {
          if part == 0 { return v(peak[id].s.position) }
          return v(peak[id].wheels[(part - 1) / 2].hub)
        }
        let d = anchor(b, partB) - anchor(a, partA)
        normal = length(d) > 0.001 ? normalize(d) : right
      }
      let flat = cross(normal, n)
      let horizontal = length(flat) > 0.01 ? normalize(flat) : side
      let z = normalize(horizontal * 0.82 + cross(horizontal, normal) * 0.57)
      let span = max(0.275, length(p - q) + 0.245)
      return (target + z * span * 1.66, target, cross(z, normal), 0.63)
    }
    let p = v(now[a].s.position)
    let q = v(now[b].s.position)
    let target = (p + q) * 0.5
    let span = max(0.77, (length(p - q) + 0.74) / 1.34)
    return (target + (n * 0.965 + side * 0.26) * span * 1.67, target, -side, 0.62)
  }
}

private func strongestPairs(_ out: URL) throws -> [InspectionShot] {
  let sim = rc_create()!
  defer { rc_free(sim) }
  var result = [InspectionShot]()
  var table =
    "course,replay_tick,replay_seconds,first,second,primary_contact,net_Ns,Jx_Ns,Jy_Ns,Jz_Ns\n"
  for region in 0..<3 {
    rc_start(sim, rc_factory(0), Int32(region), 3)
    for tick in 1...108000 {
      rc_tick(sim, RCInput())
      for index in 0..<rc_step_impulse_count(sim) {
        let h = rc_step_impulse(sim, index)
        guard h.impulse > 0 else { continue }
        result.append(InspectionShot.contact(sim, region: region, tick: tick, index: index, hit: h))
        let a = name(rc_car(sim, h.first).name)
        let b = name(rc_car(sim, h.second).name)
        let j = h.impulseOnSecond
        table +=
          "\(name(rc_course(sim).country)),\(tick),\(Double(tick)/600),\(a),\(b),\(h.label),\(h.impulse),\(j.x),\(j.y),\(j.z)\n"
      }
      if rc_event(sim).phase == 2 { break }
    }
    precondition(rc_event(sim).phase == 2)
  }
  try table.write(
    to: out.appendingPathComponent("Pair-impulses.csv"), atomically: true, encoding: .utf8)
  return result
}

// Pick the largest distinct peaks, then include a representative from any
// venue not already in the selection. A sustained rub gets one clip.
private func peaks(_ shots: [InspectionShot], limit: Int) -> [InspectionShot] {
  var selected = [InspectionShot]()
  for h in shots.sorted(by: { $0.score > $1.score }) {
    if selected.count >= limit && selected.contains(where: { $0.region == h.region }) { continue }
    if selected.contains(where: {
      $0.region == h.region && $0.a == h.a && $0.b == h.b && abs($0.tick - h.tick) < 300
    }) {
      continue
    }
    selected.append(h)
    if selected.count >= limit && Set(selected.map { $0.region }).count == 3 { break }
  }
  return selected
}

extension Capture {
  // Crossings are supplied by an independent pass over every recorded pose.
  // With no failures to display, rank the actual impulses from the solver.
  func collisionReview(_ url: URL, faults: [MeshFault], reference: Bool = false) throws {
    try FileManager.default.createDirectory(at: url, withIntermediateDirectories: true)
    var candidates = faults.map { f in
      InspectionShot(
        region: f.region, tick: f.tick, a: f.a, b: f.b, partA: f.partA, partB: f.partB,
        point: f.point, cuts: f.cuts,
        label: auditLabels[f.partA] + " × " + auditLabels[f.partB])
    }
    let failed = !candidates.isEmpty
    if !failed { candidates = try strongestPairs(url) }
    let clips = peaks(candidates, limit: failed ? 4 : 7)
    guard !clips.isEmpty else { throw CocoaError(.fileReadCorruptFile) }
    let title = failed ? (reference ? "Reference-failures" : "Mesh-failures") : "Worst-collisions"
    let g = game
    var current = -1
    var probe: InspectionProbe!
    var chapters = "# " + title.replacingOccurrences(of: "-", with: " ") + "\n\n"
    chapters +=
      failed
      ? "Ranked by intersecting triangle pairs in one mesh pair. Counts depend on tessellation and do not measure depth. Magenta dots mark surface crossings.\n\n"
      : "Ranked by the magnitude of the net car-to-car impulse in one 600 Hz step. Includes continuing contacts. The parts are the largest individual contact in the pair.\n\n"
    if reference {
      chapters += "Recorded on the archived build from before the rim and bumper changes.\n\n"
    }
    chapters +=
      "| Clip start | Venue | Replay tick | Cars | Parts | Peak |\n|---|---|---|---|---|---|\n"
    try encode(url.appendingPathComponent(title + ".mp4"), frames: clips.count * 180) { frame in
      let clip = frame / 180
      let k = frame % 180
      let shot = clips[clip]
      if k == 0 {
        if current != shot.region {
          current = shot.region
          g.region = current
          g.camera = 2
          g.enter(true)
          g.hud = false
        }
        self.renderer.inspection = shot
        probe = InspectionProbe(g, shot)
        let drivers = [shot.a, shot.b].map { name(rc_car(g.sim, Int32($0)).name) }.joined(
          separator: " / ")
        let peak = failed ? "\(shot.cuts) crossings" : String(format: "%.3f N·s", shot.impulse)
        chapters +=
          "| \(6*clip) s | \(name(g.info.name)) | \(shot.tick) | \(drivers) | \(shot.label) | \(peak) |\n"
      }
      // 80 ms of approach and 218 ms of aftermath. Each frame advances
      // exactly one physics sample. There is no visual interpolation.
      let tick = shot.tick + k - 48
      precondition(g.tape.indices.contains(tick))
      g.seek(Double(tick) / 600)
      let points = probe.points(g.frame, shot)
      if k == 48 && failed {
        precondition(points.count == shot.cuts, "The replay changed since the mesh audit")
      }
      let image = self.inspectionFrame(
        shot, clip: clip, count: clips.count, relative: k - 48, points: points, reference: reference
      )
      if k == 48 {
        let bitmap = NSBitmapImageRep(cgImage: image.makeImage()!)
        try bitmap.representation(using: .png, properties: [:])!.write(
          to: url.appendingPathComponent("\(title)-\(clip+1).png"))
      }
      return image
    }
    try chapters.write(
      to: url.appendingPathComponent(title + ".md"), atomically: true, encoding: .utf8)
    renderer.inspection = nil
    renderer.isolate = false
  }

  func inspectionFrame(
    _ shot: InspectionShot, clip: Int, count: Int, relative: Int, points: [V], reference: Bool
  ) -> CGContext {
    let g = game
    renderer.isolate = false
    let plan = draw().makeImage()!
    let viewA = renderer.inspectionVP
    renderer.isolate = true
    let close = draw().makeImage()!
    let viewB = renderer.inspectionVP
    let ctx = CGContext(
      data: nil, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w * 4,
      space: CGColorSpace(name: CGColorSpace.sRGB)!,
      bitmapInfo: CGImageAlphaInfo.premultipliedFirst.rawValue
        | CGBitmapInfo.byteOrder32Little.rawValue)!
    ctx.setFillColor(hex(0x0d1118).cgColor)
    ctx.fill(CGRect(x: 0, y: 0, width: w, height: h))
    let left = CGRect(x: 16, y: 94, width: 718, height: 496)
    let right = CGRect(x: 742, y: 94, width: 522, height: 496)
    func panel(_ image: CGImage, _ r: CGRect) {
      ctx.saveGState()
      ctx.clip(to: CGRect(x: r.minX, y: CGFloat(h) - r.maxY, width: r.width, height: r.height))
      let span = r.height * CGFloat(w) / CGFloat(h)
      ctx.draw(
        image,
        in: CGRect(x: r.midX - span / 2, y: CGFloat(h) - r.maxY, width: span, height: r.height))
      ctx.restoreGState()
    }
    panel(plan, left)
    panel(close, right)
    ctx.translateBy(x: 0, y: CGFloat(h))
    ctx.scaleBy(x: 1, y: -1)
    NSGraphicsContext.saveGraphicsState()
    NSGraphicsContext.current = NSGraphicsContext(cgContext: ctx, flipped: true)
    defer { NSGraphicsContext.restoreGraphicsState() }
    let fail = shot.cuts > 0
    let shade = fail ? 0xff7fc9 : lime
    let label =
      fail
      ? (reference ? "ARCHIVED BUILD   /   MESH CROSSING" : "MESH CROSSING")
      : "RACE REPLAY   /   IMPACT"
    hud.tag(String(format: "%@    %02d / %02d", label, clip + 1, count), 25, 14, shade)
    let cars = [shot.a, shot.b].map { name(rc_car(g.sim, Int32($0)).name) }
    hud.text(cars.joined(separator: "   ×   "), 24, 34, 31, white, .bold)
    hud.text(
      name(g.info.country) + "   /   " + name(g.info.name), 630, 19, 16, sub, .semibold, true, 0.5)
    hud.text(
      String(format: "Tick %d     %+.1f ms", shot.tick + relative, Double(relative) / 0.6), 630, 46,
      17, white, .semibold, true, 0.5)
    hud.tag(fail ? "PEAK TRIANGLE PAIRS" : "PEAK STEP IMPULSE", 1004, 17, sub)
    hud.text(
      fail ? "\(shot.cuts)" : String(format: "%.3f N·s", shot.impulse), 1003, 36, 29, shade, .bold,
      true)
    for (r, vp, name) in [
      (left, viewA, "FULL CARS"), (right, viewB, "ISOLATED   /   " + shot.label),
    ] {
      ctx.saveGState()
      ctx.clip(to: r)
      if !points.isEmpty {
        ctx.setFillColor(hex(0xff289d, 0.85).cgColor)
        for p in points {
          let clip = vp * SIMD4(p, 1)
          if clip.w > 0 {
            let s = CGFloat(clip.x / clip.w) * r.height * 0.8
            let t = CGFloat(clip.y / clip.w) * r.height * 0.5
            ctx.fillEllipse(in: CGRect(x: r.midX + s - 2, y: r.midY - t - 2, width: 4, height: 4))
          }
        }
      }
      if abs(relative) < 12 {
        let m = vp * SIMD4(shot.point, 1)
        let x = r.midX + CGFloat(m.x / m.w) * r.height * 0.8
        let y = r.midY - CGFloat(m.y / m.w) * r.height * 0.5
        ctx.setStrokeColor(hex(shade, 0.94).cgColor)
        ctx.setLineWidth(2)
        ctx.strokeEllipse(in: CGRect(x: x - 17, y: y - 17, width: 34, height: 34))
      }
      ctx.restoreGState()
      hud.box(
        CGRect(x: r.minX + 12, y: r.minY + 12, width: CGFloat(name.count) * 7 + 24, height: 26),
        black, 4, 0.91)
      hud.tag(name, r.minX + 24, r.minY + 18, white)
    }
    for (index, id) in [shot.a, shot.b].enumerated() {
      let x = CGFloat(index) * 630 + 26
      let s = g.frame.field[id].s
      let spec = rc_car(g.sim, Int32(id))
      let psi = simd_dot(v(s.omega), v(s.basis.u))
      let roll = simd_dot(v(s.omega), v(s.basis.f))
      hud.box(CGRect(x: x, y: 615, width: 6, height: 21), Int(spec.paint), 2)
      hud.text(cars[index], x + 15, 612, 19, white, .bold)
      let labels = ["SPEED", "YAW RATE", "ROLL RATE", "LOADED TIRES"]
      let values = [
        String(format: "%.2f m/s", s.speed), String(format: "%+.1f rad/s", psi),
        String(format: "%+.1f rad/s", roll), "\(s.contacts) / 4",
      ]
      for j in 0..<4 {
        let xx = x + CGFloat(j) * 153
        hud.tag(labels[j], xx, 655)
        hud.text(values[j], xx, 675, 17, white, .semibold, true)
      }
    }
    hud.box(CGRect(x: 25, y: 723, width: 1230, height: 4), stroke, 2)
    hud.box(CGRect(x: 25, y: 723, width: 1230 * CGFloat(relative + 48) / 179, height: 4), shade, 2)
    hud.box(CGRect(x: 24 + 1230 * 48 / 179, y: 717, width: 2, height: 16), white, 1)
    hud.text(
      "1/20×     •     600 Hz     •     One physics step per frame", 25, 751, 15, sub, .medium, true
    )
    hud.text(
      "\(points.count) triangle pairs crossing in detail view", 1256, 751, 15,
      points.isEmpty ? sub : shade, .semibold, true, 1)
    return ctx
  }
}
