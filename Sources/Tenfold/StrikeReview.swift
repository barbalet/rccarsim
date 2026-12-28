import AppKit
import RCPhysics
import simd

extension HUD {
  // Each column follows one of the two hubs. The two impulses refer to
  // the recorded strike. Momentum includes the ground and drive train too.
  func strikeColumn(_ hit: RCIncident, _ first: Bool, _ x: CGFloat) {
    let g = game
    let id = first ? hit.first : hit.second
    let part = first ? hit.partA : hit.partB
    let color = first ? lime : 0x62dbff
    let car = g.frame.field[Int(id)]
    let wheel = car.wheels[Int(part)]
    let spec = rc_car(g.sim, id)
    let road = rc_road(g.sim, hit.distance)
    let j = v(hit.impulseOnSecond) * Float(first ? -1 : 1)
    let p = v(car.s.velocity) * spec.mass
    let time = g.frame.event.clock - hit.time
    let top: CGFloat = 82
    box(rect(x, top, 201, 353), 0x0c1119, 10, 0.94)
    box(rect(x + 14, top + 16, 5, 18), color, 2)
    text(name(spec.name), x + 26, top + 14, 15, white, .bold)
    text(parts[Int(part)], x + 186, top + 14, 15, color, .bold, true, 1)
    func line(_ title: String, _ value: String, _ y: CGFloat) {
      text(title, x + 14, top + y, 12, sub)
      text(value, x + 187, top + y, 13, white, .semibold, true, 1)
    }
    tag("WHEEL", x + 14, top + 51, color)
    line("Travel", String(format: "%+.1f mm", wheel.travel * 1000), 72)
    line("Road load", String(format: "%.1f N", wheel.normal), 95)
    line("Spin", String(format: "%.0f rpm", wheel.rpm), 118)
    box(rect(x + 14, top + 147, 173, 1), stroke)
    tag("VEHICLE", x + 14, top + 159, color)
    line("Momentum¹", String(format: "%+.2f N·s", simd_dot(p, v(road.forward))), 180)
    line(
      "Roll rate", String(format: "%+.1f rad/s", simd_dot(v(car.s.omega), v(car.s.basis.f))), 203)
    line("Yaw rate", String(format: "%+.1f rad/s", simd_dot(v(car.s.omega), v(car.s.basis.u))), 226)
    box(rect(x + 14, top + 253, 173, 1), stroke)
    tag("STRIKE IMPULSE¹", x + 14, top + 265, color)
    text(
      time < -0.0001 ? "—" : String(format: "%+.3f N·s", simd_dot(j, v(road.forward))),
      x + 14, top + 282, 20, color, .bold, true)
    tag("¹ Along track at impact", x + 13, top + 324, sub)
  }

  func strikeGraphs(_ hit: RCIncident) {
    let g = game
    let count = g.tape.count
    let start = 1800
    let now = Int((g.playhead * 600).rounded())
    let at = Int((hit.time * 600).rounded()) + start
    let y = H - 135
    box(rect(0, y, W, 135), 0x0c1016, 0, 0.97)
    let width = (W - 100) / 3
    for k in 0..<3 {
      let x = 25 + CGFloat(k) * (width + 25)
      let title = ["WHEEL TRAVEL   /   mm", "BODY ROLL RATE   /   rad/s", "HUB HEIGHT   /   mm"][k]
      tag(title, x, y + 13)
      let limit: Float = [20, 10, 250][k]
      let zero = y + (k == 2 ? 100 : 70)
      let gain: CGFloat = k == 2 ? 65 : 34
      func screenX(_ index: Int) -> CGFloat {
        x + width * CGFloat(index - start) / CGFloat(count - start - 1)
      }
      box(rect(x, zero, width, 1), stroke)
      box(rect(screenX(at), y + 35, 1, 69), 0xff7dda)
      for (i, id) in [hit.first, hit.second].enumerated() {
        let part = Int(i == 0 ? hit.partA : hit.partB)
        let path = NSBezierPath()
        for j in start..<count {
          let car = g.tape[j].field[Int(id)]
          let w = car.wheels[part]
          let value: Float
          switch k {
          case 0: value = w.travel * 1000
          case 1: value = simd_dot(v(car.s.omega), v(car.s.basis.f))
          default: value = w.hub.y * 1000
          }
          let p = CGPoint(x: screenX(j), y: zero - gain * CGFloat(value / limit))
          if j == start { path.move(to: p) } else { path.line(to: p) }
        }
        hex(i == 0 ? lime : 0x62dbff).setStroke()
        path.lineWidth = 1.9
        path.stroke()
      }
      box(rect(screenX(now) - 1, y + 35, 2, 69), white)
      tag("0 ms", x, y + 108, 0xff7dda)
      text("+240 ms", x + width, y + 108, 11, sub, .semibold, true, 1)
      text(String(format: "+%.0f", limit), x + width, y + 13, 11, sub, .semibold, true, 1)
    }
  }
}

extension Capture {
  // The positions and controls are those in testWheelOverrun. Save every
  // physics sample, including the peak road reaction at the instant of impact.
  func wheelBench(_ url: URL, movieEnabled: Bool) {
    let g = game
    g.garage = false
    g.region = 1
    g.bodyOff = false
    g.bench = true
    g.revision += 1
    g.speed = 0.05
    g.tape.removeAll()
    g.markers.removeAll()
    rc_start(g.sim, rc_factory(0), 1, 1)
    for _ in 0..<1800 {
      g.tape.append(Frame(g.sim))
      rc_tick(g.sim, RCInput())
    }
    for i: Int32 in 2..<10 { rc_place(g.sim, i, Float(36 + i * 3), 0, 0, 0) }
    rc_place(g.sim, 0, 5, 0, 0, 10)
    rc_place(g.sim, 1, 5.38, 0.205, 0, 4)
    g.tape.append(Frame(g.sim))
    for _ in 1...148 {
      rc_tick(g.sim, RCInput())
      g.tape.append(Frame(g.sim))
    }
    let hit = rc_incident(g.sim, 0)
    precondition(
      hit.wheelPair && hit.first == 0 && hit.second == 1 && hit.partA == 1 && hit.partB == 2)
    g.selectImpact(hit)
    g.speed = 0.05
    hud.isExport = true
    g.seek(3 + Double(hit.time) + 5.0 / 600)
    png(url.appendingPathComponent("Wheel-bench.png"))
    var table =
      "time_ms,car,wheel,road_impulse_Ns,travel_mm,rpm,hub_height_mm,vehicle_forward_momentum_Ns,roll_rad_s,yaw_rad_s\n"
    for frame in g.tape.dropFirst(1800) {
      for (id, part) in [(0, 1), (1, 2)] {
        let car = frame.field[id]
        let w = car.wheels[part]
        let p = car.s.velocity.x * rc_car(g.sim, Int32(id)).mass
        let roll = simd_dot(v(car.s.omega), v(car.s.basis.f))
        let yaw = simd_dot(v(car.s.omega), v(car.s.basis.u))
        table +=
          "\((frame.event.clock-hit.time)*1000),\(id),\(parts[part]),\(w.normal/600),\(w.travel*1000),\(w.rpm),\(w.hub.y*1000),\(p),\(roll),\(yaw)\n"
      }
    }
    try! table.write(
      to: url.appendingPathComponent("Wheel-bench.csv"), atomically: true, encoding: .utf8)
    if movieEnabled { try! movie(url.appendingPathComponent("Wheel-bench.mp4"), highlights: true) }
    g.bench = false
    g.impact = nil
    hud.isExport = false
  }
}
