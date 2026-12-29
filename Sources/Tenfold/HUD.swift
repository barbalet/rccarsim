import AppKit
import RCPhysics
import simd

func hex(_ c: Int, _ a: CGFloat = 1) -> NSColor {
  NSColor(
    srgbRed: CGFloat((c >> 16) & 255) / 255, green: CGFloat((c >> 8) & 255) / 255,
    blue: CGFloat(c & 255) / 255, alpha: a)
}
let lime = 0xd0fc41
let white = 0xf6f7f8
let sub = 0xa8b5c6
let faint = 0x778596
let black = 0x111419
let panels = 0x171b22
let stroke = 0x323943
let modeNames = ["Practice", "Sprint", "Club meet", "Watch race"]
let cameraNames = ["Chase", "Rostrum", "Overhead", "Trackside", "Field", "Onboard"]
let regionNames = ["United States", "United Kingdom", "Japan"]
func timeText(_ t: Float) -> String {
  String(format: "%d:%05.2f", Int(t) / 60, t.truncatingRemainder(dividingBy: 60))
}
struct Hit {
  var rect: NSRect
  var action: () -> Void
}
final class HUD {
  let game: Session
  var hits = [Hit]()
  var bar = NSRect.zero
  var W: CGFloat = 1280, H: CGFloat = 760, scale: CGFloat = 1
  var pointer = CGPoint(x: -1, y: -1)
  weak var renderer: Renderer?
  var isExport = false
  init(_ game: Session) { self.game = game }
  func box(_ r: NSRect, _ color: Int, _ radius: CGFloat = 0, _ alpha: CGFloat = 1) {
    hex(color, alpha).setFill()
    NSBezierPath(roundedRect: r, xRadius: radius, yRadius: radius).fill()
  }
  func rect(_ x: CGFloat, _ y: CGFloat, _ w: CGFloat, _ h: CGFloat) -> NSRect {
    NSRect(x: x, y: y, width: w, height: h)
  }
  func text(
    _ s: String, _ x: CGFloat, _ y: CGFloat, _ size: CGFloat = 14, _ color: Int = white,
    _ weight: NSFont.Weight = .medium, _ mono: Bool = false, _ align: CGFloat = 0,
    _ italic: Bool = false
  ) {
    var font =
      mono
      ? NSFont.monospacedSystemFont(ofSize: size, weight: weight)
      : NSFont.systemFont(ofSize: size, weight: weight)
    if italic { font = NSFontManager.shared.convert(font, toHaveTrait: .italicFontMask) }
    let attr: [NSAttributedString.Key: Any] = [.font: font, .foregroundColor: hex(color)]
    let width = align == 0 ? 0 : (s as NSString).size(withAttributes: attr).width
    (s as NSString).draw(at: NSPoint(x: x - align * width, y: y), withAttributes: attr)
  }
  func tag(_ s: String, _ x: CGFloat, _ y: CGFloat, _ color: Int = sub) {
    text(s, x, y, 11, color, .semibold, true)
  }
  func button(_ s: String, _ r: NSRect, _ on: Bool = false, _ action: @escaping () -> Void) {
    let hover = r.contains(pointer)
    box(r, on ? lime : hover ? 0x424a57 : 0x282e37, 6)
    text(s, r.midX, r.midY - 8, 13, on ? black : white, .semibold, false, 0.5)
    hits.append(Hit(rect: r, action: action))
  }
  func mark(_ x: CGFloat, _ y: CGFloat) {
    for i in 0..<3 {
      let dx = x + CGFloat(i) * 9
      let path = NSBezierPath()
      path.move(to: NSPoint(x: dx, y: y + 19))
      path.line(to: NSPoint(x: dx + 8, y: y))
      path.line(to: NSPoint(x: dx + 15, y: y))
      path.line(to: NSPoint(x: dx + 7, y: y + 19))
      path.close()
      hex(lime).setFill()
      path.fill()
    }
    text("TENFOLD", x + 41, y - 5, 22, white, .black, false, 0, true)
  }
  func map(_ r: NSRect, _ show: Bool) {
    let g = game
    let sx: CGFloat = [35, 27, 25][g.region]
    let sy: CGFloat = [23, 17, 19][g.region]
    let k = min(r.width / sx, r.height / sy)
    func point(_ p: V) -> CGPoint {
      CGPoint(x: r.midX + CGFloat(p.x) * k, y: r.midY + CGFloat(p.z) * k)
    }
    let path = NSBezierPath()
    path.move(to: point(g.courseMap[0]))
    for p in g.courseMap.dropFirst() { path.line(to: point(p)) }
    path.close()
    path.lineWidth = show ? 4 : 3.5
    path.lineJoinStyle = .round
    hex(show ? 0x657384 : lime).setStroke()
    path.stroke()
    let start = point(v(rc_road(g.sim, 3).center))
    box(rect(start.x - 1.5, start.y - 5, 3, 10), white)
    guard show else { return }
    for j in g.frame.field.indices.reversed() {
      let s = g.frame.field[j].s
      if !s.onTrack { continue }
      let p = point(v(s.position))
      let d: CGFloat = j == g.focus ? 6 : 4
      box(rect(p.x - d - 1, p.y - d - 1, 2 * d + 2, 2 * d + 2), j == g.focus ? white : black, d + 1)
      box(rect(p.x - d, p.y - d, 2 * d, 2 * d), Int(rc_car(g.sim, Int32(j)).paint), d)
    }
  }
  func draw(_ size: CGSize) {
    scale = min(size.width / 1200, size.height / 740)
    W = size.width / scale
    H = size.height / scale
    hits.removeAll()
    bar = .zero
    let cg = NSGraphicsContext.current!.cgContext
    cg.saveGState()
    cg.scaleBy(x: scale, y: scale)
    if game.garage {
      garage()
    } else if game.hud {
      if game.liveHundred { hundred() } else { race() }
    }
    if game.inShop {
      let x = W / 2 - 155
      let y = H / 2 - 245
      box(rect(x, y, 310, 490), panels, 12)
      tag("PIT STOP    /    REPLACE FAILED PARTS", x + 14, y + 17, 0xffac5d)
      shop(x, y + 50)
    }
    cg.restoreGState()
  }
  func hundred() {
    let g = game
    let e = g.frame.event
    let s = g.frame.field[g.focus].s
    let spec = rc_car(g.sim, Int32(g.focus))
    let done = e.phase == 2
    box(rect(0, 0, W, 62), black, 0, 0.95)
    mark(20, 22)
    tag("SIERRA DOWNS   /   LIVE 100", 205, 13, lime)
    text("Outdoor dirt   ·   600 Hz", 205, 31, 13, sub)
    text(timeText(e.clock), W * 0.47, 16, 23, white, .bold, true, 0.5)
    button("C   " + cameraNames[g.camera], rect(W - 450, 13, 134, 36)) {
      g.camera = (g.camera + 1) % cameraNames.count
    }
    button(done ? "Restart" : g.paused ? "Resume" : "Pause", rect(W - 306, 13, 96, 36), g.paused) {
      if done { g.startHundred() } else { g.paused.toggle() }
    }
    let rate = g.speed == 1 ? "1×" : g.speed == 0.25 ? "¼×" : "1/20×"
    button("S   " + rate, rect(W - 200, 13, 83, 36)) {
      g.speed = g.speed == 1 ? 0.25 : g.speed == 0.25 ? 0.05 : 1
    }
    button("Garage", rect(W - 107, 13, 90, 36)) { g.enter(false) }
    if e.phase == 0 || g.paused || done {
      let message =
        done
        ? "Finish    /    #\(e.winner+1) wins"
        : g.paused ? "Paused   ·   .   Step" : "Start   \(Int(ceil(e.countdown)))"
      box(rect(W / 2 - 130, 84, 260, 48), black, 7, 0.89)
      text(message, W / 2, 95, 19, lime, .bold, true, 0.5)
    }
    box(rect(0, H - 80, W, 80), black, 0, 0.95)
    box(rect(20, H - 62, 5, 43), Int(spec.paint), 2)
    tag("FOLLOWING", 38, H - 65)
    text("#\(g.focus+1)   \(name(spec.name))", 38, H - 46, 18, white, .bold)
    button("←", rect(242, H - 58, 37, 36)) { g.changeDriver(-1) }
    button("→", rect(285, H - 58, 37, 36)) { g.changeDriver(1) }
    button("1   Leader", rect(333, H - 58, 86, 36)) { g.followLeader() }
    let stats = [
      ("POSITION", "\(s.rank)/100"), ("LAP", "\(min(3,s.lap+1))/3"),
      ("SPEED", String(format: "%.1f km/h", s.speed * 3.6)), ("CONTACTS", "\(e.collisions)"),
      ("FINISHED", "\(g.frame.field.filter { $0.s.done != 0 }.count)/100"),
    ]
    for (i, stat) in stats.enumerated() {
      let x = 450 + (W - 450) / 5 * CGFloat(i)
      tag(stat.0, x, H - 65)
      text(stat.1, x, H - 46, 18, i == 0 ? lime : white, .bold, true)
    }
  }

  func garage() {
    let g = game
    let c = g.selected
    box(rect(0, 0, W, 67), 0x0e1116, 0, 0.97)
    mark(26, 24)
    tag("1/10   •   ELECTRIC RC", 214, 28, faint)
    button("L   Live 100-car race", rect(W - 450, 15, 172, 37)) { g.startHundred() }
    button("Garage", rect(W - 267, 15, 110, 37), !g.setup) {
      g.setup = false
      g.bodyOff = false
      g.revision += 1
    }
    button("Workbench", rect(W - 150, 15, 124, 37), g.setup) {
      g.setup = true
      g.bodyOff = true
      g.revision += 1
    }
    let deck = H - 144
    box(rect(20, 84, 255, deck - 103), panels, 12, 0.97)
    tag("VEHICLES    /    12", 38, 103)
    let row = (deck - 165) / 12
    for i in g.cars.indices {
      let item = g.cars[i]
      let r = rect(28, 132 + CGFloat(i) * row, 239, row - 3)
      let on = i == g.car
      if on || r.contains(pointer) { box(r, on ? 0x303941 : 0x232831, 6) }
      if on { box(rect(28, r.minY + 5, 3, r.height - 10), lime, 1) }
      box(rect(41, r.midY - 5, 10, 10), Int(item.paint), 3)
      text(name(item.name), 63, r.midY - 9, 14, on ? white : 0xcbced6, .semibold)
      text(name(rc_drive(item.drive)), 253, r.midY - 7, 11, on ? lime : faint, .medium, true, 1)
      hits.append(
        Hit(rect: r) {
          g.car = i
          g.zoom = 1
          g.prepare()
        })
    }
    let start: CGFloat = 307
    tag(name(c.family).uppercased() + "     /     " + name(rc_drive(c.drive)), start, 102, lime)
    text(name(c.name), start - 3, 118, 44, white, .black, false, 0, true)
    let chips = [
      String(format: "%.0f g", c.mass * 1000), String(format: "%.0f mm WB", c.base * 1000),
      name(rc_motor(c.motor)), name(rc_tire(c.tire)),
    ]
    var x = start
    for label in chips {
      let w = CGFloat(label.count) * 7.6 + 18
      box(rect(x, 180, w, 25), 0x323c48, 4)
      text(label, x + 9, 185, 12, white, .medium, true)
      x += w + 6
    }
    if g.setup {
      workbench()
    } else {
      text(name(c.description), start, deck - 78, 15, white, .medium)
      tag("DRAG TO ROTATE    /    SCROLL TO ZOOM    /    B  BODY", start, deck - 47)
      button(g.bodyOff ? "Fit body" : "Remove body", rect(W - 170, deck - 70, 142, 38)) {
        g.bodyOff.toggle()
        g.revision += 1
      }
    }
    box(rect(0, deck, W, 144), 0x101319)
    box(rect(0, deck, W, 1), stroke)
    map(rect(23, deck + 27, 130, 84), false)
    text(name(g.info.name), 173, deck + 19, 21, white, .bold)
    text(
      name(g.info.surface) + "    ·    " + String(format: "%.1f m", g.info.length), 173, deck + 49,
      13, sub)
    for i in 0..<3 {
      button(["US", "UK", "JP"][i], rect(173 + CGFloat(i) * 59, deck + 82, 52, 33), g.region == i) {
        g.region = i
        g.prepare()
      }
    }
    let mid = max(395, W * 0.34)
    tag("SESSION", mid, deck + 22)
    for i in 0..<4 {
      button(modeNames[i], rect(mid + CGFloat(i) * 106, deck + 45, 100, 37), g.mode == i) {
        g.mode = i
      }
    }
    let formats = [
      "6 min timed main", "Three legs  ·  3 laps each", "5 min  ·  Best 3 consecutive laps",
    ]
    let help = [
      "Solo laps  ·  Personal best and three-lap pace", "3 laps  ·  Ten-car grid",
      formats[g.region], "Automated  ·  10 cars  ·  Replay with incident markers",
    ]
    text(help[g.mode], mid, deck + 96, 13, sub)
    let action = rect(W - 256, deck + 38, 228, 64)
    box(action, action.contains(pointer) ? 0xe3ff83 : lime, 8)
    text(
      g.mode == 3 ? "Watch race   →" : g.needed != 0 ? "Repair car   →" : "Start driving   →",
      action.midX, action.midY - 13, 20,
      black, .bold, false, 0.5)
    hits.append(Hit(rect: action) { g.enter(true) })
  }
  func workbench() {
    let g = game
    let left = W - 329
    box(rect(left, 84, 309, H - 247), panels, 12, 0.98)
    let groups = [0..<8, 8..<15, 15..<22, 22..<22]
    for i in groups.indices {
      button(
        ["Power", "Springs", "Chassis", "Parts"][i], rect(left + 9 + CGFloat(i) * 74, 98, 69, 32),
        g.page == i
      ) {
        g.page = i
        if i == 3 { g.selectRepair() }
      }
    }
    if g.page == 3 {
      shop(left, 142)
      return
    }
    var hint = "Hover over a part to see how it affects the car."
    for (j, i) in groups[g.page].enumerated() {
      let y = 145 + CGFloat(j) * 38
      let k = Int32(i)
      let spec = rc_setting(k)
      let value = rc_get(g.selected, k)
      var label = String(format: "%g", round(value * 100) / 100) + " " + name(spec.unit)
      if i == 0 { label = name(rc_motor(g.selected.motor)) }
      if i == 4 { label = name(rc_diff(g.selected.diff)) }
      if i == 15 { label = name(rc_tire(g.selected.tire)) }
      let r = rect(left + 8, y - 3, 293, 37)
      if r.contains(pointer) { hint = name(spec.detail) }
      text(name(spec.name), left + 15, y + 6, 13, sub)
      text(label, left + 196, y + 7, 12, white, .medium, true, 1)
      if i == 5 && g.selected.drive != 2 { continue }
      for j in 0..<2 {
        button(j == 0 ? "−" : "+", rect(left + 207 + CGFloat(j) * 45, y, 40, 29)) {
          rc_set(&g.cars[g.car], k, value + (j == 0 ? -spec.step : spec.step))
          g.prepare()
        }
      }
    }
    let font = NSFont.systemFont(ofSize: 13, weight: .medium)
    (hint as NSString).draw(
      in: rect(left + 16, 455, 277, 52), withAttributes: [.font: font, .foregroundColor: hex(sub)])
    button("Reset build", rect(left + 15, H - 217, 133, 37)) {
      g.cars[g.car] = rc_factory(Int32(g.car))
      g.prepare()
    }
    button(g.bodyOff ? "Fit body" : "Remove body", rect(left + 157, H - 217, 137, 37)) {
      g.bodyOff.toggle()
      g.revision += 1
    }
    tag(
      String(
        format: "FINAL DRIVE  %.2f : 1     /     %.0f kV", rc_ratio(g.selected),
        rc_kv(g.selected.motor)), 306, H - 199)
  }
  func race() {
    let g = game
    let f = g.frame!
    let e = f.event
    let focus = g.focus
    let car = f.field[focus]
    let s = car.s
    let lower = H - (g.review ? 99 : 68)
    let firstOnLeft = renderer?.firstOnLeft ?? true
    for (i, item) in (renderer?.wheelMarks ?? []).enumerated() {
      let p = item.0
      let x = p.x * W
      let y = p.y * H
      let dx: CGFloat = (i == 0) == firstOnLeft ? -60 : 60
      let shade = i == 0 ? lime : 0x62dbff
      let ring = NSBezierPath(ovalIn: rect(x - 20, y - 20, 40, 40))
      ring.move(to: NSPoint(x: x + dx * 0.22, y: y - 12))
      ring.line(to: NSPoint(x: x + dx, y: y - 60))
      hex(black, 0.85).setStroke()
      ring.lineWidth = 4
      ring.stroke()
      hex(shade).setStroke()
      ring.lineWidth = 1.8
      ring.stroke()
      box(rect(x + dx - 17, y - 71, 34, 23), shade, 4)
      text(item.1, x + dx, y - 69, 14, black, .bold, true, 0.5)
    }
    for (pt, age, wheelPair) in renderer?.impactMarks ?? [] {
      let r = 7 + age * 22
      let path = NSBezierPath(ovalIn: rect(pt.x * W - r, pt.y * H - r, 2 * r, 2 * r))
      hex(black, 0.8 * (1 - age)).setStroke()
      path.lineWidth = 5
      path.stroke()
      hex(wheelPair ? 0xff50c8 : 0xff963b, 1 - age).setStroke()
      path.lineWidth = 2.6
      path.stroke()
    }
    box(rect(0, 0, W, 62), 0x0c1016, 0, 0.96)
    mark(22, 22)
    tag(name(g.info.country) + "   /   " + name(g.info.name).uppercased(), 207, 15, lime)
    let bank = abs(rc_road(g.sim, s.distance).bank) * 180 / Float.pi
    if bank > 15 && g.impact == nil {
      box(rect(W / 2 - 75, 77, 150, 30), black, 5, 0.89)
      text(String(format: "BANK   %02.0f°", bank), W / 2, 82, 15, lime, .bold, true, 0.5)
    }
    text(
      g.bench
        ? "Offset wheel strike    /    10 and 4 m/s"
        : name(g.info.surface) + "   ·   " + modeNames[g.mode], 207, 32, 12, sub)
    let top = e.limit > 0 ? timeText(max(0, e.limit - e.clock)) : timeText(e.clock)
    text(top, W * 0.48, 15, 24, white, .bold, true, 0.5)
    if !isExport {
      button(
        g.impact != nil || g.damageCorner != nil ? "Exit close-up" : "C   " + cameraNames[g.camera],
        rect(W - 410, 13, 138, 36)
      ) {
        g.impact = nil
        g.damageCorner = nil
        g.showcase = false
        g.speed = 1
        g.camera = (g.camera + 1) % cameraNames.count
        g.revision += 1
      }
      button(g.paused ? "Resume" : "Pause", rect(W - 264, 13, 106, 36)) { g.paused.toggle() }
      button("Garage  ↗", rect(W - 150, 13, 128, 36)) { g.enter(false) }
    } else {
      tag(
        (g.speed == 0.05
          ? "WHEEL IMPACT  1/20×   /   "
          : g.speed == 0.25 ? "WHEEL IMPACT  ¼×   /   " : "AUTOMATED TEST    /    ")
          + cameraNames[g.camera].uppercased(), W - 250, 24)
    }
    if let hit = g.impact {
      strikeColumn(hit, firstOnLeft, 19)
      strikeColumn(hit, !firstOnLeft, W - 220)
    } else {
      let h = CGFloat(e.count) * 31 + 49
      box(rect(19, 83, 234, h), 0x0c1119, 9, 0.92)
      tag(e.legs > 1 ? "LEG  \(e.leg) / 3" : e.count == 1 ? "PRACTICE" : "RUNNING ORDER", 32, 97)
      tag(e.target > 0 ? "LAP" : "LAPS", 205, 97)
      for i in f.field.indices {
        let state = f.field[i].s
        let k = rc_car(g.sim, Int32(i))
        let y = 123 + CGFloat(state.rank - 1) * 31
        let r = rect(26, y, 220, 29)
        if state.impact > 0 {
          box(r, 0x994524, 4)
        } else if i == focus || r.contains(pointer) {
          box(r, 0x37404b, 4)
        }
        text("\(state.rank)", 35, y + 6, 14, white, .bold, true)
        box(rect(57, y + 6, 4, 20), Int(k.paint), 1)
        text(name(k.name), 72, y + 6, 14, i == focus ? white : sub, .semibold)
        let lap =
          e.target == 0
          ? "\(state.lap)" : state.done != 0 ? "END" : "\(min(state.lap+1,e.target))/\(e.target)"
        let service = state.service > 0
        let damaged = f.field[i].wheels.contains { $0.damage.failed != 0 }
        text(
          service ? String(format: "PIT %.0f", ceil(state.service)) : damaged ? "DAMAGE" : lap, 234,
          y + 6, 13, damaged ? 0xffad53 : white, .medium, true, 1)
        if g.review {
          hits.append(
            Hit(rect: r) {
              g.impact = nil
              g.showcase = false
              g.damageCorner = nil
              g.focus = i
            })
        }
      }
      if let j = g.damageCorner {
        let d = car.wheels[j].damage
        let metal = rc_material(rc_car(g.sim, Int32(focus)), Int32(j))
        box(rect(W - 247, 83, 228, 210), 0x0c1119, 9, 0.94)
        tag(parts[j] + "    /    PART DAMAGE", W - 231, 99, lime)
        for k in componentNames.indices {
          let alloy = metal & (1 << k) != 0
          let failed = d.failed & (1 << k) != 0
          let wear = [d.arm, d.link, d.eye, d.pivot][k]
          let y = CGFloat(125 + k * 40)
          text(componentNames[k], W - 231, y, 14, white, .semibold)
          tag(alloy ? "ALUMINUM" : "NYLON", W - 231, y + 17, alloy ? 0x68c9ff : sub)
          let status = failed ? (alloy ? "BENT" : "SPLIT") : String(format: "%.0f%%", wear * 100)
          text(status, W - 33, y + 6, 14, failed ? 0xffac5d : white, .semibold, true, 1)
        }
      } else if g.camera != 2 {
        box(rect(W - 222, 83, 201, 159), 0x0c1119, 9, 0.88)
        map(rect(W - 204, 94, 166, 115), true)
        tag("BEST   " + (s.best > 0 ? timeText(s.best) : "—"), W - 198, 214)
      }
      let y = lower - 132
      box(rect(19, y, 234, 116), 0x0c1119, 9, 0.93)
      tag(name(rc_car(g.sim, Int32(focus)).name).uppercased(), 34, y + 13, lime)
      text(String(format: "%02.0f", s.speed * 3.6), 32, y + 29, 37, white, .bold, true)
      tag("KM/H", 87, y + 51)
      tag(String(format: "%5.0f RPM", abs(s.motorRPM)), 139, y + 38)
      tag(String(format: "%.2f V", s.volts), 139, y + 58)
      for (j, val) in [s.input.power, s.input.brake].enumerated() {
        let x = 34 + CGFloat(j) * 106
        box(rect(x, y + 89, 97, 6), stroke, 3)
        box(rect(x, y + 89, 97 * CGFloat(abs(val)), 6), j == 0 ? lime : 0xff5232, 3)
      }
      if g.camera != 2 {
        box(rect(W - 222, y, 201, 116), 0x0c1119, 9, 0.93)
        tag("WHEEL LOAD   /   N", W - 207, y + 13)
        for (j, w) in car.wheels.enumerated() {
          let x = W - 206 + CGFloat(j % 2) * 91
          let yy = y + 38 + CGFloat(j / 2) * 34
          text(["FL", "FR", "RL", "RR"][j], x, yy, 12, sub, .medium, true)
          text(String(format: "%.1f", w.normal), x + 74, yy, 12, white, .semibold, true, 1)
          box(rect(x, yy + 18, 74, 4), stroke, 2)
          box(
            rect(x, yy + 18, min(74, CGFloat(w.normal) * 7), 4), w.normal > 10 ? 0xff9d37 : lime, 2)
        }
      }
    }
    if g.impact == nil && !car.faults.isEmpty {
      let items = car.faults
      let row = lower - 56
      box(rect(W / 2 - 205, row, 410, 39), 0x231b18, 8, 0.96)
      let status = s.service > 0 ? String(format: "Repair   %.1f s", s.service) : "Damage"
      text(
        status + "   /   " + items.prefix(2).joined(separator: "   ·   ")
          + (items.count > 2 ? "  +\(items.count-2)" : ""), W / 2, row + 11, 14, 0xffb761, .bold,
        false, 0.5)
    }
    if e.phase == 0 {
      text("\(Int(ceil(e.countdown)))", W / 2, H * 0.35, 88, lime, .black, true, 0.5)
    } else if let hit = g.impact {
      let elapsed = e.clock - hit.time
      let a = name(rc_car(g.sim, firstOnLeft ? hit.first : hit.second).name)
      let b = name(rc_car(g.sim, firstOnLeft ? hit.second : hit.first).name)
      let left = parts[Int(firstOnLeft ? hit.partA : hit.partB)]
      let right = parts[Int(firstOnLeft ? hit.partB : hit.partA)]
      box(rect(W / 2 - 231, 80, 462, 74), black, 9, 0.94)
      text(a + "  " + left, W / 2 - 14, 90, 16, firstOnLeft ? lime : 0x62dbff, .bold, true, 1)
      text("×", W / 2, 90, 16, white, .bold, true, 0.5)
      text(right + "  " + b, W / 2 + 14, 90, 16, firstOnLeft ? 0x62dbff : lime, .bold, true)
      text(
        String(format: "%+.1f ms    %.2f m/s    %.2f N·s", elapsed * 1000, hit.speed, hit.impulse),
        W / 2,
        119, 14, elapsed >= 0 ? 0xff7dda : white, .semibold, true, 0.5)
    } else if let hit = g.recentHits().filter({ $0.first == focus || $0.second == focus }).max(by: {
      $0.impulse < $1.impulse
    }) {
      let a = name(rc_car(g.sim, hit.first).name)
      let b = name(rc_car(g.sim, hit.second).name)
      box(rect(W / 2 - 197, 112, 394, 56), black, 8, 0.89)
      text(
        a + "   " + hit.label + "   " + b, W / 2, 118, 15, hit.wheelPair ? 0xff7dda : 0xffb156,
        .bold, true, 0.5)
      text(
        String(format: "%.2f m/s closing     %.2f N·s impulse", hit.speed, hit.impulse), W / 2, 141,
        12, white, .medium, true, 0.5)
    } else if s.airTime > 0.045 {
      text("AIR  " + String(format: "%.2f s", s.airTime), W / 2, 86, 16, lime, .bold, true, 0.5)
    }
    if g.bench, let hit = g.impact {
      strikeGraphs(hit)
      return
    }
    box(rect(0, lower, W, H - lower), 0x0c1016, 0, 0.98)
    if g.review {
      bar = rect(28, lower + 21, W - 56, 6)
      box(bar, 0x465263, 3)
      box(rect(bar.minX, bar.minY, bar.width * g.playhead / g.duration, 6), lime, 3)
      for (t, kind) in g.markers {
        let x = bar.minX + bar.width * CGFloat(t) / g.duration
        box(
          rect(x - 1, bar.midY - 6, 3, 12),
          kind == "Tires"
            ? 0xff3fbd : kind == "Contact" ? 0xff603f : kind == "Barrier" ? 0xffc756 : 0x43cffd, 1)
      }
      box(rect(bar.minX + bar.width * g.playhead / g.duration - 6, bar.minY - 3, 12, 12), white, 6)
      text(
        timeText(Float(g.playhead)) + " / " + timeText(Float(g.duration)), 28, lower + 53, 12,
        white, .medium, true)
      if !isExport {
        button("↶  5 s", rect(177, lower + 42, 57, 34)) { g.seek(g.playhead - 5) }
        button(String(format: "%g×", g.speed), rect(241, lower + 42, 58, 34)) {
          g.speed = g.speed == 2 ? 0.25 : g.speed * 2
        }
        button("Next incident", rect(306, lower + 42, 108, 34)) {
          g.jumpToIncident()
        }
        button("Wheel hit", rect(421, lower + 42, 86, 34)) { g.wheelReplay() }
        if !g.breakEvents.isEmpty {
          button("F  Debris", rect(617, lower + 42, 87, 34)) { g.debrisReplay() }
        }
        if !g.failures.isEmpty {
          button("D  Damage", rect(514, lower + 42, 96, 34), g.damageCorner != nil) {
            g.damageReplay()
          }
        }
      }
      tag("●  HITS  \(e.collisions)", W - 482, lower + 53, 0xff775d)
      tag("●  WHEEL  \(e.wheelHits)", W - 373, lower + 53, 0xff7dda)
      tag("●  RAIL  \(e.barriers)", W - 258, lower + 53, 0xffc756)
      tag("●  RECOVERIES  \(f.field.reduce(0){$0+$1.s.recoveries})", W - 159, lower + 53, 0x43cffd)
    } else {
      tag(
        "W ↑  POWER     S ↓  BRAKE / REVERSE     A D  STEER     SPACE  BRAKE     R  MARSHAL     C  CAMERA",
        23, lower + 26)
      tag("BEST 3   " + (s.triple > 0 ? timeText(s.triple) : "—"), W - 477, lower + 26)
      button(
        g.assist ? "Assist on   T" : "Assist off   T", rect(W - 280, lower + 15, 132, 36), g.assist
      ) { g.assist.toggle() }
      button("Restart", rect(W - 139, lower + 15, 116, 36)) { g.prepare() }
    }
    if e.phase == 2 {
      let r = rect(W / 2 - 208, H / 2 - 231, 416, 460)
      box(r, 0x10141a, 14, 0.97)
      text(
        e.legs > 1 ? "Leg \(e.leg) results" : "Session results", r.minX + 24, r.minY + 17, 23,
        white, .bold)
      tag("DRIVER", r.minX + 25, r.minY + 60)
      tag("BEST", r.minX + 202, r.minY + 60)
      tag(e.legs > 1 ? "POINTS" : e.limit > 0 ? "LAPS" : "FINISH", r.minX + 305, r.minY + 60)
      for (j, a) in f.field.enumerated() {
        let y = r.minY + 85 + CGFloat(a.s.rank - 1) * 31
        text(
          "\(a.s.rank)   " + name(rc_car(g.sim, Int32(j)).name), r.minX + 25, y, 14,
          j == focus ? lime : white, .semibold)
        tag(timeText(a.s.best), r.minX + 202, y + 2)
        tag(
          e.legs > 1
            ? "\(rc_score(g.sim,Int32(j)))" : e.limit > 0 ? "\(a.s.lap)" : timeText(a.s.finish),
          r.minX + 305, y + 2)
      }
      if !isExport {
        button(
          g.canAdvance ? "Next leg" : g.review ? "Replay" : "Restart",
          rect(r.minX + 24, r.maxY - 59, 176, 38), true
        ) {
          if g.canAdvance {
            rc_next(g.sim)
            g.revision += 1
            g.frame = Frame(g.sim)
          } else if g.review {
            g.seek(0)
            g.paused = false
          } else {
            g.prepare()
          }
        }
        button("Garage", rect(r.minX + 215, r.maxY - 59, 176, 38)) { g.enter(false) }
      }
    }
  }
}
