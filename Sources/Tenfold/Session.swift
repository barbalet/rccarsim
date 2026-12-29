import Foundation
import RCPhysics
import simd

let parts = [
  "FL", "FR", "RL", "RR", "Tail", "Deck", "Rear glass", "Roof", "Screen", "Hood", "Front", "Floor",
  "Bumper", "Bumper", "Wing", "Front arms", "Rear arms",
]
extension RCIncident {
  var wheelPair: Bool { kind == 0 && partA < 4 && partB < 4 }
  var label: String {
    if kind == 1 { return "Barrier" }
    if kind == 2 { return "Recovery" }
    return parts[Int(partA)] + " × " + parts[Int(partB)]
  }
}
let componentNames = ["Lower arm", "Toe link", "Shock eye", "Arm pivot"]
extension RCState {
  var onTrack: Bool { done == 0 && service <= 0 }
}
struct CarFrame {
  var s: RCState
  var wheels: [RCWheel]
  var faults: [String] {
    let lost = (0..<4).compactMap { hasWheel($0) ? nil : parts[$0] + " wheel" }
    return lost + (s.torn == 0 ? [] : ["Body shell"])
      + wheels.enumerated().flatMap { j, w in
        componentNames.indices.compactMap { k in
          w.damage.failed & (1 << k) == 0 ? nil : parts[j] + " " + componentNames[k]
        }
      }
  }
}
struct Frame {
  var loose: [RCLoose]
  var event: RCEvent
  var field: [CarFrame]
  init(_ sim: OpaquePointer) {
    loose = (0..<rc_loose_count(sim)).map { rc_loose(sim, $0) }
    event = rc_event(sim)
    field = (0..<rc_event(sim).count).map { i in
      CarFrame(s: rc_state(sim, i), wheels: (0..<4).map { rc_wheel(sim, i, $0) })
    }
  }
}
final class Session {
  let sim = rc_create()!
  var cars = (0..<RC_CARS).map { rc_factory($0) }
  var car = 0, region = 0, mode = 3, camera = 0, focus = 0, revision = 0, page = 0
  var setup = false, bodyOff = false, garage = true, paused = false, assist = true
  var angle: Float = 1.00, elevation: Float = 0.24, zoom: Float = 1
  var impact: RCIncident?
  var damageCorner: Int?
  private var selectedFailure = -1
  var breakEvents = [BreakEvent]()
  private var breakIndex = -1
  var failures = [(tick: Int, driver: Int, corner: Int)]()
  var showcase = false, bench = false
  var tape = [Frame](), markers = [(Float, String)]()
  var playhead: Double = 0, speed = 1.0, residual = 0.0
  var throttle: Float = 0, steer: Float = 0
  var frame: Frame!
  var hud: Bool = true
  var liveHundred = false
  var info: RCCourse { rc_course(sim) }
  var courseMap = [V]()
  var selected: RCCar { rc_owned(sim, Int32(car), cars[car]) }
  let persistent: Bool
  var pitCorner = 0, buySpare = false, shopNotice = ""
  private var savedRevision: Int32 = 0
  private let saveKey = "Tenfold.parts.v1"
  var needed: Int32 { rc_needed(sim, Int32(car)) }
  var inShop: Bool {
    !garage && !review && !liveHundred
      && (frame.field[0].s.service > 0
        || (frame.field[0].s.done != 0 && frame.event.leg < frame.event.legs))
      && needed != 0
  }
  func damaged(_ j: Int) -> Bool { needed & ((15 << (4 * j)) | (1 << (16 + j))) != 0 }
  func selectRepair() {
    pitCorner = (0..<4).first(where: damaged) ?? pitCorner
    buySpare = false
    shopNotice = ""
  }
  func save() {
    guard persistent && savedRevision != rc_revision(sim) else { return }
    var record = [Int32](repeating: 0, count: Int(RC_SAVE_WORDS))
    rc_save(sim, &record)
    UserDefaults.standard.set(record.withUnsafeBytes { Data($0) }, forKey: saveKey)
    savedRevision = rc_revision(sim)
  }
  func trade(_ part: Int, _ alloy: Bool) {
    let before = rc_credits(sim)
    guard
      rc_trade(
        sim, Int32(car), Int32(pitCorner), Int32(part), alloy ? 1 : 0, garage && buySpare ? 1 : 0)
        > 0
    else {
      shopNotice = "Insufficient credits"
      return
    }
    save()
    if garage { prepare() }
    if needed != 0 && !damaged(pitCorner) && !buySpare { selectRepair() }
    let cost = before - rc_credits(sim)
    shopNotice =
      cost == 0
      ? "Fitted from stock" : (buySpare ? "Stocked" : "Fitted") + "  −" + String(cost) + " cr"
  }
  var duration: Double { Double(max(0, tape.count - 1)) / 600 }
  var review: Bool { !garage && !liveHundred && mode == 3 }
  var canAdvance: Bool { frame.event.phase == 2 && frame.event.leg < frame.event.legs }
  init(persistent: Bool = false) {
    self.persistent = persistent
    if persistent, let data = UserDefaults.standard.data(forKey: saveKey),
      data.count == Int(RC_SAVE_WORDS) * 4
    {
      var record = [Int32](repeating: 0, count: Int(RC_SAVE_WORDS))
      _ = record.withUnsafeMutableBytes { data.copyBytes(to: $0) }
      _ = rc_load(sim, &record)
      savedRevision = rc_revision(sim)
    }
    prepare()
  }
  deinit { rc_free(sim) }
  func prepare() {
    shopNotice = ""
    if !garage && rc_start_owned(sim, Int32(car), selected, Int32(region), Int32(mode)) == 0 {
      garage = true
      setup = true
      bodyOff = true
      page = 3
      selectRepair()
    }
    if garage { rc_start(sim, selected, Int32(region), 0) }
    courseMap = stride(from: 0, to: Int(info.count), by: 6).map {
      v(rc_sample(sim, Int32($0)).center)
    }
    revision += 1
    frame = Frame(sim)
    if garage && needed != 0 {
      for j in 0..<4 { frame.field[0].wheels[j].damage.failed = (needed >> (4 * j)) & 15 }
      frame.field[0].s.lost = (needed >> 16) & 15
      frame.field[0].s.torn = rc_torn(sim, Int32(car))
    }
    focus = 0
    playhead = 0
    impact = nil
    showcase = false
    paused = false
    residual = 0
    speed = 1
    throttle = 0
    steer = 0
    tape.removeAll()
    damageCorner = nil
    breakEvents.removeAll()
    breakIndex = -1
    failures.removeAll()
    selectedFailure = -1
    markers.removeAll()
    if review {
      tape.append(frame)
      for _ in 1...108000 {
        rc_tick(sim, RCInput())
        let next = Frame(sim)
        for (id, car) in next.field.enumerated() {
          for (j, w) in car.wheels.enumerated() where w.damage.failed != 0 {
            if w.damage.failed != tape.last!.field[id].wheels[j].damage.failed {
              failures.append((tape.count, id, j))
            }
          }
        }
        breakEvents += BreakEvent.scan(sim, region, tape.count, next.loose)
        tape.append(next)
        if next.event.phase == 2 { break }
      }
      breakEvents.sort { $0.impulse > $1.impulse }
      var seen = Set<Int>()
      breakEvents = breakEvents.filter { e in
        let key = e.recipient.map { Int(e.part.id) * 16 + Int($0) } ?? (-e.tick)
        return seen.insert(key).inserted
      }
      for i in 0..<rc_incident_count(sim) {
        let incident = rc_incident(sim, i)
        markers.append(
          (
            incident.time + 3,
            incident.wheelPair ? "Tires" : ["Contact", "Barrier", "Recovery"][Int(incident.kind)]
          ))
      }
    }
  }
  func enter(_ race: Bool) {
    liveHundred = false
    garage = !race
    setup = false
    bodyOff = false
    hud = true
    camera = 0
    prepare()
  }
  func startHundred(follow driver: Int = 36) {
    liveHundred = true
    garage = false
    setup = false
    bodyOff = false
    paused = false
    hud = true
    impact = nil
    damageCorner = nil
    showcase = false
    region = 0
    mode = 3
    camera = 5
    focus = driver
    speed = 1
    residual = 0
    tape.removeAll()
    rc_start_hundred(sim)
    frame = Frame(sim)
    revision += 1
  }

  func changeDriver(_ direction: Int) {
    for _ in frame.field.indices {
      focus = (focus + frame.field.count + direction) % frame.field.count
      if frame.field[focus].s.onTrack { return }
    }
  }

  func followLeader() {
    let field = frame!.field
    focus =
      field.indices.filter { field[$0].s.onTrack }.min {
        field[$0].s.rank < field[$1].s.rank
      } ?? focus
  }

  func advanceHundred(_ dt: Double, single: Bool = false) {
    if frame.event.phase == 2 { return }
    // Bound work on the main thread in a pile-up. Slow the race clock
    // when necessary, while still resolving each individual 600 Hz tick.
    let deadline = ProcessInfo.processInfo.systemUptime + 0.011
    residual = single ? 1 : min(12, residual + dt * Double(RC_HZ) * speed)
    guard residual >= 1 else { return }
    repeat {
      rc_tick(sim, RCInput())
      residual -= 1
    } while residual >= 1 && ProcessInfo.processInfo.systemUptime < deadline
    frame = Frame(sim)
    if !frame.field[focus].s.onTrack { followLeader() }
    if frame.event.phase == 2 { paused = true }
  }

  func recentHits() -> [RCIncident] {
    let time = frame.event.clock
    return (0..<rc_incident_count(sim)).compactMap { i in
      let hit = rc_incident(sim, i)
      return hit.kind == 0 && time >= hit.time && time - hit.time < 0.38 ? hit : nil
    }
  }
  func debrisReplay() {
    guard !breakEvents.isEmpty else { return }
    breakIndex = (breakIndex + 1) % breakEvents.count
    let e = breakEvents[breakIndex]
    damageCorner = nil
    impact = nil
    showcase = false
    camera = 3
    revision += 1
    focus = e.driver
    speed = 0.05
    paused = false
    seek(Double(e.tick - 36) / 600)
  }
  func damageReplay() {
    guard !failures.isEmpty else { return }
    if damageCorner != nil && failures.indices.contains(selectedFailure) {
      selectedFailure = (selectedFailure + 1) % failures.count
    } else {
      selectedFailure = failures.firstIndex(where: { Double($0.tick) > playhead * 600 }) ?? 0
    }
    let next = failures[selectedFailure]
    impact = nil
    showcase = false
    focus = next.driver
    damageCorner = next.corner
    speed = 0.05
    paused = false
    seek(Double(next.tick - 24) / 600)
  }
  func selectImpact(_ hit: RCIncident) {
    damageCorner = nil
    impact = hit
    focus = Int(hit.first)
    camera = 4
    revision += 1
    speed = 0.25
    paused = false
    seek(Double(hit.time) + 2.6)
  }
  func startShowcase() {
    region = 1
    enter(true)
    showcase = true
    if let hit = (0..<rc_incident_count(sim)).map({ rc_incident(sim, $0) }).filter({ $0.wheelPair })
      .max(by: { $0.impulse < $1.impulse })
    {
      selectImpact(hit)
    }
  }
  func wheelReplay() {
    let list = (0..<rc_incident_count(sim)).map { rc_incident(sim, $0) }.filter {
      $0.wheelPair && $0.impulse > 0.04
    }
    if let hit = list.first(where: { Double($0.time + 3) > playhead + 0.41 }) ?? list.first {
      selectImpact(hit)
    }
  }
  func jumpToIncident() {
    damageCorner = nil
    showcase = false
    impact = nil
    if let index = markers.firstIndex(where: { Double($0.0) > playhead + 0.55 })
      ?? markers.indices.first
    {
      focus = Int(rc_incident(sim, Int32(index)).first)
      seek(Double(markers[index].0) - 0.5)
    }
  }
  func seek(_ time: Double) {
    guard !tape.isEmpty else { return }
    playhead = min(duration, max(0, time))
    frame = tape[Int((playhead * 600).rounded())]
    if !frame.field[focus].s.onTrack && frame.event.phase != 2 {
      damageCorner = nil
      focus =
        frame.field.indices.filter { frame.field[$0].s.onTrack }.min(by: {
          frame.field[$0].s.rank < frame.field[$1].s.rank
        }) ?? 0
    }
  }
  func update(_ dt: Double, _ input: RCInput) {
    if garage || paused { return }
    if liveHundred {
      advanceHundred(dt)
    } else if review {
      var step = dt * speed
      if let hit = impact, abs(Double(hit.time) + 3 - playhead) < 0.044 {
        step = min(step, 1.0 / 600)
      }
      seek(playhead + step)
      if let hit = impact, abs(frame.event.clock - hit.time) > 0.84 {
        if showcase {
          let list = (0..<rc_incident_count(sim)).map { rc_incident(sim, $0) }.filter {
            $0.wheelPair && $0.impulse > 0.28
          }
          if let next = list.first(where: { $0.time > hit.time + 0.42 }) ?? list.first {
            selectImpact(next)
          }
        } else {
          impact = nil
        }
      }
    } else if frame.event.phase != 2 {
      residual += min(0.12, dt) * 600
      while residual >= 1 {
        let v = frame.field[0].s.speed
        let rate: Float = 6.5 / 600
        steer += max(-rate, min(rate, input.steer - steer))
        let target =
          input.power < 0 && dot(self.frame.field[0].s) < 0.3 ? input.power : max(0, input.power)
        throttle += max(-0.025, min(0.018, target - throttle))
        var ctl = RCInput(steer: steer / (1 + 0.016 * v * v), power: throttle, brake: input.brake)
        if input.power < 0 && dot(frame.field[0].s) > 0.3 {
          ctl.brake = 1
          ctl.power = 0
        }
        if assist {
          let pilot = rc_pilot(sim, 0)
          if abs(input.steer) < 0.08 { ctl.steer = pilot.steer }
          if input.power > 0 {
            ctl.power = min(ctl.power, pilot.power)
            ctl.brake = max(ctl.brake, pilot.brake)
          }
        }
        rc_tick(sim, ctl)
        residual -= 1
      }
      let wasWaiting = inShop
      let old = frame.field[0].s.repairs
      frame = Frame(sim)
      if inShop && !wasWaiting { selectRepair() }
      if old != frame.field[0].s.repairs { revision += 1 }
      save()
      if frame.field[focus].s.done != 0 && frame.event.phase != 2 {
        damageCorner = nil
        focus =
          frame.field.indices.filter { frame.field[$0].s.onTrack }
          .min(by: { frame.field[$0].s.rank < frame.field[$1].s.rank }) ?? 0
      }
    }
  }
  private func dot(_ s: RCState) -> Float { simd_dot(v(s.velocity), v(s.basis.f)) }
}
