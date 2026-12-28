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
struct CarFrame {
  var s: RCState
  var wheels: [RCWheel]
}
struct Frame {
  var event: RCEvent
  var field: [CarFrame]
  init(_ sim: OpaquePointer) {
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
  var showcase = false, bench = false
  var tape = [Frame](), markers = [(Float, String)]()
  var playhead: Double = 0, speed = 1.0, residual = 0.0
  var throttle: Float = 0, steer: Float = 0
  var frame: Frame!
  var hud: Bool = true
  var info: RCCourse { rc_course(sim) }
  var courseMap = [V]()
  var selected: RCCar { cars[car] }
  var duration: Double { Double(max(0, tape.count - 1)) / 600 }
  var review: Bool { !garage && mode == 3 }
  var canAdvance: Bool { frame.event.phase == 2 && frame.event.leg < frame.event.legs }
  init() { prepare() }
  deinit { rc_free(sim) }
  func prepare() {
    rc_start(sim, selected, Int32(region), garage ? 0 : Int32(mode))
    courseMap = stride(from: 0, to: Int(info.count), by: 6).map {
      v(rc_sample(sim, Int32($0)).center)
    }
    revision += 1
    frame = Frame(sim)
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
    markers.removeAll()
    if review {
      tape.append(frame)
      for _ in 1...108000 {
        rc_tick(sim, RCInput())
        let next = Frame(sim)
        tape.append(next)
        if next.event.phase == 2 { break }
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
    garage = !race
    setup = false
    bodyOff = false
    hud = true
    camera = 0
    prepare()
  }
  func recentHits() -> [RCIncident] {
    let time = frame.event.clock
    return (0..<rc_incident_count(sim)).compactMap { i in
      let hit = rc_incident(sim, i)
      return hit.kind == 0 && time >= hit.time && time - hit.time < 0.38 ? hit : nil
    }
  }
  func selectImpact(_ hit: RCIncident) {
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
    if frame.field[focus].s.done != 0 && frame.event.phase != 2 {
      focus =
        frame.field.indices.filter { frame.field[$0].s.done == 0 }.min(by: {
          frame.field[$0].s.rank < frame.field[$1].s.rank
        }) ?? 0
    }
  }
  func update(_ dt: Double, _ input: RCInput) {
    if garage || paused { return }
    if review {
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
      frame = Frame(sim)
      if frame.field[focus].s.done != 0 && frame.event.phase != 2 {
        focus = frame.field.indices.filter { frame.field[$0].s.done == 0 }
          .min(by: { frame.field[$0].s.rank < frame.field[$1].s.rank }) ?? 0
      }
    }
  }
  private func dot(_ s: RCState) -> Float { simd_dot(v(s.velocity), v(s.basis.f)) }
}
