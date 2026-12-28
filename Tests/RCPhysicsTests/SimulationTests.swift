import RCPhysics
import XCTest

final class SimulationTests: XCTestCase {
  let sim = rc_create()!
  deinit { rc_free(sim) }

  func runSteps(_ ticks: Int, _ power: Float = 0, _ steer: Float = 0, _ brake: Float = 0) {
    for _ in 0..<ticks { rc_tick(sim, RCInput(steer: steer, power: power, brake: brake)) }
  }

  func testFullGrids() {
    for course in 0..<3 {
      rc_start(sim, rc_factory(0), Int32(course), 3)
      runSteps(1799)
      XCTAssertEqual(rc_event(sim).phase, 0)
      XCTAssertEqual(rc_state(sim, 0).speed, 0)
      var previous = [Int32](repeating: 0, count: 10)
      var maximumAir: Float = 0
      var wallContacts = 0
      var contactCars = Set<Int>()
      for _ in 0..<1800 {
        runSteps(60)
        let e = rc_event(sim)
        var ranks = Set<Int32>()
        for j in 0..<10 {
          let s = rc_state(sim, Int32(j))
          ranks.insert(s.rank)
          XCTAssertTrue(s.speed.isFinite && s.speed < 30)
          XCTAssertTrue(s.gap.isFinite && abs(s.gap) < 1.8)
          XCTAssertTrue(s.lap == previous[j] || s.lap == previous[j] + 1)
          previous[j] = s.lap
          maximumAir = max(maximumAir, s.maxAir)
          if s.impact > 0 { contactCars.insert(j) }
          if rc_road(sim, s.distance).bank > 1.47 && s.contacts == 4 { wallContacts += 1 }
        }
        XCTAssertEqual(ranks.count, 10)
        if e.phase == 2 { break }
      }
      let e = rc_event(sim)
      XCTAssertEqual(e.phase, 2)
      XCTAssertGreaterThan(e.collisions, 0)
      XCTAssertGreaterThanOrEqual(contactCars.count, 2)
      XCTAssertGreaterThan(maximumAir, 0.04)
      if course == 1 { XCTAssertGreaterThan(wallContacts, 10) }
      let field = (0..<10).map { rc_state(sim, $0) }.sorted { $0.rank < $1.rank }
      XCTAssertEqual(field.map(\.finish), field.map(\.finish).sorted())
      for s in field {
        XCTAssertEqual(s.lap, 3)
        XCTAssertGreaterThan(s.best, rc_course(sim).length / 24)
        XCTAssertEqual(s.triple, s.finish, accuracy: 0.001)
        XCTAssertLessThan(s.recoveries, 6)
      }
      XCTAssertEqual(rc_state(sim, e.winner).rank, 1)
      runSteps(60)
      XCTAssertEqual(e.clock, rc_event(sim).clock)
      print(
        "Track \(course) — 10 finishers, \(e.collisions) car contacts, \(e.barriers) rail contacts, \(wallContacts) wall samples"
      )
    }
  }

  func testRestAndAxleLoads() {
    for id in 0..<RC_CARS {
      let c = rc_factory(id)
      rc_start(sim, c, 1, 0)
      runSteps(600)
      let w = (0..<4).map { rc_wheel(sim, 0, $0).normal }
      let weight = c.mass * 9.80665
      XCTAssertEqual(w.reduce(0, +), weight, accuracy: 0.04)
      XCTAssertEqual(w[0] + w[1], weight * c.front, accuracy: 0.04)
      XCTAssertLessThan(rc_state(sim, 0).speed, 0.01)
    }
  }

  func testWeightTransferAndStopping() {
    for id: Int32 in [0, 8, 9] {
      let c = rc_factory(id)
      rc_start(sim, c, 1, 0)
      runSteps(120, 0.7)
      let front = rc_wheel(sim, 0, 0).normal + rc_wheel(sim, 0, 1).normal
      XCTAssertLessThan(front, c.mass * 9.80665 * c.front)
      runSteps(240, 0.7)
      let speed = rc_state(sim, 0).speed
      XCTAssertGreaterThan(speed, 2)
      runSteps(120, 0, 0, 1)
      XCTAssertLessThan(rc_state(sim, 0).speed, speed - 0.5)
      XCTAssertLessThan(rc_state(sim, 0).charge, 1)
    }
  }

  func testGravityAndAirControl() {
    rc_start(sim, rc_factory(0), 1, 0)
    rc_place(sim, 0, 4, 0, 1, 0)
    runSteps(120, 0, 1)
    let s = rc_state(sim, 0)
    XCTAssertEqual(s.contacts, 0)
    XCTAssertEqual(s.velocity.y, -1.96, accuracy: 0.01)
    XCTAssertEqual(s.velocity.z, 0, accuracy: 0.0001)
    runSteps(35, 1)
    XCTAssertGreaterThan(rc_state(sim, 0).omega.z, 0.2)
    runSteps(80, 0, 0, 1)
    XCTAssertLessThan(abs(rc_state(sim, 0).omega.z), 0.1)
  }

  func testBarrierBounceAndReverseLapGuard() {
    rc_start(sim, rc_factory(0), 1, 0)
    rc_place(sim, 0, 4, 0.85, 0, 5)
    runSteps(240, 0.5, 0.25)
    XCTAssertGreaterThan(rc_event(sim).barriers, 0)
    rc_start(sim, rc_factory(0), 1, 0)
    runSteps(810, -0.6)
    XCTAssertEqual(rc_state(sim, 0).lap, 0)
    rc_recover(sim, 0)
    XCTAssertEqual(rc_state(sim, 0).lap, 0)
  }

  func testRegionalTiming() {
    for region in 0..<3 {
      rc_start(sim, rc_factory(0), Int32(region), 2)
      for leg in 1...(region == 1 ? 3 : 1) {
        for _ in 0..<(400 * 600) {
          rc_tick(sim, rc_pilot(sim, 0))
          if rc_event(sim).phase == 2 { break }
        }
        let e = rc_event(sim)
        XCTAssertEqual(e.phase, 2)
        XCTAssertEqual(Int(e.leg), leg)
        if region == 1 {
          XCTAssertEqual(rc_state(sim, 0).lap, 3)
          XCTAssertGreaterThanOrEqual(rc_score(sim, 0), Int32(leg))
          rc_next(sim)
        } else {
          XCTAssertGreaterThanOrEqual(e.clock, region == 0 ? 360 : 300)
          XCTAssertGreaterThan(rc_state(sim, 0).triple, 0)
        }
      }
    }
  }

  func testWheelOverrun() {
    rc_start(sim, rc_factory(0), 1, 1)
    runSteps(1800)
    for i in 2..<10 { rc_place(sim, Int32(i), Float(36 + i * 3), 0, 0, 0) }
    rc_place(sim, 0, 5, 0, 0, 10)
    rc_place(sim, 1, 5.38, 0.205, 0, 4)
    runSteps(3)
    XCTAssertEqual(rc_event(sim).wheelHits, 0)
    let baseLoad = rc_wheel(sim, 1, 2).normal
    let initialSpin = rc_wheel(sim, 0, 1).rpm
    runSteps(1)
    XCTAssertGreaterThan(rc_event(sim).wheelHits, 0)
    let hit = rc_incident(sim, 0)
    XCTAssertEqual(hit.partA, 1)
    XCTAssertEqual(hit.partB, 2)
    XCTAssertEqual(hit.speed, 6, accuracy: 0.2)
    XCTAssertGreaterThan(hit.impulse, 2)
    // The second wheel has road support. Its load must rise during the
    // strike, while the first wheel rises and subsequently loads the shock.
    XCTAssertGreaterThan(rc_wheel(sim, 1, 2).normal, 3 * baseLoad)
    XCTAssertLessThan(rc_wheel(sim, 0, 1).rpm, initialSpin)
    let contactRoll = rc_state(sim, 0).omega.x
    let firstTravel = rc_wheel(sim, 0, 1).travel
    runSteps(3)
    XCTAssertGreaterThan(rc_wheel(sim, 0, 1).travel, firstTravel + 0.005)
    XCTAssertLessThan(rc_wheel(sim, 0, 1).travel, rc_car(sim, 0).ride)
    XCTAssertEqual(rc_wheel(sim, 0, 1).normal, 0)
    let a = rc_state(sim, 0)
    let b = rc_state(sim, 1)
    XCTAssertGreaterThan(abs(a.omega.x), abs(contactRoll))
    XCTAssertGreaterThan(a.velocity.y, 0.2)
    XCTAssertGreaterThanOrEqual(rc_wheel(sim, 1, 2).hub.y, rc_car(sim, 1).radius - 0.0001)
    XCTAssertLessThan(abs(b.velocity.y), 0.03)
    XCTAssertLessThan(a.velocity.x, 9)
    XCTAssertGreaterThan(b.velocity.x, 5)
    XCTAssertGreaterThan(abs(a.omega.x), 3)
    XCTAssertGreaterThan(abs(a.omega.y), 6)
    XCTAssertLessThan(a.contacts, 4)
    runSteps(68)
    XCTAssertGreaterThan(rc_state(sim, 0).position.y, 0.07)
    XCTAssertGreaterThanOrEqual(rc_event(sim).collisions, 1)
  }

  func testAirborneWheelStrike() {
    // Same strike as testWheelOverrun, with no external road reaction.
    rc_start(sim, rc_factory(0), 1, 1)
    runSteps(1800)
    for i in 2..<10 { rc_place(sim, Int32(i), Float(36 + i * 3), 0, 0, 0) }
    rc_place(sim, 0, 5, 0, 0.25, 10)
    rc_place(sim, 1, 5.38, 0.205, 0.25, 4)
    runSteps(3)
    XCTAssertEqual(rc_step_impulse_count(sim), 0)
    let mA = rc_car(sim, 0).mass
    let mB = rc_car(sim, 1).mass
    let priorA = rc_state(sim, 0).velocity
    let priorB = rc_state(sim, 1).velocity
    runSteps(1)
    let a = rc_state(sim, 0)
    let b = rc_state(sim, 1)
    XCTAssertEqual(a.contacts + b.contacts, 0)
    XCTAssertEqual(rc_event(sim).wheelHits, 1)
    XCTAssertGreaterThan(a.velocity.y, 0.1)
    XCTAssertLessThan(b.velocity.y, -0.1)
    XCTAssertEqual(rc_step_impulse_count(sim), 1)
    let j = rc_step_impulse(sim, 0).impulseOnSecond
    // Include the momentum of every part that left its donor in this tick.
    func total(_ id: Int32, _ axis: KeyPath<RCVec, Float>, _ before: Float) -> Float {
      var p = rc_car(sim, id).mass * rc_state(sim, id).velocity[keyPath: axis]
      var mass = rc_car(sim, id).mass
      for k in 0..<rc_loose_count(sim) {
        let part = rc_loose(sim, k)
        if part.owner == id {
          p += part.mass * part.velocity[keyPath: axis]
          mass += part.mass
        }
      }
      XCTAssertEqual(mass, before, accuracy: 0.000001)
      return p
    }
    // The tolerance covers a tick of drag and wing downforce.
    let gravity: Float = 9.80665 / 600
    XCTAssertEqual(total(0, \.y, mA) - mA * (priorA.y - gravity), -j.y, accuracy: 0.002)
    XCTAssertEqual(total(1, \.y, mB) - mB * (priorB.y - gravity), j.y, accuracy: 0.002)
    XCTAssertEqual(total(0, \.x, mA) - mA * priorA.x, -j.x, accuracy: 0.003)
    XCTAssertEqual(total(1, \.x, mB) - mB * priorB.x, j.x, accuracy: 0.003)
    XCTAssertEqual(rc_overlap(sim, 0, 1), 0)
    runSteps(1)
    XCTAssertEqual(rc_step_impulse_count(sim), 0)
  }

  func testClearPassAndVerticalSeparation() {
    for lift: Float in [0, 0.3] {
      rc_start(sim, rc_factory(0), 1, 1)
      runSteps(1800)
      for i in 2..<10 { rc_place(sim, Int32(i), Float(36 + i * 3), 0, 0, 0) }
      rc_place(sim, 0, 5, 0, lift, 10)
      rc_place(sim, 1, 5.38, lift == 0 ? 0.3 : 0.205, 0, 4)
      runSteps(34)
      XCTAssertEqual(rc_event(sim).collisions, 0)
    }
  }

  func testSlowCarSlidesOffWall() {
    rc_start(sim, rc_factory(0), 1, 0)
    rc_place(sim, 0, 23, 0, 0, 0)
    runSteps(150)
    XCTAssertGreaterThan(rc_state(sim, 0).offset, 0.12)
    XCTAssertLessThan(rc_state(sim, 0).velocity.y, -1)
  }

  func testThreeCarSqueeze() {
    // Repeat the original wedged start and a deeper, over-40 mm overlap.
    checkSqueeze(third: 5.74, minDepth: 0.03)
    checkSqueeze(third: 5.63, minDepth: 0.04)
  }

  private func checkSqueeze(third: Float, minDepth: Float) {
    rc_start(sim, rc_factory(7), 1, 1)
    runSteps(1800)
    for i in 3..<10 { rc_place(sim, Int32(i), Float(36 + i * 2), 0, 0, 0) }
    rc_place(sim, 0, 5, 0, 0, 0)
    rc_place(sim, 1, 5.4, 0, 0, 0)
    rc_place(sim, 2, third, 0, 0, 0)
    XCTAssertGreaterThan(rc_overlap(sim, 0, 1), 0.02)
    XCTAssertGreaterThan(rc_overlap(sim, 1, 2), minDepth)
    for _ in 0..<120 {
      runSteps(1)
      XCTAssertEqual(rc_overlap(sim, 0, 1), 0)
      XCTAssertEqual(rc_overlap(sim, 1, 2), 0)
      XCTAssertEqual(rc_overlap(sim, 0, 2), 0)
    }
  }
}
