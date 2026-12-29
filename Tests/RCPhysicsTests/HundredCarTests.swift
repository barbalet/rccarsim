import RCPhysics
import XCTest

final class HundredCarTests: XCTestCase {
  func testHundredCarRace() throws {
    let sim = try XCTUnwrap(rc_create())
    defer { rc_free(sim) }
    rc_start_hundred(sim)
    let start = rc_event(sim)
    XCTAssertEqual(start.count, 100)
    XCTAssertEqual(start.target, 3)
    XCTAssertEqual(start.phase, 0)
    let drivers = Int32(0)..<start.count
    let models = Set(drivers.map { String(cString: rc_car(sim, $0).name) })
    XCTAssertEqual(models.count, Int(RC_CARS))

    var laps = [Int32](repeating: 0, count: drivers.count)
    var moving = Set<Int32>()
    var pairs = 0
    var bad = 0
    var worst: Float = 0
    var loosePairs = 0
    var looseBad = 0
    var worstPart: Float = 0
    var worstPartLocation = ""
    var whereWorst = ""
    let countdown = Int(RC_HZ) * 3
    // Include the starting grid, every countdown pose and the finishing tick.
    for tick in 0...(countdown + 300 * Int(RC_HZ)) {
      if tick > 0 { rc_tick(sim, RCInput()) }
      let event = rc_event(sim)
      var ranks = Set<Int32>()
      for i in drivers {
        let s = rc_state(sim, i)
        let lap = laps[Int(i)]
        guard s.speed.isFinite && s.speed < 30 && s.gap.isFinite && abs(s.gap) < 2.6,
          s.position.x.isFinite && s.position.y.isFinite && s.position.z.isFinite,
          s.lap == lap || s.lap == lap + 1, (1...start.count).contains(s.rank),
          ranks.insert(s.rank).inserted
        else { return XCTFail("Invalid state for #\(i+1) at tick \(tick)") }
        laps[Int(i)] = s.lap
        if s.speed > 0.1 { moving.insert(i) }
        for j in (i + 1)..<start.count {
          let depth = rc_overlap(sim, i, j)
          pairs += 1
          if depth > 0 || !depth.isFinite {
            bad += 1
            if depth > worst || !depth.isFinite {
              worst = depth
              whereWorst = "#\(i+1) × #\(j+1) at tick \(tick)"
            }
          }
        }
      }
      for k in 0..<rc_loose_count(sim) {
        let p = rc_loose(sim, k)
        for i in drivers where i != p.owner {
          let depth = rc_loose_overlap(sim, k, i)
          loosePairs += 1
          if depth > 0 || !depth.isFinite {
            looseBad += 1
            if depth > worstPart || !depth.isFinite {
              worstPart = depth
              worstPartLocation = "debris \(p.id) × #\(i+1) at tick \(tick)"
            }
          }
        }
      }
      if tick == countdown {
        XCTAssertEqual(event.phase, 1)
        XCTAssertTrue(moving.isEmpty)
      }
      if tick == countdown + Int(RC_HZ) {
        XCTAssertEqual(moving.count, 100)
      }
      if event.phase == 2 { break }
    }
    let end = rc_event(sim)
    print(
      "Sierra Downs  •  \(pairs) pair slots  •  \(bad) overlaps  •  \(end.collisions) car contacts")
    print(
      "\(loosePairs) debris / other car slots  •  \(looseBad) overlaps  •  \(end.wheelHits) wheel contacts"
    )
    XCTAssertEqual(looseBad, 0, "Worst overlap \(worstPart * 1000) mm \(worstPartLocation)")
    XCTAssertEqual(bad, 0, "Worst overlap \(worst * 1000) mm \(whereWorst)")
    XCTAssertEqual(end.phase, 2, "Race timed out at \(end.clock) s")
    let order = drivers.sorted { rc_state(sim, $0).rank < rc_state(sim, $1).rank }
    XCTAssertEqual(order.first, end.winner)
    var finish: Float = 0
    var recoveries: Int32 = 0
    for i in order {
      let s = rc_state(sim, i)
      XCTAssertEqual(s.done, 1, "#\(i+1)")
      XCTAssertEqual(s.lap, 3)
      XCTAssertGreaterThan(s.best, rc_course(sim).length / 30)
      XCTAssertGreaterThanOrEqual(s.finish, finish)
      XCTAssertEqual(s.finish, s.triple, accuracy: 0.001)
      finish = s.finish
      recoveries += s.recoveries
    }
    print("\(laps.reduce(0,+)) laps  •  winner #\(end.winner+1)  •  last finish \(finish) s")
    XCTAssertEqual(finish, end.clock)
    XCTAssertEqual(rc_incident_count(sim), end.collisions + end.barriers + recoveries)
    let strikes = (0..<rc_incident_count(sim)).map { rc_incident(sim, $0) }.filter { $0.kind == 0 }
    XCTAssertEqual(strikes.count, Int(end.collisions))
    XCTAssertTrue(strikes.contains { $0.partA < 4 && $0.partB < 4 && $0.impulse > 0 })
    XCTAssertTrue(strikes.contains { $0.second >= RC_DRIVERS })
    // A large event must not leak drivers or damage into the next normal race.
    rc_start(sim, rc_factory(0), 0, 3)
    XCTAssertEqual(rc_event(sim).count, RC_DRIVERS)
    XCTAssertEqual(rc_incident_count(sim), 0)
    XCTAssertEqual(rc_loose_count(sim), 0)
  }
}
