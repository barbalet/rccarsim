import RCPhysics
import XCTest

final class BreakawayTests: XCTestCase {
  let sim = rc_create()!
  deinit { rc_free(sim) }
  private func advance(_ n: Int) { for _ in 0..<n { rc_tick(sim, RCInput()) } }
  private func start(_ speed: Float = 10) {
    XCTAssertEqual(rc_start_owned(sim, 0, rc_factory(0), 1, 1), 1)
    advance(1800)
    for id: Int32 in 2..<10 { rc_place(sim, id, Float(36 + id * 3), 0, 0, 0) }
    rc_place(sim, 0, 4.7, 0, 0, speed)
    rc_place(sim, 1, 5.38, 0.205, 0, 4)
  }
  private func record() -> [Int32] {
    var data = [Int32](repeating: 0, count: Int(RC_SAVE_WORDS))
    rc_save(sim, &data)
    return data
  }
  func testReleaseAndSecondaryImpact() {
    start(15)
    let mass = rc_car(sim, 0).mass
    for _ in 0..<50 {
      advance(1)
      if rc_state(sim, 0).lost != 0 { break }
    }
    let a = rc_state(sim, 0)
    XCTAssertEqual(a.lost, 2)
    XCTAssertEqual(a.torn, 1)
    XCTAssertNotEqual(rc_state(sim, 1).lost, 0)
    XCTAssertEqual(rc_part(sim, 0, 1, 4).broken, 1)
    XCTAssertEqual(rc_part(sim, 0, 1, 5).broken, 1)
    let pieces = (0..<rc_loose_count(sim)).map { rc_loose(sim, $0) }.filter { $0.owner == 0 }
    XCTAssertEqual(Set(pieces.map { $0.kind }), [0, 1, 2])
    XCTAssertEqual(pieces.reduce(rc_car(sim, 0).mass) { $0 + $1.mass }, mass, accuracy: 0.000001)
    guard let wheel = pieces.first(where: { $0.kind == RC_TIRE }) else {
      return XCTFail("wheel still attached")
    }
    var peak: Float = 0
    for _ in 0..<160 {
      advance(1)
      for k in 0..<rc_loose_hits(sim) {
        let hit = rc_loose_hit(sim, k)
        if hit.id == wheel.id && hit.driver == 1 {
          let j = hit.impulseOnCar
          peak = max(peak, sqrt(j.x * j.x + j.y * j.y + j.z * j.z))
        }
      }
      let hub = rc_wheel(sim, 0, 1)
      XCTAssertEqual(hub.normal, 0)
      XCTAssertEqual(hub.longitudinal, 0)
      XCTAssertEqual(hub.lateral, 0)
    }
    XCTAssertGreaterThan(peak, 0.2)
    let free = (0..<rc_loose_count(sim)).map { rc_loose(sim, $0) }.first { $0.id == wheel.id }!
    let hub = rc_wheel(sim, 0, 1).hub
    XCTAssertGreaterThan(abs(free.position.x - hub.x) + abs(free.position.z - hub.z), 0.12)
    rc_recover(sim, 0)
    XCTAssertEqual(rc_state(sim, 0).lost, 2)
    XCTAssertEqual(rc_state(sim, 0).torn, 1)
    advance(1300)
    XCTAssertGreaterThan(rc_state(sim, 0).service, 0)
    for corner: Int32 in 0..<4 {
      for k: Int32 in 0..<6 where rc_part(sim, 0, corner, k).broken != 0 {
        XCTAssertEqual(rc_trade(sim, 0, corner, k, 0, 0), 1)
      }
    }
    XCTAssertEqual(rc_needed(sim, 0), 0)
    // Check the exact rejoin step. Traffic can create a second failure.
    for _ in 0..<8500 {
      advance(1)
      if rc_state(sim, 0).repairs == 1 { break }
    }
    XCTAssertEqual(rc_state(sim, 0).repairs, 1)
    XCTAssertEqual(rc_state(sim, 0).lost, 0)
    XCTAssertEqual(rc_state(sim, 0).torn, 0)
    XCTAssertEqual(rc_car(sim, 0).mass, mass)
    XCTAssertEqual(rc_torn(sim, 0), 0)
    advance(60)
    XCTAssertEqual(rc_needed(sim, 0), 0)
  }
  func testFactoryAndFitment() {
    for car in 0..<RC_CARS {
      for j: Int32 in 0..<4 {
        XCTAssertEqual(rc_material(rc_factory(car), j), 0)
      }
    }
    XCTAssertEqual(rc_credits(sim), 180)
    XCTAssertEqual(rc_trade(sim, 0, 1, 0, 1, 1), 1)
    XCTAssertEqual(rc_part(sim, 1, 1, 0).alloy, 0)
    XCTAssertEqual(rc_part(sim, 0, 3, 0).alloy, 1)
    XCTAssertEqual(rc_trade(sim, 0, 1, 0, 1, 0), 1)
    XCTAssertEqual(rc_part(sim, 0, 3, 0).alloy, 0)
    XCTAssertEqual(rc_part(sim, 0, 3, 0).nylon, 1)
    XCTAssertEqual(rc_credits(sim), 156)
    let car = rc_owned(sim, 0, rc_factory(0))
    XCTAssertEqual(rc_material(car, 1), 1)
    XCTAssertEqual(rc_material(car, 0) | rc_material(car, 2) | rc_material(car, 3), 0)
    XCTAssertEqual(rc_trade(sim, 0, 1, 0, 1, 0), 0)
    XCTAssertEqual(rc_trade(sim, 0, 1, 5, 1, 0), 0)
    let saved = record()
    XCTAssertEqual(rc_trade(sim, 0, 1, 0, 0, 0), 1)
    XCTAssertEqual(rc_credits(sim), 156)
    var bad = saved
    bad[bad.count - 1] = -1
    let pre = record()
    XCTAssertEqual(rc_load(sim, bad), 0)
    XCTAssertEqual(record(), pre)
    XCTAssertEqual(rc_load(sim, saved), 1)
    XCTAssertEqual(record(), saved)
    XCTAssertEqual(rc_start_owned(sim, 0, car, 1, 3), 1)
    advance(7500)
    XCTAssertEqual(record(), saved)
  }
  func testOnlyDrivenLapsPay() {
    XCTAssertEqual(rc_start_owned(sim, 0, rc_factory(0), 2, 0), 1)
    for _ in 0..<40000 {
      rc_tick(sim, rc_pilot(sim, 0))
      if rc_state(sim, 0).lap > 0 { break }
    }
    XCTAssertEqual(rc_state(sim, 0).lap, 1)
    XCTAssertEqual(rc_credits(sim), 205)
    XCTAssertEqual(rc_start_owned(sim, 0, rc_factory(0), 2, 3), 1)
    advance(25000)
    XCTAssertEqual(rc_credits(sim), 205)
  }
  func testPaidPitUpgrade() {
    start()
    advance(1400)
    let delay = rc_state(sim, 0).service
    XCTAssertGreaterThan(delay, 6)
    XCTAssertEqual(rc_needed(sim, 0), 16)
    advance(800)
    XCTAssertEqual(rc_state(sim, 0).service, delay)
    XCTAssertEqual(rc_trade(sim, 0, 0, 0, 1, 0), 0)
    XCTAssertEqual(rc_trade(sim, 0, 1, 0, 1, 0), 1)
    XCTAssertEqual(rc_credits(sim), 156)
    XCTAssertEqual(rc_needed(sim, 0), 0)
    XCTAssertEqual(rc_part(sim, 0, 1, 0).nylon, 0)
    advance(4900)
    XCTAssertEqual(rc_state(sim, 0).repairs, 1)
    XCTAssertEqual(rc_material(rc_car(sim, 0), 1), 1)
  }
  func testStockConsumedOnce() {
    XCTAssertEqual(rc_trade(sim, 0, 0, 0, 0, 1), 1)
    start()
    advance(1400)
    XCTAssertEqual(rc_part(sim, 0, 1, 0).nylon, 0)
    XCTAssertEqual(rc_needed(sim, 0), 0)
    advance(4900)
    XCTAssertEqual(rc_state(sim, 0).repairs, 1)
    XCTAssertEqual(rc_credits(sim), 172)
  }
  func testUnrepairedCarCannotRestartForFree() {
    for _ in 0..<7 { XCTAssertEqual(rc_trade(sim, 0, 0, 0, 1, 1), 1) }
    XCTAssertEqual(rc_trade(sim, 0, 0, 0, 1, 1), 0)
    XCTAssertEqual(rc_trade(sim, 0, 0, 1, 1, 1), 0)
    XCTAssertEqual(rc_trade(sim, 0, 0, 2, 1, 1), 1)
    start()
    advance(130)
    XCTAssertEqual(rc_credits(sim), 0)
    XCTAssertEqual(rc_trade(sim, 0, 1, 0, 0, 0), 0)
    let saved = record()
    rc_start(sim, rc_factory(0), 0, 0)
    XCTAssertEqual(rc_load(sim, saved), 1)
    XCTAssertEqual(rc_start_owned(sim, 0, rc_factory(0), 0, 0), 0)
    XCTAssertEqual(rc_trade(sim, 0, 1, 0, 0, 0), 1)
    XCTAssertEqual(rc_credits(sim), -8)
    XCTAssertEqual(rc_start_owned(sim, 0, rc_factory(0), 0, 0), 1)
  }
}
