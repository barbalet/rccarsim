import RCPhysics
import XCTest

final class DamageTests: XCTestCase {
  let sim = rc_create()!
  deinit { rc_free(sim) }

  private func run(_ n: Int) {
    for _ in 0..<n { rc_tick(sim, RCInput()) }
  }

  private func strike(_ mask: Int32, speed: Float = 10) -> RCWheel {
    var car = rc_factory(0)
    for i in 0..<4 {
      rc_set(&car, Int32(22 + i), mask & (1 << i) != 0 ? 1 : 0)
    }
    XCTAssertEqual(car.metal, mask)
    rc_start(sim, car, 1, 1)
    run(1800)
    for i: Int32 in 2..<10 { rc_place(sim, i, Float(36 + i * 3), 0, 0, 0) }
    rc_place(sim, 0, 4.70, 0, 0, speed)
    rc_place(sim, 1, 5.38, 0.205, 0, 4)
    run(160)
    XCTAssertEqual(rc_overlap(sim, 0, 1), 0)
    return rc_wheel(sim, 0, 1)
  }

  func testArmUpgradeTransfersLoadToPivot() {
    let stock = strike(0)
    XCTAssertEqual(stock.damage.failed, 1)
    XCTAssertEqual(stock.damage.arm, 1)
    XCTAssertGreaterThan(abs(stock.camber), 0.27)
    XCTAssertEqual(rc_wheel(sim, 0, 0).damage.failed, 0)
    XCTAssertEqual(rc_wheel(sim, 0, 2).damage.failed, 0)
    XCTAssertEqual(rc_wheel(sim, 0, 3).damage.failed, 0)
    let alloy = strike(1)
    XCTAssertEqual(alloy.damage.failed, 8)
    XCTAssertLessThan(alloy.damage.arm, stock.damage.arm)
    XCTAssertGreaterThan(alloy.damage.pivot, stock.damage.pivot)
    let both = strike(9)
    XCTAssertEqual(both.damage.failed, 0)
    XCTAssertLessThan(abs(both.camber), abs(stock.camber) * 0.5)
    XCTAssertLessThan(both.damage.pivot, alloy.damage.pivot)
    XCTAssertGreaterThan(abs(stock.travel - both.travel), 0.002)
  }

  func testLightHitAndMetalOverload() {
    let brush = strike(0, speed: 6.4)
    XCTAssertGreaterThan(rc_event(sim).wheelHits, 0)
    XCTAssertEqual(brush.damage.failed, 0)
    let heavy = strike(15, speed: 15)
    XCTAssertNotEqual(heavy.damage.failed, 0)
    XCTAssertTrue(heavy.angle.isFinite && heavy.camber.isFinite)
  }

  func testMarshalCannotRepairAndServiceCostsRaceTime() {
    let failed = strike(0).damage.failed
    XCTAssertNotEqual(failed, 0)
    rc_recover(sim, 0)
    XCTAssertEqual(rc_wheel(sim, 0, 1).damage.failed, failed)
    run(1100)
    let entry = rc_state(sim, 0)
    XCTAssertGreaterThan(entry.service, 6)
    rc_recover(sim, 0)
    run(3000)
    XCTAssertEqual(entry.distance, rc_state(sim, 0).distance)
    XCTAssertEqual(rc_state(sim, 0).repairs, 0)
    XCTAssertGreaterThan(rc_state(sim, 0).time - entry.time, 4.99)
    run(2500)
    XCTAssertEqual(rc_state(sim, 0).repairs, 1)
    XCTAssertEqual(rc_state(sim, 0).service, 0)
    XCTAssertEqual(rc_wheel(sim, 0, 1).damage.failed, 0)
    rc_start(sim, rc_factory(0), 1, 1)
    XCTAssertEqual(rc_state(sim, 0).repairs, 0)
  }
}
