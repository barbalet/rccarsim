import RCPhysics
import simd

// The Metal draw calls and the audit consume the same car meshes and
// model matrices, including the animated links and individually spun rims.
struct CarGeometry {
  let body, front, rear: Mesh
  let links: [Mesh]

  init(_ spec: RCCar, open: Bool = false, detail: Bool = false) {
    body = .body(spec, open, detail)
    front = .wheel(spec, true, detail)
    rear = .wheel(spec, false, detail)
    links = (0..<4).map { .suspension(spec, $0, detail) }
  }

  static func matrices(_ spec: RCCar, _ car: CarFrame, garage: Bool = false) -> [M] {
    let b = car.s.basis
    let body = garage ? xf(V(0, spec.cg, 0)) : xf(v(car.s.position), v(b.f), v(b.u), v(b.r))
    var result = [body]
    result.reserveCapacity(9)
    for (j, wheel) in car.wheels.enumerated() {
      let r = j < 2 ? spec.frontRadius : spec.radius
      let side: Float = j % 2 == 0 ? -1 : 1
      let ref = V(spec.base * ((j < 2 ? 1 : 0) - spec.front), r - spec.cg, side * spec.axle * 0.5)
      let hub = ref + Y * wheel.travel
      let lean = garage ? side * spec.camber * 0.01745 : wheel.camber
      let tr = xf(hub) * rot(Y, -wheel.angle) * rot(X, lean) * rot(Z, -wheel.spin)
      result.append(body * tr)
      let slope = wheel.travel * side / (spec.axle * 0.41)
      result.append(body * xf(Y * wheel.travel * 0.1, X, Y, Z + Y * slope))
    }
    return result
  }
}
