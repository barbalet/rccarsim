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
      let slope = wheel.travel * side / (spec.axle * 0.388)
      result.append(body * xf(Y * (-wheel.travel * 0.112 / 0.388), X, Y, Z + Y * slope))
    }
    return result
  }
}

extension CarFrame {
  func hasWheel(_ j: Int) -> Bool { s.lost & (1 << j) == 0 }
}
extension RCLoose {
  var model: M { xf(v(position), v(basis.f), v(basis.u), v(basis.r)) }
  var label: String {
    if kind == RC_TIRE { return parts[Int(corner)] + " wheel" }
    if kind == RC_PANEL { return corner == 0 ? "Nose panel" : "Tail panel" }
    return componentNames[part.trailingZeroBitCount] + " fragment"
  }
  func mesh(_ c: RCCar) -> Mesh {
    if kind == RC_TIRE { return .wheel(c, corner < 2, false) }
    if kind == RC_PANEL { return .body(c, false, false, piece: Int(corner)) }
    return .fragment(part)
  }
}
extension Mesh {
  static func fragment(_ bit: Int32) -> Mesh {
    var m = Mesh()
    let h = v(rc_shard_half(bit))
    for s in sides {
      let x: Float = bit == RC_ARM ? s * h.x * 0.61 : 0
      let p = V(x, 0, 0)
      let a = p - Z * h.z * 0.83
      let b = p + Z * h.z * 0.83
      let r = min(h.x, h.y) * 0.95
      m.tube(a, b, r, 0x384253, 7)
      m.tube(a, p - Z * h.z, r, 0xe1cdb1, 6, r * 0.4)
      m.tube(b, p + Z * h.z, r, 0xe1cdb1, 6, r * 0.35)
      if bit != RC_ARM { break }
    }
    if bit == RC_ARM { m.box(.zero, V(h.x * 1.45, h.y * 1.7, 0.006), carbon) }
    return m
  }
}
