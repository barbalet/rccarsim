import RCPhysics
import simd

typealias V = SIMD3<Float>
typealias M = simd_float4x4
let X = V(1, 0, 0)
let Y = V(0, 1, 0)
let Z = V(0, 0, 1)
let tau = Float.pi * 2
func v(_ p: RCVec) -> V { V(p.x, p.y, p.z) }
func name(_ s: UnsafePointer<CChar>) -> String { String(cString: s) }
func xf(_ p: V, _ x: V = X, _ y: V = Y, _ z: V = Z) -> M {
  M(SIMD4(x, 0), SIMD4(y, 0), SIMD4(z, 0), SIMD4(p, 1))
}
func rot(_ axis: V, _ angle: Float) -> M { M(simd_quatf(angle: angle, axis: axis)) }
func transform(_ m: M, _ a: V) -> V {
  let t = m * SIMD4(a, 1)
  return V(t.x, t.y, t.z)
}
func axes(_ a: V) -> (V, V) {
  let b = normalize(cross(a, abs(a.y) > 0.85 ? X : Y))
  return (b, normalize(cross(a, b)))
}
struct Vertex {
  var p, n: V
  var color: SIMD4<Float>
}
struct Mesh {
  var data = [Vertex]()
  var mat: Float = 0
  mutating func triangle(_ a: V, _ b: V, _ c: V, _ col: Int) {
    let n = cross(b - a, c - a)
    if !length_squared(n).isFinite || length_squared(n) < 1e-17 { return }
    let tint = SIMD4(
      Float(col >> 16 & 255) / 255, Float(col >> 8 & 255) / 255, Float(col & 255) / 255, mat)
    let normal = normalize(n)
    data.append(Vertex(p: a, n: normal, color: tint))
    data.append(Vertex(p: b, n: normal, color: tint))
    data.append(Vertex(p: c, n: normal, color: tint))
  }
  mutating func quad(_ a: V, _ b: V, _ c: V, _ d: V, _ color: Int) {
    triangle(a, b, c, color)
    triangle(a, c, d, color)
  }
  mutating func block(_ p: V, _ a: V, _ b: V, _ c: V, _ color: Int) {
    for s: Float in [-1, 1] {
      let u = p + a * s
      let j = p + b * s
      let k = p + c * s
      quad(u - b - c, u + b - c, u + b + c, u - b + c, color)
      quad(j - a - c, j + a - c, j + a + c, j - a + c, color)
      quad(k - a - b, k + a - b, k + a + b, k - a + b, color)
    }
  }
  mutating func box(_ p: V, _ size: V, _ color: Int) {
    block(p, X * size.x * 0.5, Y * size.y * 0.5, Z * size.z * 0.5, color)
  }
  mutating func tube(
    _ a: V, _ b: V, _ radius: Float, _ col: Int, _ count: Int = 10, _ end: Float? = nil
  ) {
    let (u, w) = axes(b - a)
    var x = u
    for i in 1...count {
      let angle = tau * Float(i) / Float(count)
      let y = u * cos(angle) + w * sin(angle)
      let p = a + x * radius
      let q = a + y * radius
      let j = b + y * (end ?? radius)
      let k = b + x * (end ?? radius)
      quad(p, q, j, k, col)
      triangle(a, q, p, col)
      triangle(b, k, j, col)
      x = y
    }
  }
  mutating func helix(_ a: V, _ b: V, _ radius: Float, _ color: Int) {
    let (u, w) = axes(b - a)
    var last = a + u * radius
    for i in 1...84 {
      let t = Float(i) / 84
      let angle = tau * t * 7
      let p = a + (b - a) * t + (u * cos(angle) + w * sin(angle)) * radius
      tube(last, p, 0.00086, color, 5)
      last = p
    }
  }
}
