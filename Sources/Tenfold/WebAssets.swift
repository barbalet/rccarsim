import Foundation
import RCPhysics
import simd

/// Bake the same original meshes for WebGL. The browser consumes 20-byte
/// interleaved vertices, with a paint mask for the six different liveries.
func webAssets(_ path: String) throws {
  let url = URL(fileURLWithPath: path, isDirectory: true)
  try FileManager.default.createDirectory(at: url, withIntermediateDirectories: true)
  var meshes = [String: [Int]]()
  var cars = [[String: Any]]()
  var tracks = [[String: Any]]()
  var bytes = Data()
  func append(_ key: String, _ mesh: Mesh, _ paint: Int = -1) {
    meshes[key] = [bytes.count / 20, mesh.data.count]
    var packed = [UInt32]()
    packed.reserveCapacity(mesh.data.count * 5)
    for v in mesh.data {
      packed.append(v.p.x.bitPattern)
      packed.append(v.p.y.bitPattern)
      packed.append(v.p.z.bitPattern)
      func channel(_ x: Float) -> UInt32 { UInt32(Int((x * 255).rounded()) & 255) }
      func norm(_ x: Float) -> UInt32 { UInt32(Int((x * 127).rounded()) & 255) }
      packed.append(
        norm(v.n.x) | (norm(v.n.y) << 8) | (norm(v.n.z) << 16) | (UInt32(v.color.w) << 24))
      let red = channel(v.color.x)
      let green = channel(v.color.y)
      let blue = channel(v.color.z)
      let mask: UInt32 = Int(red << 16 | green << 8 | blue) == paint ? 1 : 0
      packed.append(red | green << 8 | blue << 16 | mask << 24)
    }
    packed.withUnsafeBytes { bytes.append(contentsOf: $0) }
  }
  let sim = rc_create()!
  defer { rc_free(sim) }
  for n in 0..<RC_CARS {
    let c = rc_factory(n)
    let p = Int(c.paint)
    cars.append([
      "name": name(c.name), "family": name(c.family), "description": name(c.description),
      "drive": name(rc_drive(c.drive)), "paint": p,
    ])
    append("b\(n)", .body(c, false, true), p)
    append("o\(n)", .body(c, true, true), p)
    for tear: Int32 in 1...3 { append("b\(n)-\(tear)", .body(c, false, true, torn: tear), p) }
    for end in 0...1 { append("panel\(n)-\(end)", .body(c, false, true, piece: end), p) }
    for i in 0..<4 {
      // Independent pieces avoid baking all combinations of 4 upgrades and 4 failures.
      for item in 0...4 {
        for variant in 0..<(item == 4 ? 2 : 4) {
          let section = Mesh.suspensionPiece(c, i, true, item, variant >= 2, variant % 2 != 0)
          append("s\(n)-\(i)-\(item)-\(variant)", section, p)
        }
      }
    }
    for f in 0..<2 {
      append("w\(n)-\(f)", .wheel(c, f == 0, true))
    }
  }
  for bit: Int32 in [1, 2, 4, 8] { append("fragment\(bit)", .fragment(bit)) }
  for i in 0..<3 {
    rc_start(sim, rc_factory(0), Int32(i), 3)
    let info = rc_course(sim)
    let points = stride(from: 0, to: Int(info.count), by: 6).map { j -> [Float] in
      let a = rc_sample(sim, Int32(j)).center
      return [a.x, a.z]
    }
    tracks.append([
      "name": name(info.name), "country": name(info.country), "surface": name(info.surface),
      "length": info.length, "points": points,
    ])
    append("track\(i)", .circuit(sim, i, roof: false))
  }
  var m = Mesh()
  m.mat = 5
  m.quad(V(-50, 0, -50), V(-50, 0, 50), V(50, 0, 50), V(50, 0, -50), 0)
  append("floor", m)
  var shadow = Mesh()
  shadow.mat = 6
  for j in 0..<28 {
    let a = tau * Float(j) / 28
    let b = tau * Float(j + 1) / 28
    shadow.triangle(.zero, V(cos(a), 0, sin(a)), V(cos(b), 0, sin(b)), 0)
  }
  append("shadow", shadow)
  let settings = (0..<RC_TUNES).map { i -> [String] in
    let s = rc_setting(i)
    return [name(s.name), name(s.unit), name(s.detail)]
  }
  let meta: [String: Any] = [
    "meshes": meshes, "cars": cars, "tracks": tracks, "settings": settings,
    "motors": (0..<6).map { name(rc_motor($0)) }, "tires": (0..<5).map { name(rc_tire($0)) },
    "diffs": (0..<4).map { name(rc_diff($0)) },
  ]
  try bytes.write(to: url.appendingPathComponent("mesh.bin"))
  try JSONSerialization.data(withJSONObject: meta, options: [.sortedKeys]).write(
    to: url.appendingPathComponent("meta.json"))
}
