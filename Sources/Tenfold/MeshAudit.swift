import Foundation
import RCPhysics
import simd

// Mesh space only. No rc_overlap, contact proxies, pilot hints or event
// filtering. The boxes are built from the actual draw vertices.
private struct Bounds {
  var lo = V(repeating: .infinity)
  var hi = V(repeating: -.infinity)
  mutating func include(_ p: V) {
    lo = simd_min(lo, p)
    hi = simd_max(hi, p)
  }
  func meets(_ b: Bounds) -> Bool {
    simd_reduce_max(simd_max(lo - b.hi, b.lo - hi)) <= 0
  }
  func placed(_ m: M) -> Bounds {
    // A transformed box encloses all descendants, even when the
    // suspension matrix shears. Expand only this rejection test for ULPs.
    let half = (hi - lo) * 0.5
    let center = transform(m, (hi + lo) * 0.5)
    let r =
      simd_abs(m.columns.0) * half.x + simd_abs(m.columns.1) * half.y + simd_abs(m.columns.2)
      * half.z
    let size = V(r.x, r.y, r.z) + V(repeating: 0.000008)
    return Bounds(lo: center - size, hi: center + size)
  }
}

private struct Face {
  let a, b, c: V
  var bounds = Bounds()
  init(_ a: V, _ b: V, _ c: V) {
    self.a = a
    self.b = b
    self.c = c
    bounds.include(a)
    bounds.include(b)
    bounds.include(c)
  }
  func placed(_ m: M) -> Face { Face(transform(m, a), transform(m, b), transform(m, c)) }

  // Strict segment/triangle intersection. Evaluate in double precision
  // after the single precision model transform. Touching on one side
  // of the plane is distinct from actually passing through the surface.
  func cut(_ p: V, _ q: V) -> V? {
    typealias D = SIMD3<Double>
    let u = D(b) - D(a)
    let v = D(c) - D(a)
    let d = D(q) - D(p)
    let h = cross(d, v)
    let det = simd_dot(u, h)
    if det == 0 { return nil }
    let s = D(p) - D(a)
    let x = simd_dot(s, h) / det
    if x < 0 || x > 1 { return nil }
    let k = cross(s, u)
    let y = simd_dot(d, k) / det
    if y < 0 || x + y > 1 { return nil }
    let t = simd_dot(v, k) / det
    guard t > 0 && t < 1 else { return nil }
    return V(D(p) + t * d)
  }
  func crossing(_ f: Face) -> V? {
    if !bounds.meets(f.bounds) { return nil }
    if let p = cut(f.a, f.b) ?? cut(f.b, f.c) ?? cut(f.c, f.a) { return p }
    return f.cut(a, b) ?? f.cut(b, c) ?? f.cut(c, a)
  }
}

private struct Node {
  let bounds: Bounds
  let range: Range<Int>
  var left = -1, right = -1
}

// Build one immutable triangle hierarchy per distinct draw buffer. Visit
// leaf pairs only if none of their enclosing volumes prove separation.
private final class Tree {
  var nodes = [Node]()
  var faces = [Face]()
  init(_ mesh: Mesh) {
    precondition(!mesh.data.isEmpty && mesh.data.count % 3 == 0)
    var source = [Face]()
    for i in stride(from: 0, to: mesh.data.count, by: 3) {
      source.append(Face(mesh.data[i].p, mesh.data[i + 1].p, mesh.data[i + 2].p))
    }
    _ = build(source)
  }
  private func build(_ items: [Face]) -> Int {
    var bounds = Bounds()
    for f in items {
      bounds.include(f.bounds.lo)
      bounds.include(f.bounds.hi)
    }
    let id = nodes.count
    nodes.append(Node(bounds: bounds, range: faces.count..<(faces.count + items.count)))
    if items.count <= 5 {
      faces.append(contentsOf: items)
    } else {
      let ext = bounds.hi - bounds.lo
      let axis = ext.x >= max(ext.y, ext.z) ? 0 : ext.y >= ext.z ? 1 : 2
      let sorted = items.sorted {
        ($0.bounds.lo[axis] + $0.bounds.hi[axis]) < ($1.bounds.lo[axis] + $1.bounds.hi[axis])
      }
      let mid = items.count / 2
      let l = build(Array(sorted[..<mid]))
      let r = build(Array(sorted[mid...]))
      nodes[id].left = l
      nodes[id].right = r
    }
    return id
  }
}

private final class CarTrees {
  private var variants = [Int: Tree]()
  func posed(_ frame: CarFrame) -> [Tree] {
    var result = trees
    if frame.s.torn != 0 {
      let key = 64 + Int(frame.s.torn)
      if variants[key] == nil {
        variants[key] = Tree(.body(spec, false, false, torn: frame.s.torn))
      }
      result[0] = variants[key]!
    }
    for (j, w) in frame.wheels.enumerated() where w.damage.failed != 0 {
      let key = j * 16 + Int(w.damage.failed)
      if variants[key] == nil {
        variants[key] = Tree(.suspension(spec, j, false, w.damage.failed))
      }
      result[2 + 2 * j] = variants[key]!
    }
    return result
  }
  let spec: RCCar
  let trees: [Tree]
  init(_ c: RCCar) {
    spec = c
    let mesh = CarGeometry(c)
    let front = Tree(mesh.front)
    let rear = Tree(mesh.rear)
    var groups = [Tree(mesh.body)]
    for i in 0..<4 {
      groups.append(i < 2 ? front : rear)
      groups.append(Tree(mesh.links[i]))
    }
    trees = groups
  }
}

private struct PlacedCar {
  let trees: [Tree]
  let matrices: [M]
  let parts: [Bounds]
  let box: Bounds
  init(_ model: CarTrees, _ frame: CarFrame) {
    trees = model.posed(frame)
    let m = CarGeometry.matrices(model.spec, frame)
    var whole = Bounds()
    var parts = [Bounds]()
    parts.reserveCapacity(9)
    for k in m.indices {
      if k % 2 == 1 && !frame.hasWheel(k / 2) {
        parts.append(Bounds())
        continue
      }
      let box = trees[k].nodes[0].bounds.placed(m[k])
      precondition(
        simd_reduce_max(simd_abs(box.hi)).isFinite && simd_reduce_max(simd_abs(box.lo)).isFinite)
      parts.append(box)
      whole.include(box.lo)
      whole.include(box.hi)
    }
    matrices = m
    self.parts = parts
    self.box = whole
  }
}

struct MeshTally {
  var loosePairs = 0, looseCuts = 0
  var slots = 0, visible = 0, candidates = 0, partPairs = 0, triangles = 0
  var pairTicks = 0, meshTicks = 0, triangleCuts = 0
}
private struct Probe {
  let a: Tree, b: Tree
  let ma: M, mb: M
  var cuts = 0, tests = 0
  var point = V.zero
  var points: [V]?
  mutating func visit(_ x: Int, _ y: Int, _ ax: Bounds, _ by: Bounds) {
    if !ax.meets(by) { return }
    let l = a.nodes[x]
    let r = b.nodes[y]
    if l.left >= 0 && (r.left < 0 || l.range.count >= r.range.count) {
      visit(l.left, y, a.nodes[l.left].bounds.placed(ma), by)
      visit(l.right, y, a.nodes[l.right].bounds.placed(ma), by)
    } else if r.left >= 0 {
      visit(x, r.left, ax, b.nodes[r.left].bounds.placed(mb))
      visit(x, r.right, ax, b.nodes[r.right].bounds.placed(mb))
    } else {
      for i in l.range {
        let f = a.faces[i].placed(ma)
        if !f.bounds.meets(by) { continue }
        for j in r.range {
          let g = b.faces[j].placed(mb)
          if !f.bounds.meets(g.bounds) { continue }
          tests += 1
          if let p = f.crossing(g) {
            cuts += 1
            point += p
            points?.append(p)
          }
        }
      }
    }
  }
}

let auditLabels = ["Body", "FL", "FL links", "FR", "FR links", "RL", "RL links", "RR", "RR links"]
struct MeshFault: Codable {
  let region, tick, a, b, partA, partB, cuts: Int
  let point: V
}

private func checkGeometry() {
  let f = Face(V(-1, 0, -1), V(1, 0, -1), V(0, 0, 1))
  precondition(f.crossing(Face(V(0, -1, 0), V(0, 1, 0), V(0, 1, 2))) != nil)
  precondition(f.crossing(Face(V(0, 1, 0), V(0, 2, 0), V(0, 1, 2))) == nil)
  // Positive and negative controls exercise the full hierarchy without
  // creating a single incident. Move a wheel into a stationary body.
  let sim = rc_create()!
  defer { rc_free(sim) }
  rc_start(sim, rc_factory(0), 1, 1)
  let model = CarTrees(rc_car(sim, 0))
  let car = Frame(sim).field[0]
  let m = PlacedCar(model, car)
  let body = model.trees[0]
  let wheel = model.trees[1]
  for (position, expected) in [(V(0, 0.015, 0), true), (V(0, 1, 0), false)] {
    let pose = m.matrices[0] * xf(position) * rot(X, 0.21)
    var test = Probe(a: body, b: wheel, ma: m.matrices[0], mb: pose)
    test.visit(0, 0, m.parts[0], wheel.nodes[0].bounds.placed(pose))
    precondition((test.cuts > 0) == expected)
  }
}

// Inspect the live draw poses as they arrive. The same checker runs on
// short saved replays and large grids that cannot keep a full 600 Hz tape.
struct RaceMeshAudit {
  private let region: Int
  private let models: [CarTrees]
  private var looseTrees = [Int32: Tree]()
  private var poses = [PlacedCar]()
  private(set) var total = MeshTally()
  private(set) var looseReport = "tick,id,piece,source_car,other_car,other_part,triangle_pairs\n"

  init(_ game: Session) {
    region = game.region
    let n = Int(rc_event(game.sim).count)
    models = (0..<n).map { CarTrees(rc_car(game.sim, Int32($0))) }
    poses.reserveCapacity(n)
  }

  mutating func inspect(_ frame: Frame, tick: Int, faults: inout [MeshFault]) {
    let n = models.count
    precondition(frame.field.count == n)
    poses.removeAll(keepingCapacity: true)
    for k in 0..<n { poses.append(PlacedCar(models[k], frame.field[k])) }
    // Verify the actual released meshes against all other rendered cars.
    // A fragment may start inside its own donor shell.
    for p in frame.loose {
      if looseTrees[p.id] == nil { looseTrees[p.id] = Tree(p.mesh(models[Int(p.owner)].spec)) }
      let tree = looseTrees[p.id]!
      let box = tree.nodes[0].bounds.placed(p.model)
      precondition(
        simd_reduce_max(simd_abs(box.hi)).isFinite && simd_reduce_max(simd_abs(box.lo)).isFinite)
      for i in 0..<n where i != Int(p.owner) && frame.field[i].s.onTrack {
        total.loosePairs += 1
        let q = poses[i]
        if !q.box.meets(box) { continue }
        for j in q.parts.indices where q.parts[j].meets(box) {
          var probe = Probe(a: tree, b: q.trees[j], ma: p.model, mb: q.matrices[j])
          probe.visit(0, 0, box, q.parts[j])
          if probe.cuts > 0 {
            if total.looseCuts < 8 {
              print(
                "  Tick \(tick) loose \(p.label) #\(p.id) × car #\(i+1) \(auditLabels[j])  \(probe.cuts) cuts"
              )
            }
            looseReport +=
              "\(tick),\(p.id),\(p.label),\(p.owner+1),\(i+1),\(auditLabels[j]),\(probe.cuts)\n"
            total.looseCuts += 1
          }
        }
      }
    }
    for i in 0..<n {
      for j in (i + 1)..<n {
        total.slots += 1
        // Metal omits finished cars and cars off the track for repairs.
        if !frame.field[i].s.onTrack || !frame.field[j].s.onTrack { continue }
        total.visible += 1
        let p = poses[i]
        let q = poses[j]
        if !p.box.meets(q.box) { continue }
        total.candidates += 1
        let previous = faults.count
        for a in p.parts.indices where p.parts[a].meets(q.box) {
          for b in q.parts.indices where p.parts[a].meets(q.parts[b]) {
            total.partPairs += 1
            var probe = Probe(
              a: p.trees[a], b: q.trees[b], ma: p.matrices[a], mb: q.matrices[b])
            probe.visit(0, 0, p.parts[a], q.parts[b])
            total.triangles += probe.tests
            if probe.cuts == 0 { continue }
            total.meshTicks += 1
            total.triangleCuts += probe.cuts
            faults.append(
              MeshFault(
                region: region, tick: tick, a: i, b: j, partA: a, partB: b, cuts: probe.cuts,
                point: probe.point / Float(probe.cuts)))
          }
        }
        if faults.count > previous { total.pairTicks += 1 }
      }
    }
  }
}

private func inspect(_ g: Session, _ faults: inout [MeshFault]) -> MeshTally {
  let n = Int(rc_event(g.sim).count)
  precondition(
    n == 10 && g.tape.last?.event.phase == 2 && g.tape.last!.field.allSatisfy { $0.s.done != 0 })
  var audit = RaceMeshAudit(g)
  for (tick, frame) in g.tape.enumerated() {
    audit.inspect(frame, tick: tick, faults: &faults)
  }
  let total = audit.total
  precondition(
    total.slots == 45 * g.tape.count && total.visible >= 1801 * 45 && total.triangles > 0)
  return total
}

func auditRaceMeshes(output: URL? = nil, model: Int = 0) -> Bool {
  checkGeometry()
  let game = Session()
  precondition(game.cars.indices.contains(model))
  game.car = model
  var faults = [MeshFault]()
  var looseCuts = 0
  print("Metal race meshes, 600 Hz, all 45 pair slots including grid and countdown")
  print("Strict triangle crossings. Hidden slots include finishers and off-track repairs.")
  for region in 0..<3 {
    game.region = region
    game.enter(true)
    let previous = faults.count
    let t = inspect(game, &faults)
    looseCuts += t.looseCuts
    print("  \(t.loosePairs) loose part / other car checks, \(t.looseCuts) crossing mesh-steps")
    print(
      "\(name(game.info.name))   \(game.tape.count) poses per car, \(game.tape.count-1801) racing steps"
    )
    print("  \(t.slots) pair slots, \(t.visible) visible pairs, \(t.slots-t.visible) hidden")
    print(
      "  \(t.candidates) intersecting car bounds, \(t.partPairs) candidate mesh pairs, \(t.triangles) triangle pairs tested"
    )
    print(
      "  \(t.pairTicks) crossing pair-steps, \(t.meshTicks) crossing mesh-steps, \(t.triangleCuts) triangle crossings"
    )
    for f in faults[previous...].sorted(by: { $0.cuts > $1.cuts }).prefix(8) {
      print(
        "  Replay tick \(f.tick), \(name(rc_car(game.sim,Int32(f.a)).name)) \(auditLabels[f.partA]) × \(name(rc_car(game.sim,Int32(f.b)).name)) \(auditLabels[f.partB]), \(f.cuts) triangle crossings"
      )
    }
    fflush(stdout)
  }
  if let output {
    let encoder = JSONEncoder()
    encoder.outputFormatting = [.prettyPrinted, .sortedKeys]
    try! encoder.encode(faults).write(to: output, options: .atomic)
  }
  return faults.isEmpty && looseCuts == 0
}

// Recompute the highlighted triangle witnesses directly on a replay pose.
final class InspectionProbe {
  private let a: CarTrees, b: CarTrees
  init(_ game: Session, _ shot: InspectionShot) {
    a = CarTrees(rc_car(game.sim, Int32(shot.a)))
    b = CarTrees(rc_car(game.sim, Int32(shot.b)))
  }
  func points(_ frame: Frame, _ shot: InspectionShot) -> [V] {
    let p = PlacedCar(a, frame.field[shot.a])
    let q = PlacedCar(b, frame.field[shot.b])
    let i = shot.partA
    let j = shot.partB
    let ma = frame.detachedWheel(shot.a, i)?.model ?? p.matrices[i]
    let mb = frame.detachedWheel(shot.b, j)?.model ?? q.matrices[j]
    var probe = Probe(a: p.trees[i], b: q.trees[j], ma: ma, mb: mb)
    probe.points = []
    probe.visit(0, 0, p.trees[i].nodes[0].bounds.placed(ma), q.trees[j].nodes[0].bounds.placed(mb))
    return probe.points!
  }
}
