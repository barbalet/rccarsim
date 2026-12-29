import MetalKit
import RCPhysics
import simd

private struct Uniforms {
  var vp, model: M
  var eye, params: SIMD4<Float>
}
private struct Part {
  let buffer: MTLBuffer
  let count: Int
  init(_ device: MTLDevice, _ m: Mesh) {
    count = m.data.count
    buffer = device.makeBuffer(bytes: m.data, length: count * MemoryLayout<Vertex>.stride)!
  }
}
private struct Kit {
  let body, front, rear: Part
  let links: [Part]
  let car: RCCar
}
final class Renderer {
  let device = MTLCreateSystemDefaultDevice()!
  let queue: MTLCommandQueue
  let samples = 4
  private var pipeline: MTLRenderPipelineState!
  private var depth: MTLDepthStencilState!
  private var venue: Part!, shadow: Part!, kits = [Kit]()
  private var revision = -1
  private var linkVariants = [Int: Part]()
  private var shells = [Int: Part](), pieces = [Int: Part]()
  var crashCamera: (eye: V, target: V, up: V, fov: Float)?
  var cutAngle: Float = 0
  var comparison = false
  var wheelMarks = [(CGPoint, String)]()
  var firstOnLeft = true
  var inspection: InspectionShot?
  var isolate = false
  var inspectionVP = matrix_identity_float4x4
  var impactMarks = [(CGPoint, CGFloat, Bool)]()
  init() {
    queue = device.makeCommandQueue()!
    let url = Bundle.module.url(forResource: "Finish", withExtension: "metal")!
    do {
      let library = try device.makeLibrary(
        source: String(contentsOf: url, encoding: .utf8), options: nil)
      let d = MTLRenderPipelineDescriptor()
      d.vertexFunction = library.makeFunction(name: "vertexMain")
      d.fragmentFunction = library.makeFunction(name: "finish")
      d.colorAttachments[0].pixelFormat = .bgra8Unorm
      d.colorAttachments[0].isBlendingEnabled = true
      d.colorAttachments[0].sourceRGBBlendFactor = .sourceAlpha
      d.colorAttachments[0].destinationRGBBlendFactor = .oneMinusSourceAlpha
      d.depthAttachmentPixelFormat = .depth32Float
      d.rasterSampleCount = samples
      pipeline = try device.makeRenderPipelineState(descriptor: d)
    } catch { fatalError(error.localizedDescription) }
    let ds = MTLDepthStencilDescriptor()
    ds.depthCompareFunction = .lessEqual
    ds.isDepthWriteEnabled = true
    depth = device.makeDepthStencilState(descriptor: ds)
    var m = Mesh()
    m.mat = 6
    for j in 0..<32 {
      let a = tau * Float(j) / 32
      let b = tau * Float(j + 1) / 32
      m.triangle(.zero, V(cos(a), 0, sin(a)), V(cos(b), 0, sin(b)), 0)
    }
    shadow = Part(device, m)
  }
  private func assemble(_ session: Session) {
    revision = session.revision
    linkVariants.removeAll()
    shells.removeAll()
    pieces.removeAll()
    let detail = session.garage
    if detail {
      var floor = Mesh()
      floor.mat = 5
      floor.quad(V(-30, 0, -30), V(-30, 0, 30), V(30, 0, 30), V(30, 0, -30), 0)
      venue = Part(device, floor)
    } else {
      venue = Part(device, .circuit(session.sim, session.region, roof: session.camera != 2))
    }
    // The 100-car grid repeats the factory builds in order. Reuse their
    // immutable Metal buffers, keeping suspension and damage per driver.
    let count = session.frame.field.count
    let unique = session.liveHundred ? Int(RC_CARS) : count
    let builds = (0..<unique).map { i -> Kit in
      let c = rc_car(session.sim, Int32(i))
      let mesh = CarGeometry(c, open: session.bodyOff, detail: detail)
      return Kit(
        body: Part(device, mesh.body), front: Part(device, mesh.front),
        rear: Part(device, mesh.rear),
        links: mesh.links.map { Part(device, $0) }, car: c)
    }
    kits = (0..<count).map { builds[$0 % unique] }
  }

  private func carSide(_ game: Session, _ state: RCState) -> Float {
    return state.offset > 0.64 ? -1 : 1
  }
  func render(
    _ session: Session, _ pass: MTLRenderPassDescriptor, _ size: CGSize,
    _ drawable: CAMetalDrawable? = nil
  ) {
    if session.revision != revision { assemble(session) }
    let frame = session.frame!
    let c = session.selected
    let garage = session.garage
    let aspect = Float(size.width / size.height)
    var eye: V
    var target: V
    var up = Y
    var fov: Float = 0.73
    var shiftX: Float = 0
    var shiftY: Float = 0
    let sky: MTLClearColor
    if garage {
      sky = MTLClearColorMake(0.054, 0.064, 0.084, 1)
      let t = session.angle
      let h = session.elevation
      let fit: Float = (session.setup ? 2.55 : 1.97) + max(0, sin(h) - 0.31) * 1.10
      let dist = c.length * fit * session.zoom * max(1, 1.65 / aspect)
      target = V((0.5 - c.front) * c.base, c.height * 0.42, 0)
      eye = target + V(cos(t) * cos(h), sin(h), sin(t) * cos(h)) * dist
      fov = 0.65
      shiftX = session.setup ? -0.055 : 0.213
      shiftY = session.setup ? 0.019 : 0.055
    } else {
      sky = MTLClearColorMake(0.55, 0.73, 0.88, 1)
      let s = frame.field[session.focus].s
      let a = rc_road(session.sim, s.distance)
      let p = v(s.position)
      let forward = v(a.forward)
      let n = v(a.normal)
      shiftY = 0.025
      if let custom = crashCamera {
        (eye, target, up, fov) = custom
        shiftY = 0
      } else if let j = session.damageCorner {
        let car = frame.field[session.focus]
        let spec = kits[session.focus].car
        let b = car.s.basis
        let side: Float = j % 2 == 0 ? -1 : 1
        let front: Float = j < 2 ? 1 : -1
        let hub = v(car.wheels[j].hub)
        target =
          hub - v(b.r) * (side * spec.axle * 0.22) + v(b.u) * (0.004 - car.wheels[j].travel * 0.54)
        let dir = v(b.f) * front * cos(cutAngle) + v(b.r) * sin(cutAngle) * side
        eye = target + (dir + v(b.u) * 0.62) * (spec.axle * (comparison ? 1.06 : 1.64))
        up = v(b.u)
        fov = 0.60
        shiftY = 0
      } else if let shot = inspection {
        (eye, target, up, fov) = shot.camera(session, close: isolate)
        shiftY = 0
      } else if let hit = session.impact {
        let left = frame.field[Int(hit.first)]
        let right = frame.field[Int(hit.second)]
        let first = v(left.wheels[Int(hit.partA)].hub)
        let second = v(right.wheels[Int(hit.partB)].hub)
        let road = rc_road(session.sim, hit.distance)
        let ax = v(road.right)
        let ay = v(road.normal)
        let az = v(road.forward)
        let away = length(first - second)
        let dist = min(5.5, 1.06 + away * 1.17)
        target = (first + second) * 0.29 + (v(left.s.position) + v(right.s.position)) * 0.21
        // Look in from the exposed side of a rear wheel to keep the wing
        // out of the line of sight to the contact patch.
        let rear = hit.partA >= 2 ? hit.partA : hit.partB
        let side: Float = rear % 2 == 0 ? -1 : 1
        eye = target + (ax * (side * 0.76) + ay * 0.63 + az * 0.19) * dist
        // Keep labels anchored to the screen order at impact even if the
        // cars pass each other during playback.
        let index = Int((hit.time * 600).rounded()) + 1800
        if session.tape.indices.contains(index) {
          let field = session.tape[index].field
          let delta = v(field[Int(hit.second)].s.position) - v(field[Int(hit.first)].s.position)
          firstOnLeft = simd_dot(delta, cross(target - eye, ay)) > 0
        }
        up = ay
        fov = 0.72
      } else {
        switch session.camera {
        case 1:
          eye = V(0, session.region == 0 ? 6 : 3.8, session.region == 0 ? 11 : 9)
          target = p
          fov = max(0.22, min(1, 6 / length(eye - p)))
        case 2:
          let scale: Float = session.region == 0 ? 1.41 : 1.05
          eye = V(0, scale * max(30, 49 / aspect), 0)
          target = V(0, 0, 0)
          up = -Z
          fov = 0.8
          shiftX = session.liveHundred ? 0 : 0.17
          shiftY = 0.04
        case 5:
          let spec = kits[session.focus].car
          let roof = (0..<8).map { rc_shell(spec, $0).z }.max()!
          let bodyUp = v(s.basis.u)
          let nose = v(s.basis.f)
          eye =
            p + bodyUp * (spec.ride - spec.cg + roof + 0.021)
            + nose * ((0.5 - spec.front) * spec.base - 0.022)
          target = eye + nose - bodyUp * 0.245
          up = bodyUp
          fov = 1.16
          shiftY = 0
        case 4:
          // Keep the horizon level to show roll and the direction of gravity on the wall.
          let flat = normalize(V(forward.x, 0, forward.z))
          let inside = cross(flat, Y)
          let high = min(1, max(0, a.bank * 1.4))
          let anchor = v(a.center)
          eye = anchor + inside * (3.15 + high * 0.31) + Y * (1.94 - 0.85 * high) + flat * 1.96
          target = anchor + flat * 0.16
          fov = 0.77
        case 3:
          let side: Float = carSide(session, s)
          eye = p + v(a.right) * side * 0.88 + n * 0.31 + forward * 0.48
          target = p + forward * 0.03
          up = n
          fov = 0.56
        default:
          let forward2 = normalize(
            v(rc_road(session.sim, s.distance + 0.54).center)
              - v(rc_road(session.sim, s.distance - 0.54).center))
          let normal = normalize(n + Y * 0.26)
          eye = p - forward2 * 1.24 + normal * 0.67
          target = p + forward2 * 0.51 + normal * 0.037
          up = normal
          fov = 0.88
          shiftY = 0.115
        }
      }
    }
    let z = normalize(eye - target)
    let x = normalize(cross(up, z))
    let y = cross(z, x)
    let view = xf(eye, x, y, z).inverse
    let f: Float = 1 / tan(fov * 0.5)
    let near: Float = garage ? 0.01 : 0.035
    let far: Float = 120
    let d = far / (near - far)
    let projection = M(
      SIMD4(f / aspect, 0, 0, 0), SIMD4(0, f, 0, 0), SIMD4(0, 0, d, -1), SIMD4(0, 0, near * d, 0))
    var u = Uniforms(
      vp: projection * view, model: matrix_identity_float4x4, eye: SIMD4(eye, garage ? 0 : 1),
      params: SIMD4(shiftX, shiftY, c.length, c.width))
    inspectionVP = u.vp
    pass.colorAttachments[0].clearColor =
      (isolate || session.damageCorner != nil) ? MTLClearColorMake(0.24, 0.28, 0.34, 1) : sky
    let command = queue.makeCommandBuffer()!
    let encoder = command.makeRenderCommandEncoder(descriptor: pass)!
    encoder.setRenderPipelineState(pipeline)
    encoder.setDepthStencilState(depth)
    func draw(_ part: Part, _ model: M) {
      u.model = model
      encoder.setVertexBuffer(part.buffer, offset: 0, index: 0)
      encoder.setVertexBytes(&u, length: MemoryLayout<Uniforms>.stride, index: 1)
      encoder.drawPrimitives(type: .triangle, vertexStart: 0, vertexCount: part.count)
    }
    if !isolate && session.damageCorner == nil { draw(venue, matrix_identity_float4x4) }
    for (i, car) in frame.field.enumerated() {
      if !car.s.onTrack { continue }
      let kit = kits[i]
      let spec = kit.car
      let b = car.s.basis
      let poses = CarGeometry.matrices(spec, car, garage: garage)
      var body = kit.body
      if car.s.torn != 0 && !session.bodyOff {
        let key = i * 4 + Int(car.s.torn)
        if shells[key] == nil {
          shells[key] = Part(device, .body(spec, false, false, torn: car.s.torn))
        }
        body = shells[key]!
      }
      func links(_ j: Int) -> Part {
        let failed = car.wheels[j].damage.failed
        let detail = session.damageCorner != nil || garage
        if failed == 0 && session.damageCorner == nil { return kit.links[j] }
        let key = ((i * 4 + j) * 16 + Int(failed)) * 2 + (detail ? 1 : 0)
        if let part = linkVariants[key] { return part }
        let part = Part(device, .suspension(spec, j, detail, failed))
        linkVariants[key] = part
        return part
      }
      if let j = session.damageCorner {
        if i == session.focus {
          draw(links(j), poses[2 + 2 * j])
          if car.hasWheel(j) { draw(j < 2 ? kit.front : kit.rear, poses[1 + 2 * j]) }
        }
        continue
      }
      if let shot = inspection, isolate {
        guard i == shot.a || i == shot.b else { continue }
        let part = i == shot.a ? shot.partA : shot.partB
        let index = (part - 1) / 2
        if part == 0 {
          draw(body, poses[0])
        } else if part % 2 == 0 {
          draw(links(index), poses[part])
        } else if let wheel = frame.detachedWheel(i, part) {
          draw(index < 2 ? kit.front : kit.rear, wheel.model)
        } else if car.hasWheel(index) {
          draw(index < 2 ? kit.front : kit.rear, poses[part])
        }
        continue
      }
      if !garage {
        let a = rc_road(session.sim, car.s.distance)
        let plane = v(a.center) + v(a.right) * car.s.offset + v(a.normal) * 0.004
        let lateral = normalize(cross(v(b.f), v(a.normal)))
        draw(
          shadow,
          xf(
            plane, cross(v(a.normal), lateral) * spec.length * 0.51, v(a.normal),
            lateral * spec.width * 0.54))
      }
      draw(body, poses[0])
      for j in car.wheels.indices {
        if garage && car.hasWheel(j) {
          let r = j < 2 ? spec.frontRadius : spec.radius
          let center = poses[1 + 2 * j].columns.3
          draw(shadow, xf(V(center.x, 0.0004, center.z), X * r * 0.66, Y, Z * spec.tread * 0.61))
        }
        if car.hasWheel(j) { draw(j < 2 ? kit.front : kit.rear, poses[1 + 2 * j]) }
        draw(links(j), poses[2 + 2 * j])
      }
    }
    if !isolate && session.damageCorner == nil {
      for p in frame.loose {
        let kit = kits[Int(p.owner)]
        if pieces[Int(p.id)] == nil { pieces[Int(p.id)] = Part(device, p.mesh(kit.car)) }
        let road = rc_road(session.sim, p.distance)
        let normal = v(road.normal)
        let pos = v(p.position)
        let ground = pos - normal * (simd_dot(pos - v(road.center), normal) - 0.003)
        let size = v(p.half)
        draw(
          shadow,
          xf(ground, v(road.forward) * max(size.x, size.y) * 0.78, normal, v(road.right) * size.z))
        draw(pieces[Int(p.id)]!, p.model)
      }
    }
    wheelMarks.removeAll(keepingCapacity: true)
    if let h = session.impact {
      for (i, part) in [(h.first, h.partA), (h.second, h.partB)] {
        let point = v(frame.field[Int(i)].wheels[Int(part)].hub)
        let p = u.vp * SIMD4(point, 1)
        wheelMarks.append(
          (
            CGPoint(
              x: CGFloat((1 + p.x / p.w + shiftX) / 2), y: CGFloat((1 - p.y / p.w - shiftY) / 2)),
            parts[Int(part)]
          ))
      }
    }
    impactMarks.removeAll(keepingCapacity: true)
    if !garage && session.hud && !session.liveHundred {
      for hit in session.recentHits() {
        if let clip = session.impact, hit.time != clip.time { continue }
        let p = u.vp * SIMD4(v(hit.point), 1)
        if p.w > 0 {
          let pt = CGPoint(
            x: CGFloat((1 + p.x / p.w + shiftX) / 2), y: CGFloat((1 - p.y / p.w - shiftY) / 2))
          impactMarks.append((pt, CGFloat((frame.event.clock - hit.time) / 0.38), hit.wheelPair))
        }
      }
    }
    encoder.endEncoding()
    if let drawable { command.present(drawable) }
    command.commit()
    if drawable == nil { command.waitUntilCompleted() }
  }
}
