import RCPhysics
import simd

let rubber = 0x14171e
let carbon = 0x252a35
let alloy = 0x99aab9
let glass = 0x122538
let sides: [Float] = [-1, 1]

extension Mesh {
  static func wheel(_ c: RCCar, _ front: Bool, _ detail: Bool) -> Mesh {
    var m = Mesh()
    let r = front ? c.frontRadius : c.radius
    let h = (front ? c.frontTread : c.tread) * 0.5
    let color = Int(c.rim)
    let n = detail ? 44 : 18
    let bead = r * rc_bead_ratio(c)
    m.mat = 3
    m.tube(-Z * h * 0.78, Z * h * 0.78, r * 0.957, rubber, n)
    for s in sides {
      let z = Z * s * h
      m.tube(z * 0.77, z, r * 0.958, 0x191c21, n, r * 0.89)
      m.tube(z, z * 1.035, r * 0.89, 0x101217, n, bead)
      m.mat = 2
      m.tube(z * 1.024, z * 1.048, bead, color, n)
      let spokes = c.shape >= 3 || c.shape == 1
      m.tube(z * 1.049, z * 1.061, bead * 0.88, spokes ? carbon : color, n, bead * 0.84)
      if spokes {
        for j in 0..<8 {
          let a = tau * Float(j) / 8
          // Cast spokes have a flat face inside the rim, clear of the nut.
          let radial = X * cos(a) + Y * sin(a)
          let half = radial * (bead * 0.44)
          m.block(z * 1.061 + half, half, cross(radial, Z) * r * 0.065, Z * h * 0.015, color)
        }
      }
      m.tube(z * 1.06, z * 1.14, r * 0.25, color, 12, r * 0.18)
      m.tube(z * 1.14, z * 1.21, 0.0046, carbon, 6)
      m.tube(z * 1.21, z * 1.23, 0.0022, alloy, 8)
      if detail {
        for j in 0..<5 {
          let a = tau * Float(j) / 5
          let axis = X * cos(a) + Y * sin(a)
          m.tube(z * 1.055 + axis * r * 0.34, z * 1.079 + axis * r * 0.34, r * 0.031, carbon, 6)
        }
        for j in 0..<12 {
          let a = tau * Float(j) / 12
          let axis = X * cos(a) + Y * sin(a)
          m.tube(z * 1.04 + axis * bead * 0.94, z * 1.068 + axis * bead * 0.94, 0.00076, carbon, 5)
          if j % 6 < 3 {
            m.block(
              z * 1.034 + axis * r * 0.79, axis * 0.0013, cross(axis, Z) * 0.003, Z * 0.0004,
              0xc1c4ba)
          }
        }
      }
      m.mat = 3
    }
    let nubs = [38, 28, 21, 34, 16][Int(c.tire)]
    let rows = detail ? (h < 0.016 ? 3 : 5) : 2
    for j in 0..<(detail ? nubs : 14) {
      for k in 0..<rows {
        let a = tau * (Float(j) + 0.43 * Float(k % 2)) / Float(detail ? nubs : 14)
        let u = X * cos(a) + Y * sin(a)
        let t = cross(u, Z)
        let dz = h * 1.64 / Float(rows)
        let z = dz * (Float(k) - Float(rows - 1) / 2)
        let thick: Float = c.tire == 3 ? 0.01 : 0.035
        // The leading corner of a skewed lug sets its rolling radius.
        // Include the offset across the row so the outermost corner
        // stays inside the tire even when the wheel spins into a lip.
        let width = r * (c.tire == 0 ? 0.04 : 0.067)
        let skew = dz * 0.13
        let reach = width + skew
        let crown = min(r * (0.964 + thick), sqrt(r * r - reach * reach))
        m.block(
          u * (crown - r * thick) + Z * z, u * r * thick, t * width,
          Z * dz * 0.39 + t * (z < 0 ? skew : -skew), 0x1c1e24)
      }
    }
    return m
  }

  // Local origin at the nominal combined centre of mass. The hubs and links transform
  // independently of the shell and follow measured strut travel.
  static func body(_ c: RCCar, _ open: Bool, _ detail: Bool, torn: Int32 = 0, piece: Int = -1)
    -> Mesh
  {
    var m = Mesh()
    let paint = Int(c.paint)
    let accent = c.paint == 0xd6ff32 ? 0x8643fd : 0xe0fc40
    let bug = c.shape < 3
    let truck = c.shape == 3 || c.shape == 4
    let mid = (0.5 - c.front) * c.base
    let floor = c.ride - c.cg
    let w = c.axle * (bug ? 0.24 : 0.28)
    let back = mid - c.base * 0.5
    let front = mid + c.base * 0.5
    let zero = V(mid, floor, 0)
    m.box(zero, V(c.base + 0.035, 0.005, w * 2), carbon)
    for s in sides {
      m.box(zero + Z * w * s + Y * 0.007, V(c.base * 0.78, 0.016, 0.004), rubber)
    }
    for f in [false, true] {
      let x = f ? front : back
      let driven = c.drive == 2 || (f ? c.drive == 0 : c.drive == 1)
      let a = V(x, floor + 0.015, 0)
      m.box(a, V(0.042, 0.026, 0.04), 0x303847)
      if driven {
        m.tube(a - Z * 0.022, a + Z * 0.022, 0.019, carbon, 14)
        m.tube(a - Z * 0.024, a + Z * 0.024, 0.009, alloy)
      }
      let hp = V(x, floor + 0.013, 0) + X * (f ? 0.029 : -0.029)
      m.box(hp, V(0.013, 0.013, c.axle * (truck ? 0.77 : 0.5)), rubber)
      if c.shape == 2 && f { continue }
      for side in sides {
        let b = shockTop(c, f, side)
        m.tube(a, b, 0.0052, carbon, 6)
        m.tube(b - X * 0.003, b + X * 0.006, 0.0042, alloy, 6)
        m.tube(b, shockTop(c, f, -side), 0.004, carbon, 6)
      }
    }
    if open {
      m.mat = 2
      let bat = V(mid - 0.013, floor + 0.016, -w * 0.45)
      m.box(bat, V(0.124, 0.027, 0.042), 0x202332)
      m.box(bat + Y * 0.014, V(0.115, 0.001, 0.036), paint)
      for s in sides { m.box(bat + X * s * 0.036 + Y * 0.015, V(0.012, 0.003, 0.046), carbon) }
      let motor = V(c.drive == 0 ? front - 0.048 : back + 0.047, floor + 0.022, w * 0.46)
      m.tube(motor - Z * 0.027, motor + Z * 0.027, 0.018, 0x414655, 24)
      for j in -4...4 {
        let p = motor + Z * Float(j) * 0.004
        m.tube(p, p + Z * 0.0017, 0.0189, j == 4 ? paint : 0x121722, 20)
      }
      if c.drive == 2 {
        m.tube(V(back, floor + 0.037, 0), V(front, floor + 0.037, 0), 0.0028, alloy)
      }
      let gear = motor - Z * 0.031 + Y * 0.014
      m.tube(gear, gear - Z * 0.004, c.spur * 0.000245, 0x818491, 28)
      m.tube(gear - Y * 0.018, gear - Y * 0.018 - Z * 0.005, c.pinion * 0.00028, 0xca903a, 14)
      let esc = V(mid, floor + 0.015, w * 0.48)
      m.box(esc, V(0.038, 0.025, 0.036), rubber)
      for j in -4...4 {
        m.box(esc + X * Float(j) * 0.004 + Y * 0.016, V(0.002, 0.01, 0.033), 0x5188bd)
      }
      m.box(esc + X * 0.04, V(0.028, 0.019, 0.033), 0x354055)
      let servo = V(front - 0.037, floor + 0.015, -w * 0.31)
      m.box(servo, V(0.022, 0.026, 0.039), 0x303748)
      m.tube(servo + Y * 0.016, servo + Y * 0.016 + Z * 0.026, 0.003, alloy)
      for j in -1...1 {
        let anchor = Z * Float(j) * 0.008
        let b = esc + anchor + Y * 0.017
        let a = motor + anchor + Y * 0.013
        let p = (b + a) * 0.5 + Y * (0.012 + Float(j) * 0.003)
        let color = [0xff4633, 0xffb832, rubber][j + 1]
        m.tube(a, p, 0.0018, color)
        m.tube(p, b, 0.0018, color)
      }
      for side in sides {
        let a = bat + X * 0.05 + Z * side * 0.007 + Y * 0.017
        let b = (a + esc) * 0.5 + Y * 0.024
        let color = side > 0 ? 0xee352b : rubber
        m.tube(a, b, 0.0023, color)
        m.tube(b, esc + Y * 0.011, 0.0023, color)
      }
    }
    if piece >= 0 { m = Mesh() }
    if !open {
      func show(_ j: Int) -> Bool {
        let end = j == 0 ? 1 : j == 6 ? 0 : -1
        if piece >= 0 { return end == piece }
        return end < 0 || (torn & (1 << end)) == 0
      }
      m.mat = 1
      let ww = bug ? w * 1.12 : c.width * (c.shape == 3 ? 0.31 : 0.487)
      let profile = (0..<8).map { v(rc_shell(c, $0)) }
      func panel(_ j: Int, _ u: Float, _ y: Float, _ side: Float) -> V {
        let a = profile[j] + (profile[j + 1] - profile[j]) * u
        let width = rc_shell_beam(c, a.x, a.y, y)
        var x = a.x
        let station = Float(j) + u
        // The freed edge and the remaining shell use the same torn seam.
        if (station == 1 && (piece == 1 || torn & 2 != 0))
          || (station == 6 && (piece == 0 || torn & 1 != 0))
        {
          x += 0.004 * sin(23 * y + 17 * side)
        }
        return V(x, floor + a.z * y, side * width)
      }
      for j in 0..<(profile.count - 1) where show(j) {
        let window = (2...4).contains(j)
        for side in sides {
          func p(_ u: Float, _ y: Float) -> V { panel(j, u, y, side) }
          for (y, z, color) in [
            (Float(0), Float(0.15), carbon), (0.15, 0.31, paint), (0.31, 0.45, carbon),
            (0.45, 0.54, paint), (0.54, 0.94, window ? glass : paint), (0.94, 1, paint),
          ] {
            m.quad(p(0, y), p(1, y), p(1, z), p(0, z), color)
          }
          if window {
            m.tube(p(0, 0.54), p(1, 0.54), 0.0015, carbon, 5)
            m.tube(p(0, 0.54), p(0, 0.97), 0.002, paint, 6)
          }
          if j == 3 || j == 5 {
            for k in 0..<3 {
              let u = 0.08 + Float(k) * 0.19
              let d = Z * side * 0.0018
              m.quad(
                p(u, 0.15) + d, p(u + 0.13, 0.15) + d, p(u + 0.36, 0.54) + d, p(u + 0.23, 0.54) + d,
                k == 1 ? accent : 0xf5f7f8)
            }
          }
        }
        let windshield = j == 4 || (j == 2 && !bug)
        for (a, b, col) in [
          (Float(-1), Float(-0.6), paint), (-0.6, -0.45, carbon), (-0.45, -0.38, accent),
          (-0.38, 0.55, paint), (0.55, 0.59, carbon), (0.59, 1, paint),
        ] {
          m.quad(
            panel(j, 0, 1, a), panel(j, 1, 1, a), panel(j, 1, 1, b), panel(j, 0, 1, b),
            windshield ? glass : col)
        }
      }
      for j in 0..<7 where show(j) {
        m.quad(panel(j, 0, 0, -1), panel(j, 0, 0, 1), panel(j, 1, 0, 1), panel(j, 1, 0, -1), rubber)
      }
      for (j, u) in [(0, Float(0)), (6, Float(1))] where show(j) {
        for (a, b) in [
          (Float(0), Float(0.15)), (0.15, 0.31), (0.31, 0.45), (0.45, 0.54), (0.54, 0.94),
          (0.94, 1),
        ] {
          m.quad(
            panel(j, u, a, -1), panel(j, u, a, 1), panel(j, u, b, 1), panel(j, u, b, -1), carbon)
        }
        for s in sides {
          if !bug && j == 6 {
            for row in 0..<3 {
              let mid = panel(j, u, 0.24 + 0.12 * Float(row), 0) + X * 0.001
              m.box(mid, V(0.002, 0.002, ww * 0.86), alloy)
            }

          }
          let a = panel(j, u, 0.70, s * 0.64)
          m.box(a, V(0.003, 0.009, ww * 0.39), j == 0 ? 0xf73036 : 0xf2f6ff)
        }
      }
    }
    if !open {
      for end in 0...1 where piece == end || torn & (1 << end) != 0 {
        let q = v(rc_shell(c, end == 0 ? 6 : 1))
        let s: Float = end == 0 ? 1 : -1
        let dir = piece < 0 ? -s : s
        let width = rc_shell_beam(c, q.x, q.y, 1)
        func seam(_ t: Float) -> V { V(q.x + 0.004 * sin(23 + 17 * t), floor + q.z, t * width) }
        let cuts: [Float] = [-1, -0.6, -0.45, -0.38, 0.55, 0.59, 1]
        for k in 0..<(cuts.count - 1) {
          let a = seam(cuts[k])
          let b = seam(cuts[k + 1])
          let fold = X * dir * 0.002 - Y * 0.003
          m.quad(a, b, b + fold, a + fold, 0xf1d6aa)
          let count = max(1, Int(length(a - b) / 0.009))
          for i in 0..<count {
            let u = a + (b - a) * (Float(i) / Float(count))
            let v = u + (b - a) / Float(count)
            m.triangle(
              u + fold, v + fold, (u + v) * 0.5 + fold - Y * Float(3 + i % 4) * 0.0015, 0xd7c4a1)
          }
        }
        if piece < 0 {
          // Exposed inner liner and cross brace behind the torn opening.
          let p = V(q.x - s * 0.014, floor + q.z * 0.37, 0)
          m.box(p, V(0.006, q.z * 0.68, width * 1.44), carbon)
          m.tube(p - Z * width * 0.68, p + Z * width * 0.68, 0.004, alloy, 8)
        }
      }
    }
    if piece >= 0 {
      let origin = v(rc_panel_center(c, Int32(piece)))
      for i in m.data.indices { m.data[i].p -= origin }
      return m
    }
    if !bug && !open {
      let lip = rc_front_lip(c)
      m.box(V(lip.x, lip.y, 0), V(0.014, 0.008, lip.z * 2), carbon)
    }
    if bug || c.shape == 3 || c.shape >= 6 {
      let a = V(mid - c.length * 0.445, c.height - c.cg - 0.012, 0)
      let width = min(0.091, c.width * 0.44)
      for s in sides {
        m.tube(V(back, floor + 0.032, 0), a + Z * s * 0.029, 0.004, carbon, 6)
        m.block(a + Z * s * width, X * 0.036 - Y * 0.007, Y * 0.014, Z * 0.0017, paint)
      }
      m.block(a, X * 0.036 - Y * 0.007, Y * 0.0018, Z * width, carbon)
      // The 5 mm trailing strip sits flush with the 36 mm wing edge.
      m.box(a - X * 0.0335 + Y * 0.009, V(0.005, 0.008, width * 2), paint)
      for j in -1...1 {
        m.block(
          a + Y * 0.0024 + Z * Float(j) * 0.021, X * 0.029 - Y * 0.006, Z * 0.006 + X * 0.003,
          Y * 0.0006, paint)
      }
    }
    return m
  }
}
func shockTop(_ c: RCCar, _ front: Bool, _ side: Float) -> V {
  let height: Float = c.shape >= 4 ? (c.shape == 4 ? 0.49 : 0.395) : (front ? 0.71 : 0.81)
  return V(c.base * ((front ? 1 : 0) - c.front), c.height * height - c.cg, c.axle * 0.147 * side)
}
func shockBottom(_ c: RCCar, _ front: Bool, _ side: Float, _ travel: Float) -> V {
  V(
    c.base * ((front ? 1 : 0) - c.front),
    (front ? c.frontRadius : c.radius) - c.cg + travel - 0.009, c.axle * 0.38 * side)
}
extension Mesh {
  // The native renderer, triangle audit and browser all use these pieces.
  // A broken plastic joint leaves two stubs. An overloaded alloy part bends.
  static func suspension(_ c: RCCar, _ i: Int, _ detail: Bool, _ failed: Int32 = 0) -> Mesh {
    var result = Mesh()
    let metal = rc_material(c, Int32(i))
    for part in 0...4 {
      let bit = Int32(1 << part)
      let damaged = part == 4 ? (failed & ~metal & 9) != 0 : (failed & bit) != 0
      let section = suspensionPiece(c, i, detail, part, (metal & bit) != 0, damaged)
      result.data += section.data
    }
    return result
  }

  static func suspensionPiece(
    _ c: RCCar, _ i: Int, _ detail: Bool, _ part: Int, _ metal: Bool, _ failed: Bool
  ) -> Mesh {
    var m = Mesh()
    let side: Float = i % 2 == 1 ? 1 : -1
    let f = i < 2
    let x = c.base * ((f ? 1 : 0) - c.front)
    let r = f ? c.frontRadius : c.radius
    let hub = V(x, r - c.cg, c.axle * 0.5 * side)
    let out = Z * side
    let a = V(x, c.ride - c.cg + 0.007, c.axle * 0.112 * side)
    let bottom = hub - Y * 0.011 - out * 0.012
    let finish = metal ? 0x258bde : 0x363f50
    let exposed = 0xd8cbb2
    let split = failed && !metal
    let n = detail ? 12 : 6
    m.mat = metal ? 2 : 0
    switch part {
    case 0:
      // Lower wishbone, twin legs and an outer pivot boss.
      let foot = bottom - out * 0.003
      for s in sides {
        let inner = a + X * s * 0.019
        let b = inner + (foot - inner) * 0.47
        if split {
          let left = b - out * 0.006 + Y * (s * 0.003 - 0.005)
          let right = b + out * 0.007 + Y * 0.006
          for (base, tip, axis) in [(inner, left, out), (foot, right, -out)] {
            m.tube(base, tip, 0.0049, finish, n, 0.0042)
            m.tube(tip, tip + axis * 0.0025, 0.0043, exposed, 6, 0.0035)
            for z in sides {
              let edge = tip + X * z * 0.002
              m.tube(
                edge, edge + axis * (0.004 + 0.001 * z) - Y * 0.0015, 0.0018, exposed, 4, 0.0003)
            }
          }
        } else {
          let mid = b + (failed ? -Y * 0.010 : V.zero)
          m.tube(inner, mid, 0.0049, finish, n)
          m.tube(mid, foot, 0.0049, finish, n, 0.0042)
          if metal { m.tube(mid - X * 0.001, mid + X * 0.001, 0.0051, alloy, 8) }
        }
      }
      m.tube(foot - X * 0.007, foot + X * 0.007, 0.0053, finish, n)
      m.tube(foot - X * 0.008, foot + X * 0.008, 0.0025, alloy, 6)
    case 1:
      let inner = a + Y * 0.018 - X * 0.018
      let outer = hub - X * 0.013 - out * 0.011
      let bend = inner + (outer - inner) * 0.58 + (failed ? X * 0.008 : V.zero)
      m.tube(inner, bend, 0.0023, finish, n)
      if split {
        m.tube(outer, outer - out * 0.011, 0.0026, finish, n)
        m.tube(bend, bend + out * 0.002, 0.0024, exposed, n, 0.0013)
      } else {
        m.tube(bend, outer, 0.0023, finish, n)
      }
      m.tube(bend - out * 0.007, bend, 0.0028, alloy, 6)
      for p in [inner, outer] { m.tube(p - Y * 0.003, p + Y * 0.003, 0.0036, finish, n) }
    case 2:
      var start = shockBottom(c, f, side, 0)
      var end = shockTop(c, f, side)
      if f && c.shape == 2 {
        let pivot = V(x, r - c.cg + 0.021, side * 0.022)
        m.tube(start, pivot, 0.002, alloy)
        start = pivot
        end = pivot - X * 0.061
      }
      let lug = start
      if failed { start += X * (metal ? 0.004 : 0.012) + Y * (metal ? 0.002 : 0.010) }
      m.tube(lug - X * 0.005, lug + X * 0.005, 0.0048, finish, n)
      m.tube(lug - X * 0.006, lug + X * 0.006, 0.0022, alloy, 6)
      m.tube(start, start + (end - start) * 0.13, 0.0038, split ? exposed : finish, n, 0.0022)
      m.mat = 2
      let delta = end - start
      m.tube(start, end, 0.002, alloy)
      m.tube(start + delta * 0.33, end, 0.005, 0x525c6b)
      m.tube(start + delta * 0.79, end, 0.0082, 0x31415b)
      if detail {
        m.helix(start + delta * 0.08, start + delta * 0.84, 0.007, Int(c.paint))
      } else {
        m.tube(start + delta * 0.12, start + delta * 0.78, 0.007, Int(c.paint), 6)
      }
    case 3:
      // Inner hinge pin, retainers and the fasteners that fix it to the tub.
      m.tube(a - X * 0.024, a + X * 0.024, 0.002, alloy, 8)
      for s in sides {
        let p = a + X * s * 0.019
        let b = p - out * 0.011
        m.box(b, V(0.011, 0.013, 0.008), finish)
        if split {
          m.tube(p - X * 0.006, p + X * 0.006, 0.005, finish, n)
          m.tube(b + out * 0.003, b + out * 0.005, 0.005, exposed, 5, 0.002)
        } else {
          let q = p + (failed ? Y * 0.006 : V.zero)
          m.tube(b, q, 0.006, finish, n)
          m.tube(q - X * 0.006, q + X * 0.006, 0.005, finish, n)
        }
        m.tube(b + Y * 0.006, b + Y * 0.008, 0.0032, alloy, 6)
      }
    default:
      m.box(hub - out * 0.012, V(0.012, 0.03, 0.012), carbon)
      m.mat = 2
      m.tube(a + Y * 0.029, hub + Y * 0.012 - out * 0.012, 0.0024, alloy, 6)
      if c.drive == 2 || (c.drive == 0) == f {
        let cup = a + Y * 0.013
        if failed {
          m.tube(cup, cup + out * 0.009, 0.004, alloy, 7)
          m.tube(cup + out * 0.021 - Y * 0.009, hub, 0.003, 0x414657, 7)
        } else {
          m.tube(cup, hub, 0.003, 0x414657, 7)
        }
      }
    }
    return m
  }
}
