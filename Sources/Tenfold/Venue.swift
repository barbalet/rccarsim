import RCPhysics
import simd

extension Mesh {
  static func circuit(_ g: OpaquePointer, _ k: Int, roof: Bool) -> Mesh {
    var m = Mesh()
    let info = rc_course(g)
    let h = info.width * 0.5
    let theme = [0xff7430, 0xc3fa36, 0xff415d][k]
    let base: Float = k == 1 ? -1.43 : -0.21
    m.box(V(0, base - 0.1, 0), V(84, 0.2, 70), k == 0 ? 0x997657 : 0x2c3544)
    let surface = [0xcb8e5c, 0x465266, 0x335779][k]
    for j in 0..<info.count {
      let a = rc_sample(g, j)
      let b = rc_sample(g, j + 1)
      func road(_ t: RCRoad, _ d: Float, _ height: Float = 0) -> V {
        v(t.center) + v(t.right) * d + v(t.normal) * height
      }
      func strip(_ l: Float, _ r: Float, _ y: Float, _ color: Int) {
        m.quad(road(a, l, y), road(a, r, y), road(b, r, y), road(b, l, y), color)
      }
      m.mat = k == 0 ? 8 : 9
      strip(-h, h, 0, surface)
      m.mat = 0
      for s in sides {
        let d = s * h
        let color = Int(a.s * 1.5) % 2 == 0 ? theme : 0xe9eef0
        strip(d - s * 0.092, d - s * 0.069, 0.002, 0xebe8da)
        if abs(a.curve) > 0.1 && s * a.curve > 0 || a.jump > 0.026 {
          strip(d - s * 0.203, d - s * 0.094, 0.003, color)
        }
        let u = road(a, d)
        let w = road(b, d)
        let x = road(a, d, 0.088)
        let y = road(b, d, 0.088)
        m.quad(u, w, y, x, color)
        strip(d, d + s * 0.072, 0.088, color)
        let lowA = road(a, d + s * 0.072, -0.06)
        let lowB = road(b, d + s * 0.072, -0.06)
        m.quad(road(a, d + s * 0.072, 0.088), road(b, d + s * 0.072, 0.088), lowB, lowA, 0x273243)
        if a.bank < 0.17 {
          m.quad(lowA, lowB, V(lowB.x, base, lowB.z), V(lowA.x, base, lowA.z), 0x273243)
        }
        if j % 33 == 0 && abs(a.curve) > 0.11 && s * a.curve < 0 {
          let p = road(a, d + s * 0.11, 0.1)
          m.tube(p, p + Y * 0.32, 0.018, alloy, 5)
          m.block(p + Y * 0.27, v(a.forward) * 0.31, Y * 0.12, v(a.right) * 0.012, carbon)
          for sign in sides {
            let r = v(a.forward) * 0.078
            let z = p + Y * 0.27 + Y * sign * 0.044 - v(a.right) * s * 0.02
            m.block(z, r - Y * sign * 0.047, Y * 0.019, v(a.right) * 0.006, theme)
          }
        }
      }
      if a.s > 2.91 && a.s < 3.095 {
        for n in 0..<24 {
          let d = Float(n) * h / 12 - h
          strip(d, d + h / 12, 0.004, (n + Int(a.s > 3 ? 1 : 0)) % 2 == 0 ? 0xf4f5ea : 0x121925)
        }
      }
      if a.s > 0.8 && a.s < 3 && Int(a.s * 9) % 7 < 3 {
        for s in sides { strip(0.5 * s, 0.52 * s, 0.003, 0xd8ddd6) }
      }
      if a.jump > 0.021 && j % 12 < 2 {
        for s in sides {
          strip(s * 0.4, s * 0.73, 0.004, theme)
        }
      }
    }
    let line = rc_road(g, 3)
    for s in sides {
      let p = v(line.center) + v(line.right) * s * (h + 0.12)
      m.box(p + Y * 0.078, V(0.14, 0.156, 0.14), carbon)
      m.box(p + Y * 0.15, V(0.15, 0.022, 0.15), theme)
    }
    if k == 0 {
      for i in 0..<106 {
        let angle = Float(i) * 2.39996
        let r: Float = 25 + Float(i % 7) * 1.45
        let a = V(r * cos(angle), base, r * sin(angle))
        m.tube(a, a + Y * (4 + Float(i % 5)), 5.4, i % 2 == 0 ? 0xaa8062 : 0xb68863, 7, 0.51)
        if i % 3 == 1 {
          let p = a * 0.81
          m.tube(p, p + Y * 1.7, 0.07, 0x795945)
          m.tube(p + Y * 0.72, p + Y * 3.4, 1.1, 0x537156, 9, 0.07)
        }
      }
    }
    let x: Float = k == 0 ? 19 : 14
    let z: Float = k == 0 ? 13 : 10.5
    for j in 0..<4 {
      let side: Float = j % 2 == 0 ? 1 : -1
      let tangent = j < 2 ? X : Z
      let out = j < 2 ? Z * side : X * side
      let span = j < 2 ? x : z
      let wall = out * (j < 2 ? z : x)
      if k > 0 {
        m.block(wall + Y * 2, tangent * span, Y * 4, out * 0.08, 0x435063)
        m.block(wall + Y * 1.6, tangent * span, Y * 0.18, out * 0.091, theme)
      }
      for i in stride(from: -span, through: span, by: 2.5) {
        let p = wall + tangent * i
        m.block(p, tangent * 1.19, out * 0.14, Y * 0.52, Int(i * 2) % 3 == 0 ? theme : 0x1b2331)
        if k > 0 {
          m.box(p + Y * 2, V(0.25, 6, 0.25), 0x222c3a)
          m.mat = 7
          m.block(p + Y * 3 - out * 0.1, tangent * 1.03, Y * 0.6, out * 0.036, 0xccdfec)
          m.mat = 0
        }
      }
    }
    if k > 0 && roof {
      m.box(V(0, 5.5, 0), V(35, 0.12, 24), carbon)
      for j in -4...4 {
        m.box(V(Float(j) * 3, 5.1, 0), V(0.15, 0.3, 21), 0x566274)
        for i in -3...3 {
          m.mat = 7
          m.box(V(Float(j) * 3, 4.89, Float(i) * 3), V(0.18, 0.04, 2.1), 0xfff9e9)
          m.mat = 0
        }
      }
    }
    return m
  }
}
