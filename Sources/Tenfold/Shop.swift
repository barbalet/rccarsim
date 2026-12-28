import AppKit
import RCPhysics

extension HUD {
  func shop(_ left: CGFloat, _ y: CGFloat) {
    let g = game
    let x = left + 12
    let spare = g.garage && g.buySpare
    let amber = 0xffad60
    text("\(rc_credits(g.sim)) cr", x, y, 17, lime, .bold, true)
    text(
      g.shopNotice.isEmpty
        ? (g.needed == 0 ? "Earn 25 cr per lap" : "\(g.needed.nonzeroBitCount) needed")
        : g.shopNotice, x + 285, y + 2, 13, g.needed == 0 ? sub : amber, .semibold, false, 1)
    for j in 0..<4 {
      button(
        parts[j] + (g.damaged(j) ? "  !" : ""), rect(x + CGFloat(j * 73), y + 29, 66, 29),
        j == g.pitCorner
      ) {
        g.pitCorner = j
        g.shopNotice = ""
      }
    }
    if g.garage {
      for k in 0...1 {
        button(
          k == 0 ? "Fit to car" : "Buy spare", rect(x + CGFloat(k * 146), y + 66, 139, 29),
          spare == (k == 1)
        ) {
          g.buySpare = k == 1
          g.shopNotice = ""
        }
      }
    } else {
      text("Service resumes when all parts are fitted.", x, y + 73, 13, white)
    }
    tag("PART", x, y + 107)
    tag("PLASTIC", x + 122, y + 107)
    tag("ALUMINUM", x + 209, y + 107, 0x68c9ff)
    for (k, title) in (componentNames + ["Wheel", "Body shell"]).enumerated() {
      let p = rc_part(g.sim, Int32(g.car), Int32(g.pitCorner), Int32(k))
      let row = y + CGFloat(127 + 41 * k)
      let broken = p.broken != 0
      text(title, x, row + 1, 13, broken ? amber : white, .semibold)
      let stock = String(p.nylon) + (k < 4 ? " / " + String(p.alloy) : "")
      text(
        (broken ? "BROKEN  " : "Stock  ") + stock, x, row + 18, 10, broken ? amber : sub, .medium,
        true)
      for material in 0...(k < 4 ? 1 : 0) {
        let alloy = material != 0
        let cost = alloy ? p.upgrade : p.price
        let held = alloy ? p.alloy : p.nylon
        let r = rect(x + 106 + CGFloat(material * 91), row, k < 4 ? 86 : 177, 33)
        let fitted = p.fitted == material && !broken
        if !spare && (fitted || (!g.garage && !broken)) {
          text(
            fitted ? "Fitted" : "—", r.midX, row + 8, 13,
            fitted ? (alloy ? 0x68c9ff : lime) : faint, .semibold, false, 0.5)
        } else {
          let label = !spare && held > 0 ? "Use 1" : "\(cost) cr"
          button(label, r) { g.trade(k, alloy) }
        }
      }
    }
    tag("STOCK    /    PLASTIC  •  ALUMINUM", x, y + 379)
    text("Matching spares fit automatically in the pit.", x, y + 397, 12, sub)
    text("Plastic repairs can go on account.", x, y + 414, 12, sub)
  }
}
