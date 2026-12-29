import AppKit
import GameController
import MetalKit
import RCPhysics

final class Overlay: NSView {
  let hud: HUD
  var keys = Set<UInt16>()
  var seeking = false, rotating = false
  var game: Session { hud.game }
  init(_ g: Session) {
    hud = HUD(g)
    super.init(frame: .zero)
    wantsLayer = true
  }
  required init?(coder: NSCoder) { fatalError() }
  override var isFlipped: Bool { true }
  override var acceptsFirstResponder: Bool { true }
  override func draw(_ dirtyRect: NSRect) { hud.draw(bounds.size) }
  func input() -> RCInput {
    var ctl = RCInput()
    if keys.contains(13) || keys.contains(126) { ctl.power = 1 }
    if keys.contains(1) || keys.contains(125) { ctl.power = -0.55 }
    if keys.contains(0) || keys.contains(123) { ctl.steer = -1 }
    if keys.contains(2) || keys.contains(124) { ctl.steer = 1 }
    if let pad = GCController.controllers().first?.extendedGamepad {
      if abs(pad.leftThumbstick.xAxis.value) > 0.06 { ctl.steer = pad.leftThumbstick.xAxis.value }
      ctl.power = max(ctl.power, pad.rightTrigger.value)
      ctl.brake = pad.leftTrigger.value
    }
    if keys.contains(49) {
      ctl.brake = 1
      ctl.power = 0
    }
    return ctl
  }
  override func keyDown(with e: NSEvent) {
    let g = game
    let k = e.keyCode
    keys.insert(k)
    if e.isARepeat && k != 123 && k != 124 { return }
    if k == 53 {
      if g.garage {
        g.setup = false
        g.bodyOff = false
        g.revision += 1
      } else {
        g.enter(false)
      }
    } else if g.garage {
      switch k {
      case 37: g.startHundred()
      case 36: g.enter(true)
      case 11:
        g.bodyOff.toggle()
        g.revision += 1
      case 123, 124:
        g.car = (g.car + (k == 123 ? 11 : 1)) % 12
        g.prepare()
      case 18, 19, 20:
        g.region = Int(k - 18)
        g.prepare()
      default: break
      }
    } else if g.liveHundred {
      switch k {
      case 35, 49: g.paused.toggle()
      case 15: g.startHundred()
      case 48: g.changeDriver(e.modifierFlags.contains(.shift) ? -1 : 1)
      case 123: g.changeDriver(-1)
      case 124: g.changeDriver(1)
      case 18: g.followLeader()
      case 4: g.hud.toggle()
      case 8: g.camera = (g.camera + 1) % cameraNames.count
      case 1: g.speed = g.speed == 1 ? 0.25 : g.speed == 0.25 ? 0.05 : 1
      case 47:
        g.paused = true
        g.advanceHundred(0, single: true)
      default: break
      }
    } else {
      switch k {
      case 11:
        g.bodyOff.toggle()
        g.revision += 1
      case 3: if g.review { g.debrisReplay() }
      case 2: if g.review { g.damageReplay() }
      case 8:
        g.damageCorner = nil
        g.impact = nil
        g.showcase = false
        g.speed = 1
        g.camera = (g.camera + 1) % cameraNames.count
        g.revision += 1
      case 4: g.hud.toggle()
      case 17: g.assist.toggle()
      case 35: g.paused.toggle()
      case 15: if g.review { g.seek(0) } else { rc_recover(g.sim, 0) }
      case 34: if g.review { g.wheelReplay() }
      case 48:
        if g.review {
          g.showcase = false
          g.impact = nil
          g.damageCorner = nil
          g.focus = (g.focus + 1) % g.frame.field.count
        }
      case 49: if g.review { g.paused.toggle() }
      case 123, 124:
        if g.review {
          g.seek(
            g.playhead + (k == 123 ? -1 : 1) * (e.modifierFlags.contains(.shift) ? 1 / 600.0 : 1))
        }
      default: break
      }
    }
    needsDisplay = true
  }
  override func keyUp(with event: NSEvent) { keys.remove(event.keyCode) }
  private func point(_ e: NSEvent) -> CGPoint {
    let p = convert(e.locationInWindow, from: nil)
    return CGPoint(x: p.x / hud.scale, y: p.y / hud.scale)
  }
  override func mouseMoved(with e: NSEvent) {
    hud.pointer = point(e)
    needsDisplay = true
  }
  override func mouseDown(with e: NSEvent) {
    let p = point(e)
    if game.review && hud.bar.insetBy(dx: -5, dy: -12).contains(p) {
      seeking = true
      mouseDragged(with: e)
      return
    }
    if let hit = hud.hits.last(where: { $0.rect.contains(p) }) {
      hit.action()
      needsDisplay = true
    } else {
      rotating = game.garage
    }
  }
  override func mouseDragged(with e: NSEvent) {
    if seeking {
      game.showcase = false
      game.impact = nil
      game.seek((point(e).x - hud.bar.minX) / hud.bar.width * game.duration)
    }
    if rotating {
      game.angle += Float(e.deltaX) * 0.009
      game.elevation = min(1.49, max(0.085, game.elevation + Float(e.deltaY) * 0.008))
    }
    needsDisplay = true
  }
  override func mouseUp(with e: NSEvent) {
    seeking = false
    rotating = false
  }
  override func scrollWheel(with e: NSEvent) {
    if game.garage {
      game.zoom = max(0.67, min(1.46, game.zoom - Float(e.scrollingDeltaY) * 0.009))
    }
  }
}
final class App: NSObject, NSApplicationDelegate, MTKViewDelegate, NSWindowDelegate {
  let game = Session(persistent: true), renderer = Renderer()
  lazy var overlay = Overlay(game)
  var window: NSWindow!
  var previous = CACurrentMediaTime()
  func applicationDidFinishLaunching(_ notification: Notification) {
    let available = NSScreen.main!.visibleFrame.size
    let w = min(1440, available.width - 40)
    let h = min(870, available.height - 55)
    let r = NSRect(x: 0, y: 0, width: w, height: h)
    window = NSWindow(
      contentRect: r, styleMask: [.titled, .closable, .miniaturizable, .resizable],
      backing: .buffered, defer: false)
    window.title = "Tenfold  •  1/10 RC Simulator"
    window.appearance = NSAppearance(named: .darkAqua)
    window.contentMinSize = NSSize(width: 930, height: 570)
    overlay.hud.renderer = renderer
    let root = NSView(frame: r)
    root.wantsLayer = true
    let view = MTKView(frame: r, device: renderer.device)
    view.sampleCount = renderer.samples
    view.depthStencilPixelFormat = .depth32Float
    view.delegate = self
    view.preferredFramesPerSecond = 60
    for item: NSView in [view, overlay] {
      item.frame = r
      item.autoresizingMask = [.width, .height]
      root.addSubview(item)
    }
    window.contentView = root
    window.delegate = self
    window.acceptsMouseMovedEvents = true
    window.center()
    window.makeKeyAndOrderFront(nil)
    window.makeFirstResponder(overlay)
    NSApp.activate(ignoringOtherApps: true)
    let menu = NSMenu()
    let main = NSMenuItem()
    menu.addItem(main)
    let file = NSMenu()
    file.addItem(
      withTitle: "Quit Tenfold", action: #selector(NSApplication.terminate(_:)), keyEquivalent: "q")
    main.submenu = file
    NSApp.mainMenu = menu
    if CommandLine.arguments.contains("--live-hundred") {
      game.startHundred()
    }
    if CommandLine.arguments.contains("--impacts") {
      window.title = "Tenfold  •  Rigid shells and wheels  /  Impact review"
      game.startShowcase()
    }
    if CommandLine.arguments.contains("--watch") {
      game.region = 1
      game.enter(true)
      game.camera = 4
      game.focus = 4
    }
  }
  func windowDidResignKey(_ notification: Notification) {
    overlay.keys.removeAll()
    if !game.garage && !game.review && !game.liveHundred { game.paused = true }
  }
  func applicationShouldTerminateAfterLastWindowClosed(_ sender: NSApplication) -> Bool { true }
  func mtkView(_ view: MTKView, drawableSizeWillChange size: CGSize) { overlay.needsDisplay = true }
  func draw(in view: MTKView) {
    let now = CACurrentMediaTime()
    game.update(min(0.1, now - previous), overlay.input())
    previous = now
    guard let pass = view.currentRenderPassDescriptor, let drawable = view.currentDrawable else {
      return
    }
    renderer.render(game, pass, view.drawableSize, drawable)
    if !game.garage { overlay.needsDisplay = true }
  }
}
