// swift-tools-version: 5.10
import PackageDescription

let package = Package(
  name: "Tenfold", platforms: [.macOS(.v14)],
  targets: [
    .target(name: "RCPhysics", cSettings: [.unsafeFlags(["-O2"])]),
    .executableTarget(
      name: "Tenfold", dependencies: ["RCPhysics"], resources: [.copy("Finish.metal")]),
    .testTarget(name: "RCPhysicsTests", dependencies: ["RCPhysics"]),
  ])
