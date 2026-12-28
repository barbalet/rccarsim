import AppKit

if let i = CommandLine.arguments.firstIndex(of: "--breakaway") {
  _ = NSApplication.shared
  let output = URL(fileURLWithPath: CommandLine.arguments[i + 1], isDirectory: true)
  try Capture().breakawayReview(output, movies: CommandLine.arguments.contains("--movies"))
} else if let i = CommandLine.arguments.firstIndex(of: "--damage") {
  _ = NSApplication.shared
  let output = URL(fileURLWithPath: CommandLine.arguments[i + 1], isDirectory: true)
  try Capture().damageReview(output, movies: CommandLine.arguments.contains("--movies"))
} else if let i = CommandLine.arguments.firstIndex(of: "--inspect") {
  _ = NSApplication.shared
  let output = URL(fileURLWithPath: CommandLine.arguments[i + 1], isDirectory: true)
  let input = output.appendingPathComponent("Crossings.json")
  let faults = try JSONDecoder().decode([MeshFault].self, from: Data(contentsOf: input))
  let review = Capture()
  try review.collisionReview(
    output, faults: faults, reference: CommandLine.arguments.contains("--reference"))
  if !faults.isEmpty && !CommandLine.arguments.contains("--reference") {
    try review.collisionReview(output, faults: [])
  }
} else if let i = CommandLine.arguments.firstIndex(of: "--mesh-audit") {
  let file = CommandLine.arguments.dropFirst(i + 1).first.map { URL(fileURLWithPath: $0) }
  let model =
    CommandLine.arguments.firstIndex(of: "--model").flatMap { Int(CommandLine.arguments[$0 + 1]) }
    ?? 0
  exit(auditRaceMeshes(output: file, model: model) ? 0 : 1)
} else if let i = CommandLine.arguments.firstIndex(of: "--web") {
  try webAssets(CommandLine.arguments[i + 1])
} else if let i = CommandLine.arguments.firstIndex(of: "--export") {
  _ = NSApplication.shared
  exportReview(
    path: CommandLine.arguments[i + 1], movies: CommandLine.arguments.contains("--movies"))
} else {
  let app = NSApplication.shared
  let delegate = App()
  app.setActivationPolicy(.regular)
  app.delegate = delegate
  app.run()
}
