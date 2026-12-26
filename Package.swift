// swift-tools-version: 5.9
import PackageDescription
// The Windows session smoke tests require the same native image decoder
// as the workspace. Playgrounds on Apple platforms uses ImageIO directly.
var engineDependencies: [Target.Dependency] = ["GModLua", "PADSourceRuntime", "PADIVP"]
var imageTargets: [Target] = []
#if os(Windows)
engineDependencies.append("GModImageDecode")
imageTargets.append(.target(name: "GModImageDecode", publicHeadersPath: "include",
                            linkerSettings: [.linkedLibrary("ole32"), .linkedLibrary("windowscodecs")]))
#endif

// Source 5198d80 and its matching IVP submodule are both required by this snapshot.
let package = Package(
    name: "GarrysPAD",
    platforms: [.iOS(.v16)],
    products: [.library(name: "GModApp", targets: ["GModApp"])],
    targets: imageTargets + [
        .target(name: "PADSourceRuntime", exclude: ["Private"], publicHeadersPath: "include"),
        .target(
            name: "PADIVP",
            path: "Sources/PADIVP",
            exclude: ["Private"],
            publicHeadersPath: "include",
            cxxSettings: [
                "ivp_physics", "ivp_collision", "ivp_compact_builder", "ivp_intern",
                "ivp_surface_manager", "ivp_controller", "ivp_utility", "havana",
                "havana/havok", "havana/havok/hk_base", "havana/havok/hk_math"
            ].map { .headerSearchPath("Private/" + $0) }
        ),
        .target(name: "GModLua"),
        .target(name: "GModGameAssets", resources: [
            .copy("Resources/ClientContent"),
            .copy("Resources/Maps"),
            .copy("Resources/GModClientContentManifest.json"),
            .copy("Resources/GModGameAssetManifest.json"),
            .copy("Resources/GModSourceMaterialAllowlist.json")
        ]),
        .target(name: "GModEngine", dependencies: engineDependencies,
                resources: [.copy("Resources/Lua51Tests")],
                linkerSettings: [
                    .linkedLibrary("sqlite3"), .linkedFramework("CoreFoundation"),
                    .linkedFramework("CoreGraphics"), .linkedFramework("ImageIO")
                ]),
        .target(name: "GModGameSession", dependencies: ["GModEngine", "GModGameAssets", "GModLua"]),
        .target(name: "GModMetal", dependencies: ["GModEngine"],
                linkerSettings: [.linkedFramework("CoreGraphics"), .linkedFramework("CoreText")]),
        .target(name: "GModApp",
                dependencies: ["GModEngine", "GModLua", "GModMetal", "GModGameAssets", "GModGameSession"],
                resources: [.process("Resources")],
                linkerSettings: [.linkedFramework("CoreGraphics"), .linkedFramework("CoreText")])
    ],
    cxxLanguageStandard: .cxx14
)
