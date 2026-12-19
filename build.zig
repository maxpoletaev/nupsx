const std = @import("std");
const manifest = @import("build.zig.zon");

pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{});

    const zglfw = b.dependency("zglfw", .{ .target = target, .optimize = optimize });
    const zgui = b.dependency("zgui", .{ .target = target, .optimize = optimize, .backend = .glfw_opengl3 });
    const zaudio = b.dependency("zaudio", .{ .target = target, .optimize = optimize });
    const zopengl = b.dependency("zopengl", .{});

    const options = b.addOptions();
    options.addOption(bool, "uncapped", b.option(bool, "uncapped", "Run uncapped (no audio/video sync)") orelse false);
    options.addOption(bool, "tty", b.option(bool, "tty", "Enable TTY output") orelse false);

    const nupsx_mod = b.createModule(.{
        .root_source_file = b.path("src/main.zig"),
        .target = target,
        .optimize = optimize,
        .omit_frame_pointer = false,
        .error_tracing = true,
        .strip = optimize != .debug,
    });
    nupsx_mod.addOptions("build_options", options);
    nupsx_mod.addAnonymousImport("openbios.bin", .{ .root_source_file = b.path("bios/openbios.bin") });
    nupsx_mod.addImport("zglfw", zglfw.module("root"));
    nupsx_mod.addImport("zopengl", zopengl.module("root"));
    nupsx_mod.addImport("zgui", zgui.module("root"));
    nupsx_mod.addImport("zaudio", zaudio.module("root"));

    const imgui = zgui.artifact("imgui");
    imgui.root_module.addCMacro("GLFW_INCLUDE_NONE", "1");

    const nupsx_exe = b.addExecutable(.{
        .name = "nupsx",
        .root_module = nupsx_mod,
    });
    switch (target.result.os.tag) {
        .windows => {
            if (optimize != .debug) {
                nupsx_exe.subsystem = .windows;
            }
            const version = std.SemanticVersion.parse(manifest.version) catch unreachable;
            nupsx_mod.addWin32ResourceFile(.{
                .file = b.path("windows/nupsx.rc"),
                .flags = &.{
                    b.fmt("/DVER_MAJOR={d}", .{version.major}),
                    b.fmt("/DVER_MINOR={d}", .{version.minor}),
                    b.fmt("/DVER_PATCH={d}", .{version.patch}),
                    b.fmt("/DVER_STR=\"{s}\"", .{manifest.version}),
                },
            });
            if (target.result.cpu.arch.isX86()) {
                if (target.result.abi.isGnu() or target.result.abi.isMusl()) {
                    if (b.lazyDependency("system_sdk", .{})) |system_sdk| {
                        nupsx_mod.addLibraryPath(system_sdk.path("windows/lib/x86_64-windows-gnu"));
                    }
                }
            }
        },
        .macos => {
            if (b.lazyDependency("system_sdk", .{})) |system_sdk| {
                nupsx_mod.addLibraryPath(system_sdk.path("macos12/usr/lib"));
                nupsx_mod.addFrameworkPath(system_sdk.path("macos12/System/Library/Frameworks"));
                imgui.root_module.addFrameworkPath(system_sdk.path("macos12/System/Library/Frameworks"));
                imgui.root_module.addSystemIncludePath(system_sdk.path("macos12/usr/include"));
            }
        },
        .linux => {
            if (target.result.cpu.arch.isX86()) {
                if (b.lazyDependency("system_sdk", .{})) |system_sdk| {
                    nupsx_mod.addLibraryPath(system_sdk.path("linux/lib/x86_64-linux-gnu"));
                }
            } else if (target.result.cpu.arch == .aarch64) {
                if (b.lazyDependency("system_sdk", .{})) |system_sdk| {
                    nupsx_mod.addLibraryPath(system_sdk.path("linux/lib/aarch64-linux-gnu"));
                }
            }
        },
        else => {},
    }
    nupsx_mod.linkLibrary(imgui);
    nupsx_mod.linkLibrary(zglfw.artifact("glfw"));
    nupsx_mod.linkLibrary(zaudio.artifact("miniaudio"));
    b.installArtifact(nupsx_exe);

    // run
    {
        const run_cmd = b.addRunArtifact(nupsx_exe);
        run_cmd.step.dependOn(b.getInstallStep());

        run_cmd.addPassthruArgs();

        const run_step = b.step("run", "Run the app");
        run_step.dependOn(&run_cmd.step);
    }

    // test
    {
        const exe_unit_tests = b.addTest(.{
            .root_module = nupsx_mod,
        });
        const run_exe_unit_tests = b.addRunArtifact(exe_unit_tests);
        const test_step = b.step("test", "Run unit tests");
        test_step.dependOn(&run_exe_unit_tests.step);
    }

    // check (required for zls)
    // see: https://zigtools.org/zls/guides/build-on-save/
    {
        const check_exe = b.addExecutable(.{
            .name = "nupsx_check",
            .root_module = nupsx_mod,
        });
        const check = b.step("check", "Check if foo compiles");
        check.dependOn(&check_exe.step);
    }

    // wasm build
    {
        const wasm_mod = b.createModule(.{
            .root_source_file = b.path("src/wasm.zig"),
            .target = b.resolveTargetQuery(.{ .cpu_arch = .wasm32, .os_tag = .freestanding }),
            .optimize = .small,
        });
        wasm_mod.addOptions("build_options", options);
        wasm_mod.addAnonymousImport("openbios.bin", .{ .root_source_file = b.path("bios/openbios.bin") });

        var wasm_exe = b.addExecutable(.{
            .name = "nupsx",
            .root_module = wasm_mod,
        });
        wasm_exe.rdynamic = true;
        wasm_exe.entry = .disabled;

        const dest_dir = "../web"; // relative to prefix dir (zig-out)
        const wasm_step = b.step("wasm", "Build WebAssembly module");
        const wasm_install = b.addInstallArtifact(wasm_exe, .{
            .dest_dir = .{ .override = .{ .custom = dest_dir } },
        });
        wasm_step.dependOn(&wasm_install.step);
    }
}
