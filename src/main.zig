const std = @import("std");

const args_mod = @import("args.zig");
const host_paths = @import("host_paths.zig");
const Config = @import("config.zig").Config;
const Session = @import("session.zig").Session;
const DebugUI = @import("debug_ui/DebugUI.zig");
const MainWindow = @import("ui/MainWindow.zig").MainWindow;
const Settings = @import("ui/Settings.zig");

const Args = args_mod.Args;

pub fn logFn(
    comptime message_level: std.log.Level,
    comptime scope: @EnumLiteral(),
    comptime format: []const u8,
    args: anytype,
) void {
    const level_str = switch (message_level) {
        .err => "ERROR",
        .warn => "WARN",
        .info => "INFO",
        .debug => "DEBUG",
    };

    var buf: [4096]u8 = undefined;
    const stderr = std.debug.lockStderr(&buf);
    defer std.debug.unlockStderr();

    const prefix = std.fmt.comptimePrint("{s}({s}): ", .{ level_str, @tagName(scope) });
    stderr.file_writer.interface.print(prefix ++ format ++ "\n", args) catch {};
}

pub const std_options = std.Options{
    .logFn = logFn,
    .log_level = .info,
    .log_scope_levels = &[_]std.log.ScopeLevel{
        // .{ .scope = .spu, .level = .debug },
        // .{ .scope = .cdrom, .level = .debug },
        // .{ .scope = .cue, .level = .debug },
        // .{ .scope = .mem, .level = .debug },
        // .{ .scope = .timer, .level = .debug },
        // .{ .scope = .gte, .level = .debug },
        // .{ .scope = .gpu, .level = .debug },
        // .{ .scope = .dma, .level = .debug },
        // .{ .scope = .mdec, .level = .debug },
        // .{ .scope = .joy, .level = .debug },
    },
};

const banner_text =
    \\
    \\              ____  ______  __
    \\  _ __  _   _|  _ \/ ___\ \/ /
    \\ | '_ \| | | | |_) \___ \\  /
    \\ | | | | |_| |  __/ ___) /  \
    \\ |_| |_|\__,_|_|   |____/_/\_\   PlayStation Emulator
    \\
    \\
;

fn printBanner(io: std.Io) void {
    var buf: [1024]u8 = undefined;
    var writer = std.Io.File.stdout().writer(io, &buf);
    _ = writer.interface.write(banner_text) catch 0;
    writer.interface.flush() catch {};
}

fn runDebugLoop(allocator: std.mem.Allocator, io: std.Io, session: *Session, args: Args) !void {
    session.loadInitialMedia(args.cd_image_path, args.exe_path) catch {
        std.process.exit(1);
    };

    const debug_ui = DebugUI.init(allocator, session.cpu, session.bus);
    defer debug_ui.deinit();

    // load/save needs opengl to be initialized for proper vram sync
    session.loadResumeState();

    while (debug_ui.is_running) {
        const paused = debug_ui.cpu_view.paused and !debug_ui.cpu_view.step_requested;
        session.audio.setPaused(paused);

        if (paused) {
            debug_ui.updatePaused();
        } else {
            if (debug_ui.cpu_view.step_requested) {
                debug_ui.cpu_view.step_requested = false;
                debug_ui.cpu_view.paused = true;
            }

            session.bus.tick();

            if (session.bus.breakpoint) {
                std.log.info("breakpoint hit at PC={x}", .{session.cpu.pc});
                debug_ui.cpu_view.paused = true;
                session.bus.breakpoint = false;
            }

            if (session.gpu.consumeFrameReady()) {
                debug_ui.update(io);
            }
        }
    }

    session.saveResumeState();
}

pub fn main(init: std.process.Init) !void {
    const allocator = init.gpa;
    const io = init.io;

    host_paths.init(allocator, io, init.environ_map, Args.hasPortableFlag(allocator, init.minimal.args));
    defer host_paths.deinit(io);

    var args = Args.parse(allocator, io, init.minimal.args) catch {
        Args.printHelp(io);
        std.process.exit(1);
    };
    defer args.deinit();

    const config = Config.init(allocator, io, host_paths.config_path);
    defer config.deinit();

    printBanner(io);

    var settings = Settings.Values.fromConfig(config);
    settings.applyArgs(args);

    const session = try Session.init(allocator, io, settings);
    defer session.deinit();

    if (args.debug) {
        try runDebugLoop(allocator, io, session, args);
        return;
    }

    const win = MainWindow.init(allocator, io, config, settings, session.gpu, session.sio0);
    defer win.deinit();

    if (args.uncapped) win.setUncapped(true);
    if (args.cd_image_path.len != 0) {
        session.openGame(args.cd_image_path, win);
    } else if (args.exe_path.len != 0) {
        session.openGame(args.exe_path, win);
    }

    var buf: [1024]u8 = undefined;
    var stdout = std.Io.File.stdout().writer(io, &buf);
    session.cpu.tty = &stdout.interface;

    while (win.is_running) {
        const emulating = win.isEmulating();
        session.audio.setPaused(!emulating);

        if (emulating) {
            session.bus.tick();
            if (session.gpu.consumeFrameReady()) {
                win.update();
            }
        } else {
            win.updateIdle();
        }

        while (win.consumeAction()) |action| {
            defer action.deinit(allocator);
            switch (action) {
                .open_game => |path| session.openGame(path, win),
                .boot_bios => session.bootBios(win),
                .close_game => session.closeGame(win),
                .reset => session.reset(),
                .toggle_mute => {
                    session.audio.toggleMuted();
                    win.setMuted(session.audio.muted);
                },
                .apply_settings => |values| session.applySettings(values, win),
            }
        }
    }

    session.saveResumeState();
}
