const std = @import("std");
const zaudio = @import("zaudio");

const args_mod = @import("args.zig");
const consts = @import("consts.zig");
const mem_mod = @import("mem.zig");
const timer_mod = @import("timer.zig");
const disasm_mod = @import("disasm.zig");
const gpu_mod = @import("gpu.zig");
const cdrom_mod = @import("cdrom.zig");
const spu_mod = @import("spu.zig");
const sio0_mod = @import("sio0.zig");
const sio1_mod = @import("sio1.zig");
const memcard_mod = @import("memcard.zig");

const CPU = @import("cpu.zig").CPU;
const DMA = @import("dma.zig").DMA;
const MDEC = @import("mdec.zig").MDEC;
const DebugUI = @import("debug_ui/DebugUI.zig");
const Args = @import("args.zig").Args;
const UI = @import("ui.zig").UI;
const exe = @import("exe.zig");
const LauncherUI = @import("launcher/LauncherUI.zig");
const host_paths = @import("host_paths.zig");
const state = @import("state.zig");
const renderer_mod = @import("renderer.zig");
const SoftwareRenderer = @import("renderer_sw.zig").SoftwareRenderer;
const ThreadedRenderer = @import("renderer_sw.zig").ThreadedRenderer;
const GLRenderer = @import("renderer_gl.zig").GLRenderer;
const VertexCache = @import("pgxp.zig").VertexCache;

const Bus = mem_mod.Bus;
const BIOS = mem_mod.BIOS;
const RAM = mem_mod.RAM;
const Scratchpad = mem_mod.Scratchpad;
const GPU = gpu_mod.GPU;
const Disasm = disasm_mod.Disasm;
const GPUEvent = gpu_mod.GPUEvent;
const Timers = timer_mod.Timers;
const CDROM = cdrom_mod.CDROM;
const Disc = cdrom_mod.Disc;
const SPU = spu_mod.SPU;
const SIO0 = sio0_mod.SIO0;
const SIO1 = sio1_mod.SIO1;
const MemoryCard = memcard_mod.MemoryCard;

const openbios_rom = @embedFile("openbios.bin");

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

const Audio = struct {
    allocator: std.mem.Allocator,
    device: *zaudio.Device,
    bus: *Bus,
    muted: bool = false,

    pub fn init(allocator: std.mem.Allocator, bus: *Bus) *@This() {
        zaudio.init(allocator);

        const self = allocator.create(Audio) catch unreachable;

        self.* = .{
            .allocator = allocator,
            .device = undefined,
            .bus = bus,
        };

        var config = zaudio.Device.Config.init(.playback);
        config.playback.format = .signed16;
        config.playback.channels = 2;
        config.data_callback = callback;
        config.sample_rate = 44100;
        config.user_data = self;

        const device = zaudio.Device.create(null, config) catch |err| {
            std.debug.panic("failed to create audio device: {}", .{err});
        };
        self.device = device;

        device.start() catch |err| {
            std.debug.panic("failed to start audio device: {}", .{err});
        };

        return self;
    }

    pub fn deinit(self: *@This()) void {
        self.device.stop() catch {};
        self.device.destroy();
        self.allocator.destroy(self);
        zaudio.deinit();
    }

    pub fn setMuted(self: *@This(), muted: bool) void {
        self.device.setMasterVolume(if (muted) 0.0 else 1.0) catch |err| {
            std.log.err("failed to set audio master volume: {}", .{err});
            return;
        };
        self.muted = muted;
    }

    pub fn toggleMuted(self: *@This()) void {
        self.setMuted(!self.muted);
    }

    fn callback(
        device: *zaudio.Device,
        output: ?*anyopaque,
        input: ?*const anyopaque,
        frame_count: u32,
    ) callconv(.c) void {
        _ = input;

        const self: *@This() = @ptrCast(@alignCast(device.getUserData()));
        const buf: [*]i16 = @ptrCast(@alignCast(output.?));

        for (0..frame_count) |i| {
            const sample = self.bus.audio_stream.pop();
            buf[i * 2 + 0] = sample[0];
            buf[i * 2 + 1] = sample[1];
        }
    }
};

fn createRenderer(allocator: std.mem.Allocator, io: std.Io, args: Args, vram: *align(16) [consts.vram_size]u16) renderer_mod.Renderer {
    const r = switch (args.renderer) {
        .software => SoftwareRenderer.init(allocator, vram, args.upscale).renderer(),
        .threaded => ThreadedRenderer.init(allocator, io, vram, args.upscale).renderer(),
        .opengl => GLRenderer.init(allocator, vram, args.upscale).renderer(),
    };
    std.log.info("using renderer: {s} (upscale={})", .{ @tagName(args.renderer), args.upscale });
    return r;
}

fn getArgs(allocator: std.mem.Allocator, io: std.Io, proc_args: std.process.Args) Args {
    if (Args.hasExplicitArgs(allocator, proc_args)) {
        return Args.parse(allocator, io, proc_args) catch {
            Args.printHelp(io);
            std.process.exit(1);
        };
    } else {
        std.log.info("no cli arguments provided, starting the launcher", .{});
        const launcher = LauncherUI.init(allocator, io);
        defer launcher.deinit();

        return launcher.run() orelse {
            std.log.info("launcher closed without input", .{});
            std.process.exit(0);
        };
    }
}

fn loadExe(allocator: std.mem.Allocator, io: std.Io, path: []const u8, bus: *Bus) !void {
    const cpu = bus.dev.cpu;
    while (cpu.pc != exe.exe_start_addr) {
        cpu.tickOnce();
    }
    std.log.info("loading exe file: {s}", .{path});
    try exe.loadExe(allocator, io, path, cpu, bus);
}

fn resetPsx(allocator: std.mem.Allocator, io: std.Io, bus: *Bus, exe_path: []const u8) void {
    std.log.info("resetting console", .{});
    bus.reset();

    if (exe_path.len != 0) {
        loadExe(allocator, io, exe_path, bus) catch |err| {
            std.log.err("failed to reload exe file: {}", .{err});
        };
    }
}

fn getResumePath(allocator: std.mem.Allocator, args: Args) ?[]const u8 {
    if (args.no_resume) return null;
    if (args.cd_image_path.len != 0) return state.buildResumePath(allocator, host_paths.resume_dir, args.cd_image_path);
    if (args.exe_path.len != 0) return state.buildResumePath(allocator, host_paths.resume_dir, args.exe_path);
    return null;
}

fn loadBios(allocator: std.mem.Allocator, io: std.Io, path: []const u8) !*BIOS {
    if (path.len == 0) {
        std.log.info("no BIOS specified, using bundled OpenBIOS", .{});
        return try BIOS.loadFromBuffer(allocator, openbios_rom);
    }
    return try BIOS.loadFromFile(allocator, io, path);
}

pub fn main(init: std.process.Init) !void {
    const allocator = init.gpa;
    const io = init.io;

    host_paths.init(allocator, io, init.environ_map);
    defer host_paths.deinit(io);

    var args = getArgs(allocator, io, init.minimal.args);
    defer args.deinit();

    printBanner(io);

    const bios = try loadBios(allocator, io, args.bios_path);
    defer bios.deinit();

    const bus = Bus.init(allocator);
    defer bus.deinit();

    const ram = RAM.init(allocator);
    defer ram.deinit();

    const scratchpad = Scratchpad.init(allocator);
    defer scratchpad.deinit();

    const vram = allocator.alignedAlloc(u16, .@"16", consts.vram_size) catch @panic("OOM");
    defer allocator.free(vram);

    const renderer = createRenderer(allocator, io, args, vram[0..consts.vram_size]);
    defer renderer.deinit();

    var pgxp_cache: ?*VertexCache = null;
    defer if (pgxp_cache) |p| p.deinit();
    if (args.pgxp and args.renderer == .opengl) {
        std.log.info("pgxp geometry correction is enabled", .{});
        pgxp_cache = VertexCache.init(allocator);
    } else if (args.pgxp) {
        std.log.warn("--pgxp requires --renderer opengl, ignoring", .{});
    }

    const gpu = GPU.init(allocator, bus, vram[0..consts.vram_size], renderer, pgxp_cache);
    defer gpu.deinit();

    const cpu = CPU.init(allocator, bus, pgxp_cache);
    defer cpu.deinit();

    const dma = DMA.init(allocator, bus);
    defer dma.deinit();

    const mdec = MDEC.init(allocator);
    defer mdec.deinit();

    const timers = Timers.init(allocator, bus);
    defer timers.deinit();

    const spu = SPU.init(allocator, bus);
    defer spu.deinit();

    const memcard_path = if (args.memcard_path.len != 0) args.memcard_path else host_paths.default_memcard_path;
    const memcard = MemoryCard.initFromFile(allocator, io, memcard_path) catch |err| {
        std.log.err("failed to load or create memory card: {}", .{err});
        return err;
    };
    std.log.info("using memory card file: {s}", .{memcard_path});
    defer memcard.deinit();

    const sio0 = SIO0.init(allocator, bus, memcard);
    defer sio0.deinit();

    const sio1 = SIO1.init(allocator);
    defer sio1.deinit();

    var disc: ?*Disc = null;
    defer if (disc) |d| d.deinit();

    const cdrom = CDROM.init(allocator, bus);
    defer cdrom.deinit();

    if (args.cd_image_path.len != 0) {
        const path = args.cd_image_path;
        if (std.mem.endsWith(u8, path, ".cue")) {
            disc = try Disc.loadCue(allocator, io, path);
        } else if (std.mem.endsWith(u8, path, ".bin")) {
            disc = try Disc.loadBin(allocator, io, path);
        } else {
            std.log.err("unsupported cd image format: {s}", .{path});
            std.process.exit(1);
        }
        cdrom.insertDisc(disc.?);
    }

    bus.connect(.{
        .cpu = cpu,
        .bios = bios,
        .ram = ram,
        .gpu = gpu,
        .dma = dma,
        .mdec = mdec,
        .spu = spu,
        .sio0 = sio0,
        .sio1 = sio1,
        .cdrom = cdrom,
        .timers = timers,
        .scratchpad = scratchpad,
    });

    const audio = Audio.init(allocator, bus);
    defer audio.deinit();

    if (args.exe_path.len != 0) {
        try loadExe(allocator, io, args.exe_path, bus);
    }

    const resume_path = getResumePath(allocator, args);
    defer if (resume_path) |p| allocator.free(p);

    if (args.debug) {
        const debug_ui = DebugUI.init(allocator, cpu, bus);
        defer debug_ui.deinit();

        // load/save needs opengl to be initialized for proper vram sync
        if (resume_path) |p| _ = state.loadFromFile(io, p, bus);

        while (debug_ui.is_running) {
            if (debug_ui.cpu_view.paused and !debug_ui.cpu_view.step_requested) {
                debug_ui.updatePaused();
            } else {
                if (debug_ui.cpu_view.step_requested) {
                    debug_ui.cpu_view.step_requested = false;
                    debug_ui.cpu_view.paused = true;
                }

                bus.tick();

                if (bus.breakpoint) {
                    std.log.info("breakpoint hit at PC={x}", .{cpu.pc});
                    debug_ui.cpu_view.paused = true;
                    bus.breakpoint = false;
                }

                if (gpu.consumeFrameReady()) {
                    debug_ui.update(io);
                }
            }
        }

        if (resume_path) |p| state.saveToFile(allocator, io, p, bus);
    } else {
        const ui = UI.init(allocator, io, gpu, sio0);
        defer ui.deinit();

        // load/save needs opengl to be initialized for proper vram sync
        if (resume_path) |p| _ = state.loadFromFile(io, p, bus);

        if (args.no_shader) ui.setNtscShaderEnabled(!args.no_shader);
        if (args.uncapped) ui.setUncapped(true);

        if (args.cd_image_path.len != 0) {
            ui.setGameNameFromPath(args.cd_image_path);
        } else if (args.exe_path.len != 0) {
            ui.setGameNameFromPath(args.exe_path);
        }

        var buf: [1024]u8 = undefined;
        var stdout = std.Io.File.stdout().writer(io, &buf);
        cpu.tty = &stdout.interface;

        while (ui.is_running) {
            bus.tick();

            if (gpu.consumeFrameReady()) {
                ui.update();

                while (ui.consumeHotkey()) |action| {
                    switch (action) {
                        .reset => resetPsx(allocator, io, bus, args.exe_path),
                        .mute_toggle => audio.toggleMuted(),
                    }
                }
            }
        }

        if (resume_path) |p| state.saveToFile(allocator, io, p, bus);
    }
}
