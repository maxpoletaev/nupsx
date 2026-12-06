const std = @import("std");
const zaudio = @import("zaudio");

const args_mod = @import("args.zig");
const consts = @import("consts.zig");
const mem_mod = @import("mem.zig");
const timer_mod = @import("timer.zig");
const gpu_mod = @import("gpu.zig");
const cdrom_mod = @import("cdrom.zig");
const spu_mod = @import("spu.zig");
const sio0_mod = @import("sio0.zig");
const sio1_mod = @import("sio1.zig");
const memcard_mod = @import("memcard.zig");
const exe = @import("exe.zig");
const host_paths = @import("host_paths.zig");
const state = @import("state.zig");
const renderer_mod = @import("renderer.zig");
const SoftwareRenderer = @import("renderer_sw.zig").SoftwareRenderer;
const ThreadedRenderer = @import("renderer_sw.zig").ThreadedRenderer;
const GLRenderer = @import("renderer_gl.zig").GLRenderer;
const VertexCache = @import("pgxp.zig").VertexCache;
const SettingsModal = @import("ui/SettingsModal.zig");
const MainWindow = @import("ui/MainWindow.zig").MainWindow;

const CPU = @import("cpu.zig").CPU;
const DMA = @import("dma.zig").DMA;
const MDEC = @import("mdec.zig").MDEC;
const Bus = mem_mod.Bus;
const BIOS = mem_mod.BIOS;
const RAM = mem_mod.RAM;
const Scratchpad = mem_mod.Scratchpad;
const GPU = gpu_mod.GPU;
const Timers = timer_mod.Timers;
const CDROM = cdrom_mod.CDROM;
const Disc = cdrom_mod.Disc;
const SPU = spu_mod.SPU;
const SIO0 = sio0_mod.SIO0;
const SIO1 = sio1_mod.SIO1;
const MemoryCard = memcard_mod.MemoryCard;
const RendererBackend = args_mod.RendererBackend;

const openbios_rom = @embedFile("openbios.bin");

pub const Audio = struct {
    allocator: std.mem.Allocator,
    device: *zaudio.Device,
    bus: *Bus,
    muted: bool = false,
    paused: std.atomic.Value(bool) = .init(true),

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

    pub fn setPaused(self: *@This(), paused: bool) void {
        self.paused.store(paused, .release);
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

        if (self.paused.load(.acquire)) {
            @memset(buf[0 .. frame_count * 2], 0);
            return;
        }

        for (0..frame_count) |i| {
            const sample = self.bus.audio_stream.pop();
            buf[i * 2 + 0] = sample[0];
            buf[i * 2 + 1] = sample[1];
        }
    }
};

fn createRenderer(
    allocator: std.mem.Allocator,
    io: std.Io,
    backend: RendererBackend,
    upscale: u32,
    vram: *align(16) [consts.vram_size]u16,
) renderer_mod.Renderer {
    const r = switch (backend) {
        .software => SoftwareRenderer.init(allocator, vram, upscale).renderer(),
        .threaded => ThreadedRenderer.init(allocator, io, vram, upscale).renderer(),
        .opengl => GLRenderer.init(allocator, vram, upscale).renderer(),
    };
    std.log.info("using renderer: {s} (upscale={})", .{ @tagName(backend), upscale });
    return r;
}

fn loadExe(allocator: std.mem.Allocator, io: std.Io, path: []const u8, bus: *Bus) !void {
    const cpu = bus.dev.cpu;
    while (cpu.pc != exe.exe_start_addr) {
        cpu.tickOnce();
    }
    std.log.info("loading exe file: {s}", .{path});
    try exe.loadExe(allocator, io, path, cpu, bus);
}

fn loadBios(allocator: std.mem.Allocator, io: std.Io, path: []const u8) !*BIOS {
    if (path.len == 0) {
        std.log.info("no BIOS specified, using bundled OpenBIOS", .{});
        return try BIOS.loadFromBuffer(allocator, openbios_rom);
    }
    return try BIOS.loadFromFile(allocator, io, path);
}

pub const Session = struct {
    allocator: std.mem.Allocator,
    io: std.Io,

    bus: *Bus,
    ram: *RAM,
    scratchpad: *Scratchpad,
    vram: []align(16) u16,
    gpu: *GPU,
    cpu: *CPU,
    dma: *DMA,
    mdec: *MDEC,
    timers: *Timers,
    spu: *SPU,
    sio0: *SIO0,
    sio1: *SIO1,
    cdrom: *CDROM,
    audio: *Audio,

    bios: *BIOS,
    bios_path: []u8,
    memcard: *MemoryCard,
    memcard_path: []u8,
    disc: ?*Disc = null,
    pgxp_cache: ?*VertexCache = null,

    renderer_backend: RendererBackend,
    upscale: u32,
    auto_resume: bool,

    current_game_path: ?[]u8 = null,
    current_exe_path: ?[]u8 = null,
    game_running: bool = false,

    pub fn init(allocator: std.mem.Allocator, io: std.Io, settings: SettingsModal.Values) !*@This() {
        const bios_path = settings.bios.path();
        const bios = loadBios(allocator, io, bios_path) catch |err| blk: {
            if (bios_path.len != 0) {
                std.log.warn("failed to load BIOS {s} ({}), falling back to bundled OpenBIOS", .{ bios_path, err });
                break :blk try BIOS.loadFromBuffer(allocator, openbios_rom);
            }
            return err;
        };
        errdefer bios.deinit();

        const memcard_path = settings.memcard.path();
        const memcard = MemoryCard.initFromFile(allocator, io, memcard_path) catch |err| {
            std.log.err("failed to load or create memory card: {}", .{err});
            return err;
        };
        std.log.info("using memory card file: {s}", .{memcard_path});
        errdefer memcard.deinit();

        const bus = Bus.init(allocator);
        const ram = RAM.init(allocator);
        const scratchpad = Scratchpad.init(allocator);
        const vram = allocator.alignedAlloc(u16, .@"16", consts.vram_size) catch @panic("OOM");
        const renderer = createRenderer(allocator, io, settings.renderer, settings.upscale, vram[0..consts.vram_size]);

        var pgxp_cache: ?*VertexCache = null;
        if (settings.pgxp) {
            std.log.info("pgxp geometry correction is enabled", .{});
            pgxp_cache = VertexCache.init(allocator);
        }

        const gpu = GPU.init(allocator, bus, vram[0..consts.vram_size], renderer, pgxp_cache);
        const cpu = CPU.init(allocator, bus, pgxp_cache);
        const dma = DMA.init(allocator, bus);
        const mdec = MDEC.init(allocator);
        const timers = Timers.init(allocator, bus);
        const spu = SPU.init(allocator, bus);
        const sio0 = SIO0.init(allocator, bus, memcard);
        const sio1 = SIO1.init(allocator);
        const cdrom = CDROM.init(allocator, bus);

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

        const self = allocator.create(@This()) catch @panic("OOM");
        self.* = .{
            .allocator = allocator,
            .io = io,
            .bus = bus,
            .ram = ram,
            .scratchpad = scratchpad,
            .vram = vram,
            .gpu = gpu,
            .cpu = cpu,
            .dma = dma,
            .mdec = mdec,
            .timers = timers,
            .spu = spu,
            .sio0 = sio0,
            .sio1 = sio1,
            .cdrom = cdrom,
            .audio = audio,
            .bios = bios,
            .bios_path = allocator.dupe(u8, bios_path) catch @panic("OOM"),
            .memcard = memcard,
            .memcard_path = allocator.dupe(u8, memcard_path) catch @panic("OOM"),
            .pgxp_cache = pgxp_cache,
            .renderer_backend = settings.renderer,
            .upscale = settings.upscale,
            .auto_resume = settings.auto_resume,
        };
        return self;
    }

    pub fn deinit(self: *@This()) void {
        self.audio.deinit();
        if (self.current_game_path) |p| self.allocator.free(p);
        if (self.current_exe_path) |p| self.allocator.free(p);
        if (self.disc) |d| d.deinit();
        self.cdrom.deinit();
        self.sio1.deinit();
        self.sio0.deinit();
        self.memcard.deinit();
        self.allocator.free(self.memcard_path);
        self.spu.deinit();
        self.timers.deinit();
        self.mdec.deinit();
        self.dma.deinit();
        self.cpu.deinit();
        self.gpu.renderer.deinit();
        self.gpu.deinit();
        if (self.pgxp_cache) |p| p.deinit();
        self.allocator.free(self.vram);
        self.scratchpad.deinit();
        self.ram.deinit();
        self.bus.deinit();
        self.bios.deinit();
        self.allocator.free(self.bios_path);
        self.allocator.destroy(self);
    }

    pub fn loadInitialMedia(self: *@This(), cd_image_path: []const u8, exe_path: []const u8) !void {
        if (cd_image_path.len != 0) {
            if (std.ascii.endsWithIgnoreCase(cd_image_path, ".cue")) {
                self.disc = try Disc.loadCue(self.allocator, self.io, cd_image_path);
            } else if (std.ascii.endsWithIgnoreCase(cd_image_path, ".bin")) {
                self.disc = try Disc.loadBin(self.allocator, self.io, cd_image_path);
            } else {
                std.log.err("unsupported cd image format: {s}", .{cd_image_path});
                return error.UnsupportedFormat;
            }
            self.cdrom.insertDisc(self.disc.?);
        }

        if (exe_path.len != 0) {
            try loadExe(self.allocator, self.io, exe_path, self.bus);
        }

        var game_path: ?[]const u8 = null;
        if (cd_image_path.len != 0) {
            game_path = cd_image_path;
        } else if (exe_path.len != 0) {
            game_path = exe_path;
        }

        if (game_path) |gp| {
            self.setCurrentPaths(gp, if (exe_path.len != 0) exe_path else null);
            self.game_running = true;
        }
    }

    pub fn saveResumeState(self: *@This()) void {
        if (!self.auto_resume or !self.game_running) return;
        const game_path = self.current_game_path orelse return;
        const resume_path = state.buildResumePath(self.allocator, host_paths.resume_dir, game_path);
        defer self.allocator.free(resume_path);
        state.saveToFile(self.allocator, self.io, resume_path, self.bus);
    }

    pub fn loadResumeState(self: *@This()) void {
        if (!self.auto_resume) return;
        const game_path = self.current_game_path orelse return;
        const resume_path = state.buildResumePath(self.allocator, host_paths.resume_dir, game_path);
        defer self.allocator.free(resume_path);
        _ = state.loadFromFile(self.io, resume_path, self.bus);
    }

    fn setCurrentPaths(self: *@This(), game_path: ?[]const u8, exe_path: ?[]const u8) void {
        if (self.current_game_path) |old| self.allocator.free(old);
        if (self.current_exe_path) |old| self.allocator.free(old);
        self.current_game_path = if (game_path) |p| self.allocator.dupe(u8, p) catch @panic("OOM") else null;
        self.current_exe_path = if (exe_path) |p| self.allocator.dupe(u8, p) catch @panic("OOM") else null;
    }

    pub fn openGame(self: *@This(), path: []const u8, win: *MainWindow) void {
        const is_exe = std.ascii.endsWithIgnoreCase(path, ".exe");
        const is_cue = std.ascii.endsWithIgnoreCase(path, ".cue");
        const is_bin = std.ascii.endsWithIgnoreCase(path, ".bin");

        if (!is_exe and !is_cue and !is_bin) {
            win.setError("Unsupported file format (expected .cue, .bin, or .exe)");
            return;
        }

        // Load disc first before mutating current session state so failures are non-destructive
        var new_disc: ?*Disc = null;
        if (is_cue) {
            new_disc = Disc.loadCue(self.allocator, self.io, path) catch |err| {
                std.log.err("failed to load cue {s}: {}", .{ path, err });
                win.setError("Failed to load .cue image");
                return;
            };
        } else if (is_bin) {
            new_disc = Disc.loadBin(self.allocator, self.io, path) catch |err| {
                std.log.err("failed to load bin {s}: {}", .{ path, err });
                win.setError("Failed to load .bin image");
                return;
            };
        } else {
            const f = std.Io.Dir.openFile(.cwd(), self.io, path, .{}) catch |err| {
                std.log.err("failed to open exe {s}: {}", .{ path, err });
                win.setError("Game file could not be found");
                return;
            };
            f.close(self.io);
        }

        self.saveResumeState();

        self.cdrom.ejectDisc();
        if (self.disc) |old| old.deinit();
        self.disc = new_disc;
        if (new_disc) |d| self.cdrom.insertDisc(d);

        self.bus.audio_stream.clear();
        self.bus.reset();

        if (is_exe) {
            loadExe(self.allocator, self.io, path, self.bus) catch |err| {
                std.log.err("failed to load exe {s}: {}", .{ path, err });
                win.setError("Failed to load PS-EXE file");
                self.setCurrentPaths(null, null);
                self.game_running = false;
                win.setGameActive(false, null);
                return;
            };
        }

        self.setCurrentPaths(path, if (is_exe) path else null);
        self.game_running = true;
        self.loadResumeState();

        win.clearError();
        win.addRecentGame(path);
        win.setGameActive(true, path);
    }

    pub fn bootBios(self: *@This(), win: *MainWindow) void {
        self.saveResumeState();

        self.cdrom.ejectDisc();
        if (self.disc) |old| old.deinit();
        self.disc = null;

        self.bus.audio_stream.clear();
        self.bus.reset();
        self.setCurrentPaths(null, null);
        self.game_running = true;
        win.setGameActive(true, null);
    }

    pub fn closeGame(self: *@This(), win: *MainWindow) void {
        self.saveResumeState();

        self.cdrom.ejectDisc();
        if (self.disc) |old| old.deinit();
        self.disc = null;

        self.bus.audio_stream.clear();
        self.setCurrentPaths(null, null);
        self.game_running = false;
        win.setGameActive(false, null);
    }

    pub fn reset(self: *@This()) void {
        if (!self.game_running) return;
        std.log.info("resetting console", .{});
        self.bus.audio_stream.clear();
        self.bus.reset();

        if (self.current_exe_path) |exe_path| {
            loadExe(self.allocator, self.io, exe_path, self.bus) catch |err| {
                std.log.err("failed to reload exe file: {}", .{err});
            };
        }
    }

    pub fn applySettings(self: *@This(), values: SettingsModal.Values, win: *MainWindow) void {
        self.auto_resume = values.auto_resume;

        if (values.renderer != self.renderer_backend or values.upscale != self.upscale) {
            self.gpu.renderer.flush();
            self.gpu.renderer.downloadVram(0, 0, consts.vram_res_x, consts.vram_res_y);
            self.gpu.renderer.deinit();

            const new_renderer = createRenderer(
                self.allocator,
                self.io,
                values.renderer,
                values.upscale,
                self.vram[0..consts.vram_size],
            );
            new_renderer.start();
            new_renderer.initBackend();
            self.gpu.renderer = new_renderer;
            self.gpu.syncRendererState();
            win.invalidateVramTexture();

            self.renderer_backend = values.renderer;
            self.upscale = values.upscale;
        }

        const pgxp_enabled = self.pgxp_cache != null;
        if (values.pgxp != pgxp_enabled) {
            if (values.pgxp) {
                const cache = VertexCache.init(self.allocator);
                self.pgxp_cache = cache;
                self.gpu.pgxp_cache = cache;
                self.cpu.gte.pgxp_cache = cache;
                std.log.info("pgxp geometry correction enabled", .{});
            } else {
                self.gpu.pgxp_cache = null;
                self.cpu.gte.pgxp_cache = null;
                if (self.pgxp_cache) |cache| cache.deinit();
                self.pgxp_cache = null;
                std.log.info("pgxp geometry correction disabled", .{});
            }
        }

        const new_bios_path = values.bios.path();
        if (!std.mem.eql(u8, new_bios_path, self.bios_path)) {
            if (loadBios(self.allocator, self.io, new_bios_path)) |new_bios| {
                self.bus.setBios(new_bios);
                self.bios.deinit();
                self.bios = new_bios;
                self.allocator.free(self.bios_path);
                self.bios_path = self.allocator.dupe(u8, new_bios_path) catch @panic("OOM");
                if (self.game_running) self.reset();
            } else |_| {
                win.setError("Failed to load selected BIOS file");
            }
        }

        const new_mc_path = if (values.memcard.path().len != 0) values.memcard.path() else host_paths.default_memcard_path;
        if (!std.mem.eql(u8, new_mc_path, self.memcard_path)) {
            if (MemoryCard.initFromFile(self.allocator, self.io, new_mc_path)) |new_mc| {
                self.sio0.memcard = new_mc;
                self.memcard.deinit();
                self.memcard = new_mc;
                self.allocator.free(self.memcard_path);
                self.memcard_path = self.allocator.dupe(u8, new_mc_path) catch @panic("OOM");
                std.log.info("using memory card file: {s}", .{new_mc_path});
            } else |err| {
                std.log.err("failed to load memory card {s}: {}", .{ new_mc_path, err });
                win.setError("Failed to load memory card file");
            }
        }
    }
};
