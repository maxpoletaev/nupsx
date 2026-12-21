const std = @import("std");
const consts = @import("consts.zig");

const log = std.log.scoped(.args);

const help_text = (
    \\nuPSX - A PlayStation emulator written in Zig
    \\
    \\Usage: nupsx [options]
    \\
    \\Options:
    \\  --bios <path>        Path to BIOS file (default: bundled OpenBIOS)
    \\  --exe <path>         Path to executable file to run
    \\  --cdrom <path>       Path to CD-ROM image file (.cue)
    \\  --memcard <path>     Path to memory card image (default: ~/.nupsx/memcard.mcd)
    \\  --debug              Enable debug user interface
    \\  --disasm             Enable disassembly output
    \\  --breakpoint <addr>  Set a breakpoint at the specified address (hexadecimal)
    \\  --uncapped           Run the emulator without frame rate limiting
    \\  --no-shader          Disable the CRT/NTSC shader
    \\  --upscale <n>        Internal resolution scale, 1-8 (default: 1)
    \\  --renderer <name>    Rendering backend: software, threaded, opengl (default: threaded)
    \\  --pgxp               PGXP geometry correction (reduces vertex jitter)
    \\  --no-resume          Start fresh without loading or saving resume state
    \\  --portable           Keep config, memory card and resume states next to the executable (also enabled by a portable.txt next to it)
    \\  -h, --help           Show this help message
    \\
    \\Controls:
    \\      [ Q ]                    [ O ]
    \\    _/[ E ]\_       ┆┆       _/[ U ]\_
    \\   /         \--------------/         \
    \\  |    [W]    |            |    [I]    |
    \\  | [A]   [D] |            | [J]   [L] |
    \\  |    [S]    | SHFT ENTR⟩ |    [K]    |
    \\  |\_________/--------------\_________/|
    \\  |       /                    \       |
    \\  |      /                      \      |
    \\   \____/                        \____/
    \\
    \\  ↑ = W     △ = I     [START]  = Enter
    \\  ← = A     ◻ = J     [SELECT] = R-Shift
    \\  ↓ = S     × = K     [L1] = E  [R1] = U
    \\  → = D     ◯ = L     [L2] = Q  [R2] = O
    \\
    \\  External gamepads are supported.
    \\
    \\Hotkeys:
    \\  Ctrl+O / Cmd+O       Open game
    \\  Ctrl+P / Cmd+P       Pause / resume
    \\  Ctrl+R / Cmd+R       Reset console
    \\  Ctrl+Q / Cmd+Q       Quit
    \\  M                    Mute / unmute
    \\
);

pub const Error = error{
    InvalidArgument,
};

pub const RendererBackend = enum {
    software,
    threaded,
    opengl,
};

pub const Args = struct {
    allocator: std.mem.Allocator,

    bios_path: []const u8,
    exe_path: []const u8,
    cd_image_path: []const u8,
    memcard_path: []const u8,

    debug: bool = false,
    disasm: bool = false,
    breakpoint: u32 = 0,
    uncapped: bool = false,

    no_shader: bool = false,
    upscale: ?u32 = null,
    renderer: ?RendererBackend = null,
    pgxp: bool = false,
    no_resume: bool = false,

    pub fn printHelp(io: std.Io) void {
        std.Io.File.stdout().writeStreamingAll(io, help_text) catch {};
    }

    pub fn hasExplicitArgs(allocator: std.mem.Allocator, proc_args: std.process.Args) bool {
        var args_iter = proc_args.iterateAllocator(allocator) catch @panic("OOM");
        defer args_iter.deinit();

        _ = args_iter.next(); // skip binary path
        while (args_iter.next()) |arg| {
            if (!std.mem.eql(u8, arg, "--portable")) return true;
        }
        return false;
    }

    pub fn hasPortableFlag(allocator: std.mem.Allocator, proc_args: std.process.Args) bool {
        var args_iter = proc_args.iterateAllocator(allocator) catch @panic("OOM");
        defer args_iter.deinit();

        _ = args_iter.next(); // skip binary path
        while (args_iter.next()) |arg| {
            if (std.mem.eql(u8, arg, "--portable")) return true;
        }
        return false;
    }

    pub fn parse(allocator: std.mem.Allocator, io: std.Io, proc_args: std.process.Args) Error!@This() {
        var args_iter = proc_args.iterateAllocator(allocator) catch @panic("OOM");
        defer args_iter.deinit();

        var args: Args = .{
            .allocator = allocator,
            .bios_path = &.{},
            .exe_path = &.{},
            .cd_image_path = &.{},
            .memcard_path = &.{},
            .debug = false,
            .disasm = false,
            .breakpoint = 0,
            .uncapped = false,
            .no_shader = false,
            .upscale = null,
            .renderer = null,
        };

        while (args_iter.next()) |arg| {
            if (std.mem.eql(u8, arg, "--help") or std.mem.eql(u8, arg, "-h")) {
                printHelp(io);
                std.process.exit(0);
            }

            if (std.mem.eql(u8, arg, "--debug")) {
                args.debug = true;
            }

            if (std.mem.eql(u8, arg, "--disasm")) {
                args.disasm = true;
            }

            if (std.mem.eql(u8, arg, "--breakpoint")) {
                const addr_str = args_iter.next() orelse {
                    log.err("missing address after --breakpoint", .{});
                    return Error.InvalidArgument;
                };
                args.breakpoint = std.fmt.parseUnsigned(u32, addr_str, 16) catch {
                    log.err("failed to parse breakpoint address: {s}", .{addr_str});
                    return Error.InvalidArgument;
                };
            }

            if (std.mem.eql(u8, arg, "--bios")) {
                const bios_path = args_iter.next() orelse {
                    log.err("missing path after --bios", .{});
                    return Error.InvalidArgument;
                };
                args.bios_path = allocator.dupe(u8, bios_path) catch @panic("OOM");
            }

            if (std.mem.eql(u8, arg, "--exe")) {
                const exe_path = args_iter.next() orelse {
                    log.err("missing path after --exe", .{});
                    return Error.InvalidArgument;
                };
                args.exe_path = allocator.dupe(u8, exe_path) catch @panic("OOM");
            }

            if (std.mem.eql(u8, arg, "--cdrom")) {
                const cd_image_path = args_iter.next() orelse {
                    log.err("missing path after --cdrom", .{});
                    return Error.InvalidArgument;
                };
                args.cd_image_path = allocator.dupe(u8, cd_image_path) catch @panic("OOM");
            }

            if (std.mem.eql(u8, arg, "--memcard")) {
                const memcard_path = args_iter.next() orelse {
                    log.err("missing path after --memcard", .{});
                    return Error.InvalidArgument;
                };
                args.memcard_path = allocator.dupe(u8, memcard_path) catch @panic("OOM");
            }

            if (std.mem.eql(u8, arg, "--uncapped")) {
                args.uncapped = true;
            }

            if (std.mem.eql(u8, arg, "--no-shader")) {
                args.no_shader = true;
            }

            if (std.mem.eql(u8, arg, "--pgxp")) {
                args.pgxp = true;
            }

            if (std.mem.eql(u8, arg, "--no-resume")) {
                args.no_resume = true;
            }

            if (std.mem.eql(u8, arg, "--upscale")) {
                const scale_str = args_iter.next() orelse {
                    log.err("missing value after --upscale", .{});
                    return Error.InvalidArgument;
                };
                const scale = std.fmt.parseUnsigned(u32, scale_str, 10) catch 0;
                if (scale < 1 or scale > consts.max_upscale) {
                    log.err("invalid --upscale value: {s} (expected 1-{d})", .{ scale_str, consts.max_upscale });
                    return Error.InvalidArgument;
                }
                args.upscale = scale;
            }

            if (std.mem.eql(u8, arg, "--renderer")) {
                const name = args_iter.next() orelse {
                    log.err("missing value after --renderer", .{});
                    return Error.InvalidArgument;
                };
                args.renderer = std.meta.stringToEnum(RendererBackend, name) orelse {
                    log.err("invalid --renderer value: {s} (expected software, threaded or opengl)", .{name});
                    return Error.InvalidArgument;
                };
            }
        }

        return args;
    }

    pub fn deinit(self: *@This()) void {
        self.allocator.free(self.bios_path);
        self.allocator.free(self.exe_path);
        self.allocator.free(self.cd_image_path);
        self.allocator.free(self.memcard_path);
    }
};
