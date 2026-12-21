const std = @import("std");
const builtin = @import("builtin");

const log = std.log.scoped(.paths);

const app_dir_name = ".nupsx";
const config_file_name = "nupsx.conf";
const memcard_file_name = "memcard.mcd";
const imgui_ini_file_name = "imgui.ini";
const resume_dir_name = "resume";
const portable_marker_name = "portable.txt";

pub var home_path: [:0]const u8 = undefined;
pub var app_root: [:0]const u8 = undefined;
pub var config_path: [:0]const u8 = undefined;
pub var default_memcard_path: [:0]const u8 = undefined;
pub var imgui_ini_path: [:0]const u8 = undefined;
pub var resume_dir: [:0]const u8 = undefined;

var context: ?struct {
    allocator: std.mem.Allocator,
    root_dir: std.Io.Dir,
} = null;

pub fn init(allocator: std.mem.Allocator, io: std.Io, environ: *const std.process.Environ.Map, portable: bool) void {
    std.debug.assert(context == null);

    const home_env = homeDirFromEnv(environ) orelse ".";
    home_path = allocator.dupeSentinel(u8, home_env, 0) catch @panic("OOM");

    app_root = portableRoot(allocator, io, portable) orelse join(allocator, home_path, app_dir_name);
    config_path = join(allocator, app_root, config_file_name);
    default_memcard_path = join(allocator, app_root, memcard_file_name);
    imgui_ini_path = join(allocator, app_root, imgui_ini_file_name);
    resume_dir = join(allocator, app_root, resume_dir_name);

    const root_dir = openOrCreateDir(io, app_root) catch |err| dir: {
        log.warn("failed to open {s}: {}, falling back to the working directory", .{ app_root, err });
        break :dir std.Io.Dir.cwd();
    };

    context = .{
        .allocator = allocator,
        .root_dir = root_dir,
    };

    log.info("using directory: {s}", .{app_root});
}

pub fn deinit(io: std.Io) void {
    const ctx = context.?;
    ctx.root_dir.close(io);
    ctx.allocator.free(resume_dir);
    ctx.allocator.free(imgui_ini_path);
    ctx.allocator.free(default_memcard_path);
    ctx.allocator.free(config_path);
    ctx.allocator.free(app_root);
    ctx.allocator.free(home_path);
    context = null;
}

fn join(allocator: std.mem.Allocator, dir: []const u8, name: []const u8) [:0]const u8 {
    return std.fs.path.joinZ(allocator, &.{ dir, name }) catch @panic("OOM");
}

fn portableRoot(allocator: std.mem.Allocator, io: std.Io, forced: bool) ?[]const u8 {
    const exe_dir = std.process.executableDirPathAlloc(io, allocator) catch |err| {
        if (forced) log.warn("failed to resolve executable directory: {}, portable mode disabled", .{err});
        return null;
    };
    if (forced or hasPortableMarker(io, exe_dir)) return exe_dir;
    allocator.free(exe_dir);
    return null;
}

fn hasPortableMarker(io: std.Io, dir_path: []const u8) bool {
    var dir = std.Io.Dir.openDirAbsolute(io, dir_path, .{ .iterate = true }) catch return false;
    defer dir.close(io);

    var it = dir.iterate();
    while (it.next(io) catch return false) |entry| {
        if (entry.kind != .directory and std.ascii.eqlIgnoreCase(entry.name, portable_marker_name)) return true;
    }
    return false;
}

fn homeDirFromEnv(environ: *const std.process.Environ.Map) ?[]const u8 {
    const key = if (builtin.os.tag == .windows) "USERPROFILE" else "HOME";
    const home = environ.get(key) orelse return null;
    return if (home.len != 0) home else null;
}

fn openOrCreateDir(io: std.Io, path: []const u8) !std.Io.Dir {
    std.Io.Dir.createDirAbsolute(io, path, .default_dir) catch |err| switch (err) {
        error.PathAlreadyExists => {},
        else => return err,
    };
    return std.Io.Dir.openDirAbsolute(io, path, .{});
}
