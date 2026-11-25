const std = @import("std");
const mem = @import("mem.zig");
const consts = @import("consts.zig");

const Bus = mem.Bus;

const log = std.log.scoped(.state);

const file_magic = "NUPSXST\x00";
const format_version: u32 = 1;

pub const Error = error{
    InvalidHeader,
    UnsupportedVersion,
    BiosMismatch,
    CorruptData,
    UnexpectedEof,
    IoError,
};

pub const Writer = struct {
    out: *std.Io.Writer,

    pub fn writeBytes(self: *@This(), bytes: []const u8) void {
        self.out.writeAll(bytes) catch |err| std.debug.panic("state write failed: {}", .{err});
    }

    fn writeIntRaw(self: *@This(), comptime T: type, value: T) void {
        self.out.writeInt(T, value, .little) catch |err| std.debug.panic("state write failed: {}", .{err});
    }

    pub fn writeSlice(self: *@This(), slice: anytype) void {
        self.writeIntRaw(u32, @intCast(slice.len));
        const Child = @typeInfo(@TypeOf(slice)).pointer.child;
        if (Child == u8) {
            self.writeBytes(slice);
            return;
        }
        for (slice) |item| self.write(item);
    }

    pub fn write(self: *@This(), value: anytype) void {
        const T = @TypeOf(value);
        switch (@typeInfo(T)) {
            .int => {
                const bits = @bitSizeOf(T);
                if (bits >= 8 and bits % 8 == 0) {
                    self.writeIntRaw(T, value);
                } else {
                    const Wire = if (bits <= 8) u8 else if (bits <= 16) u16 else u32;
                    self.writeIntRaw(Wire, @intCast(value));
                }
            },
            .float => {
                const Int = switch (T) {
                    f32 => u32,
                    f64 => u64,
                    else => @compileError("unsupported float type: " ++ @typeName(T)),
                };
                self.writeIntRaw(Int, @bitCast(value));
            },
            .bool => {
                self.writeIntRaw(u8, if (value) 1 else 0);
            },
            .@"enum" => {
                const tag_bits = @bitSizeOf(@typeInfo(T).@"enum".tag_type);
                const Wire = if (tag_bits <= 8) u8 else if (tag_bits <= 16) u16 else u32;
                self.writeIntRaw(Wire, @intCast(@backingInt(value)));
            },
            .array => |arr| {
                if (arr.child == u8) {
                    self.writeBytes(&value);
                } else {
                    for (value) |item| self.write(item);
                }
            },
            .optional => {
                if (value) |v| {
                    self.write(true);
                    self.write(v);
                } else {
                    self.write(false);
                }
            },
            .@"struct" => |s| {
                if (s.layout == .@"packed") {
                    const backing = s.backing_integer.?;
                    self.writeIntRaw(backing, @bitCast(value));
                } else {
                    inline for (s.field_names) |field_name| {
                        self.write(@field(value, field_name));
                    }
                }
            },
            else => @compileError("unsupported state type: " ++ @typeName(T)),
        }
    }

    pub fn writeStaticFifo(self: *@This(), f: anytype) void {
        const capacity = f.buf.len;
        self.writeIntRaw(u32, @intCast(f.len));
        var idx = f.head;
        for (0..f.len) |_| {
            self.write(f.buf[idx]);
            idx = (idx + 1) % capacity;
        }
    }
};

pub const Reader = struct {
    in: *std.Io.Reader,
    err: ?Error = null,

    pub fn fail(self: *@This(), e: Error) void {
        if (self.err == null) self.err = e;
    }

    pub fn readBytes(self: *@This(), buf: []u8) void {
        if (self.err != null) {
            @memset(buf, 0);
            return;
        }
        self.in.readSliceAll(buf) catch |err| {
            @memset(buf, 0);
            self.fail(if (err == error.EndOfStream) Error.UnexpectedEof else Error.IoError);
        };
    }

    fn takeIntRaw(self: *@This(), comptime T: type) T {
        if (self.err != null) return 0;
        return self.in.takeInt(T, .little) catch |err| {
            self.fail(if (err == error.EndOfStream) Error.UnexpectedEof else Error.IoError);
            return 0;
        };
    }

    pub fn take(self: *@This(), comptime T: type) T {
        var value: T = undefined;
        self.read(&value);
        return value;
    }

    pub fn read(self: *@This(), ptr: anytype) void {
        const ptr_info = @typeInfo(@TypeOf(ptr));
        if (ptr_info != .pointer or ptr_info.pointer.size != .one) {
            @compileError("Reader.read expects a single-item pointer, got: " ++ @typeName(@TypeOf(ptr)));
        }

        const T = ptr_info.pointer.child;
        switch (@typeInfo(T)) {
            .int => {
                const bits = @bitSizeOf(T);
                if (bits >= 8 and bits % 8 == 0) {
                    ptr.* = self.takeIntRaw(T);
                } else {
                    const Wire = if (bits <= 8) u8 else if (bits <= 16) u16 else u32;
                    const raw = self.takeIntRaw(Wire);
                    if (std.math.cast(T, raw)) |v| {
                        ptr.* = v;
                    } else {
                        self.fail(Error.CorruptData);
                        ptr.* = 0;
                    }
                }
            },
            .float => {
                const Int = switch (T) {
                    f32 => u32,
                    f64 => u64,
                    else => @compileError("unsupported float type: " ++ @typeName(T)),
                };
                ptr.* = @bitCast(self.takeIntRaw(Int));
            },
            .bool => {
                const v = self.takeIntRaw(u8);
                ptr.* = switch (v) {
                    0 => false,
                    1 => true,
                    else => blk: {
                        self.fail(Error.CorruptData);
                        break :blk false;
                    },
                };
            },
            .@"enum" => |info| {
                const tag_type = info.tag_type;
                const tag_bits = @bitSizeOf(tag_type);
                const Wire = if (tag_bits <= 8) u8 else if (tag_bits <= 16) u16 else u32;
                const raw = self.takeIntRaw(Wire);
                if (std.math.cast(tag_type, raw)) |tag| {
                    inline for (info.field_values) |val| {
                        if (val == tag) {
                            ptr.* = @fromBackingInt(tag);
                            return;
                        }
                    }
                }
                self.fail(Error.CorruptData);
                ptr.* = @fromBackingInt(@as(tag_type, info.field_values[0]));
            },
            .array => |arr| {
                if (arr.child == u8) {
                    self.readBytes(ptr);
                } else {
                    for (ptr) |*item| self.read(item);
                }
            },
            .optional => |opt| {
                if (self.take(bool)) {
                    var v: opt.child = undefined;
                    self.read(&v);
                    ptr.* = v;
                } else {
                    ptr.* = null;
                }
            },
            .@"struct" => |s| {
                if (s.layout == .@"packed") {
                    const backing = s.backing_integer.?;
                    ptr.* = @bitCast(self.takeIntRaw(backing));
                } else {
                    inline for (s.field_names) |field_name| {
                        self.read(&@field(ptr.*, field_name));
                    }
                }
            },
            else => @compileError("unsupported state type: " ++ @typeName(T)),
        }
    }

    pub fn readArrayList(self: *@This(), allocator: std.mem.Allocator, list: anytype, max_len: usize) void {
        const len = self.take(u32);
        list.clearRetainingCapacity();
        if (self.err != null or len > max_len) {
            self.fail(Error.CorruptData);
            return;
        }
        list.ensureTotalCapacity(allocator, len) catch @panic("OOM");
        list.items.len = len;
        const Child = @typeInfo(@TypeOf(list.items)).pointer.child;
        if (Child == u8) {
            self.readBytes(list.items);
        } else {
            for (list.items) |*item| self.read(item);
        }
    }

    pub fn readStaticFifo(self: *@This(), f: anytype) void {
        const FifoType = @TypeOf(f.*);
        const Child = @typeInfo(@FieldType(FifoType, "buf")).array.child;
        const capacity = f.buf.len;

        const len = self.take(u32);
        f.clear();

        if (self.err != null or len > capacity) {
            self.fail(Error.CorruptData);
            return;
        }
        for (0..len) |_| {
            f.push(self.take(Child));
        }
    }
};

pub fn hashBios(rom: []const u8) u64 {
    return std.hash.Wyhash.hash(0x4e555053_5842494f, rom);
}

pub fn buildResumePath(
    allocator: std.mem.Allocator,
    resume_dir: []const u8,
    game_path: []const u8,
) []const u8 {
    const stem = std.fs.path.stem(game_path);
    var name_buf: [128]u8 = undefined;
    var name_len: usize = 0;
    var prev_dash = true;

    for (stem) |ch| {
        if (name_len >= name_buf.len) break;
        if (std.ascii.isAlphanumeric(ch) or ch == '.') {
            name_buf[name_len] = std.ascii.toLower(ch);
            name_len += 1;
            prev_dash = false;
        } else if (!prev_dash) {
            name_buf[name_len] = '-';
            name_len += 1;
            prev_dash = true;
        }
    }

    if (name_len > 0 and name_buf[name_len - 1] == '-') {
        name_len -= 1;
    }

    const prefix = if (name_len > 0) name_buf[0..name_len] else "game";
    const filename = std.fmt.allocPrint(allocator, "{s}.state", .{prefix}) catch @panic("OOM");
    defer allocator.free(filename);

    return std.fs.path.join(allocator, &.{ resume_dir, filename }) catch @panic("OOM");
}

pub fn saveToWriter(out: *std.Io.Writer, bus: *Bus) void {
    var w: Writer = .{ .out = out };

    // Header
    w.writeBytes(file_magic);
    w.write(format_version);
    w.write(hashBios(bus.dev.bios.rom));

    // Sync GPU renderer into native VRAM before reading it
    bus.dev.gpu.renderer.flush();
    bus.dev.gpu.renderer.downloadVram(0, 0, consts.vram_res_x, consts.vram_res_y);

    // Bus & memory
    w.write(bus.irq_mask);
    w.write(bus.irq_stat);
    w.write(bus.audio_counter);
    w.writeBytes(&bus.dev.ram.data);
    w.writeBytes(&bus.dev.scratchpad.data);

    // Devices
    bus.dev.cpu.saveState(&w);
    bus.dev.gpu.saveState(&w);
    bus.dev.dma.saveState(&w);
    bus.dev.mdec.saveState(&w);
    bus.dev.timers.saveState(&w);
    bus.dev.spu.saveState(&w);
    bus.dev.cdrom.saveState(&w);
    bus.dev.sio0.saveState(&w);
    bus.dev.sio1.saveState(&w);
}

pub fn loadFromReader(in: *std.Io.Reader, bus: *Bus) Error!void {
    var r: Reader = .{ .in = in };

    // Header
    var magic: [file_magic.len]u8 = undefined;
    r.readBytes(&magic);
    if (r.err) |e| return e;
    if (!std.mem.eql(u8, &magic, file_magic)) return Error.InvalidHeader;

    const version = r.take(u32);
    if (r.err) |e| return e;
    if (version != format_version) return Error.UnsupportedVersion;

    const saved_bios_hash = r.take(u64);
    if (r.err) |e| return e;
    if (saved_bios_hash != hashBios(bus.dev.bios.rom)) return Error.BiosMismatch;

    // Bus & memory
    r.read(&bus.irq_mask);
    r.read(&bus.irq_stat);
    r.read(&bus.audio_counter);
    r.readBytes(&bus.dev.ram.data);
    r.readBytes(&bus.dev.scratchpad.data);

    // Devices
    bus.dev.cpu.loadState(&r);
    bus.dev.gpu.loadState(&r);
    bus.dev.dma.loadState(&r);
    bus.dev.mdec.loadState(&r);
    bus.dev.timers.loadState(&r);
    bus.dev.spu.loadState(&r);
    bus.dev.cdrom.loadState(&r);
    bus.dev.sio0.loadState(&r);
    bus.dev.sio1.loadState(&r);

    if (r.err) |e| return e;

    // Post-load coherence
    bus.updateCpuIrq();
    bus.dev.cpu.invalidateAllBlocks();
    bus.dev.gpu.syncRendererState();
}

pub fn saveToFile(allocator: std.mem.Allocator, io: std.Io, path: []const u8, bus: *Bus) void {
    if (std.fs.path.dirname(path)) |dir| {
        std.Io.Dir.createDirPath(.cwd(), io, dir) catch |err| {
            log.warn("failed to create resume directory {s}: {}", .{ dir, err });
            return;
        };
    }

    const tmp_path = std.mem.concat(allocator, u8, &.{ path, ".tmp" }) catch @panic("OOM");
    defer allocator.free(tmp_path);

    {
        const file = std.Io.Dir.createFile(.cwd(), io, tmp_path, .{ .truncate = true }) catch |err| {
            log.warn("failed to create state file {s}: {}", .{ tmp_path, err });
            return;
        };
        defer file.close(io);

        var write_buf: [64 * 1024]u8 = undefined;
        var file_writer = file.writer(io, &write_buf);

        saveToWriter(&file_writer.interface, bus);
        file_writer.interface.flush() catch |err| {
            log.warn("failed to flush state {s}: {}", .{ path, err });
            return;
        };
    }

    std.Io.Dir.rename(.cwd(), tmp_path, .cwd(), path, io) catch |err| {
        log.warn("failed to rename state file {s}: {}", .{ path, err });
        return;
    };

    log.info("saved state: {s}", .{path});
}

pub fn loadFromFile(io: std.Io, path: []const u8, bus: *Bus) bool {
    const file = std.Io.Dir.openFile(.cwd(), io, path, .{}) catch |err| {
        if (err != error.FileNotFound) {
            log.warn("failed to open state file {s}: {}", .{ path, err });
        }
        return false;
    };
    defer file.close(io);

    var read_buf: [64 * 1024]u8 = undefined;
    var file_reader = file.reader(io, &read_buf);

    loadFromReader(&file_reader.interface, bus) catch |err| {
        log.warn("ignoring incompatible or corrupt state file {s}: {}", .{ path, err });
        return false;
    };

    log.info("loaded state: {s}", .{path});
    return true;
}
