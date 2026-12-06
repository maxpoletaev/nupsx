const std = @import("std");
const glfw = @import("zglfw");

const sio0_mod = @import("../sio0.zig");
const Config = @import("../config.zig").Config;

pub const Button = sio0_mod.Button;

pub const Binding = struct {
    button: Button,
    label: [:0]const u8,
    config_key: []const u8,
    default_key: glfw.Key,
};

pub const left_bindings = [_]Binding{
    .{ .button = .up, .label = "D-Pad Up", .config_key = "key_up", .default_key = .w },
    .{ .button = .down, .label = "D-Pad Down", .config_key = "key_down", .default_key = .s },
    .{ .button = .left, .label = "D-Pad Left", .config_key = "key_left", .default_key = .a },
    .{ .button = .right, .label = "D-Pad Right", .config_key = "key_right", .default_key = .d },
    .{ .button = .l1, .label = "L1", .config_key = "key_l1", .default_key = .e },
    .{ .button = .l2, .label = "L2", .config_key = "key_l2", .default_key = .q },
    .{ .button = .select, .label = "Select", .config_key = "key_select", .default_key = .right_shift },
};

pub const right_bindings = [_]Binding{
    .{ .button = .triangle, .label = "Triangle", .config_key = "key_triangle", .default_key = .i },
    .{ .button = .cross, .label = "Cross", .config_key = "key_cross", .default_key = .k },
    .{ .button = .square, .label = "Square", .config_key = "key_square", .default_key = .j },
    .{ .button = .circle, .label = "Circle", .config_key = "key_circle", .default_key = .l },
    .{ .button = .r1, .label = "R1", .config_key = "key_r1", .default_key = .u },
    .{ .button = .r2, .label = "R2", .config_key = "key_r2", .default_key = .o },
    .{ .button = .start, .label = "Start", .config_key = "key_start", .default_key = .enter },
};

pub const all_bindings = left_bindings ++ right_bindings;

pub const KeyMap = struct {
    keys: std.enums.EnumArray(Button, glfw.Key) = defaults(),

    pub fn defaults() std.enums.EnumArray(Button, glfw.Key) {
        var map = std.enums.EnumArray(Button, glfw.Key).initFill(.unknown);
        for (all_bindings) |b| {
            map.set(b.button, b.default_key);
        }
        return map;
    }

    pub fn get(self: *const @This(), button: Button) glfw.Key {
        return self.keys.get(button);
    }

    pub fn bind(self: *@This(), button: Button, key: glfw.Key) void {
        const prev = self.keys.get(button);
        for (all_bindings) |b| {
            if (b.button != button and self.keys.get(b.button) == key) {
                self.keys.set(b.button, prev);
                break;
            }
        }
        self.keys.set(button, key);
    }

    pub fn loadFromConfig(self: *@This(), config: *const Config) void {
        for (all_bindings) |b| {
            if (config.getEnum(glfw.Key, b.config_key)) |key| {
                if (@intFromEnum(key) >= 0) {
                    self.keys.set(b.button, key);
                }
            }
        }
    }

    pub fn saveToConfig(self: *const @This(), config: *Config) void {
        for (all_bindings) |b| {
            config.setEnum(b.config_key, self.keys.get(b.button));
        }
    }
};

pub fn pollPressedKey(window: *glfw.Window) ?glfw.Key {
    inline for (@typeInfo(glfw.Key).@"enum".field_values) |val| {
        if (val >= 0) {
            const key: glfw.Key = @fromBackingInt(val);
            if (glfw.getKey(window, key) == .press) return key;
        }
    }
    return null;
}

pub fn formatKeyName(key: glfw.Key, buf: []u8) [:0]const u8 {
    const raw = @tagName(key);
    var src = raw;
    var out_len: usize = 0;

    if (std.mem.startsWith(u8, src, "left_")) {
        const prefix = "L-";
        @memcpy(buf[0..prefix.len], prefix);
        out_len = prefix.len;
        src = src[5..];
    } else if (std.mem.startsWith(u8, src, "right_")) {
        const prefix = "R-";
        @memcpy(buf[0..prefix.len], prefix);
        out_len = prefix.len;
        src = src[6..];
    }

    if (std.mem.eql(u8, src, "control")) src = "ctrl";

    const max_copy = @min(src.len, buf.len - 1 - out_len);
    var new_word = true;
    for (0..max_copy) |i| {
        const c = src[i];
        if (c == '_') {
            buf[out_len + i] = ' ';
            new_word = true;
        } else if (new_word) {
            buf[out_len + i] = std.ascii.toUpper(c);
            new_word = false;
        } else {
            buf[out_len + i] = c;
        }
    }
    const total = out_len + max_copy;
    buf[total] = 0;
    return buf[0..total :0];
}
