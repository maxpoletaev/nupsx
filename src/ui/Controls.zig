const std = @import("std");
const glfw = @import("zglfw");
const zgui = @import("zgui");

const Config = @import("../config.zig").Config;
const keymap_mod = @import("keymap.zig");
const KeyMap = keymap_mod.KeyMap;
const widgets = @import("widgets.zig");

const modal_width = 580.0;
const window_padding = 20.0;
const button_width = 100.0;
const listening_color: [4]f32 = .{ 0.25, 0.55, 0.85, 1.0 };

config: *Config,
keymap: KeyMap = .{},
draft: KeyMap = .{},
is_open: bool = false,
listening_button: ?keymap_mod.Button = null,

pub fn init(config: *Config) @This() {
    var keymap: KeyMap = .{};
    keymap.loadFromConfig(config);
    return .{
        .config = config,
        .keymap = keymap,
    };
}

pub fn open(self: *@This()) void {
    self.draft = self.keymap;
    self.listening_button = null;
    self.is_open = true;
}

pub fn update(self: *@This(), window: *glfw.Window, parent_w: f32, parent_h: f32) void {
    if (!self.is_open) return;
    zgui.openPopup("Controls", .{});

    zgui.setNextWindowSize(.{ .w = @min(modal_width, parent_w - 40.0), .h = 0, .cond = .always });
    zgui.setNextWindowPos(.{
        .x = parent_w * 0.5,
        .y = parent_h * 0.5,
        .pivot_x = 0.5,
        .pivot_y = 0.5,
        .cond = .always,
    });

    zgui.pushStyleVar2f(.{ .idx = .window_padding, .v = .{ window_padding, window_padding } });
    const visible = zgui.beginPopupModal("Controls", .{
        .popen = &self.is_open,
        .flags = .{ .no_resize = true, .no_scrollbar = true },
    });
    zgui.popStyleVar(.{ .count = 1 });
    if (!visible) return;
    defer zgui.endPopup();

    if (self.listening_button) |target| {
        if (keymap_mod.pollPressedKey(window)) |pressed| {
            if (pressed != .escape) {
                self.draft.bind(target, pressed);
            }
            self.listening_button = null;
        }
    }

    widgets.hint("Click a button and press a key to remap (Esc to cancel)");
    widgets.hint("External gamepads are supported automatically");
    zgui.dummy(.{ .w = 0, .h = 10 });

    const content_w = zgui.getContentRegionAvail()[0];
    const col_gap: f32 = 24.0;
    const col_w = (content_w - col_gap) * 0.5;
    const label_w: f32 = 120.0;
    const key_btn_w = @max(100.0, col_w - label_w);
    const left_x = window_padding;
    const right_x = left_x + col_w + col_gap;

    for (0..keymap_mod.left_bindings.len) |i| {
        self.drawBindingItem(keymap_mod.left_bindings[i], left_x, label_w, key_btn_w);
        zgui.sameLine(.{ .offset_from_start_x = right_x });
        self.drawBindingItem(keymap_mod.right_bindings[i], right_x, label_w, key_btn_w);
        zgui.dummy(.{ .w = 0, .h = 2 });
    }

    zgui.dummy(.{ .w = 0, .h = 6 });
    zgui.separator();
    zgui.dummy(.{ .w = 0, .h = 8 });

    if (zgui.button("Save", .{ .w = button_width, .h = 0 })) {
        self.keymap = self.draft;
        self.keymap.saveToConfig(self.config);
        self.config.saveConfig();
        self.listening_button = null;
        self.is_open = false;
        zgui.closeCurrentPopup();
    }
    zgui.sameLine(.{ .spacing = 10 });
    if (widgets.greyButton("Cancel", button_width, 0)) {
        self.listening_button = null;
        self.is_open = false;
        zgui.closeCurrentPopup();
    }
    zgui.sameLine(.{ .spacing = 10 });
    const reset_w: f32 = 150.0;
    zgui.setCursorPosX(window_padding + content_w - reset_w);
    if (widgets.greyButton("Reset Defaults", reset_w, 0)) {
        self.draft = .{};
        self.listening_button = null;
    }
}

fn drawBindingItem(self: *@This(), b: keymap_mod.Binding, base_x: f32, label_w: f32, key_btn_w: f32) void {
    zgui.alignTextToFramePadding();
    zgui.text("{s}", .{b.label});
    zgui.sameLine(.{ .offset_from_start_x = base_x + label_w });

    const is_listening = self.listening_button == b.button;
    var key_name_buf: [64]u8 = undefined;
    var btn_label_buf: [80:0]u8 = undefined;

    var key_text: [:0]const u8 = "Press a key...";
    if (!is_listening) {
        key_text = keymap_mod.formatKeyName(self.draft.get(b.button), &key_name_buf);
    }

    const btn_label = std.mem.printSentinel(
        &btn_label_buf,
        "{s}##bind_{s}",
        .{ key_text, b.config_key },
        0,
    ) catch return;

    if (is_listening) {
        zgui.pushStyleColor4f(.{ .idx = .button, .c = listening_color });
        zgui.pushStyleColor4f(.{ .idx = .button_hovered, .c = listening_color });
        if (zgui.button(btn_label, .{ .w = key_btn_w, .h = 0 })) {
            self.listening_button = null;
        }
        zgui.popStyleColor(.{ .count = 2 });
    } else {
        if (widgets.greyButton(btn_label, key_btn_w, 0)) {
            self.listening_button = b.button;
        }
    }
}
