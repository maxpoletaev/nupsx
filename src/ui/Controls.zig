const std = @import("std");
const glfw = @import("zglfw");
const zgui = @import("zgui");

const Config = @import("../config.zig").Config;
const keymap_mod = @import("keymap.zig");
const KeyMap = keymap_mod.KeyMap;
const Button = keymap_mod.Button;
const widgets = @import("widgets.zig");

const modal_width = 700.0;
const window_padding = 20.0;
const footer_button_width = 100.0;

const pad_w = 660.0;
const pad_h = 374.0;
const btn_w = 66.0;
const btn_h = 34.0;
const shoulder_w = 68.0;
const shoulder_h = 30.0;
const center_w = 66.0;
const center_h = 32.0;

const body_bg_color: [4]f32 = .{ 0.11, 0.12, 0.15, 1.0 };
const body_border_color: [4]f32 = .{ 0.22, 0.25, 0.32, 1.0 };
const ring_color: [4]f32 = .{ 0.17, 0.19, 0.24, 1.0 };
const listening_color: [4]f32 = .{ 0.22, 0.50, 0.78, 1.0 };
const key_text_color: [4]f32 = .{ 0.94, 0.96, 1.0, 1.0 };
const label_muted_color: [4]f32 = .{ 0.56, 0.61, 0.69, 1.0 };
const tri_color: [4]f32 = .{ 0.35, 0.85, 0.62, 1.0 };
const cir_color: [4]f32 = .{ 0.95, 0.45, 0.45, 1.0 };
const crs_color: [4]f32 = .{ 0.45, 0.68, 1.0, 1.0 };
const sqr_color: [4]f32 = .{ 0.88, 0.52, 0.88, 1.0 };

const PadButton = struct {
    button: Button,
    label: []const u8,
    id: [:0]const u8,
    x: f32,
    y: f32,
    w: f32 = btn_w,
    h: f32 = btn_h,
    accent: [4]f32 = label_muted_color,
};

const pad_buttons = [_]PadButton{
    .{ .button = .l2, .label = "L2", .id = "##pad_l2", .x = 130, .y = 12, .w = shoulder_w, .h = shoulder_h },
    .{ .button = .l1, .label = "L1", .id = "##pad_l1", .x = 130, .y = 46, .w = shoulder_w, .h = shoulder_h },
    .{ .button = .r2, .label = "R2", .id = "##pad_r2", .x = 462, .y = 12, .w = shoulder_w, .h = shoulder_h },
    .{ .button = .r1, .label = "R1", .id = "##pad_r1", .x = 462, .y = 46, .w = shoulder_w, .h = shoulder_h },

    .{ .button = .up, .label = "UP", .id = "##pad_up", .x = 131, .y = 99 },
    .{ .button = .left, .label = "LEFT", .id = "##pad_left", .x = 92, .y = 137 },
    .{ .button = .right, .label = "RIGHT", .id = "##pad_right", .x = 170, .y = 137 },
    .{ .button = .down, .label = "DOWN", .id = "##pad_down", .x = 131, .y = 175 },

    .{ .button = .select, .label = "SELECT", .id = "##pad_select", .x = 260, .y = 176, .w = center_w, .h = center_h },
    .{ .button = .start, .label = "START", .id = "##pad_start", .x = 334, .y = 176, .w = center_w, .h = center_h },

    .{ .button = .triangle, .label = "TRIANGLE", .id = "##pad_tri", .x = 463, .y = 99, .accent = tri_color },
    .{ .button = .square, .label = "SQUARE", .id = "##pad_sqr", .x = 424, .y = 137, .accent = sqr_color },
    .{ .button = .circle, .label = "CIRCLE", .id = "##pad_cir", .x = 502, .y = 137, .accent = cir_color },
    .{ .button = .cross, .label = "CROSS", .id = "##pad_crs", .x = 463, .y = 175, .accent = crs_color },
};

config: *Config,
keymap: KeyMap = .{},
draft: KeyMap = .{},
is_open: bool = false,
listening_button: ?Button = null,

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

fn rgba(c: [4]f32) u32 {
    return zgui.colorConvertFloat4ToU32(c);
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
    const origin_local = zgui.getCursorPos();
    const origin_screen = zgui.getCursorScreenPos();
    const offset_x = @max(0.0, (content_w - pad_w) * 0.5);
    const pad_screen_x = origin_screen[0] + offset_x;
    const pad_screen_y = origin_screen[1];

    const dl = zgui.getWindowDrawList();
    drawControllerBody(dl, pad_screen_x, pad_screen_y, 1.5, rgba(body_border_color));
    drawControllerBody(dl, pad_screen_x, pad_screen_y, 0.0, rgba(body_bg_color));

    dl.addCircle(.{ .p = .{ pad_screen_x + 164.0, pad_screen_y + 154.0 }, .r = 84.0, .col = rgba(ring_color), .num_segments = 48 });
    dl.addCircle(.{ .p = .{ pad_screen_x + 496.0, pad_screen_y + 154.0 }, .r = 84.0, .col = rgba(ring_color), .num_segments = 48 });

    zgui.pushFont(null, 15.0);
    const brand = "nuPSX";
    const brand_size = zgui.calcTextSize(brand, .{});
    dl.addTextUnformatted(
        .{ pad_screen_x + (pad_w - brand_size[0]) * 0.5, pad_screen_y + 124.0 },
        rgba(body_border_color),
        brand,
    );
    zgui.popFont();

    for (pad_buttons) |pb| {
        zgui.setCursorPos(.{ origin_local[0] + offset_x + pb.x, origin_local[1] + pb.y });
        self.drawPadButton(pb, dl);
    }

    zgui.setCursorPos(.{ origin_local[0], origin_local[1] + pad_h + 12.0 });
    zgui.separator();
    zgui.dummy(.{ .w = 0, .h = 8 });

    if (zgui.button("Save", .{ .w = footer_button_width, .h = 0 })) {
        self.keymap = self.draft;
        self.keymap.saveToConfig(self.config);
        self.config.saveConfig();
        self.listening_button = null;
        self.is_open = false;
        zgui.closeCurrentPopup();
    }
    zgui.sameLine(.{ .spacing = 10 });
    if (widgets.greyButton("Cancel", footer_button_width, 0)) {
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

fn drawTangentCapsule(dl: zgui.DrawList, x1: f32, y1: f32, r1: f32, x2: f32, y2: f32, r2: f32, col: u32) void {
    const dx = x2 - x1;
    const dy = y2 - y1;
    const dist = @sqrt(dx * dx + dy * dy);
    const base = std.math.atan2(dy, dx);
    const offset = std.math.acos(std.math.clamp((r1 - r2) / dist, -1.0, 1.0));

    const a1 = base + offset;
    const a2 = base - offset;

    dl.addQuadFilled(.{
        .p1 = .{ x1 + r1 * @cos(a1), y1 + r1 * @sin(a1) },
        .p2 = .{ x2 + r2 * @cos(a1), y2 + r2 * @sin(a1) },
        .p3 = .{ x2 + r2 * @cos(a2), y2 + r2 * @sin(a2) },
        .p4 = .{ x1 + r1 * @cos(a2), y1 + r1 * @sin(a2) },
        .col = col,
    });
    dl.addCircleFilled(.{ .p = .{ x2, y2 }, .r = r2, .col = col, .num_segments = 36 });
}

fn drawControllerBody(dl: zgui.DrawList, ox: f32, oy: f32, pad: f32, col: u32) void {
    const lx = ox + 164.0;
    const rx = ox + 496.0;
    const cy = oy + 154.0;
    const main_r = 92.0 + pad;
    const tip_r = 44.0 + pad;

    dl.addRectFilled(.{
        .pmin = .{ ox + 122.0 - pad, oy + 4.0 - pad },
        .pmax = .{ ox + 206.0 + pad, oy + 96.0 + pad },
        .col = col,
        .rounding = 16.0,
    });
    dl.addRectFilled(.{
        .pmin = .{ ox + 454.0 - pad, oy + 4.0 - pad },
        .pmax = .{ ox + 538.0 + pad, oy + 96.0 + pad },
        .col = col,
        .rounding = 16.0,
    });

    dl.addRectFilled(.{
        .pmin = .{ lx, oy + 90.0 - pad },
        .pmax = .{ rx, oy + 226.0 + pad },
        .col = col,
    });

    drawTangentCapsule(dl, lx, cy, main_r, lx - 56.0, cy + 166.0, tip_r, col);
    drawTangentCapsule(dl, rx, cy, main_r, rx + 56.0, cy + 166.0, tip_r, col);

    dl.addCircleFilled(.{ .p = .{ lx, cy }, .r = main_r, .col = col, .num_segments = 48 });
    dl.addCircleFilled(.{ .p = .{ rx, cy }, .r = main_r, .col = col, .num_segments = 48 });
}

fn drawPadButton(self: *@This(), pb: PadButton, dl: zgui.DrawList) void {
    const pos = zgui.getCursorScreenPos();
    const is_listening = self.listening_button == pb.button;

    if (is_listening) {
        zgui.pushStyleColor4f(.{ .idx = .button, .c = listening_color });
        zgui.pushStyleColor4f(.{ .idx = .button_hovered, .c = listening_color });
        if (zgui.button(pb.id, .{ .w = pb.w, .h = pb.h })) {
            self.listening_button = null;
        }
        zgui.popStyleColor(.{ .count = 2 });
    } else {
        if (widgets.greyButton(pb.id, pb.w, pb.h)) {
            self.listening_button = pb.button;
        }
    }

    var key_name_buf: [64]u8 = undefined;
    var key_text: [:0]const u8 = "...";
    if (!is_listening) {
        key_text = keymap_mod.formatKeyName(self.draft.get(pb.button), &key_name_buf);
    }

    dl.pushClipRect(.{
        .pmin = .{ pos[0] + 3.0, pos[1] + 2.0 },
        .pmax = .{ pos[0] + pb.w - 3.0, pos[1] + pb.h - 2.0 },
    });
    defer dl.popClipRect();

    zgui.pushFont(null, 10.0);
    const label_size = zgui.calcTextSize(pb.label, .{});
    const label_col = if (is_listening) key_text_color else pb.accent;
    dl.addTextUnformatted(
        .{ pos[0] + (pb.w - label_size[0]) * 0.5, pos[1] + 2.0 },
        rgba(label_col),
        pb.label,
    );
    zgui.popFont();

    zgui.pushFont(null, 13.0);
    const key_size = zgui.calcTextSize(key_text, .{});
    dl.addTextUnformatted(
        .{ pos[0] + (pb.w - key_size[0]) * 0.5, pos[1] + pb.h - key_size[1] - 3.0 },
        rgba(key_text_color),
        key_text,
    );
    zgui.popFont();
}
