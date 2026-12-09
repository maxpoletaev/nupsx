const std = @import("std");
const zgui = @import("zgui");

const consts = @import("../consts.zig");
const BIOS = @import("../mem.zig").BIOS;
const Config = @import("../config.zig").Config;
const host_paths = @import("../host_paths.zig");
const Args = @import("../args.zig").Args;
const RendererBackend = @import("../args.zig").RendererBackend;
const FileBrowser = @import("FileBrowser.zig");
const PathInput = FileBrowser.PathInput;
const widgets = @import("widgets.zig");

const upscale_combo_width = 150.0;
const renderer_combo_width = 130.0;
const browse_button_width = 80.0;
const browse_button_spacing = 8.0;
const modal_width = 700.0;
const modal_height = 480.0;
const modal_margin = 60.0;
const window_padding = 20.0;
const section_spacing = 10.0;
const button_width = 100.0;

const error_color: [4]f32 = .{ 1.0, 0.35, 0.35, 1.0 };

pub const Values = struct {
    shader_enabled: bool = true,
    upscale: u32 = 1,
    renderer: RendererBackend = .threaded,
    pgxp: bool = false,
    auto_resume: bool = true,
    bios: PathInput = .{},
    memcard: PathInput = .{},

    pub fn fromConfig(config: *const Config) Values {
        var values: Values = .{};
        values.memcard.set(host_paths.default_memcard_path);

        if (config.getBool("shader_enabled")) |v| values.shader_enabled = v;
        if (config.getInt(u32, "upscale")) |v| {
            if (v >= 1 and v <= consts.max_upscale) values.upscale = v;
        }
        if (config.getEnum(RendererBackend, "renderer")) |v| values.renderer = v;
        if (config.getBool("pgxp")) |v| values.pgxp = v;
        if (config.getBool("auto_resume")) |v| values.auto_resume = v;
        if (config.get("bios")) |v| values.bios.set(v);
        if (config.get("memcard")) |v| {
            if (v.len > 0) values.memcard.set(v);
        }

        return values;
    }

    pub fn applyArgs(self: *Values, args: Args) void {
        if (args.bios_path.len != 0) self.bios.set(args.bios_path);
        if (args.memcard_path.len != 0) self.memcard.set(args.memcard_path);
        if (args.renderer) |r| self.renderer = r;
        if (args.upscale) |u| self.upscale = u;
        if (args.pgxp) self.pgxp = true;
        if (args.no_shader) self.shader_enabled = false;
        if (args.no_resume) self.auto_resume = false;
    }
};

io: std.Io,
config: *Config,
values: Values = .{},
draft: Values = .{}, // edited in the modal, committed on Save
is_open: bool = false,
error_message: ?[:0]const u8 = null,

pub fn init(io: std.Io, config: *Config, initial: Values) @This() {
    return .{
        .io = io,
        .config = config,
        .values = initial,
    };
}

pub fn open(self: *@This()) void {
    self.draft = self.values;
    self.error_message = null;
    self.is_open = true;
}

pub fn saveToConfig(self: *const @This()) void {
    self.config.setBool("shader_enabled", self.values.shader_enabled);
    self.config.setInt("upscale", self.values.upscale);
    self.config.setEnum("renderer", self.values.renderer);
    self.config.setBool("pgxp", self.values.pgxp);
    self.config.setBool("auto_resume", self.values.auto_resume);
    self.config.set("bios", self.values.bios.path());
    self.config.set("memcard", self.values.memcard.path());
    self.config.saveConfig();
}

fn isValidBios(self: *const @This(), path: []const u8) bool {
    const file = std.Io.Dir.openFile(.cwd(), self.io, path, .{}) catch return false;
    defer file.close(self.io);
    const len = file.length(self.io) catch return false;
    return len == BIOS.bios_rom_size;
}

fn validateDraft(self: *@This()) bool {
    const bios = self.draft.bios.path();
    if (bios.len > 0 and !self.isValidBios(bios)) {
        self.error_message = "BIOS file not found or not 512 KB";
        return false;
    }
    self.error_message = null;
    return true;
}

pub fn update(self: *@This(), parent_w: f32, parent_h: f32, browser: *FileBrowser) bool {
    if (!self.is_open) return false;
    zgui.openPopup("Settings", .{});

    zgui.setNextWindowSize(.{
        .w = @min(modal_width, parent_w - modal_margin),
        .h = @min(modal_height, parent_h - modal_margin),
        .cond = .always,
    });
    zgui.setNextWindowPos(.{
        .x = parent_w * 0.5,
        .y = parent_h * 0.5,
        .pivot_x = 0.5,
        .pivot_y = 0.5,
        .cond = .always,
    });

    zgui.pushStyleVar2f(.{ .idx = .window_padding, .v = .{ window_padding, window_padding } });
    const visible = zgui.beginPopupModal("Settings", .{
        .popen = &self.is_open,
        .flags = .{
            .no_resize = true,
            .no_collapse = true,
            .no_scrollbar = true,
            .no_scroll_with_mouse = true,
        },
    });
    zgui.popStyleVar(.{ .count = 1 });
    if (!visible) return false;
    defer zgui.endPopup();

    var saved = false;
    const content_w = zgui.getContentRegionAvail()[0];
    const input_w = content_w - browse_button_width - browse_button_spacing;
    const error_h: f32 = if (self.error_message != null) zgui.getTextLineHeightWithSpacing() + 4.0 else 0.0;
    const footer_h = zgui.getFrameHeightWithSpacing() + 18.0 + error_h;

    if (zgui.beginTabBar("##SettingsTabs", .{})) {
        defer zgui.endTabBar();

        if (zgui.beginTabItem("Graphics", .{})) {
            defer zgui.endTabItem();

            if (zgui.beginChild("##GraphicsTab", .{ .w = 0, .h = -footer_h })) {
                zgui.dummy(.{ .w = 0, .h = 6 });

                {
                    zgui.alignTextToFramePadding();
                    zgui.text("Renderer Backend:", .{});
                    zgui.sameLine(.{ .spacing = 10 });
                    var renderer_idx: i32 = @backingInt(self.draft.renderer);
                    zgui.pushItemWidth(renderer_combo_width);
                    if (zgui.combo("##renderer", .{
                        .current_item = &renderer_idx,
                        .items_separated_by_zeros = "Software\x00Threaded\x00OpenGL\x00",
                    })) self.draft.renderer = @fromBackingInt(@intCast(renderer_idx));
                    zgui.popItemWidth();
                    widgets.hint("Threaded runs the software rasterizer on a separate thread");
                    widgets.hint("OpenGL is faster (especially for upscaled res), but incomplete");
                    zgui.dummy(.{ .w = 0, .h = section_spacing });
                }

                {
                    zgui.alignTextToFramePadding();
                    zgui.text("Internal Resolution:", .{});
                    zgui.sameLine(.{ .spacing = 10 });
                    var upscale_idx: i32 = @intCast(self.draft.upscale - 1);
                    zgui.pushItemWidth(upscale_combo_width);
                    if (zgui.combo("##upscale", .{
                        .current_item = &upscale_idx,
                        .items_separated_by_zeros = "1x (~240p)\x00" ++
                            "2x (~480p)\x00" ++
                            "3x (~720p)\x00" ++
                            "4x (~960p)\x00" ++
                            "5x (~1080p)\x00" ++
                            "6x (~1440p)\x00" ++
                            "7x (~1680p)\x00" ++
                            "8x (~4K)\x00",
                    })) self.draft.upscale = @intCast(upscale_idx + 1);
                    zgui.popItemWidth();
                    widgets.hint("Higher rendering quality at the cost of performance");
                    zgui.dummy(.{ .w = 0, .h = section_spacing });
                }

                {
                    _ = zgui.checkbox("Geometry Correction (PGXP)", .{ .v = &self.draft.pgxp });
                    widgets.hint("Reduces polygon jitter (works best with upscaling)");
                    zgui.dummy(.{ .w = 0, .h = section_spacing });
                }

                {
                    _ = zgui.checkbox("Enable NTSC Shader", .{ .v = &self.draft.shader_enabled });
                    widgets.hint("Simulates composite video artifacts");
                }
            }
            zgui.endChild();
        }

        if (zgui.beginTabItem("System", .{})) {
            defer zgui.endTabItem();

            if (zgui.beginChild("##SystemTab", .{ .w = 0, .h = -footer_h })) {
                zgui.dummy(.{ .w = 0, .h = 6 });

                {
                    zgui.text("BIOS File:", .{});
                    zgui.pushItemWidth(input_w);
                    _ = zgui.inputTextWithHint("##bios", .{ .hint = "Bundled OpenBIOS", .buf = &self.draft.bios.buf });
                    zgui.popItemWidth();
                    zgui.sameLine(.{ .spacing = browse_button_spacing });
                    if (zgui.button("Browse##bios", .{ .w = browse_button_width, .h = 0 })) {
                        browser.open(.bios);
                    }
                    widgets.hint("Select a 512 KB PS1 BIOS dump (leave empty to use bundled OpenBIOS)");
                    widgets.hint("NOTE: Changing BIOS will break existing saved states");
                    zgui.dummy(.{ .w = 0, .h = section_spacing });
                }

                {
                    zgui.text("Memory Card Path:", .{});
                    zgui.pushItemWidth(input_w);
                    _ = zgui.inputText("##memcard", .{ .buf = &self.draft.memcard.buf });
                    zgui.popItemWidth();
                    zgui.sameLine(.{ .spacing = browse_button_spacing });
                    if (zgui.button("Browse##memcard", .{ .w = browse_button_width, .h = 0 })) {
                        browser.open(.memcard);
                    }
                    widgets.hint("Auto-created if not found");
                    zgui.dummy(.{ .w = 0, .h = section_spacing });
                }

                {
                    _ = zgui.checkbox("Auto-Save & Resume", .{ .v = &self.draft.auto_resume });
                    widgets.hint("Preserve game state on exit and restore on next launch");
                }
            }
            zgui.endChild();
        }
    }

    if (browser.is_open and browser.kind != .game) {
        if (browser.update(parent_w, parent_h)) |picked| {
            switch (browser.kind) {
                .bios => self.draft.bios.set(picked),
                .memcard => self.draft.memcard.set(picked),
                .game => {},
            }
            self.error_message = null;
        }
    }

    if (self.error_message) |msg| {
        zgui.textColored(error_color, "{s}", .{msg});
        zgui.dummy(.{ .w = 0, .h = 4 });
    }

    zgui.separator();
    zgui.dummy(.{ .w = 0, .h = 8 });

    if (zgui.button("Save", .{ .w = button_width, .h = 0 })) {
        if (self.validateDraft()) {
            if (self.draft.memcard.path().len == 0) {
                self.draft.memcard.set(host_paths.default_memcard_path);
            }
            self.values = self.draft;
            self.saveToConfig();
            self.is_open = false;
            saved = true;
            zgui.closeCurrentPopup();
        }
    }
    zgui.sameLine(.{ .spacing = 10 });
    if (widgets.greyButton("Cancel", button_width, 0)) {
        self.is_open = false;
        zgui.closeCurrentPopup();
    }

    return saved;
}
