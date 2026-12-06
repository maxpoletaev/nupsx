const std = @import("std");
const glfw = @import("zglfw");
const zopengl = @import("zopengl");
const zgui = @import("zgui");
const options = @import("build_options");

const imgui_fix = @import("../imgui_fix.zig");
const assets = @import("../assets/embed.zig");
const gpu_mod = @import("../gpu.zig");
const sio0_mod = @import("../sio0.zig");
const BIOS = @import("../mem.zig").BIOS;
const Config = @import("../config.zig").Config;
const host_paths = @import("../host_paths.zig");
const FileBrowser = @import("FileBrowser.zig");
const SettingsModal = @import("SettingsModal.zig");
const widgets = @import("widgets.zig");

const GPU = gpu_mod.GPU;
const SIO0 = sio0_mod.SIO0;

const gl = zopengl.bindings;
const log = std.log.scoped(.ui);

const gl_version = .{ 4, 1 };
const window_title = "nuPSX";
const scale = 3;
const game_width = 320 * scale;
const game_height = 240 * scale;
const initial_menu_height = 26;
const window_width = game_width;
const window_height = game_height + initial_menu_height;
const ntsc_width = 960;
const ntsc_height = 720;

const default_font = assets.departure_mono_otf;
const default_font_size = 16.0;
const max_recent_games = 10;

const bg_color: [4]f32 = .{ 0.07, 0.08, 0.10, 1.0 };
const card_bg_color: [4]f32 = .{ 0.10, 0.11, 0.14, 1.0 };
const card_border_color: [4]f32 = .{ 0.18, 0.21, 0.26, 1.0 };
const row_hover_color: [4]f32 = .{ 0.15, 0.21, 0.29, 1.0 };
const row_active_color: [4]f32 = .{ 0.18, 0.27, 0.38, 1.0 };
const title_color: [4]f32 = .{ 0.94, 0.97, 1.0, 1.0 };
const accent_color: [4]f32 = .{ 0.35, 0.75, 1.0, 1.0 };
const subtitle_color: [4]f32 = .{ 0.56, 0.60, 0.68, 1.0 };
const muted_color: [4]f32 = .{ 0.52, 0.56, 0.63, 1.0 };
const error_color: [4]f32 = .{ 1.0, 0.38, 0.38, 1.0 };
const error_bg_color: [4]f32 = .{ 0.26, 0.10, 0.10, 0.92 };

const vertex_shader_source = @embedFile("../shaders/display_vertex.glsl");
const fragment_shader_source = @embedFile("../shaders/display_fragment.glsl");
const ntsc_encoder_source = @embedFile("../shaders/ntsc_encoder.glsl");
const ntsc_decoder_source = @embedFile("../shaders/ntsc_decoder.glsl");

fn createShaderProgram(vertex: []const u8, fragment: []const u8) !gl.Uint {
    const vertex_shader = gl.createShader(gl.VERTEX_SHADER);
    defer gl.deleteShader(vertex_shader);

    gl.shaderSource(vertex_shader, 1, &vertex.ptr, &(@as(c_int, @intCast(vertex.len))));
    gl.compileShader(vertex_shader);

    var success: gl.Int = undefined;
    gl.getShaderiv(vertex_shader, gl.COMPILE_STATUS, &success);
    if (success == 0) {
        var info_log: [512]u8 = undefined;
        gl.getShaderInfoLog(vertex_shader, 512, null, &info_log);
        log.err("vertex shader compilation failed: {s}", .{info_log});
        return error.ShaderCompilationFailed;
    }

    const fragment_shader = gl.createShader(gl.FRAGMENT_SHADER);
    defer gl.deleteShader(fragment_shader);

    gl.shaderSource(fragment_shader, 1, &fragment.ptr, &(@as(c_int, @intCast(fragment.len))));
    gl.compileShader(fragment_shader);

    gl.getShaderiv(fragment_shader, gl.COMPILE_STATUS, &success);
    if (success == 0) {
        var info_log: [512]u8 = undefined;
        gl.getShaderInfoLog(fragment_shader, 512, null, &info_log);
        log.err("fragment shader compilation failed: {s}", .{info_log});
        return error.ShaderCompilationFailed;
    }

    const shader_program = gl.createProgram();
    gl.attachShader(shader_program, vertex_shader);
    gl.attachShader(shader_program, fragment_shader);
    gl.linkProgram(shader_program);

    gl.getProgramiv(shader_program, gl.LINK_STATUS, &success);
    if (success == 0) {
        var info_log: [512]u8 = undefined;
        gl.getProgramInfoLog(shader_program, 512, null, &info_log);
        log.err("shader program linking failed: {s}", .{info_log});
        return error.ShaderLinkingFailed;
    }

    return shader_program;
}

const DisplayPass = struct {
    program: gl.Uint,
    u_display_offset: gl.Int,
    u_display_size: gl.Int,
    u_video_mode: gl.Int,
    u_display_range_y: gl.Int,
    u_vram_size: gl.Int,

    fn init() @This() {
        const program = createShaderProgram(vertex_shader_source, fragment_shader_source) catch {
            @panic("display shader compilation failed");
        };
        return .{
            .program = program,
            .u_display_offset = gl.getUniformLocation(program, "uDisplayOffset"),
            .u_display_size = gl.getUniformLocation(program, "uDisplaySize"),
            .u_video_mode = gl.getUniformLocation(program, "uVideoMode"),
            .u_display_range_y = gl.getUniformLocation(program, "uDisplayRangeY"),
            .u_vram_size = gl.getUniformLocation(program, "uVramSize"),
        };
    }

    fn draw(self: *@This(), fbo: gl.Uint, vram_tex: gl.Uint, vx: gl.Int, vy: gl.Int, fw: gl.Sizei, fh: gl.Sizei, gpu: *GPU) void {
        const color_depth = gpu.getColorDepth();
        const display_res = gpu.getDisplayRes();
        const start_x: f32 = @floatFromInt(gpu.gp1_display_area_start.x);
        var start_y: f32 = @floatFromInt(gpu.gp1_display_area_start.y);

        const res_scale: f32 = switch (color_depth) {
            .bit15 => @floatFromInt(gpu.renderer.framebuffer().upscale),
            .bit24 => 1.0, // always native since this is mostly mdec
        };
        const offset_x: f32 = switch (color_depth) {
            .bit15 => start_x * res_scale,
            .bit24 => start_x * (2.0 / 3.0),
        };
        start_y *= res_scale;
        const vram_size_x: f32 = switch (color_depth) {
            .bit15 => 1024.0 * res_scale,
            .bit24 => 682.0,
        };

        gl.bindFramebuffer(gl.FRAMEBUFFER, fbo);
        gl.viewport(vx, vy, fw, fh);
        if (fbo != 0) gl.clear(gl.COLOR_BUFFER_BIT);
        gl.useProgram(self.program);
        gl.activeTexture(gl.TEXTURE0);
        gl.bindTexture(gl.TEXTURE_2D, vram_tex);
        gl.uniform2f(self.u_display_offset, offset_x, start_y);
        gl.uniform2f(self.u_display_size, @as(f32, @floatFromInt(display_res[0])) * res_scale, @as(f32, @floatFromInt(display_res[1])) * res_scale);
        gl.uniform1i(self.u_video_mode, @intCast(gpu.getVideoMode()));
        gl.uniform2f(self.u_display_range_y, @floatFromInt(gpu.gp1_display_range_y.y1), @floatFromInt(gpu.gp1_display_range_y.y2));
        gl.uniform2f(self.u_vram_size, vram_size_x, 512.0 * res_scale);
        gl.drawArrays(gl.TRIANGLES, 0, 6);
    }

    fn deinit(self: *@This()) void {
        gl.deleteProgram(self.program);
    }
};

const NtscEncoder = struct {
    program: gl.Uint,
    u_resolution: gl.Int,
    u_frame: gl.Int,
    u_noise: gl.Int,

    fn init() @This() {
        const program = createShaderProgram(vertex_shader_source, ntsc_encoder_source) catch {
            @panic("ntsc encoder compilation failed");
        };
        return .{
            .program = program,
            .u_resolution = gl.getUniformLocation(program, "uResolution"),
            .u_frame = gl.getUniformLocation(program, "uFrame"),
            .u_noise = gl.getUniformLocation(program, "uNoise"),
        };
    }

    fn draw(self: *@This(), fbo: gl.Uint, rgb_tex: gl.Uint, fw: gl.Sizei, fh: gl.Sizei, frame: gl.Int) void {
        gl.bindFramebuffer(gl.FRAMEBUFFER, fbo);
        gl.viewport(0, 0, fw, fh);
        gl.clear(gl.COLOR_BUFFER_BIT);
        gl.useProgram(self.program);
        gl.activeTexture(gl.TEXTURE0);
        gl.bindTexture(gl.TEXTURE_2D, rgb_tex);
        gl.uniform2f(self.u_resolution, @floatFromInt(fw), @floatFromInt(fh));
        gl.uniform1i(self.u_frame, frame);
        gl.uniform1f(self.u_noise, 0.03);
        gl.drawArrays(gl.TRIANGLES, 0, 6);
    }

    fn deinit(self: *@This()) void {
        gl.deleteProgram(self.program);
    }
};

const NtscDecoder = struct {
    program: gl.Uint,
    u_resolution: gl.Int,
    u_frame: gl.Int,

    fn init() @This() {
        const program = createShaderProgram(vertex_shader_source, ntsc_decoder_source) catch {
            @panic("ntsc decoder compilation failed");
        };
        return .{
            .program = program,
            .u_resolution = gl.getUniformLocation(program, "uResolution"),
            .u_frame = gl.getUniformLocation(program, "uFrame"),
        };
    }

    fn draw(self: *@This(), output_fbo: gl.Uint, composite_tex: gl.Uint, w: gl.Sizei, h: gl.Sizei, frame: gl.Int) void {
        gl.bindFramebuffer(gl.FRAMEBUFFER, output_fbo);
        gl.viewport(0, 0, w, h);
        gl.useProgram(self.program);
        gl.activeTexture(gl.TEXTURE0);
        gl.bindTexture(gl.TEXTURE_2D, composite_tex);
        gl.uniform2f(self.u_resolution, @floatFromInt(w), @floatFromInt(h));
        gl.uniform1i(self.u_frame, frame);
        gl.drawArrays(gl.TRIANGLES, 0, 6);
    }

    fn deinit(self: *@This()) void {
        gl.deleteProgram(self.program);
    }
};

const KeyMapping = struct { glfw.Key, sio0_mod.Button };
const key_mappings = [_]KeyMapping{
    .{ glfw.Key.w, .up },
    .{ glfw.Key.a, .left },
    .{ glfw.Key.s, .down },
    .{ glfw.Key.d, .right },
    .{ glfw.Key.k, .cross },
    .{ glfw.Key.l, .circle },
    .{ glfw.Key.j, .square },
    .{ glfw.Key.i, .triangle },
    .{ glfw.Key.e, .l1 },
    .{ glfw.Key.q, .l2 },
    .{ glfw.Key.u, .r1 },
    .{ glfw.Key.o, .r2 },
    .{ glfw.Key.enter, .start },
    .{ glfw.Key.right_shift, .select },
};

const GamepadMapping = struct { u8, sio0_mod.Button };
const gamepad_mappings = [_]GamepadMapping{
    .{ @backingInt(glfw.Gamepad.Button.dpad_up), .up },
    .{ @backingInt(glfw.Gamepad.Button.dpad_down), .down },
    .{ @backingInt(glfw.Gamepad.Button.dpad_left), .left },
    .{ @backingInt(glfw.Gamepad.Button.dpad_right), .right },
    .{ @backingInt(glfw.Gamepad.Button.cross), .cross },
    .{ @backingInt(glfw.Gamepad.Button.circle), .circle },
    .{ @backingInt(glfw.Gamepad.Button.square), .square },
    .{ @backingInt(glfw.Gamepad.Button.triangle), .triangle },
    .{ @backingInt(glfw.Gamepad.Button.left_bumper), .l1 },
    .{ @backingInt(glfw.Gamepad.Button.left_thumb), .l2 },
    .{ @backingInt(glfw.Gamepad.Button.right_bumper), .r1 },
    .{ @backingInt(glfw.Gamepad.Button.right_thumb), .r2 },
    .{ @backingInt(glfw.Gamepad.Button.start), .start },
    .{ @backingInt(glfw.Gamepad.Button.back), .select },
};

const Hotkey = enum {
    mute_toggle,
    reset,
    open_game,
    pause_toggle,
    quit,
};

const HotkeyMapping = struct {
    key: glfw.Key,
    hotkey: Hotkey,
    require_mod: bool = false,
};

const hotkey_mappings = [_]HotkeyMapping{
    .{ .key = .m, .hotkey = .mute_toggle },
    .{ .key = .r, .hotkey = .reset, .require_mod = true },
    .{ .key = .o, .hotkey = .open_game, .require_mod = true },
    .{ .key = .p, .hotkey = .pause_toggle, .require_mod = true },
    .{ .key = .q, .hotkey = .quit, .require_mod = true },
};

pub const Action = union(enum) {
    open_game: []const u8,
    boot_bios,
    close_game,
    reset,
    toggle_mute,
    apply_settings: SettingsModal.Values,

    pub fn deinit(self: Action, allocator: std.mem.Allocator) void {
        switch (self) {
            .open_game => |p| allocator.free(p),
            else => {},
        }
    }
};

fn isPrimaryModifierDown(window: *glfw.Window) bool {
    return glfw.getKey(window, .left_super) == .press or
        glfw.getKey(window, .right_super) == .press or
        glfw.getKey(window, .left_control) == .press or
        glfw.getKey(window, .right_control) == .press;
}

fn rgba(c: [4]f32, alpha: f32) u32 {
    return zgui.colorConvertFloat4ToU32(.{ c[0], c[1], c[2], c[3] * alpha });
}

fn displayNameFromPath(path: []const u8) []const u8 {
    const basename = std.fs.path.basename(path);
    if (std.mem.lastIndexOfScalar(u8, basename, '.')) |dot| {
        if (dot > 0) return basename[0..dot];
    }
    return basename;
}

pub const MainWindow = struct {
    allocator: std.mem.Allocator,
    io: std.Io,
    config: *Config,
    window: *glfw.Window,
    gpu: *GPU,
    joy: *SIO0,

    vram_tex: gl.Uint,
    vram_tex_depth: ?gpu_mod.ColorDepth = null,
    vram_tex_size: [2]gl.Sizei = .{ 0, 0 },
    vao: gl.Uint,
    vbo: gl.Uint,
    display: DisplayPass,
    encoder: NtscEncoder,
    decoder: NtscDecoder,
    rgb_fbo: gl.Uint,
    rgb_tex: gl.Uint,
    composite_fbo: gl.Uint,
    composite_tex: gl.Uint,
    output_fbo: gl.Uint,
    output_tex: gl.Uint,
    ntsc_frame: gl.Int,

    browser: *FileBrowser,
    settings: SettingsModal,
    recent_games: std.ArrayList([]u8) = .empty,
    pending_actions: std.ArrayList(Action) = .empty,
    hotkey_down: std.enums.EnumArray(Hotkey, bool) = .initFill(false),

    game_active: bool = false,
    user_paused: bool = false,
    muted: bool = false,
    uncapped: bool = false,
    is_running: bool = true,
    menu_bar_height: f32 = initial_menu_height,

    last_fps_update_time: f64 = 0,
    frame_count: u64 = 0,
    next_frame_time: f64 = 0,
    game_name: ?[]const u8 = null,
    error_message: ?[]u8 = null,

    var active_instance: ?*@This() = null;

    const vertices = [_]f32{ // [x, y, u, v]
        -1.0, 1.0, 0.0, 0.0, // top left
        -1.0, -1.0, 0.0, 1.0, // bottom left
        1.0, -1.0, 1.0, 1.0, // bottom right
        -1.0, 1.0, 0.0, 0.0, // top left
        1.0, -1.0, 1.0, 1.0, // bottom right
        1.0, 1.0, 1.0, 0.0, // top right
    };

    pub fn init(
        allocator: std.mem.Allocator,
        io: std.Io,
        config: *Config,
        initial_settings: SettingsModal.Values,
        gpu: *GPU,
        joy: *SIO0,
    ) *@This() {
        glfw.init() catch @panic("GLFW");
        glfw.windowHint(.context_version_major, gl_version[0]);
        glfw.windowHint(.context_version_minor, gl_version[1]);
        glfw.windowHint(.opengl_profile, .opengl_core_profile);
        glfw.windowHint(.opengl_forward_compat, true);
        glfw.windowHint(.cocoa_retina_framebuffer, true);
        glfw.windowHint(.client_api, .opengl_api);
        glfw.windowHint(.doublebuffer, true);

        const window = glfw.createWindow(window_width, window_height, window_title, null, null) catch @panic("GLFW");

        glfw.makeContextCurrent(window);
        glfw.swapInterval(0);

        zopengl.loadCoreProfile(glfw.getProcAddress, gl_version[0], gl_version[1]) catch @panic("OpenGL");
        gpu.renderer.initBackend();

        zgui.init(allocator);
        zgui.backend.init(window);

        const style = zgui.getStyle();
        zgui.styleColorsDark(style);
        style.window_rounding = 6.0;
        style.frame_rounding = 4.0;
        style.popup_rounding = 6.0;
        style.child_rounding = 6.0;
        style.window_border_size = 1.0;
        style.frame_padding = .{ 8.0, 5.0 };
        style.item_spacing = .{ 8.0, 6.0 };
        style.setColor(.menu_bar_bg, .{ 0.09, 0.10, 0.13, 1.0 });
        style.setColor(.popup_bg, .{ 0.10, 0.11, 0.14, 0.98 });
        style.setColor(.window_bg, bg_color);
        style.setColor(.border, card_border_color);
        style.setColor(.header, .{ 0.16, 0.28, 0.42, 0.85 });
        style.setColor(.header_hovered, .{ 0.20, 0.36, 0.54, 0.90 });
        style.setColor(.header_active, .{ 0.24, 0.44, 0.66, 1.0 });
        style.setColor(.button, .{ 0.17, 0.42, 0.66, 1.0 });
        style.setColor(.button_hovered, .{ 0.22, 0.50, 0.78, 1.0 });
        style.setColor(.button_active, .{ 0.14, 0.35, 0.56, 1.0 });

        _ = zgui.io.addFontFromMemory(default_font, default_font_size);

        // VAO and VBO for fullscreen quad
        var vao: gl.Uint = undefined;
        var vbo: gl.Uint = undefined;
        gl.genVertexArrays(1, &vao);
        gl.genBuffers(1, &vbo);
        gl.bindVertexArray(vao);
        gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
        gl.bufferData(gl.ARRAY_BUFFER, @intCast(vertices.len * @sizeOf(f32)), &vertices, gl.STATIC_DRAW);
        gl.vertexAttribPointer(0, 2, gl.FLOAT, gl.FALSE, 4 * @sizeOf(f32), null);
        gl.enableVertexAttribArray(0);
        gl.vertexAttribPointer(1, 2, gl.FLOAT, gl.FALSE, 4 * @sizeOf(f32), @ptrFromInt(2 * @sizeOf(f32)));
        gl.enableVertexAttribArray(1);

        // VRAM texture
        var vram_tex: gl.Uint = undefined;
        gl.genTextures(1, &vram_tex);
        gl.bindTexture(gl.TEXTURE_2D, vram_tex);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);

        // RGB FBO (display pass output, input to NTSC encoder)
        var rgb_fbo: gl.Uint = undefined;
        var rgb_tex: gl.Uint = undefined;
        gl.genFramebuffers(1, &rgb_fbo);
        gl.genTextures(1, &rgb_tex);
        gl.bindTexture(gl.TEXTURE_2D, rgb_tex);
        gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGB8, game_width, game_height, 0, gl.RGB, gl.UNSIGNED_BYTE, null);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
        gl.bindFramebuffer(gl.FRAMEBUFFER, rgb_fbo);
        gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, rgb_tex, 0);

        // Composite signal FBO (R16F to preserve full dynamic range)
        var composite_fbo: gl.Uint = undefined;
        var composite_tex: gl.Uint = undefined;
        gl.genFramebuffers(1, &composite_fbo);
        gl.genTextures(1, &composite_tex);
        gl.bindTexture(gl.TEXTURE_2D, composite_tex);
        gl.texImage2D(gl.TEXTURE_2D, 0, gl.R16F, ntsc_width, ntsc_height, 0, gl.RED, gl.FLOAT, null);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
        gl.bindFramebuffer(gl.FRAMEBUFFER, composite_fbo);
        gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, composite_tex, 0);

        // Output FBO: decoder renders here at fixed ntsc resolution, then blitted to window
        var output_fbo: gl.Uint = undefined;
        var output_tex: gl.Uint = undefined;
        gl.genFramebuffers(1, &output_fbo);
        gl.genTextures(1, &output_tex);
        gl.bindTexture(gl.TEXTURE_2D, output_tex);
        gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGB8, ntsc_width, ntsc_height, 0, gl.RGB, gl.UNSIGNED_BYTE, null);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
        gl.bindFramebuffer(gl.FRAMEBUFFER, output_fbo);
        gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, output_tex, 0);
        gl.bindFramebuffer(gl.FRAMEBUFFER, 0);

        const start_dir = config.get("current_dir") orelse host_paths.home_path;
        const browser = FileBrowser.init(allocator, io, start_dir);
        const settings = SettingsModal.init(io, config, initial_settings);

        const self = allocator.create(@This()) catch @panic("OOM");
        self.* = .{
            .allocator = allocator,
            .io = io,
            .config = config,
            .window = window,
            .gpu = gpu,
            .joy = joy,
            .vram_tex = vram_tex,
            .vao = vao,
            .vbo = vbo,
            .display = DisplayPass.init(),
            .encoder = NtscEncoder.init(),
            .decoder = NtscDecoder.init(),
            .rgb_fbo = rgb_fbo,
            .rgb_tex = rgb_tex,
            .composite_fbo = composite_fbo,
            .composite_tex = composite_tex,
            .output_fbo = output_fbo,
            .output_tex = output_tex,
            .ntsc_frame = 0,
            .browser = browser,
            .settings = settings,
            .uncapped = options.uncapped,
        };

        self.loadRecentGames();

        std.debug.assert(active_instance == null);
        active_instance = self;
        _ = glfw.setDropCallback(window, dropCallback);

        return self;
    }

    pub fn deinit(self: *@This()) void {
        self.config.set("current_dir", self.browser.currentDir());
        self.saveRecentGames();
        self.config.saveConfig();

        active_instance = null;

        for (self.pending_actions.items) |act| act.deinit(self.allocator);
        self.pending_actions.deinit(self.allocator);

        for (self.recent_games.items) |path| self.allocator.free(path);
        self.recent_games.deinit(self.allocator);

        if (self.game_name) |f| self.allocator.free(f);
        if (self.error_message) |e| self.allocator.free(e);

        self.browser.deinit();

        gl.deleteTextures(1, &self.vram_tex);
        gl.deleteTextures(1, &self.rgb_tex);
        gl.deleteFramebuffers(1, &self.rgb_fbo);
        gl.deleteTextures(1, &self.composite_tex);
        gl.deleteFramebuffers(1, &self.composite_fbo);
        gl.deleteTextures(1, &self.output_tex);
        gl.deleteFramebuffers(1, &self.output_fbo);
        gl.deleteBuffers(1, &self.vbo);
        gl.deleteVertexArrays(1, &self.vao);
        self.display.deinit();
        self.encoder.deinit();
        self.decoder.deinit();

        zgui.backend.deinit();
        zgui.deinit();
        self.window.destroy();
        glfw.terminate();

        const allocator = self.allocator;
        allocator.destroy(self);
    }

    pub fn isModalOpen(self: *const @This()) bool {
        return self.browser.is_open or self.settings.is_open;
    }

    pub fn isEmulating(self: *const @This()) bool {
        return self.game_active and !self.user_paused and !self.isModalOpen();
    }

    pub fn setGameActive(self: *@This(), active: bool, path: ?[]const u8) void {
        self.game_active = active;
        self.user_paused = false;
        self.frame_count = 0;
        self.last_fps_update_time = glfw.getTime();
        self.next_frame_time = glfw.getTime();

        if (self.game_name) |old| self.allocator.free(old);
        if (active) {
            if (path) |p| {
                self.game_name = self.allocator.dupe(u8, displayNameFromPath(p)) catch @panic("OOM");
            } else {
                self.game_name = null;
            }
        } else {
            self.game_name = null;
            self.window.setTitle(window_title);
        }
    }

    pub fn setError(self: *@This(), msg: []const u8) void {
        if (self.error_message) |old| self.allocator.free(old);
        self.error_message = self.allocator.dupe(u8, msg) catch @panic("OOM");
    }

    pub fn clearError(self: *@This()) void {
        if (self.error_message) |old| {
            self.allocator.free(old);
            self.error_message = null;
        }
    }

    pub fn setUncapped(self: *@This(), uncapped: bool) void {
        self.uncapped = uncapped;
        self.next_frame_time = glfw.getTime();
    }

    pub fn setMuted(self: *@This(), muted: bool) void {
        self.muted = muted;
    }

    pub fn invalidateVramTexture(self: *@This()) void {
        self.vram_tex_depth = null;
    }

    pub fn addRecentGame(self: *@This(), path: []const u8) void {
        if (path.len == 0) return;

        for (self.recent_games.items, 0..) |existing, i| {
            if (std.mem.eql(u8, existing, path)) {
                const moved = self.recent_games.orderedRemove(i);
                self.recent_games.insert(self.allocator, 0, moved) catch @panic("OOM");
                self.saveRecentGames();
                self.config.saveConfig();
                return;
            }
        }

        const copy = self.allocator.dupe(u8, path) catch @panic("OOM");
        self.recent_games.insert(self.allocator, 0, copy) catch @panic("OOM");

        while (self.recent_games.items.len > max_recent_games) {
            if (self.recent_games.pop()) |removed| {
                self.allocator.free(removed);
            }
        }

        self.saveRecentGames();
        self.config.saveConfig();
    }

    fn clearRecentGames(self: *@This()) void {
        for (self.recent_games.items) |path| self.allocator.free(path);
        self.recent_games.clearRetainingCapacity();
        self.saveRecentGames();
        self.config.saveConfig();
    }

    fn loadRecentGames(self: *@This()) void {
        for (0..max_recent_games) |i| {
            var key_buf: [16]u8 = undefined;
            const key = std.fmt.bufPrint(&key_buf, "recent_{d}", .{i}) catch unreachable;
            if (self.config.get(key)) |path| {
                if (path.len > 0) {
                    const copy = self.allocator.dupe(u8, path) catch @panic("OOM");
                    self.recent_games.append(self.allocator, copy) catch @panic("OOM");
                }
            }
        }
    }

    fn saveRecentGames(self: *@This()) void {
        for (0..max_recent_games) |i| {
            var key_buf: [16]u8 = undefined;
            const key = std.fmt.bufPrint(&key_buf, "recent_{d}", .{i}) catch unreachable;
            if (i < self.recent_games.items.len) {
                self.config.set(key, self.recent_games.items[i]);
            } else {
                self.config.remove(key);
            }
        }
    }

    fn pushAction(self: *@This(), action: Action) void {
        self.pending_actions.append(self.allocator, action) catch @panic("OOM");
    }

    fn pushOpenGame(self: *@This(), path: []const u8) void {
        const copy = self.allocator.dupe(u8, path) catch @panic("OOM");
        self.pushAction(.{ .open_game = copy });
    }

    pub fn consumeAction(self: *@This()) ?Action {
        if (self.pending_actions.items.len == 0) return null;
        return self.pending_actions.orderedRemove(0);
    }

    fn isValidBios(self: *const @This(), path: []const u8) bool {
        const file = std.Io.Dir.openFile(.cwd(), self.io, path, .{}) catch return false;
        defer file.close(self.io);
        const len = file.length(self.io) catch return false;
        return len == BIOS.bios_rom_size;
    }

    fn dropCallback(_: *glfw.Window, count: i32, paths: [*][*:0]const u8) callconv(.c) void {
        const self = active_instance orelse return;
        if (count <= 0) return;

        const path = std.mem.sliceTo(paths[0], 0);
        self.clearError();

        if (std.ascii.endsWithIgnoreCase(path, ".cue") or
            std.ascii.endsWithIgnoreCase(path, ".exe"))
        {
            self.pushOpenGame(path);
            return;
        }

        if (std.ascii.endsWithIgnoreCase(path, ".mcd")) {
            self.settings.values.memcard.set(path);
            self.settings.saveToConfig();
            self.pushAction(.{ .apply_settings = self.settings.values });
            return;
        }

        if (std.ascii.endsWithIgnoreCase(path, ".bin") or
            std.ascii.endsWithIgnoreCase(path, ".rom"))
        {
            if (self.isValidBios(path)) {
                self.settings.values.bios.set(path);
                self.settings.saveToConfig();
                self.pushAction(.{ .apply_settings = self.settings.values });
            } else {
                self.pushOpenGame(path);
            }
        }
    }

    pub fn update(self: *@This()) void {
        const now = glfw.getTime();
        if (!self.uncapped and self.next_frame_time > now) {
            const sleep_seconds = self.next_frame_time - now;
            const ns: i96 = @intFromFloat(sleep_seconds * std.time.ns_per_s);
            self.io.sleep(.{ .nanoseconds = ns }, .awake) catch {};
        }

        glfw.pollEvents();
        self.handleInput();
        self.renderFrame(glfw.getTime(), true);

        const after = glfw.getTime();
        if (self.uncapped) {
            self.next_frame_time = after;
        } else {
            self.next_frame_time = @max(self.next_frame_time + self.gpu.targetFrameTime(), after);
        }
    }

    pub fn updateIdle(self: *@This()) void {
        glfw.waitEventsTimeout(1.0 / 60.0);
        self.handleInput();
        self.renderFrame(glfw.getTime(), false);
        self.next_frame_time = glfw.getTime();
    }

    fn handleInput(self: *@This()) void {
        if (self.window.shouldClose()) {
            self.is_running = false;
        }

        const ui_capturing = zgui.io.getWantCaptureKeyboard() or self.isModalOpen();

        if (!ui_capturing) {
            const mod_down = isPrimaryModifierDown(self.window);
            for (hotkey_mappings) |mapping| {
                const pressed = glfw.getKey(self.window, mapping.key) == .press and (!mapping.require_mod or mod_down);
                const was_pressed = self.hotkey_down.get(mapping.hotkey);
                if (pressed and !was_pressed) {
                    switch (mapping.hotkey) {
                        .mute_toggle => self.pushAction(.toggle_mute),
                        .reset => if (self.game_active) self.pushAction(.reset),
                        .open_game => self.browser.open(.game),
                        .pause_toggle => if (self.game_active) {
                            self.user_paused = !self.user_paused;
                        },
                        .quit => self.is_running = false,
                    }
                }
                self.hotkey_down.set(mapping.hotkey, pressed);
            }
        }

        if (!self.isEmulating() or ui_capturing) return;

        inline for (key_mappings) |mapping| {
            const key_state = glfw.getKey(self.window, mapping[0]);
            const pressed = key_state == .press or key_state == .repeat;
            self.joy.setButtonState(mapping[1], pressed);
        }

        const gamepad_id = 0;
        if (glfw.joystickIsGamepad(@fromBackingInt(@intCast(gamepad_id)))) {
            const gp_state = glfw.Gamepad.getState(@fromBackingInt(@intCast(gamepad_id))) catch |err| {
                log.err("failed to get gamepad state: {}", .{err});
                return;
            };
            inline for (gamepad_mappings) |mapping| {
                const pressed = gp_state.buttons[mapping[0]] == .press;
                self.joy.setButtonState(mapping[1], pressed);
            }
        }
    }

    fn updateTitle(self: *@This(), now: f64, ticked: bool) void {
        if (!self.game_active) return;

        if (!ticked) {
            if (self.user_paused) {
                var title_buf: [256]u8 = undefined;
                const name = self.game_name orelse "BIOS";
                const title = std.mem.printSentinel(
                    &title_buf,
                    "{s} - {s} (Paused)",
                    .{ window_title, name },
                    0,
                ) catch return;
                self.window.setTitle(title);
            }
            return;
        }

        self.frame_count += 1;
        const fps_elapsed = now - self.last_fps_update_time;
        if (fps_elapsed < 1.0) return;

        const fps = @as(f64, @floatFromInt(self.frame_count)) / fps_elapsed;
        var title_buf: [256]u8 = undefined;

        if (self.game_name) |filename| {
            const title = std.mem.printSentinel(
                &title_buf,
                "{s} - {s} - {d:.1} FPS",
                .{ window_title, filename, fps },
                0,
            ) catch unreachable;
            self.window.setTitle(title);
        } else {
            const title = std.mem.printSentinel(
                &title_buf,
                "{s} - BIOS - {d:.1} FPS",
                .{ window_title, fps },
                0,
            ) catch unreachable;
            self.window.setTitle(title);
        }

        self.last_fps_update_time = now;
        self.frame_count = 0;
    }

    fn vramTexture(self: *@This()) gl.Uint {
        if (self.gpu.renderer.texture()) |tex| {
            if (self.gpu.getColorDepth() == .bit15) return tex;
            self.gpu.renderer.downloadVram(0, 0, 1024, 512);
        }
        self.uploadVram();
        return self.vram_tex;
    }

    fn ensureVramTexture(self: *@This(), depth: gpu_mod.ColorDepth, w: gl.Sizei, h: gl.Sizei) void {
        gl.bindTexture(gl.TEXTURE_2D, self.vram_tex);
        if (self.vram_tex_depth == depth and
            self.vram_tex_size[0] == w and
            self.vram_tex_size[1] == h) return;

        switch (depth) {
            .bit15 => gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGB5, w, h, 0, gl.RGBA, gl.UNSIGNED_SHORT_1_5_5_5_REV, null),
            .bit24 => gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGB8, w, h, 0, gl.RGB, gl.UNSIGNED_BYTE, null),
        }
        self.vram_tex_depth = depth;
        self.vram_tex_size = .{ w, h };
    }

    fn uploadVram(self: *@This()) void {
        const depth = self.gpu.getColorDepth();
        const res = self.gpu.getDisplayRes();
        const start_x: i32 = self.gpu.gp1_display_area_start.x;
        const start_y: i32 = self.gpu.gp1_display_area_start.y;

        switch (depth) {
            .bit15 => {
                const fb = self.gpu.renderer.framebuffer();
                self.ensureVramTexture(depth, fb.width, fb.height);

                const s = fb.upscale;
                const x = start_x * s;
                const y = start_y * s;
                const w = @min(@as(i32, res[0]) * s, fb.width - x);
                const h = @min(@as(i32, res[1]) * s, fb.height - y);
                if (w <= 0 or h <= 0) return;

                const offset: usize = @intCast(y * fb.width + x);
                gl.pixelStorei(gl.UNPACK_ROW_LENGTH, fb.width);
                gl.texSubImage2D(gl.TEXTURE_2D, 0, x, y, w, h, gl.RGBA, gl.UNSIGNED_SHORT_1_5_5_5_REV, fb.pixels[offset..].ptr);
            },
            .bit24 => {
                const tex_w: i32 = 682;
                const tex_h: i32 = 512;
                self.ensureVramTexture(depth, tex_w, tex_h);

                const x = @divFloor(start_x * 2, 3);
                const y = start_y;
                const w = @min(@as(i32, res[0]), tex_w - x);
                const h = @min(@as(i32, res[1]), tex_h - y);
                if (w <= 0 or h <= 0) return;

                const vram: [*]const u8 = @ptrCast(self.gpu.vram);
                const offset: usize = @intCast(y * 2048 + x * 3);
                gl.pixelStorei(gl.UNPACK_ROW_LENGTH, tex_w);
                gl.texSubImage2D(gl.TEXTURE_2D, 0, x, y, w, h, gl.RGB, gl.UNSIGNED_BYTE, vram + offset);
            },
        }
        gl.pixelStorei(gl.UNPACK_ROW_LENGTH, 0);
    }

    fn renderGame(self: *@This(), fb_w: gl.Sizei, fb_h: gl.Sizei, win_h: f32) void {
        if (self.gpu.gp1_display_enable != .on) return;

        const scale_y: f32 = if (win_h > 0) @as(f32, @floatFromInt(fb_h)) / win_h else 1.0;
        const menu_h_px: gl.Sizei = @intFromFloat(@round(self.menu_bar_height * scale_y));
        const avail_h: gl.Sizei = @max(1, fb_h - menu_h_px);

        // Fit 4:3 viewport centered below the menu bar
        var vp_w: gl.Sizei = fb_w;
        var vp_h: gl.Sizei = @divTrunc(fb_w * 3, 4);
        if (vp_h > avail_h) {
            vp_h = avail_h;
            vp_w = @divTrunc(avail_h * 4, 3);
        }
        const vp_x: gl.Int = @divTrunc(fb_w - vp_w, 2);
        const vp_y: gl.Int = @divTrunc(avail_h - vp_h, 2);

        const vram_tex = self.vramTexture();
        gl.bindVertexArray(self.vao);

        if (self.settings.values.shader_enabled) {
            self.display.draw(self.rgb_fbo, vram_tex, 0, 0, game_width, game_height, self.gpu);
            self.encoder.draw(self.composite_fbo, self.rgb_tex, ntsc_width, ntsc_height, self.ntsc_frame);
            self.decoder.draw(self.output_fbo, self.composite_tex, ntsc_width, ntsc_height, self.ntsc_frame);
            self.ntsc_frame +%= 1;

            gl.bindFramebuffer(gl.READ_FRAMEBUFFER, self.output_fbo);
            gl.bindFramebuffer(gl.DRAW_FRAMEBUFFER, 0);
            gl.blitFramebuffer(
                0,
                0,
                ntsc_width,
                ntsc_height,
                vp_x,
                vp_y,
                vp_x + vp_w,
                vp_y + vp_h,
                gl.COLOR_BUFFER_BIT,
                gl.LINEAR,
            );
        } else {
            self.display.draw(0, vram_tex, vp_x, vp_y, vp_w, vp_h, self.gpu);
        }

        gl.bindFramebuffer(gl.FRAMEBUFFER, 0);
        gl.viewport(0, 0, fb_w, fb_h);
    }

    fn drawMenuBar(self: *@This()) void {
        zgui.pushStyleVar1f(.{ .idx = .window_border_size, .v = 0.0 });
        const open = zgui.beginMainMenuBar();
        zgui.popStyleVar(.{ .count = 1 });
        if (!open) return;
        defer zgui.endMainMenuBar();

        self.menu_bar_height = zgui.getWindowHeight();

        if (zgui.beginMenu("File", true)) {
            defer zgui.endMenu();

            if (zgui.menuItem("Open Game...", .{ .shortcut = "Cmd/Ctrl+O" })) {
                self.browser.open(.game);
            }
            if (zgui.menuItem("Boot BIOS", .{})) {
                self.clearError();
                self.pushAction(.boot_bios);
            }

            if (zgui.beginMenu("Recent Games", self.recent_games.items.len > 0)) {
                defer zgui.endMenu();

                for (self.recent_games.items, 0..) |path, i| {
                    var label_buf: [512:0]u8 = undefined;
                    const label = std.mem.printSentinel(
                        &label_buf,
                        "{s}##recent_{d}",
                        .{ displayNameFromPath(path), i },
                        0,
                    ) catch continue;
                    if (zgui.menuItem(label, .{})) {
                        self.clearError();
                        self.pushOpenGame(path);
                    }
                }
                zgui.separator();
                if (zgui.menuItem("Clear Recent", .{})) {
                    self.clearRecentGames();
                }
            }

            zgui.separator();
            if (zgui.menuItem("Quit", .{ .shortcut = "Cmd/Ctrl+Q" })) {
                self.is_running = false;
            }
        }

        if (zgui.beginMenu("Emulation", true)) {
            defer zgui.endMenu();

            const pause_label: [:0]const u8 = if (self.user_paused) "Resume" else "Pause";
            if (zgui.menuItem(pause_label, .{ .shortcut = "Cmd/Ctrl+P", .enabled = self.game_active })) {
                self.user_paused = !self.user_paused;
            }
            if (zgui.menuItem("Reset", .{ .shortcut = "Cmd/Ctrl+R", .enabled = self.game_active })) {
                self.pushAction(.reset);
            }
            zgui.separator();
            if (zgui.menuItem("Close Game", .{ .enabled = self.game_active })) {
                self.clearError();
                self.pushAction(.close_game);
            }
        }

        if (zgui.beginMenu("Settings", true)) {
            defer zgui.endMenu();

            if (zgui.menuItem("Settings...", .{})) {
                self.settings.open();
            }

            zgui.separator();

            if (zgui.menuItem("NTSC Shader", .{ .selected = self.settings.values.shader_enabled })) {
                self.settings.values.shader_enabled = !self.settings.values.shader_enabled;
                self.settings.saveToConfig();
                self.pushAction(.{ .apply_settings = self.settings.values });
            }
            if (zgui.menuItem("PGXP Geometry Correction", .{ .selected = self.settings.values.pgxp })) {
                self.settings.values.pgxp = !self.settings.values.pgxp;
                self.settings.saveToConfig();
                self.pushAction(.{ .apply_settings = self.settings.values });
            }
            if (zgui.menuItem("Mute Audio", .{ .shortcut = "M", .selected = self.muted })) {
                self.pushAction(.toggle_mute);
            }
            if (zgui.menuItem("Uncapped Speed", .{ .selected = self.uncapped })) {
                self.setUncapped(!self.uncapped);
            }
            if (zgui.menuItem("Auto-Save & Resume", .{ .selected = self.settings.values.auto_resume })) {
                self.settings.values.auto_resume = !self.settings.values.auto_resume;
                self.settings.saveToConfig();
                self.pushAction(.{ .apply_settings = self.settings.values });
            }
        }
    }

    fn drawHomeScreen(self: *@This(), win_w: f32, win_h: f32) void {
        const panel_y = self.menu_bar_height;
        const panel_h = @max(100.0, win_h - panel_y);

        zgui.setNextWindowPos(.{ .x = 0, .y = panel_y, .cond = .always });
        zgui.setNextWindowSize(.{ .w = win_w, .h = panel_h, .cond = .always });

        const flags = zgui.WindowFlags{
            .no_title_bar = true,
            .no_resize = true,
            .no_move = true,
            .no_collapse = true,
            .no_bring_to_front_on_focus = true,
            .no_scrollbar = true,
        };

        zgui.pushStyleVar1f(.{ .idx = .window_rounding, .v = 0 });
        zgui.pushStyleVar1f(.{ .idx = .window_border_size, .v = 0 });
        zgui.pushStyleColor4f(.{ .idx = .window_bg, .c = bg_color });
        defer zgui.popStyleColor(.{ .count = 1 });
        defer zgui.popStyleVar(.{ .count = 2 });

        if (!zgui.begin("##Home", .{ .flags = flags })) {
            zgui.end();
            return;
        }
        defer zgui.end();

        const content_w = @min(win_w - 64.0, 560.0);
        const start_x = @max(16.0, (win_w - content_w) * 0.5);
        const top_margin = @min(56.0, panel_h * 0.08);

        zgui.setCursorPos(.{ start_x, top_margin });

        zgui.beginGroup();
        defer zgui.endGroup();

        {
            const dl = zgui.getWindowDrawList();
            const pos = zgui.getCursorScreenPos();

            zgui.pushFont(null, 44.0);
            const prefix_dim = zgui.calcTextSize("nu", .{});
            dl.addTextUnformatted(.{ pos[0], pos[1] }, rgba(title_color, 1.0), "nu");
            dl.addTextUnformatted(.{ pos[0] + prefix_dim[0], pos[1] }, rgba(accent_color, 1.0), "PSX");
            zgui.popFont();

            zgui.pushFont(null, 13.0);
            dl.addTextUnformatted(
                .{ pos[0] + 2.0, pos[1] + prefix_dim[1] + 2.0 },
                rgba(subtitle_color, 0.9),
                "PLAYSTATION EMULATOR",
            );
            zgui.popFont();

            zgui.dummy(.{ .w = content_w, .h = prefix_dim[1] + 28.0 });
        }

        {
            const gap: f32 = 10.0;
            const open_w = content_w * 0.48;
            const secondary_w = (content_w - open_w - gap * 2.0) * 0.5;
            const btn_h: f32 = 38.0;

            if (zgui.button("Open Game...", .{ .w = open_w, .h = btn_h })) {
                self.browser.open(.game);
            }
            zgui.sameLine(.{ .spacing = gap });
            if (widgets.greyButton("Boot BIOS", secondary_w, btn_h)) {
                self.clearError();
                self.pushAction(.boot_bios);
            }
            zgui.sameLine(.{ .spacing = gap });
            if (widgets.greyButton("Settings", secondary_w, btn_h)) {
                self.settings.open();
            }

            zgui.dummy(.{ .w = 0, .h = 6.0 });
            widgets.hint("Drag and drop a .cue, .bin, or .exe file anywhere to play");
        }

        if (self.error_message) |msg| {
            zgui.dummy(.{ .w = 0, .h = 12.0 });
            zgui.pushStyleColor4f(.{ .idx = .child_bg, .c = error_bg_color });
            zgui.pushStyleColor4f(.{ .idx = .border, .c = error_color });
            if (zgui.beginChild("##HomeError", .{
                .w = content_w,
                .h = 36.0,
                .child_flags = .{ .border = true },
            })) {
                zgui.setCursorPos(.{ 10.0, 9.0 });
                zgui.textColored(error_color, "{s}", .{msg});
            }
            zgui.endChild();
            zgui.popStyleColor(.{ .count = 2 });
        }

        zgui.dummy(.{ .w = 0, .h = 22.0 });

        {
            zgui.textColored(title_color, "Recent Games", .{});
            if (self.recent_games.items.len > 0) {
                zgui.sameLine(.{});
                const clear_w: f32 = 56.0;
                zgui.setCursorPosX(start_x + content_w - clear_w);
                zgui.pushFont(null, 13.0);
                if (widgets.greyButton("Clear", clear_w, 22.0)) {
                    self.clearRecentGames();
                }
                zgui.popFont();
            }

            zgui.dummy(.{ .w = 0, .h = 4.0 });

            const pad_y: f32 = 10.0;
            const row_h: f32 = 46.0;
            const spacing_y = zgui.getStyle().item_spacing[1];
            const n = self.recent_games.items.len;
            var desired_h: f32 = 72.0;
            if (n > 0) {
                desired_h = pad_y * 2.0 +
                    @as(f32, @floatFromInt(n)) * row_h +
                    @as(f32, @floatFromInt(n - 1)) * spacing_y +
                    2.0;
            }
            const max_h = @max(72.0, panel_h - zgui.getCursorPosY() - 28.0);
            const list_h = @min(desired_h, max_h);

            zgui.pushStyleColor4f(.{ .idx = .child_bg, .c = card_bg_color });
            zgui.pushStyleColor4f(.{ .idx = .border, .c = card_border_color });
            zgui.pushStyleVar2f(.{ .idx = .window_padding, .v = .{ 10.0, pad_y } });

            if (zgui.beginChild("##RecentGames", .{
                .w = content_w,
                .h = list_h,
                .child_flags = .{ .border = true },
            })) {
                if (n == 0) {
                    const empty_text = "No recent games yet";
                    const text_size = zgui.calcTextSize(empty_text, .{});
                    const avail = zgui.getContentRegionAvail();
                    zgui.setCursorPos(.{
                        @max(8.0, (avail[0] - text_size[0]) * 0.5),
                        @max(8.0, (avail[1] - text_size[1]) * 0.5),
                    });
                    zgui.textColored(muted_color, "{s}", .{empty_text});
                } else {
                    const row_w = zgui.getContentRegionAvail()[0];

                    zgui.pushStyleColor4f(.{ .idx = .header, .c = .{ 0, 0, 0, 0 } });
                    zgui.pushStyleColor4f(.{ .idx = .header_hovered, .c = row_hover_color });
                    zgui.pushStyleColor4f(.{ .idx = .header_active, .c = row_active_color });
                    defer zgui.popStyleColor(.{ .count = 3 });

                    for (self.recent_games.items, 0..) |path, i| {
                        const row_pos = zgui.getCursorScreenPos();

                        var id_buf: [32:0]u8 = undefined;
                        const id = std.mem.printSentinel(&id_buf, "##recent_row_{d}", .{i}, 0) catch continue;
                        if (zgui.selectable(id, .{ .w = row_w, .h = row_h })) {
                            self.clearError();
                            self.pushOpenGame(path);
                        }

                        const dl = zgui.getWindowDrawList();
                        const name = displayNameFromPath(path);
                        const dir = std.fs.path.dirname(path) orelse "";

                        dl.pushClipRect(.{
                            .pmin = .{ row_pos[0] + 10.0, row_pos[1] },
                            .pmax = .{ row_pos[0] + row_w - 10.0, row_pos[1] + row_h },
                        });
                        dl.addTextUnformatted(.{ row_pos[0] + 10.0, row_pos[1] + 6.0 }, rgba(title_color, 1.0), name);

                        zgui.pushFont(null, 12.0);
                        dl.addTextUnformatted(.{ row_pos[0] + 10.0, row_pos[1] + 25.0 }, rgba(muted_color, 1.0), dir);
                        zgui.popFont();
                        dl.popClipRect();
                    }
                }
            }
            zgui.endChild();
            zgui.popStyleVar(.{ .count = 1 });
            zgui.popStyleColor(.{ .count = 2 });
        }
    }

    fn drawErrorOverlay(self: *@This(), win_w: f32) void {
        const msg = self.error_message orelse return;
        if (!self.game_active) return; // shown inline on home screen

        const flags = zgui.WindowFlags{
            .no_title_bar = true,
            .no_resize = true,
            .no_move = true,
            .always_auto_resize = true,
            .no_saved_settings = true,
        };
        zgui.setNextWindowPos(.{
            .x = win_w * 0.5,
            .y = self.menu_bar_height + 14.0,
            .pivot_x = 0.5,
            .pivot_y = 0.0,
            .cond = .always,
        });
        zgui.pushStyleColor4f(.{ .idx = .window_bg, .c = error_bg_color });
        zgui.pushStyleColor4f(.{ .idx = .border, .c = error_color });
        defer zgui.popStyleColor(.{ .count = 2 });

        if (zgui.begin("##ErrorOverlay", .{ .flags = flags })) {
            zgui.textColored(error_color, "{s}", .{msg});
            zgui.sameLine(.{ .spacing = 12 });
            if (widgets.greyButton("OK", 42, 0)) {
                self.clearError();
            }
        }
        zgui.end();
    }

    fn renderFrame(self: *@This(), now: f64, ticked: bool) void {
        self.updateTitle(now, ticked);

        const fb_size = self.window.getFramebufferSize();
        const fb_w: gl.Sizei = @intCast(fb_size[0]);
        const fb_h: gl.Sizei = @intCast(fb_size[1]);
        const win_size = self.window.getSize();
        const win_w: f32 = @floatFromInt(win_size[0]);
        const win_h: f32 = @floatFromInt(win_size[1]);

        gl.bindFramebuffer(gl.FRAMEBUFFER, 0);
        gl.viewport(0, 0, fb_w, fb_h);
        if (self.game_active) {
            gl.clearColor(0.0, 0.0, 0.0, 1.0);
        } else {
            gl.clearColor(bg_color[0], bg_color[1], bg_color[2], 1.0);
        }
        gl.clear(gl.COLOR_BUFFER_BIT);

        if (self.game_active) {
            self.renderGame(fb_w, fb_h, win_h);
        }

        imgui_fix.newFrame();

        self.drawMenuBar();

        if (!self.game_active) {
            self.drawHomeScreen(win_w, win_h);
        } else {
            self.drawErrorOverlay(win_w);
        }

        if (self.settings.update(win_w, win_h, self.browser)) {
            self.pushAction(.{ .apply_settings = self.settings.values });
        }

        if (!self.settings.is_open and self.browser.is_open) {
            if (self.browser.update(win_w, win_h)) |picked| {
                self.clearError();
                self.pushOpenGame(picked);
            }
        }

        gl.bindFramebuffer(gl.FRAMEBUFFER, 0);
        zgui.backend.draw();
        self.window.swapBuffers();
    }
};
