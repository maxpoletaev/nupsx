const std = @import("std");
const zgui = @import("zgui");
const glfw = @import("zglfw");
const zopengl = @import("zopengl");

const imgui_fix = @import("../imgui_fix.zig");
const host_paths = @import("../host_paths.zig");
const assets = @import("../assets/embed.zig");
const mem = @import("../mem.zig");
const sio0_mod = @import("../sio0.zig");
const cpu_mod = @import("../cpu.zig");
const disasm = @import("../disasm.zig");

const Bus = mem.Bus;
const CPU = cpu_mod.CPU;

const VramView = @import("VramView.zig");
const TTYView = @import("TTYView.zig");
const AssemblyView = @import("AssemblyView.zig");
const CPUView = @import("CPUView.zig");
const GPUView = @import("GPUView.zig");
const TimerView = @import("TimerView.zig");
const CDROMView = @import("CDROMView.zig");
const DMAView = @import("DMAView.zig");
const InterruptView = @import("InterruptView.zig");

const default_font = assets.departure_mono_otf;
const default_font_size = 16.0;
const window_title = "nuPSX (Debug)";
const gl_version = .{ 4, 1 };
const gl = zopengl.bindings;

const logger = std.log.scoped(.debug);

allocator: std.mem.Allocator,
window: *glfw.Window,
bus: *Bus,
cpu_view: *CPUView,
gpu_view: *GPUView,
timer_view: *TimerView,
assembly_view: *AssemblyView,
vram_view: *VramView,
tty_view: *TTYView,
cdrom_view: *CDROMView,
dma_view: *DMAView,
interrupt_view: *InterruptView,
last_frame_time: f64 = 0,
next_frame_time: f64 = 0,
is_running: bool = true,

pub fn init(allocator: std.mem.Allocator, cpu: *CPU, bus: *Bus) *@This() {
    glfw.init() catch @panic("GLFW");
    glfw.windowHint(.context_version_major, gl_version[0]);
    glfw.windowHint(.context_version_minor, gl_version[1]);
    glfw.windowHint(.opengl_profile, .opengl_core_profile);
    glfw.windowHint(.opengl_forward_compat, true);
    glfw.windowHint(.cocoa_retina_framebuffer, true);
    glfw.windowHint(.client_api, .opengl_api);
    glfw.windowHint(.doublebuffer, true);

    const monitor = glfw.getPrimaryMonitor();
    const video_mode = glfw.getVideoMode(monitor.?) catch @panic("GLFW");

    const window = glfw.createWindow(video_mode.width, video_mode.height, window_title, null, null) catch @panic("GLFW");
    glfw.makeContextCurrent(window);
    glfw.swapInterval(1); // vsync

    zopengl.loadCoreProfile(glfw.getProcAddress, gl_version[0], gl_version[1]) catch @panic("OpenGL");
    bus.dev.gpu.renderer.initBackend();

    zgui.init(allocator);
    zgui.io.setIniFilename(host_paths.imgui_ini_path.ptr);
    zgui.backend.init(window);

    const style = zgui.getStyle();
    style.window_rounding = 6.0;
    style.frame_rounding = 4.0;
    zgui.styleColorsDark(style);

    _ = zgui.io.addFontFromMemory(default_font, default_font_size);

    const tty_view = TTYView.init(allocator);
    const cpu_view = CPUView.init(allocator, cpu, bus);
    const gpu_view = GPUView.init(allocator, bus.dev.gpu);
    const timer_view = TimerView.init(allocator, bus.dev.timers);
    const assembly_view = AssemblyView.init(allocator, cpu, bus);
    const vram_view = VramView.init(allocator, bus.dev.gpu);
    const cdrom_view = CDROMView.init(allocator, bus.dev.cdrom);
    const dma_view = DMAView.init(allocator, bus.dev.dma);
    const interrupt_view = InterruptView.init(allocator, cpu, bus);

    const self = allocator.create(@This()) catch @panic("OOM");
    self.* = .{
        .allocator = allocator,
        .bus = bus,
        .cpu_view = cpu_view,
        .gpu_view = gpu_view,
        .timer_view = timer_view,
        .assembly_view = assembly_view,
        .tty_view = tty_view,
        .vram_view = vram_view,
        .cdrom_view = cdrom_view,
        .dma_view = dma_view,
        .interrupt_view = interrupt_view,
        .window = window,
    };

    return self;
}

pub fn deinit(self: *@This()) void {
    self.assembly_view.deinit();
    self.cpu_view.deinit();
    self.gpu_view.deinit();
    self.timer_view.deinit();
    self.tty_view.deinit();
    self.vram_view.deinit();
    self.cdrom_view.deinit();
    self.dma_view.deinit();
    self.interrupt_view.deinit();

    zgui.backend.deinit();
    zgui.deinit();
    self.window.destroy();
    glfw.terminate();

    const allocator = self.allocator;
    allocator.destroy(self);
}

pub fn updatePaused(self: *@This()) void {
    const now = glfw.getTime();
    const elapsed = now - self.last_frame_time;
    const target_frame_time = self.bus.dev.gpu.targetFrameTime();

    if (elapsed < target_frame_time) {
        glfw.waitEventsTimeout(target_frame_time - elapsed);
        return;
    }

    self.updateInternal(now);
    self.handleInput();
}

pub fn update(self: *@This(), io: std.Io) void {
    const now = glfw.getTime();

    if (self.next_frame_time > now) {
        const sleep_seconds = self.next_frame_time - now;
        const ns: i96 = @intFromFloat(sleep_seconds * std.time.ns_per_s);
        io.sleep(.{ .nanoseconds = ns }, .awake) catch {};
    }

    self.updateInternal(now);
    self.handleInput();

    const after = glfw.getTime();
    self.next_frame_time = @max(self.next_frame_time + self.bus.dev.gpu.targetFrameTime(), after);
}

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

inline fn handleInput(self: *@This()) void {
    if (glfw.getKey(self.window, glfw.Key.escape) == .press) {
        glfw.setWindowShouldClose(self.window, true);
    }
    if (self.window.shouldClose()) {
        self.is_running = false;
    }
    inline for (key_mappings) |mapping| {
        const key_state = glfw.getKey(self.window, mapping[0]);
        const pressed = key_state == .press or key_state == .repeat;
        self.bus.dev.sio0.setButtonState(mapping[1], pressed);
    }
}

inline fn updateInternal(self: *@This(), now: f64) void {
    imgui_fix.newFrame();
    glfw.pollEvents();

    gl.clearColor(0.1, 0.1, 0.1, 1.0);
    gl.clear(gl.COLOR_BUFFER_BIT);
    gl.flush();

    self.updateFrameRate(now);
    self.cpu_view.update();
    self.gpu_view.update();
    self.timer_view.update();
    self.assembly_view.update();
    self.tty_view.update();
    self.vram_view.update();
    self.cdrom_view.update();
    self.dma_view.update();
    self.interrupt_view.update();

    zgui.backend.draw();
    self.window.swapBuffers();
    self.last_frame_time = now;
}

fn updateFrameRate(self: *@This(), now: f64) void {
    const delta = now - self.last_frame_time;
    const fps = 1.0 / delta;
    const cur_frame_time = delta * 1000.0;

    const flags = zgui.WindowFlags{
        .no_title_bar = true,
        .no_resize = true,
        .no_move = true,
        .no_scrollbar = true,
        .no_collapse = true,
        .no_background = true,
        .always_auto_resize = true,
    };

    zgui.setNextWindowPos(.{ .x = 10, .y = 10 });
    if (zgui.begin("Frame Rate", .{ .flags = flags })) {
        zgui.text("FPS: {:.2}", .{fps});
        zgui.text("Frame Time: {:.4} ms", .{cur_frame_time});
    }
    zgui.end();
}
