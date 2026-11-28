function formatWasmError(err) {
    const type = err?.name ?? 'Error';
    const msg  = err?.message ?? String(err);
    return `${type}: ${msg}`;
}

class NuPSX {
    constructor() {
        this.instance = null;
        this.memory = null;
        this.decoder = new TextDecoder('utf-8');
        this._lastLog = null;
    }

    _call(fn) {
        try {
            return fn();
        } catch (err) {
            const wasmMsg = this._lastLog ? `\nLast log: ${this._lastLog}` : '';
            alert(`nuPSX error\n${formatWasmError(err)}${wasmMsg}`);
            throw err;
        }
    }

    async load(wasmPath = 'nupsx.wasm') {
        const response = await fetch(wasmPath);
        const buffer = await response.arrayBuffer();
        const module = await WebAssembly.compile(buffer);

        const imports = {
            env: {
                js_console_log: (ptr, len) => {
                    const bytes = new Uint8Array(this.memory.buffer, ptr, len);
                    const text = this.decoder.decode(bytes);
                    this._lastLog = text;
                    console.log(text);
                }
            }
        };

        this.instance = await WebAssembly.instantiate(module, imports);
        this.memory = this.instance.exports.memory;
        return this;
    }

    alloc(size) {
        return this._call(() => this.instance.exports.alloc(size));
    }

    allocAligned(size, alignment) {
        return this._call(() => this.instance.exports.allocAligned(size, alignment));
    }

    init(biosPtr, biosLen, upscale, pgxp) {
        this._call(() => this.instance.exports.init(biosPtr, biosLen, upscale, pgxp ? 1 : 0));
    }

    loadBin(binPtr, binLen) {
        this._call(() => this.instance.exports.loadBin(binPtr, binLen));
    }

    runFrame() {
        this._call(() => this.instance.exports.runFrame());
    }

    getVRAM() {
        const ptr = this._call(() => this.instance.exports.getVRAMPtr());
        return new Uint16Array(this.memory.buffer, ptr, 1024 * 512);
    }

    getFramebuffer(upscale) {
        const ptr = this._call(() => this.instance.exports.getFramebufferPtr());
        return new Uint16Array(this.memory.buffer, ptr, 1024 * upscale * 512 * upscale);
    }

    getDisplayInfo() {
        const ptr = this._call(() => this.instance.exports.getDisplayInfoPtr());
        const mem = new Uint16Array(this.memory.buffer);
        const base = ptr / 2; // each field is u16
        return {
            offsetX:    mem[base + 0],
            offsetY:    mem[base + 1],
            width:      mem[base + 2],
            height:     mem[base + 3],
            colorDepth: mem[base + 4], // 0 = 15-bit, 1 = 24-bit
            upscale:    mem[base + 5],
        };
    }

    setButtonState(state) {
        this._call(() => this.instance.exports.setButtonState(state));
    }

    getAudioSamples(ptr, maxFrames) {
        return this._call(() => this.instance.exports.getAudioSamples(ptr, maxFrames));
    }

    static Button = {
        SELECT: 1 << 0,
        L3: 1 << 1,
        R3: 1 << 2,
        START: 1 << 3,
        UP: 1 << 4,
        RIGHT: 1 << 5,
        DOWN: 1 << 6,
        LEFT: 1 << 7,
        L2: 1 << 8,
        R2: 1 << 9,
        L1: 1 << 10,
        R1: 1 << 11,
        TRIANGLE: 1 << 12,
        CIRCLE: 1 << 13,
        CROSS: 1 << 14,
        SQUARE: 1 << 15,
    };
}

document.addEventListener('DOMContentLoaded', () => {
    const $biosFile = document.getElementById('biosFile');
    const $binFile = document.getElementById('binFile');
    const $upscale = document.getElementById('upscale');
    const $pgxp = document.getElementById('pgxp');
    const $startBtn = document.getElementById('startBtn');
    const $setup = document.getElementById('setup');
    const $fps = document.getElementById('fps');
    const $display = document.getElementById('display');

    const ctx = $display.getContext('2d');
    let imageData = ctx.createImageData(320, 240);
    let emu = null;
    let buttonState = 0;
    let audioNode = null;
    let audioPtr = null;
    let audioBuf = null;
    
    const TARGET_FPS = 60;
    const FRAME_TIME = 1000 / TARGET_FPS;
    const AUDIO_DRAIN_FRAMES = 2048;

    let lastFrameTime = performance.now();
    let lastTime = performance.now();
    let frameCount = 0;

    const keyMap = {
        'KeyW': NuPSX.Button.UP,
        'KeyA': NuPSX.Button.LEFT,
        'KeyS': NuPSX.Button.DOWN,
        'KeyD': NuPSX.Button.RIGHT,
        'KeyK': NuPSX.Button.CROSS,
        'KeyL': NuPSX.Button.CIRCLE,
        'KeyJ': NuPSX.Button.SQUARE,
        'KeyI': NuPSX.Button.TRIANGLE,
        'KeyE': NuPSX.Button.L1,
        'KeyQ': NuPSX.Button.L2,
        'KeyU': NuPSX.Button.R1,
        'KeyO': NuPSX.Button.R2,
        'Enter': NuPSX.Button.START,
        'ShiftRight': NuPSX.Button.SELECT,
    };

    async function init(biosData, binData, upscale, pgxp) {
        emu = await new NuPSX().load();

        if (biosData) {
            const biosPtr = emu.alloc(biosData.length);
            new Uint8Array(emu.memory.buffer).set(biosData, biosPtr);
            emu.init(biosPtr, biosData.length, upscale, pgxp);
        } else {
            emu.init(0, 0, upscale, pgxp);
        }

        const binPtr = emu.allocAligned(binData.length, 2);
        new Uint8Array(emu.memory.buffer).set(binData, binPtr);
        emu.loadBin(binPtr, binData.length);

        // Set up audio (AudioContext requires user gesture but we're already inside a click handler)
        const audioCtx = new AudioContext({ sampleRate: 44100 });
        await audioCtx.audioWorklet.addModule('audio.js');
        audioNode = new AudioWorkletNode(audioCtx, 'nupsx-audio', { outputChannelCount: [2] });
        audioNode.connect(audioCtx.destination);
        
        // Planar f32: left channel [0..AUDIO_DRAIN_FRAMES), right [AUDIO_DRAIN_FRAMES..AUDIO_DRAIN_FRAMES*2)
        // Must be 4-byte aligned for Float32Array; slice() copies out of WASM memory before postMessage
        audioPtr = emu.allocAligned(AUDIO_DRAIN_FRAMES * 2 * 4, 4); // frames * channels * 4 bytes (f32)
        audioBuf = new Float32Array(emu.memory.buffer, audioPtr, AUDIO_DRAIN_FRAMES * 2);

        window.addEventListener('keydown', (e) => {
            if (keyMap[e.code] !== undefined) {
                e.preventDefault();
                buttonState |= keyMap[e.code];
            }
        });

        window.addEventListener('keyup', (e) => {
            if (keyMap[e.code] !== undefined) {
                e.preventDefault();
                buttonState &= ~keyMap[e.code];
            }
        });

        requestAnimationFrame(loop);
    }

    const GAMEPAD_DEADZONE = 0.25;
    const GAMEPAD_THRESHOLD = 0.5;

    function readGamepadInput() {
        const gamepads = navigator.getGamepads();
        if (!gamepads || !gamepads[0]) return 0;

        const gp = gamepads[0];
        let buttons = 0;

        // D-pad
        if (gp.buttons[12]?.pressed) buttons |= NuPSX.Button.UP;
        if (gp.buttons[13]?.pressed) buttons |= NuPSX.Button.DOWN;
        if (gp.buttons[14]?.pressed) buttons |= NuPSX.Button.LEFT;
        if (gp.buttons[15]?.pressed) buttons |= NuPSX.Button.RIGHT;

        // Face buttons (standard layout: A=Cross, B=Circle, X=Square, Y=Triangle)
        if (gp.buttons[0]?.pressed) buttons |= NuPSX.Button.CROSS;
        if (gp.buttons[1]?.pressed) buttons |= NuPSX.Button.CIRCLE;
        if (gp.buttons[2]?.pressed) buttons |= NuPSX.Button.SQUARE;
        if (gp.buttons[3]?.pressed) buttons |= NuPSX.Button.TRIANGLE;

        // Shoulders
        if (gp.buttons[4]?.pressed) buttons |= NuPSX.Button.L1;
        if (gp.buttons[5]?.pressed) buttons |= NuPSX.Button.R1;
        if (gp.buttons[6]?.pressed) buttons |= NuPSX.Button.L2;
        if (gp.buttons[7]?.pressed) buttons |= NuPSX.Button.R2;

        // Select / Start
        if (gp.buttons[8]?.pressed) buttons |= NuPSX.Button.SELECT;
        if (gp.buttons[9]?.pressed) buttons |= NuPSX.Button.START;

        // L3 / R3
        if (gp.buttons[10]?.pressed) buttons |= NuPSX.Button.L3;
        if (gp.buttons[11]?.pressed) buttons |= NuPSX.Button.R3;

        // Left analog stick as d-pad
        let lx = Math.abs(gp.axes[0] || 0) < GAMEPAD_DEADZONE ? 0 : gp.axes[0];
        let ly = Math.abs(gp.axes[1] || 0) < GAMEPAD_DEADZONE ? 0 : gp.axes[1];
        if (lx < -GAMEPAD_THRESHOLD) buttons |= NuPSX.Button.LEFT;
        if (lx >  GAMEPAD_THRESHOLD) buttons |= NuPSX.Button.RIGHT;
        if (ly < -GAMEPAD_THRESHOLD) buttons |= NuPSX.Button.UP;
        if (ly >  GAMEPAD_THRESHOLD) buttons |= NuPSX.Button.DOWN;

        return buttons;
    }

    function isInFocus() {
        return document.hasFocus() && document.visibilityState === 'visible';
    }

    function loop() {
        requestAnimationFrame(loop);
        if (!isInFocus()) return;

        const now = performance.now();
        const elapsed = now - lastFrameTime;
        if (elapsed < FRAME_TIME) return;

        lastFrameTime = now - (elapsed % FRAME_TIME);

        const filled = emu.getAudioSamples(audioPtr, AUDIO_DRAIN_FRAMES);
        if (filled > 0) {
            audioNode.port.postMessage({
                l: audioBuf.slice(0, filled),
                r: audioBuf.slice(AUDIO_DRAIN_FRAMES, AUDIO_DRAIN_FRAMES + filled),
            });
        }

        emu.setButtonState(buttonState | readGamepadInput());
        emu.runFrame();
        frameCount++;

        const { offsetX, offsetY, width, height, colorDepth, upscale } = emu.getDisplayInfo();

        const is24bit = colorDepth === 1;
        const outW = is24bit ? width : width * upscale;
        const outH = is24bit ? height : height * upscale;

        if ($display.width !== outW || $display.height !== outH) {
            $display.width = outW;
            $display.height = outH;
            imageData = ctx.createImageData(outW, outH);
        }

        const pixels = imageData.data;

        if (is24bit) {
            const vram = emu.getVRAM();
            const vram8 = new Uint8Array(emu.memory.buffer, vram.byteOffset, vram.byteLength);
            for (let row = 0; row < height; row++) {
                const rowBase = (offsetY + row) * 2048 + offsetX * 2;
                const outRow = row * width;
                for (let col = 0; col < width; col++) {
                    const b = rowBase + col * 3;
                    const i = (outRow + col) * 4;
                    pixels[i + 0] = vram8[b + 0];
                    pixels[i + 1] = vram8[b + 1];
                    pixels[i + 2] = vram8[b + 2];
                    pixels[i + 3] = 255;
                }
            }
        } else {
            const fb = emu.getFramebuffer(upscale);
            const fbStride = 1024 * upscale;
            const startX = offsetX * upscale;
            const startY = offsetY * upscale;
            for (let row = 0; row < outH; row++) {
                const fbRow = (startY + row) * fbStride + startX;
                const outRow = row * outW;
                for (let col = 0; col < outW; col++) {
                    const rgb555 = fb[fbRow + col];
                    const i = (outRow + col) * 4;
                    pixels[i + 0] = ((rgb555 >>  0) & 0x1f) << 3;
                    pixels[i + 1] = ((rgb555 >>  5) & 0x1f) << 3;
                    pixels[i + 2] = ((rgb555 >> 10) & 0x1f) << 3;
                    pixels[i + 3] = 255;
                }
            }
        }
        ctx.putImageData(imageData, 0, 0);

        if (now - lastTime >= 1000) {
            $fps.textContent = `FPS: ${frameCount}`;
            frameCount = 0;
            lastTime = now;
        }
    }

    async function readFile(input) {
        const file = input.files[0];
        if (!file) return null;
        return new Uint8Array(await file.arrayBuffer());
    }

    $startBtn.addEventListener('click', async function() {
        const biosData = await readFile($biosFile);
        const binData = await readFile($binFile);
        if (!binData) {
            alert('Please select a CD-ROM (.bin) file.');
            return;
        }

        const upscale = parseInt($upscale.value, 10) || 1;
        const pgxp = $pgxp.checked;
        $startBtn.disabled = true;
        await init(biosData, binData, upscale, pgxp);
        $setup.style.display = 'none';
        $fps.style.display = 'block';
        document.documentElement.style.overflow = 'hidden';
    });
});
