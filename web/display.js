async function fetchShader(path) {
    const res = await fetch(path);
    if (!res.ok) throw new Error(`Failed to load shader ${path}: ${res.status}`);
    return res.text();
}

function compileShader(gl, type, source) {
    const shader = gl.createShader(type);
    gl.shaderSource(shader, source);
    gl.compileShader(shader);
    if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) {
        const info = gl.getShaderInfoLog(shader);
        gl.deleteShader(shader);
        throw new Error(`Shader compilation failed: ${info}`);
    }
    return shader;
}

function createProgram(gl, vertSrc, fragSrc) {
    const vert = compileShader(gl, gl.VERTEX_SHADER, vertSrc);
    const frag = compileShader(gl, gl.FRAGMENT_SHADER, fragSrc);
    const prog = gl.createProgram();
    gl.attachShader(prog, vert);
    gl.attachShader(prog, frag);
    gl.linkProgram(prog);
    gl.deleteShader(vert);
    gl.deleteShader(frag);
    if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) {
        const info = gl.getProgramInfoLog(prog);
        gl.deleteProgram(prog);
        throw new Error(`Shader link failed: ${info}`);
    }
    return prog;
}

class WebGLDisplay {
    static async create(canvas) {
        const gl = canvas.getContext('webgl2', { antialias: false, alpha: false });
        if (!gl) throw new Error('WebGL2 is not supported by this browser');

        const [vert, disp15, disp24] = await Promise.all([
            fetchShader('shaders/display_vertex.glsl'),
            fetchShader('shaders/display15_fragment.glsl'),
            fetchShader('shaders/display24_fragment.glsl'),
        ]);
        return new WebGLDisplay(canvas, gl, { vert, disp15, disp24 });
    }

    constructor(canvas, gl, shaders) {
        this.canvas = canvas;
        this.gl = gl;

        // Fullscreen quad
        const vertices = new Float32Array([
            -1.0,  1.0, 0.0, 0.0,
            -1.0, -1.0, 0.0, 1.0,
             1.0, -1.0, 1.0, 1.0,
            -1.0,  1.0, 0.0, 0.0,
             1.0, -1.0, 1.0, 1.0,
             1.0,  1.0, 1.0, 0.0,
        ]);
        this.vao = gl.createVertexArray();
        const vbo = gl.createBuffer();
        gl.bindVertexArray(this.vao);
        gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
        gl.bufferData(gl.ARRAY_BUFFER, vertices, gl.STATIC_DRAW);
        gl.vertexAttribPointer(0, 2, gl.FLOAT, false, 16, 0);
        gl.enableVertexAttribArray(0);
        gl.vertexAttribPointer(1, 2, gl.FLOAT, false, 16, 8);
        gl.enableVertexAttribArray(1);

        // Programs
        this.display15Prog = createProgram(gl, shaders.vert, shaders.disp15);
        this.display15Loc = {
            offset: gl.getUniformLocation(this.display15Prog, 'uDisplayOffset'),
            size: gl.getUniformLocation(this.display15Prog, 'uDisplaySize'),
        };

        this.display24Prog = createProgram(gl, shaders.vert, shaders.disp24);
        this.display24Loc = {
            size: gl.getUniformLocation(this.display24Prog, 'uDisplaySize')
        };

        // 15-bit integer texture (resized lazily to 1024*upscale x 512*upscale)
        this.tex15 = gl.createTexture();
        gl.bindTexture(gl.TEXTURE_2D, this.tex15);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
        this.tex15Size = [0, 0];

        // 24-bit RGB texture (resized lazily to display width x height)
        this.tex24 = gl.createTexture();
        gl.bindTexture(gl.TEXTURE_2D, this.tex24);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
        this.tex24Size = [0, 0];
        this.rgb24Buf = null;
    }

    _upload15(emu, { offsetX, offsetY, width, height, upscale }) {
        const gl = this.gl;
        const fbW = 1024 * upscale;
        const fbH = 512 * upscale;
        const startX = offsetX * upscale;
        const startY = offsetY * upscale;
        const w = Math.min(width * upscale, fbW - startX);
        const h = Math.min(height * upscale, fbH - startY);

        gl.bindTexture(gl.TEXTURE_2D, this.tex15);
        if (this.tex15Size[0] !== fbW || this.tex15Size[1] !== fbH) {
            gl.texImage2D(gl.TEXTURE_2D, 0, gl.R16UI, fbW, fbH, 0, gl.RED_INTEGER, gl.UNSIGNED_SHORT, null);
            this.tex15Size = [fbW, fbH];
        }

        if (w > 0 && h > 0) {
            const fb = emu.getFramebuffer(upscale);
            gl.pixelStorei(gl.UNPACK_ALIGNMENT, 2);
            gl.pixelStorei(gl.UNPACK_ROW_LENGTH, fbW);
            gl.texSubImage2D(
                gl.TEXTURE_2D, 0, startX, startY, w, h,
                gl.RED_INTEGER, gl.UNSIGNED_SHORT, fb, startY * fbW + startX,
            );
            gl.pixelStorei(gl.UNPACK_ROW_LENGTH, 0);
        }
    }

    _upload24(emu, { offsetX, offsetY, width, height }) {
        const gl = this.gl;
        const vram = emu.getVRAM();
        const vram8 = new Uint8Array(emu.memory.buffer, vram.byteOffset, vram.byteLength);

        const needed = width * height * 3;
        if (!this.rgb24Buf || this.rgb24Buf.length !== needed) {
            this.rgb24Buf = new Uint8Array(needed);
        }

        const rowBytes = width * 3;
        for (let row = 0; row < height; row++) {
            const src = (offsetY + row) * 2048 + offsetX * 2;
            this.rgb24Buf.set(vram8.subarray(src, src + rowBytes), row * rowBytes);
        }

        gl.bindTexture(gl.TEXTURE_2D, this.tex24);
        gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
        if (this.tex24Size[0] !== width || this.tex24Size[1] !== height) {
            gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGB8, width, height, 0, gl.RGB, gl.UNSIGNED_BYTE, this.rgb24Buf);
            this.tex24Size = [width, height];
        } else {
            gl.texSubImage2D(gl.TEXTURE_2D, 0, 0, 0, width, height, gl.RGB, gl.UNSIGNED_BYTE, this.rgb24Buf);
        }
    }

    render(emu, info) {
        const gl = this.gl;
        const is24bit = info.colorDepth === 1;

        if (is24bit) {
            this._upload24(emu, info);
        } else {
            this._upload15(emu, info);
        }

        const outW = is24bit ? info.width : info.width * info.upscale;
        const outH = is24bit ? info.height : info.height * info.upscale;
        if (this.canvas.width !== outW || this.canvas.height !== outH) {
            this.canvas.width = outW;
            this.canvas.height = outH;
        }

        gl.bindVertexArray(this.vao);
        gl.viewport(0, 0, outW, outH);
        gl.activeTexture(gl.TEXTURE0);

        if (is24bit) {
            gl.useProgram(this.display24Prog);
            gl.bindTexture(gl.TEXTURE_2D, this.tex24);
            gl.uniform2f(this.display24Loc.size, info.width, info.height);
        } else {
            gl.useProgram(this.display15Prog);
            gl.bindTexture(gl.TEXTURE_2D, this.tex15);
            gl.uniform2f(this.display15Loc.offset, info.offsetX * info.upscale, info.offsetY * info.upscale);
            gl.uniform2f(this.display15Loc.size, info.width * info.upscale, info.height * info.upscale);
        }

        gl.drawArrays(gl.TRIANGLES, 0, 6);
    }
}
