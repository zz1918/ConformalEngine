export class WebGLRenderer {
    constructor(canvas, vertSrc, fragSrc, stride, resolution, halo) {
        this.canvas = canvas;
        this.stride = stride;
        this.resolution = resolution;
        this.halo = halo;

        const gl = canvas.getContext('webgl2', { antialias: true });
        if (!gl) {
            throw new Error('WebGL2 is required for Conformal Earth Engine.');
        }
        this.gl = gl;
        gl.getExtension('OES_texture_float_linear');

        this.program = this.#createProgram(vertSrc, fragSrc);
        this.vao = gl.createVertexArray();

        this.sdfTex = this.#createFaceArrayTexture();
        this.topoTex = this.#createFaceArrayTexture();
        this.windUTex = this.#createFaceArrayTexture();
        this.windVTex = this.#createFaceArrayTexture();
    }

    #compileShader(type, src) {
        const gl = this.gl;
        const shader = gl.createShader(type);
        gl.shaderSource(shader, src);
        gl.compileShader(shader);
        if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) {
            const log = gl.getShaderInfoLog(shader);
            gl.deleteShader(shader);
            throw new Error(`Shader compile error: ${log}`);
        }
        return shader;
    }

    #createProgram(vertSrc, fragSrc) {
        const gl = this.gl;
        const vs = this.#compileShader(gl.VERTEX_SHADER, vertSrc);
        const fs = this.#compileShader(gl.FRAGMENT_SHADER, fragSrc);
        const prog = gl.createProgram();
        gl.attachShader(prog, vs);
        gl.attachShader(prog, fs);
        gl.linkProgram(prog);
        if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) {
            const log = gl.getProgramInfoLog(prog);
            throw new Error(`Program link error: ${log}`);
        }
        return prog;
    }

    #createFaceArrayTexture() {
        const gl = this.gl;
        const tex = gl.createTexture();
        gl.bindTexture(gl.TEXTURE_2D_ARRAY, tex);
        gl.texStorage3D(gl.TEXTURE_2D_ARRAY, 1, gl.R32F, this.stride, this.stride, 6);
        gl.texParameteri(gl.TEXTURE_2D_ARRAY, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
        gl.texParameteri(gl.TEXTURE_2D_ARRAY, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
        gl.texParameteri(gl.TEXTURE_2D_ARRAY, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
        gl.texParameteri(gl.TEXTURE_2D_ARRAY, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
        return tex;
    }

    uploadStaticFields(engine) {
        this.#uploadField(this.sdfTex, engine, 'sdf_coast');
        this.#uploadField(this.topoTex, engine, 'topo_h');
    }

    uploadDynamicFields(engine) {
        this.#uploadField(this.windUTex, engine, 'u_wind');
        this.#uploadField(this.windVTex, engine, 'v_wind');
    }

    #uploadField(tex, engine, fieldName) {
        const gl = this.gl;
        gl.bindTexture(gl.TEXTURE_2D_ARRAY, tex);
        for (let face = 0; face < 6; ++face) {
            const view = engine.getFaceFieldView(face, fieldName);
            gl.texSubImage3D(
                gl.TEXTURE_2D_ARRAY,
                0,
                0,
                0,
                face,
                this.stride,
                this.stride,
                1,
                gl.RED,
                gl.FLOAT,
                view
            );
        }
    }

    render(camera, timeSec, options) {
        const gl = this.gl;
        const width = this.canvas.clientWidth * (window.devicePixelRatio || 1);
        const height = this.canvas.clientHeight * (window.devicePixelRatio || 1);
        if (this.canvas.width !== width || this.canvas.height !== height) {
            this.canvas.width = width;
            this.canvas.height = height;
        }
        gl.viewport(0, 0, this.canvas.width, this.canvas.height);

        gl.useProgram(this.program);
        gl.bindVertexArray(this.vao);

        gl.uniform2f(gl.getUniformLocation(this.program, 'u_resolution'), this.canvas.width, this.canvas.height);
        gl.uniform2f(gl.getUniformLocation(this.program, 'u_ship_z0'), camera.z0.x, camera.z0.y);
        gl.uniform1f(gl.getUniformLocation(this.program, 'u_heading'), camera.heading);
        gl.uniform1f(gl.getUniformLocation(this.program, 'u_zoom'), camera.zoom);
        gl.uniform1f(gl.getUniformLocation(this.program, 'u_time'), timeSec);
        gl.uniform1f(gl.getUniformLocation(this.program, 'u_N'), this.resolution);
        gl.uniform1f(gl.getUniformLocation(this.program, 'u_halo'), this.halo);
        gl.uniform1f(gl.getUniformLocation(this.program, 'u_stride'), this.stride);
        gl.uniform1i(gl.getUniformLocation(this.program, 'u_show_wind'), options.showWind ? 1 : 0);
        gl.uniform1i(gl.getUniformLocation(this.program, 'u_show_contours'), options.showContours ? 1 : 0);
        gl.uniform1i(gl.getUniformLocation(this.program, 'u_show_fog'), options.showFog ? 1 : 0);
        gl.uniform3f(
            gl.getUniformLocation(this.program, 'u_ship_sphere'),
            options.shipSphere.x,
            options.shipSphere.y,
            options.shipSphere.z
        );
        gl.uniform3f(
            gl.getUniformLocation(this.program, 'u_target_sphere'),
            options.targetSphere.x,
            options.targetSphere.y,
            options.targetSphere.z
        );

        this.#bindTexture(this.sdfTex, 0, 'u_sdf_tex');
        this.#bindTexture(this.topoTex, 1, 'u_topo_tex');
        this.#bindTexture(this.windUTex, 2, 'u_wind_u_tex');
        this.#bindTexture(this.windVTex, 3, 'u_wind_v_tex');

        gl.drawArrays(gl.TRIANGLES, 0, 3);
    }

    #bindTexture(tex, unit, uniformName) {
        const gl = this.gl;
        gl.activeTexture(gl.TEXTURE0 + unit);
        gl.bindTexture(gl.TEXTURE_2D_ARRAY, tex);
        gl.uniform1i(gl.getUniformLocation(this.program, uniformName), unit);
    }
}
