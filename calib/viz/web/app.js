/**
 * @typedef {{ id: string, label?: string, script: string }} CloudVizFrameEntry
 * @typedef {{ name: string, corners: number[][] }} CloudVizBoardEntry
 * @typedef {{ label: string, src: string }} CloudVizVideoEntry
 * @typedef {{ w: number, h: number, lw: number, lh: number, lxyz: string, lint: string, intensity: string, range: string, height: string, edge: string }} CloudVizOverlay2D
 * @typedef {{ nPts: number, nTris: number, ptsB64: string, mvB64?: string, miB64?: string, texB64?: string, center: number[], span: number, rangeMin: number, rangeMax: number, zMin: number, zMax: number, o2d?: CloudVizOverlay2D }} CloudVizFrameData
 * @typedef {{ title?: string, quality?: string, frames: CloudVizFrameEntry[], frustum?: number[], bevGrid?: number[], boards?: CloudVizBoardEntry[], videos?: CloudVizVideoEntry[] }} CloudVizManifest
 */

(() => {
  /** @type {CloudVizManifest | undefined} */
  const MANIFEST = window["__CLOUD_VIZ_MANIFEST__"];
  if (!MANIFEST || !MANIFEST.frames || !MANIFEST.frames.length) {
    alert("未找到 frames/manifest.js 数据清单");
    return;
  }

  // ==================== Frame Registry & Dynamic Script Loader (Zero-CORS file://) ====================
  const frameCache = new Map(); // id -> frameData
  const pendingLoads = new Map(); // id -> [resolve, ...]

  window.__CLOUD_VIZ_REGISTER_FRAME__ = (id, data) => {
    frameCache.set(id, data);
    // Keep at most 4 decoded frames in RAM to stay lightweight across 26+ poses
    if (frameCache.size > 4) {
      const oldest = frameCache.keys().next().value;
      if (oldest !== id) frameCache.delete(oldest);
    }
    const cbs = pendingLoads.get(id);
    if (cbs) {
      pendingLoads.delete(id);
      cbs.forEach(fn => fn(data));
    }
  };

  /**
   * @param {CloudVizFrameEntry} entry
   * @returns {Promise<CloudVizFrameData>}
   */
  function loadFrameData(entry) {
    if (frameCache.has(entry.id)) return Promise.resolve(frameCache.get(entry.id));
    if (pendingLoads.has(entry.id)) {
      return new Promise(res => pendingLoads.get(entry.id).push(res));
    }
    return new Promise((resolve, reject) => {
      pendingLoads.set(entry.id, [resolve]);
      const sc = document.createElement("script");
      sc.src = entry.script;
      sc.async = true;
      sc.onerror = () => {
        pendingLoads.delete(entry.id);
        reject(new Error("加载帧失败: " + entry.script));
      };
      document.head.appendChild(sc);
    });
  }

  function b64ToU8(b64) {
    const s = atob(b64), u = new Uint8Array(s.length);
    for (let i = 0; i < s.length; i++) u[i] = s.charCodeAt(i);
    return u;
  }

  // ==================== WebGL2 Engine ====================
  const canvas = document.getElementById("gl");
  let isWebGL2 = true;
  let gl = canvas.getContext("webgl2", { antialias: true, preserveDrawingBuffer: true });
  if (!gl) { isWebGL2 = false; gl = canvas.getContext("webgl", { antialias: true, preserveDrawingBuffer: true }); }
  if (!gl) { alert("当前浏览器不支持 WebGL"); return; }
  if (!isWebGL2) gl.getExtension("OES_element_index_uint");
  const anisoExt = gl.getExtension("EXT_texture_filter_anisotropic") || gl.getExtension("WEBKIT_EXT_texture_filter_anisotropic");

  function compile(t, src) {
    const s = gl.createShader(t); gl.shaderSource(s, src); gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
    return s;
  }
  function link(vs, fs) {
    const p = gl.createProgram();
    gl.attachShader(p, compile(gl.VERTEX_SHADER, vs));
    gl.attachShader(p, compile(gl.FRAGMENT_SHADER, fs));
    gl.linkProgram(p);
    return p;
  }

  const ptProg = link(`
    attribute vec3 aPos; attribute vec4 aCol;
    uniform mat4 uMVP; uniform float uPointScale; uniform float uMinPx;
    uniform int uMode; uniform vec2 uRangeLim; uniform vec2 uZLim;
    varying vec3 vColor;
    vec3 jet(float t) {
      t = clamp(t, 0.0, 1.0);
      return vec3(clamp(1.5-abs(4.0*t-3.0),0.0,1.0), clamp(1.5-abs(4.0*t-2.0),0.0,1.0), clamp(1.5-abs(4.0*t-1.0),0.0,1.0));
    }
    vec3 turboLite(float t) {
      t = clamp(t, 0.0, 1.0);
      vec3 c1=vec3(0.12,0.14,0.45), c2=vec3(0.10,0.72,0.75), c3=vec3(0.95,0.88,0.20), c4=vec3(0.92,0.22,0.12);
      if (t < 0.33) return mix(c1, c2, t/0.33);
      if (t < 0.66) return mix(c2, c3, (t-0.33)/0.33);
      return mix(c3, c4, (t-0.66)/0.34);
    }
    void main() {
      gl_Position = uMVP * vec4(aPos, 1.0);
      gl_PointSize = clamp(uPointScale / max(gl_Position.w, 0.4), uMinPx, 10.0);
      if (uMode == 0) vColor = aCol.rgb;
      else if (uMode == 1) vColor = jet((length(aPos)-uRangeLim.x)/max(uRangeLim.y-uRangeLim.x,1e-4));
      else if (uMode == 2) vColor = turboLite(aCol.a);
      else vColor = jet((aPos.z-uZLim.x)/max(uZLim.y-uZLim.x,1e-4));
    }
  `, `precision mediump float; varying vec3 vColor; void main(){ gl_FragColor = vec4(vColor,1.0); }`);

  const meshProg = link(`
    attribute vec3 aPos; attribute vec2 aUV; uniform mat4 uMVP; varying vec2 vUV;
    void main() { gl_Position = uMVP * vec4(aPos, 1.0); vUV = aUV; }
  `, `precision highp float; uniform sampler2D uTex; varying vec2 vUV; void main(){ gl_FragColor = texture2D(uTex, vUV); }`);

  const lineProg = link(`
    attribute vec3 aPos; uniform mat4 uMVP;
    void main() { gl_Position = uMVP * vec4(aPos, 1.0); }
  `, `precision mediump float; uniform vec4 uColor; void main(){ gl_FragColor = uColor; }`);

  function makeBuf(data, target = gl.ARRAY_BUFFER) {
    const b = gl.createBuffer(); gl.bindBuffer(target, b); gl.bufferData(target, data, gl.STATIC_DRAW); return b;
  }

  // Static shared geometry buffers
  const axisBuf = makeBuf(new Float32Array([
    0,0,0, 1,0,0, 1,0,0, 1,0,0,
    0,0,0, 0,1,0, 0,1,0, 0,1,0,
    0,0,0, 0,0,1, 0,0,1, 0,0,1,
  ]));
  const frustumBuf = makeBuf(new Float32Array(MANIFEST.frustum || []));
  const bevBuf = makeBuf(new Float32Array(MANIFEST.bevGrid || []));

  // Per-frame GPU resources (recreated cleanly on frame switch)
  let ptBuf = null, meshVBuf = null, meshIBuf = null, meshTex = null;
  let boardsOtherBuf = null, boardsCurrBuf = null, boardsOtherCount = 0, boardsCurrCount = 0;
  let texReady = false, origImgEl = null;
  let curFrame = null, curFrameIdx = 0;

  // 2D resources
  const cv2d = document.getElementById("cv2d");
  const ctx2d = cv2d.getContext("2d");
  let ovImgs = {}, lxyz = null, lint = null, curO2D = null;
  let curOv = "intensity", splitPct = 50, probePt = null;

  // Camera & UI state
  let target = [4, 0, 0], yaw = Math.PI + 0.35, pitch = 0.22, dist = 6.0, cameraInitialized = false;
  let renderMode = "mesh", colorMode = 0, ptScale = 1.6;
  let showAxis = true, showFrustum = true, showGrid = false, showBoards = false;
  let autoOrbit = false, activeTab = "3d", seqTimer = null;
  const bgs = [
    { label: "背景：深黑", c: [0.05, 0.06, 0.09, 1] },
    { label: "背景：暗灰", c: [0.16, 0.18, 0.21, 1] },
    { label: "背景：纯白", c: [0.96, 0.97, 0.98, 1] },
  ];
  let bgIdx = 0;

  // Matrix math
  function mul4(a, b) {
    const o = new Float32Array(16);
    for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++)
      o[c*4+r] = a[r]*b[c*4] + a[4+r]*b[c*4+1] + a[8+r]*b[c*4+2] + a[12+r]*b[c*4+3];
    return o;
  }
  function perspective(fovy, aspect, near, far) {
    const f = 1/Math.tan(fovy/2), nf = 1/(near-far);
    return new Float32Array([f/aspect,0,0,0, 0,f,0,0, 0,0,(far+near)*nf,-1, 0,0,2*far*near*nf,0]);
  }
  function lookAt(eye, t, up) {
    let zx=eye[0]-t[0], zy=eye[1]-t[1], zz=eye[2]-t[2], zl=Math.hypot(zx,zy,zz)||1; zx/=zl; zy/=zl; zz/=zl;
    let xx=up[1]*zz-up[2]*zy, xy=up[2]*zx-up[0]*zz, xz=up[0]*zy-up[1]*zx, xl=Math.hypot(xx,xy,xz)||1; xx/=xl; xy/=xl; xz/=xl;
    const yx=zy*xz-zz*xy, yy=zz*xx-zx*xz, yz=zx*xy-zy*xx;
    return new Float32Array([
      xx,yx,zx,0, xy,yy,zy,0, xz,yz,zz,0,
      -(xx*eye[0]+xy*eye[1]+xz*eye[2]), -(yx*eye[0]+yy*eye[1]+yz*eye[2]), -(zx*eye[0]+zy*eye[1]+zz*eye[2]), 1
    ]);
  }

  function rebuildBoardsBuffers(currentId) {
    if (boardsOtherBuf) { gl.deleteBuffer(boardsOtherBuf); boardsOtherBuf = null; }
    if (boardsCurrBuf) { gl.deleteBuffer(boardsCurrBuf); boardsCurrBuf = null; }
    const other = [], curr = [];
    for (const b of (MANIFEST.boards || [])) {
      const dst = (b.name === currentId) ? curr : other;
      const c = b.corners;
      for (let i = 0; i < 4; i++) {
        const j = (i + 1) % 4;
        dst.push(...c[i], ...c[j]);
      }
      dst.push(...c[0], ...c[2]);
    }
    boardsOtherCount = other.length / 3;
    boardsCurrCount = curr.length / 3;
    if (other.length) boardsOtherBuf = makeBuf(new Float32Array(other));
    if (curr.length) boardsCurrBuf = makeBuf(new Float32Array(curr));
  }

  /**
   * @param {string} id
   * @param {CloudVizFrameData} data
   */
  function applyFrame(id, data) {
    curFrame = data;
    if (ptBuf) gl.deleteBuffer(ptBuf);
    if (meshVBuf) gl.deleteBuffer(meshVBuf);
    if (meshIBuf) gl.deleteBuffer(meshIBuf);
    if (meshTex) gl.deleteTexture(meshTex);
    meshVBuf = meshIBuf = meshTex = null;
    texReady = false;

    ptBuf = makeBuf(b64ToU8(data.ptsB64));
    rebuildBoardsBuffers(id);

    if (data.nTris > 0 && data.mvB64 && data.miB64 && data.texB64) {
      meshVBuf = makeBuf(b64ToU8(data.mvB64));
      meshIBuf = makeBuf(b64ToU8(data.miB64), gl.ELEMENT_ARRAY_BUFFER);
      meshTex = gl.createTexture();
      const im = new Image();
      origImgEl = im;
      im.onload = () => {
        if (curFrame !== data) return;
        gl.bindTexture(gl.TEXTURE_2D, meshTex);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
        gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGB, gl.RGB, gl.UNSIGNED_BYTE, im);
        if (isWebGL2) {
          gl.generateMipmap(gl.TEXTURE_2D);
          gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR_MIPMAP_LINEAR);
        } else {
          gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
        }
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
        if (anisoExt) gl.texParameterf(gl.TEXTURE_2D, anisoExt.TEXTURE_MAX_ANISOTROPY_EXT, Math.min(16, gl.getParameter(anisoExt.MAX_TEXTURE_MAX_ANISOTROPY_EXT)));
        texReady = true;
        draw3D();
        draw2D();
      };
      im.src = "data:image/jpeg;base64," + data.texB64;
    }

    // 2D data
    curO2D = data.o2d || null;
    ovImgs = {};
    probePt = null;
    document.getElementById("probeBox").textContent = "点击图像中任意物体查看 X / Y / Z、距离与反射强度";
    if (curO2D) {
      cv2d.width = curO2D.w; cv2d.height = curO2D.h;
      lxyz = new Float32Array(b64ToU8(curO2D.lxyz).buffer);
      lint = new Float32Array(b64ToU8(curO2D.lint).buffer);
      for (const k of ["intensity", "range", "height", "edge"]) {
        const im = new Image();
        im.onload = () => { if (curFrame === data && activeTab === "2d") draw2D(); };
        im.src = "data:image/jpeg;base64," + curO2D[k];
        ovImgs[k] = im;
      }
    }

    document.getElementById("frameMeta").textContent =
      `${id} · 点云 ${data.nPts} 点 · 网格 ${data.nTris} 面 · ${data.rangeMin}–${data.rangeMax} m`;

    if (!cameraInitialized) {
      cameraInitialized = true;
      setPreset("default");
    } else {
      draw3D();
      draw2D();
    }
  }

  async function selectPose(idx) {
    const frames = MANIFEST.frames;
    curFrameIdx = (idx + frames.length) % frames.length;
    const entry = frames[curFrameIdx];
    const sel = document.getElementById("poseSelect");
    if (sel) sel.value = String(curFrameIdx);
    document.getElementById("poseCounter").textContent = `${curFrameIdx + 1} / ${frames.length}`;

    const toast = document.getElementById("loadingToast");
    toast.textContent = `正在加载 ${entry.id}...`;
    toast.classList.remove("hidden");
    try {
      const data = await loadFrameData(entry);
      applyFrame(entry.id, data);
    } catch (err) {
      alert(err.message);
    } finally {
      toast.classList.add("hidden");
    }
  }

  function drawLines(buf, count, color, mvp) {
    if (!buf || count <= 0) return;
    gl.useProgram(lineProg);
    gl.uniformMatrix4fv(gl.getUniformLocation(lineProg, "uMVP"), false, mvp);
    gl.uniform4fv(gl.getUniformLocation(lineProg, "uColor"), color);
    gl.bindBuffer(gl.ARRAY_BUFFER, buf);
    const lp = gl.getAttribLocation(lineProg, "aPos");
    gl.enableVertexAttribArray(lp);
    gl.vertexAttribPointer(lp, 3, gl.FLOAT, false, 12, 0);
    gl.drawArrays(gl.LINES, 0, count);
    gl.disableVertexAttribArray(lp);
  }

  function draw3D() {
    if (activeTab !== "3d" || !curFrame) return;
    const bg = bgs[bgIdx].c;
    gl.clearColor(bg[0], bg[1], bg[2], bg[3]);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST);

    const cp = Math.cos(pitch), sp = Math.sin(pitch);
    const eye = [target[0]+dist*cp*Math.cos(yaw), target[1]+dist*cp*Math.sin(yaw), target[2]+dist*sp];
    const mvp = mul4(perspective(50*Math.PI/180, canvas.width/Math.max(canvas.height,1), 0.05, 220.0), lookAt(eye, target, [0,0,1]));

    if ((renderMode === "mesh" || renderMode === "both") && texReady && meshVBuf) {
      gl.useProgram(meshProg);
      gl.uniformMatrix4fv(gl.getUniformLocation(meshProg, "uMVP"), false, mvp);
      gl.activeTexture(gl.TEXTURE0); gl.bindTexture(gl.TEXTURE_2D, meshTex);
      gl.uniform1i(gl.getUniformLocation(meshProg, "uTex"), 0);
      gl.bindBuffer(gl.ARRAY_BUFFER, meshVBuf);
      const mp = gl.getAttribLocation(meshProg, "aPos"), mu = gl.getAttribLocation(meshProg, "aUV");
      gl.enableVertexAttribArray(mp); gl.vertexAttribPointer(mp, 3, gl.FLOAT, false, 16, 0);
      gl.enableVertexAttribArray(mu); gl.vertexAttribPointer(mu, 2, gl.UNSIGNED_SHORT, true, 16, 12);
      gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, meshIBuf);
      gl.drawElements(gl.TRIANGLES, curFrame.nTris * 3, gl.UNSIGNED_INT, 0);
      gl.disableVertexAttribArray(mp); gl.disableVertexAttribArray(mu);
    }

    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    if ((renderMode === "points" || renderMode === "both") && ptBuf) {
      gl.useProgram(ptProg);
      gl.uniformMatrix4fv(gl.getUniformLocation(ptProg, "uMVP"), false, mvp);
      gl.uniform1f(gl.getUniformLocation(ptProg, "uPointScale"), ptScale * 5.5 * dpr);
      gl.uniform1f(gl.getUniformLocation(ptProg, "uMinPx"), Math.max(1.0, ptScale * 0.65) * dpr);
      gl.uniform1i(gl.getUniformLocation(ptProg, "uMode"), colorMode);
      gl.uniform2f(gl.getUniformLocation(ptProg, "uRangeLim"), curFrame.rangeMin, curFrame.rangeMax);
      gl.uniform2f(gl.getUniformLocation(ptProg, "uZLim"), curFrame.zMin, curFrame.zMax);
      gl.bindBuffer(gl.ARRAY_BUFFER, ptBuf);
      const pp = gl.getAttribLocation(ptProg, "aPos"), pc = gl.getAttribLocation(ptProg, "aCol");
      gl.enableVertexAttribArray(pp); gl.vertexAttribPointer(pp, 3, gl.FLOAT, false, 16, 0);
      gl.enableVertexAttribArray(pc); gl.vertexAttribPointer(pc, 4, gl.UNSIGNED_BYTE, true, 16, 12);
      gl.drawArrays(gl.POINTS, 0, curFrame.nPts);
      gl.disableVertexAttribArray(pp); gl.disableVertexAttribArray(pc);
    }

    if (showGrid) drawLines(bevBuf, (MANIFEST.bevGrid || []).length / 3, [0.35, 0.45, 0.60, 0.7], mvp);
    if (showFrustum) drawLines(frustumBuf, (MANIFEST.frustum || []).length / 3, [1.0, 0.62, 0.15, 1.0], mvp);
    if (showBoards) {
      drawLines(boardsOtherBuf, boardsOtherCount, [0.22, 0.85, 0.95, 0.85], mvp);
      drawLines(boardsCurrBuf, boardsCurrCount, [0.20, 1.0, 0.45, 1.0], mvp);
    }

    if (showAxis) {
      gl.useProgram(ptProg);
      gl.uniformMatrix4fv(gl.getUniformLocation(ptProg, "uMVP"), false, mvp);
      gl.uniform1i(gl.getUniformLocation(ptProg, "uMode"), 0);
      gl.bindBuffer(gl.ARRAY_BUFFER, axisBuf);
      const pp = gl.getAttribLocation(ptProg, "aPos"), pc = gl.getAttribLocation(ptProg, "aCol");
      gl.enableVertexAttribArray(pp); gl.vertexAttribPointer(pp, 3, gl.FLOAT, false, 24, 0);
      gl.enableVertexAttribArray(pc); gl.vertexAttribPointer(pc, 3, gl.FLOAT, false, 24, 12);
      gl.drawArrays(gl.LINES, 0, 6);
      gl.disableVertexAttribArray(pp); gl.disableVertexAttribArray(pc);
    }
  }

  function setPreset(name) {
    if (!curFrame) return;
    const [CX, CY, CZ] = curFrame.center;
    const SPAN = curFrame.span;
    if (name === "default") { target=[CX,CY,CZ]; yaw=Math.PI+0.35; pitch=0.22; dist=Math.max(SPAN*0.85, 3.8); }
    else if (name === "camera") { target=[CX,0,0]; yaw=Math.PI; pitch=0.02; dist=Math.max(CX, 2.0); }
    else if (name === "bev") { target=[CX,CY,CZ]; yaw=Math.PI; pitch=1.52; dist=Math.max(SPAN*1.4, 6.0); showGrid = true; document.getElementById("gridBtn").textContent="BEV 网格：开"; document.getElementById("gridBtn").classList.add("active"); }
    else if (name === "side") { target=[CX,CY,CZ]; yaw=-Math.PI/2; pitch=0.05; dist=Math.max(SPAN*1.1, 5.0); }
    draw3D();
  }

  function resize() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    canvas.width = Math.floor(window.innerWidth * dpr);
    canvas.height = Math.floor(window.innerHeight * dpr);
    gl.viewport(0, 0, canvas.width, canvas.height);
    draw3D();
  }

  // ==================== 2D Draw & Click Lookup ====================
  function draw2D() {
    if (!curO2D || activeTab !== "2d") return;
    const W = cv2d.width, H = cv2d.height;
    const sx = Math.round(W * splitPct / 100);
    ctx2d.clearRect(0, 0, W, H);
    if (origImgEl && origImgEl.complete) ctx2d.drawImage(origImgEl, 0, 0, W, H);
    const ov = ovImgs[curOv];
    if (ov && ov.complete) {
      ctx2d.save();
      ctx2d.beginPath(); ctx2d.rect(sx, 0, W - sx, H); ctx2d.clip();
      ctx2d.drawImage(ov, 0, 0, W, H);
      ctx2d.restore();
    }
    ctx2d.strokeStyle = "#ffffff"; ctx2d.lineWidth = 3;
    ctx2d.beginPath(); ctx2d.moveTo(sx, 0); ctx2d.lineTo(sx, H); ctx2d.stroke();
    ctx2d.fillStyle = "rgba(15,19,27,0.78)";
    ctx2d.fillRect(sx - 92, 16, 82, 28); ctx2d.fillRect(sx + 10, 16, 118, 28);
    ctx2d.fillStyle = "#fff"; ctx2d.font = "bold 15px sans-serif";
    ctx2d.fillText("原始照片", sx - 82, 35);
    const names = { intensity: "反射强度叠图", range: "距离叠图", height: "高度 Z 叠图", edge: "边缘对齐验证" };
    ctx2d.fillText(names[curOv] || curOv, sx + 20, 35);

    if (probePt) {
      const { u, v, text } = probePt;
      ctx2d.strokeStyle = "#00ff88"; ctx2d.lineWidth = 2.5;
      ctx2d.beginPath();
      ctx2d.moveTo(u - 16, v); ctx2d.lineTo(u + 16, v);
      ctx2d.moveTo(u, v - 16); ctx2d.lineTo(u, v + 16);
      ctx2d.stroke();
      ctx2d.beginPath(); ctx2d.arc(u, v, 8, 0, Math.PI * 2); ctx2d.stroke();
      ctx2d.font = "bold 16px Consolas, monospace";
      const tw = ctx2d.measureText(text).width + 18;
      const bx = Math.min(Math.max(10, u + 16), W - tw - 10);
      const by = v > 60 ? v - 42 : v + 18;
      ctx2d.fillStyle = "rgba(12,16,24,0.88)"; ctx2d.fillRect(bx, by, tw, 30);
      ctx2d.strokeStyle = "#00ff88"; ctx2d.lineWidth = 1.5; ctx2d.strokeRect(bx, by, tw, 30);
      ctx2d.fillStyle = "#a8ffd4"; ctx2d.fillText(text, bx + 9, by + 20);
    }
  }

  cv2d.addEventListener("click", e => {
    if (!curO2D || !lxyz) return;
    const rect = cv2d.getBoundingClientRect();
    const u = Math.round((e.clientX - rect.left) * curO2D.w / rect.width);
    const v = Math.round((e.clientY - rect.top) * curO2D.h / rect.height);
    const gx = Math.min(curO2D.lw - 1, Math.max(0, Math.floor(u * curO2D.lw / curO2D.w)));
    const gy = Math.min(curO2D.lh - 1, Math.max(0, Math.floor(v * curO2D.lh / curO2D.h)));
    let found = null;
    for (let rad = 0; rad <= 2 && !found; rad++) {
      for (let dy = -rad; dy <= rad && !found; dy++) {
        for (let dx = -rad; dx <= rad && !found; dx++) {
          const xx = gx + dx, yy = gy + dy;
          if (xx < 0 || xx >= curO2D.lw || yy < 0 || yy >= curO2D.lh) continue;
          const idx = yy * curO2D.lw + xx;
          const x = lxyz[idx*3], y = lxyz[idx*3+1], z = lxyz[idx*3+2];
          if (Number.isFinite(x)) found = { x, y, z, inten: lint[idx] };
        }
      }
    }
    const box = document.getElementById("probeBox");
    if (found) {
      const r = Math.hypot(found.x, found.y, found.z);
      const label = `D=${r.toFixed(2)}m (${found.x.toFixed(2)}, ${found.y.toFixed(2)}, ${found.z.toFixed(2)})`;
      probePt = { u, v, text: label };
      box.innerHTML = `像素 (${u}, ${v})<br>距离: <b>${r.toFixed(3)} m</b> · 强度: ${found.inten.toFixed(0)}<br>雷达系 X=${found.x.toFixed(3)} Y=${found.y.toFixed(3)} Z=${found.z.toFixed(3)} m`;
    } else {
      probePt = null;
      box.textContent = `像素 (${u}, ${v}) 附近无雷达点（可能超出垂直 FOV 盲区）`;
    }
    draw2D();
  });

  // ==================== Orbit & WebM Recording ====================
  let rafId = null, recorder = null, recChunks = [];
  function animLoop() {
    if (autoOrbit && activeTab === "3d") { yaw += 0.008; draw3D(); rafId = requestAnimationFrame(animLoop); }
    else { rafId = null; }
  }
  function toggleOrbit(force) {
    autoOrbit = force !== undefined ? force : !autoOrbit;
    const b = document.getElementById("orbitBtn");
    b.classList.toggle("active", autoOrbit);
    b.textContent = autoOrbit ? "停止环绕" : "自动环绕";
    if (autoOrbit && !rafId) rafId = requestAnimationFrame(animLoop);
  }
  function getRecSize() {
    const isLandscape = curO2D ? (curO2D.w >= curO2D.h) : true;
    return isLandscape ? [1280, 720] : [720, 1280];
  }

  // ==================== UI Initialization & Event Bindings ====================
  document.title = MANIFEST.title || "真彩 3D 实景与标定看板";
  document.getElementById("appTitle").textContent = MANIFEST.title || "真彩 3D 实景与标定看板";
  document.getElementById("qualityBadge").textContent = MANIFEST.quality || "";
  document.getElementById("boardsBtn").textContent = `标定板(${(MANIFEST.boards || []).length})：关`;

  if (MANIFEST.frames.length > 1) {
    document.getElementById("poseSwitcherRow").classList.remove("hidden");
    const sel = document.getElementById("poseSelect");
    MANIFEST.frames.forEach((f, i) => {
      const opt = document.createElement("option");
      opt.value = String(i);
      opt.textContent = f.label || f.id;
      sel.appendChild(opt);
    });
    sel.addEventListener("change", () => selectPose(parseInt(sel.value, 10)));
    document.getElementById("prevPoseBtn").addEventListener("click", () => selectPose(curFrameIdx - 1));
    document.getElementById("nextPoseBtn").addEventListener("click", () => selectPose(curFrameIdx + 1));
    document.getElementById("playSeqBtn").addEventListener("click", e => {
      if (seqTimer) {
        clearInterval(seqTimer); seqTimer = null;
        e.target.classList.remove("active"); e.target.textContent = "轮播";
      } else {
        e.target.classList.add("active"); e.target.textContent = "停止";
        seqTimer = setInterval(() => selectPose(curFrameIdx + 1), 1200);
      }
    });
    window.addEventListener("keydown", e => {
      if (e.target.tagName === "INPUT" || e.target.tagName === "SELECT") return;
      if (e.key === "ArrowLeft") void selectPose(curFrameIdx - 1);
      else if (e.key === "ArrowRight") void selectPose(curFrameIdx + 1);
    });
  }

  // Videos tab (if any MP4 videos are registered in manifest)
  if (MANIFEST.videos && MANIFEST.videos.length > 0) {
    document.getElementById("videoTabBtn").classList.remove("hidden");
    const vTabs = document.getElementById("videoTabs");
    const vEl = document.getElementById("demoVideo");
    MANIFEST.videos.forEach((v, idx) => {
      const b = document.createElement("button");
      b.textContent = v.label;
      if (idx === 0) { b.classList.add("active"); vEl.src = v.src; }
      b.addEventListener("click", () => {
        vTabs.querySelectorAll("button").forEach(x => x.classList.toggle("active", x === b));
        vEl.src = v.src; vEl.play().catch(() => {});
      });
      vTabs.appendChild(b);
    });
  }

  // Mouse interaction (3D)
  let dragging = false, panning = false, lx = 0, ly = 0;
  canvas.addEventListener("contextmenu", e => e.preventDefault());
  canvas.addEventListener("mousedown", e => { dragging=true; panning=(e.button===2||e.shiftKey); lx=e.clientX; ly=e.clientY; });
  window.addEventListener("mouseup", () => { dragging=false; });
  window.addEventListener("mousemove", e => {
    if (!dragging || activeTab !== "3d") return;
    const dx = e.clientX - lx, dy = e.clientY - ly; lx = e.clientX; ly = e.clientY;
    if (panning) {
      const s = dist * 0.0016;
      const rx=-Math.sin(yaw), ry=Math.cos(yaw);
      const ux=-Math.sin(pitch)*Math.cos(yaw), uy=-Math.sin(pitch)*Math.sin(yaw), uz=Math.cos(pitch);
      target[0]+=(-dx*rx+dy*ux)*s; target[1]+=(-dx*ry+dy*uy)*s; target[2]+=(dy*uz)*s;
    } else {
      yaw -= dx * 0.006; pitch = Math.max(-1.54, Math.min(1.54, pitch + dy * 0.006));
    }
    draw3D();
  });
  canvas.addEventListener("wheel", e => { e.preventDefault(); dist=Math.max(0.2, Math.min(120, dist*Math.exp(e.deltaY*0.0012))); draw3D(); }, { passive: false });
  canvas.addEventListener("dblclick", () => setPreset("default"));

  document.getElementById("mainTabs").addEventListener("click", e => {
    const b = e.target.closest("button"); if (!b) return;
    activeTab = b.dataset.tab;
    document.querySelectorAll("#mainTabs button").forEach(x => x.classList.toggle("active", x === b));
    document.getElementById("panel3d").classList.toggle("hidden", activeTab !== "3d");
    document.getElementById("panel2d").classList.toggle("hidden", activeTab !== "2d");
    document.getElementById("panelVideo").classList.toggle("hidden", activeTab !== "video");
    canvas.style.display = activeTab === "3d" ? "block" : "none";
    document.getElementById("view2dWrap").style.display = activeTab === "2d" ? "flex" : "none";
    document.getElementById("viewVideoWrap").classList.toggle("hidden", activeTab !== "video");
    if (activeTab === "3d") draw3D();
    else if (activeTab === "2d") draw2D();
  });

  document.getElementById("renderBtns").addEventListener("click", e => {
    const b = e.target.closest("button"); if (!b) return;
    renderMode = b.dataset.render;
    document.querySelectorAll("#renderBtns button").forEach(x => x.classList.toggle("active", x === b));
    draw3D();
  });
  document.getElementById("modeBtns").addEventListener("click", e => {
    const b = e.target.closest("button"); if (!b) return;
    colorMode = parseInt(b.dataset.mode, 10);
    document.querySelectorAll("#modeBtns button").forEach(x => x.classList.toggle("active", x === b));
    if (renderMode === "mesh") {
      renderMode = "points";
      document.querySelectorAll("#renderBtns button").forEach(x => x.classList.toggle("active", x.dataset.render === "points"));
    }
    draw3D();
  });
  document.getElementById("viewBtns").addEventListener("click", e => { const b = e.target.closest("button"); if (b) setPreset(b.dataset.view); });
  document.getElementById("ptSize").addEventListener("input", e => { ptScale = parseFloat(e.target.value); document.getElementById("ptVal").textContent = ptScale.toFixed(1); draw3D(); });
  document.getElementById("bgBtn").addEventListener("click", e => { bgIdx = (bgIdx + 1) % bgs.length; e.target.textContent = bgs[bgIdx].label; draw3D(); });
  document.getElementById("resetBtn").addEventListener("click", () => setPreset("default"));
  document.getElementById("axisBtn").addEventListener("click", e => { showAxis = !showAxis; e.target.textContent = showAxis ? "坐标轴：开" : "坐标轴：关"; e.target.classList.toggle("active", showAxis); draw3D(); });
  document.getElementById("frustumBtn").addEventListener("click", e => { showFrustum = !showFrustum; e.target.textContent = showFrustum ? "FOV 视锥：开" : "FOV 视锥：关"; e.target.classList.toggle("active", showFrustum); draw3D(); });
  document.getElementById("gridBtn").addEventListener("click", e => { showGrid = !showGrid; e.target.textContent = showGrid ? "BEV 网格：开" : "BEV 网格：关"; e.target.classList.toggle("active", showGrid); draw3D(); });
  document.getElementById("boardsBtn").addEventListener("click", e => { showBoards = !showBoards; e.target.textContent = `标定板(${(MANIFEST.boards||[]).length})：${showBoards ? "开" : "关"}`; e.target.classList.toggle("active", showBoards); draw3D(); });
  document.getElementById("orbitBtn").addEventListener("click", () => toggleOrbit());

  function saveCanvasPng(cv, name) {
    const a = document.createElement("a"); a.download = name; a.href = cv.toDataURL("image/png"); a.click();
  }
  document.getElementById("shot3dBtn").addEventListener("click", () => { draw3D(); saveCanvasPng(canvas, `${MANIFEST.frames[curFrameIdx].id}_3d.png`); });
  document.getElementById("shot2dBtn").addEventListener("click", () => { draw2D(); saveCanvasPng(cv2d, `${MANIFEST.frames[curFrameIdx].id}_2d.png`); });

  document.getElementById("recBtn").addEventListener("click", e => {
    const btn = e.target;
    if (recorder && recorder.state === "recording") { recorder.stop(); return; }
    if (!canvas.captureStream || typeof MediaRecorder === "undefined") { alert("当前浏览器不支持 Canvas 录屏"); return; }
    recChunks = [];
    const [rw, rh] = getRecSize();
    const savedW = canvas.width, savedH = canvas.height;
    canvas.width = rw; canvas.height = rh;
    gl.viewport(0, 0, rw, rh);
    draw3D();
    const mime = MediaRecorder.isTypeSupported("video/webm;codecs=vp9") ? "video/webm;codecs=vp9" : "video/webm";
    recorder = new MediaRecorder(canvas.captureStream(30), { mimeType: mime, videoBitsPerSecond: 6000000 });
    recorder.ondataavailable = ev => { if (ev.data.size > 0) recChunks.push(ev.data); };
    recorder.onstop = () => {
      toggleOrbit(false);
      canvas.width = savedW; canvas.height = savedH;
      gl.viewport(0, 0, savedW, savedH);
      draw3D();
      btn.classList.remove("rec"); btn.textContent = "录屏 WebM";
      const blob = new Blob(recChunks, { type: "video/webm" });
      const a = document.createElement("a"); a.href = URL.createObjectURL(blob); a.download = `${MANIFEST.frames[curFrameIdx].id}_orbit.webm`; a.click();
    };
    toggleOrbit(true);
    recorder.start();
    btn.classList.add("rec"); btn.textContent = "停止录制";
  });

  document.getElementById("ovBtns").addEventListener("click", e => {
    const b = e.target.closest("button"); if (!b) return;
    curOv = b.dataset.ov;
    document.querySelectorAll("#ovBtns button").forEach(x => x.classList.toggle("active", x === b));
    draw2D();
  });
  document.getElementById("splitRange").addEventListener("input", e => {
    splitPct = parseInt(e.target.value, 10);
    document.getElementById("splitVal").textContent = splitPct + "%";
    draw2D();
  });
  document.getElementById("clearProbeBtn").addEventListener("click", () => {
    probePt = null;
    document.getElementById("probeBox").textContent = "点击图像中任意物体查看 X / Y / Z、距离与反射强度";
    draw2D();
  });

  window.addEventListener("resize", resize);
  resize();
  void selectPose(0);
})();
