// ESP32-S3-CAM smooth live view.
//
// Page:    http://<ip>/          (or http://esp32cam.local/)
// Stream:  http://<ip>:81/stream (MJPEG, pushed continuously by the board)
//
// Smoothest on the official core: Tools > Board > ESP32 Arduino > "ESP32S3 Dev Module",
// PSRAM = OPI PSRAM, Flash Size = 16MB. It also builds on "ESP32 Arduino + Bluepad32", but
// that package keeps Bluetooth on, so Wi-Fi must stay in modem sleep (turning it off aborts
// the board) and ACKs arrive late.
//
// Why frames are kept under ~5.5 KB: lwIP's send buffer is 5760 bytes (4 TCP segments).
// A frame that fits is sent in one window, so a single delayed ACK does not hold it up, and
// a lost segment costs one quick retransmit instead of a 1 s -> 2 s -> 4 s timeout chain.
#if __has_include(<ArduinoBluepad32.h>)
#include <ArduinoBluepad32.h>
#define BLUETOOTH_ON 1
#else
#define BLUETOOTH_ON 0
#endif
#include <WiFi.h>
#include <ESPmDNS.h>
#include "esp_wifi.h"
#include "esp_camera.h"
#include "esp_http_server.h"
#include "lwip/sockets.h"

// Wi-Fi mode.
//   true  = the board makes its own Wi-Fi (fastest: one radio hop, no hotspot in the middle).
//           Join AP_SSID from the Mac or phone, then open http://192.168.4.1/
//   false = the board joins WIFI_SSID (for example the iPhone hotspot), as before.
//
// Names and passwords live in wifi_secrets.h, which git ignores. To set it up, copy
// wifi_secrets.example.h to wifi_secrets.h in this folder and fill in your own values.
const bool USE_SOFTAP = true;
#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#else
#error "ไม่พบ wifi_secrets.h: คัดลอก wifi_secrets.example.h เป็น wifi_secrets.h แล้วใส่ชื่อและรหัส Wi-Fi"
#endif

// ESP32-S3-CAM N16R8 + OV2640, using the ESP32-S3-EYE DVP pin order.
#define CAM_PWDN    -1
#define CAM_RESET   -1
#define CAM_XCLK     15
#define CAM_SIOD      4
#define CAM_SIOC      5
#define CAM_Y9       16
#define CAM_Y8       17
#define CAM_Y7       18
#define CAM_Y6       12
#define CAM_Y5       10
#define CAM_Y4        8
#define CAM_Y3        9
#define CAM_Y2       11
#define CAM_VSYNC     6
#define CAM_HREF      7
#define CAM_PCLK     13

// Auto quality keeps the average JPEG near this size (see the note at the top).
const uint32_t TARGET_FRAME_BYTES = 5500;
const int WORST_QUALITY = 40;  // OV2640 JPEG quality: lower number = sharper and bigger.

esp_err_t cameraInitError = ESP_FAIL;

// Stream statistics, written only by the stream task and read once a second.
volatile uint32_t statFrames = 0, statBytes = 0, statWaitUs = 0, statSendUs = 0;
volatile float shownFps = 0, shownKb = 0;

struct Mode {
  const char *name;
  framesize_t size;
  int bestQuality;  // Sharpest quality auto mode may use when the link has room.
};
const Mode MODES[] = {
  {"qvga", FRAMESIZE_QVGA, 10},  // 320x240 — smoothest
  {"hvga", FRAMESIZE_HVGA, 12},  // 480x320
  {"vga",  FRAMESIZE_VGA,  14},  // 640x480
  {"svga", FRAMESIZE_SVGA, 16},  // 800x600
};
volatile int currentMode = 0;
volatile int liveQuality = 14;

const char PAGE[] PROGMEM = R"HTML(
<!doctype html>
<html lang="th">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="theme-color" content="#0b0d0e">
<title>ESP32-S3 CAM</title>
<style>
  :root{--bg:#0b0d0e;--panel:#14181a;--panel-2:#1b2023;--line:#262d31;--text:#e9eef0;--muted:#8a979d;
        --accent:#5dff9a;--warn:#ffb648;--bad:#ff5c5c;--radius:14px;
        --mono:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;color-scheme:dark}
  *{box-sizing:border-box}
  body{margin:0;background:var(--bg);color:var(--text);
       font:15px/1.45 system-ui,-apple-system,"Segoe UI","Noto Sans Thai",sans-serif;-webkit-font-smoothing:antialiased}
  main{max-width:980px;margin:0 auto;padding:16px max(16px,env(safe-area-inset-right)) 48px max(16px,env(safe-area-inset-left))}
  header{display:flex;align-items:center;justify-content:space-between;gap:12px;margin-bottom:14px}
  .brand{display:flex;flex-direction:column;gap:2px;min-width:0}
  .brand b{font:700 13px var(--mono);letter-spacing:.16em;text-transform:uppercase}
  .brand span{color:var(--muted);font-size:13px}
  .pill{display:inline-flex;align-items:center;gap:8px;padding:6px 12px;border:1px solid var(--line);border-radius:999px;
        background:var(--panel);font:700 12px var(--mono);letter-spacing:.1em;white-space:nowrap}
  .pill i{width:8px;height:8px;border-radius:50%;background:var(--warn)}
  .pill[data-state=live] i{background:var(--bad);animation:pulse 1.6s ease-out infinite}
  .pill[data-state=off] i{background:var(--muted)}
  @keyframes pulse{0%{box-shadow:0 0 0 0 rgba(255,92,92,.55)}70%,100%{box-shadow:0 0 0 7px rgba(255,92,92,0)}}

  #view{position:relative;aspect-ratio:4/3;background:#000;border:1px solid var(--line);border-radius:var(--radius);
        overflow:hidden;isolation:isolate}
  #view:fullscreen,#view.maxed{border:0;border-radius:0;aspect-ratio:auto!important;width:100vw;height:100vh}
  #view.maxed{position:fixed;inset:0;z-index:20;height:100dvh;padding:env(safe-area-inset-top) env(safe-area-inset-right)
              env(safe-area-inset-bottom) env(safe-area-inset-left);background:#000}
  body:has(#view.maxed){overflow:hidden}
  #cam,#cam-img{display:block;width:100%;height:100%;object-fit:contain}
  #cam[hidden],#cam-img[hidden]{display:none}
  .frame{position:absolute;inset:10px;width:calc(100% - 20px);height:calc(100% - 20px);pointer-events:none;
         color:rgba(255,255,255,.55)}
  #crosshair{position:absolute;top:var(--mark-y);left:var(--mark-x);width:var(--mark-size);height:auto;
             transform:translate(-50%,-50%);pointer-events:none;color:var(--mark-color)}
  #view:not(.live) #crosshair{display:none}
  .hud{position:absolute;inset:0;padding:16px 18px;display:flex;flex-direction:column;justify-content:space-between;
       pointer-events:none}
  .row{display:flex;justify-content:space-between;align-items:flex-start;gap:8px}
  .chip{font:600 12px/1 var(--mono);padding:6px 8px;border-radius:7px;background:rgba(5,7,8,.62);color:#fff;
        -webkit-backdrop-filter:blur(6px);backdrop-filter:blur(6px);white-space:nowrap}
  .fps{display:flex;align-items:baseline;gap:5px;padding:7px 10px}
  .fps strong{font:800 26px/1 var(--mono);font-variant-numeric:tabular-nums;color:var(--muted)}
  .fps small{font-size:10px;letter-spacing:.14em;color:var(--muted)}
  .fps[data-level=ok] strong{color:var(--accent)}
  .fps[data-level=mid] strong{color:var(--warn)}
  .fps[data-level=low] strong{color:var(--bad)}
  #gap[data-bad]{color:var(--warn)}
  .icon-btn{pointer-events:auto;display:grid;place-items:center;width:38px;height:38px;border:0;border-radius:9px;
            background:rgba(5,7,8,.62);color:#fff;cursor:pointer;-webkit-backdrop-filter:blur(6px);backdrop-filter:blur(6px)}
  .icon-btn:hover{background:rgba(5,7,8,.85)}
  .icon-btn svg{width:18px;height:18px}
  #overlay{position:absolute;inset:0;display:grid;place-items:center;text-align:center;padding:24px;color:var(--muted);
           font-size:14px;background:radial-gradient(circle at center,#151a1d 0,#000 75%)}
  #view.live #overlay{display:none}
  #resume{margin-top:14px;pointer-events:auto}
  .spinner{width:28px;height:28px;margin:0 auto 12px;border:2px solid #2b3337;border-top-color:var(--accent);
           border-radius:50%;animation:spin .9s linear infinite}
  @keyframes spin{to{transform:rotate(360deg)}}

  .toolbar{display:flex;flex-wrap:wrap;align-items:center;justify-content:space-between;gap:10px;margin:14px 0 6px}
  .seg{display:inline-grid;grid-auto-flow:column;gap:3px;padding:3px;background:var(--panel);border:1px solid var(--line);
       border-radius:11px;max-width:100%}
  .seg button{min-height:40px;padding:4px 12px;border:0;border-radius:8px;background:transparent;color:var(--muted);
              font:600 13px var(--mono);cursor:pointer;display:flex;flex-direction:column;align-items:center;justify-content:center;line-height:1.15}
  .seg button span{font:500 11px system-ui,sans-serif;opacity:.8}
  .seg button[aria-pressed=true]{background:var(--panel-2);color:var(--accent);box-shadow:inset 0 0 0 1px #2f383d}
  .seg button:disabled{opacity:.5;cursor:wait}
  .link{color:#aee0ff;font-size:14px;text-decoration:none}
  .link:hover{text-decoration:underline}
  #status{margin:6px 0 0;min-height:1.45em;color:var(--muted);font-size:14px}

  details{margin-top:18px;background:var(--panel);border:1px solid var(--line);border-radius:var(--radius)}
  summary{list-style:none;cursor:pointer;padding:14px 16px;display:flex;align-items:center;justify-content:space-between;
          font-weight:600}
  summary::-webkit-details-marker{display:none}
  summary::after{content:"";width:8px;height:8px;border-right:2px solid var(--muted);border-bottom:2px solid var(--muted);
                 transform:rotate(45deg);transition:transform .2s}
  details[open] summary::after{transform:rotate(-135deg)}
  .panel-body{padding:0 16px 16px}
  .fields{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,13rem),1fr));gap:14px 18px}
  .fields label{display:grid;gap:6px;font-size:14px;color:#c5ced2}
  .control-label{display:flex;justify-content:space-between;gap:8px}
  output{font:600 13px var(--mono);color:var(--accent)}
  input[type=range]{width:100%;height:28px;margin:0;accent-color:var(--accent)}
  .swatches{display:flex;gap:8px}
  .swatches label{display:block;position:relative}
  .swatches input{position:absolute;opacity:0}
  .swatches span{display:block;width:34px;height:34px;border-radius:50%;background:var(--c);cursor:pointer;
                 box-shadow:0 0 0 2px var(--panel),0 0 0 3px var(--line)}
  .swatches input:checked+span{box-shadow:0 0 0 2px var(--panel),0 0 0 4px var(--text)}
  .swatches input:focus-visible+span{outline:2px solid #aee0ff;outline-offset:4px}
  .ghost{min-height:36px;padding:4px 12px;border:1px solid var(--line);border-radius:8px;background:transparent;
         color:var(--text);font:inherit;font-size:13px;cursor:pointer}
  .panel-foot{display:flex;justify-content:flex-end;margin-top:14px}
  @media (max-width:520px){.fps strong{font-size:21px}.hud{padding:12px}.seg button{padding:4px 9px}}
</style>
</head>
<body>
<main>
  <header>
    <div class="brand"><b>ESP32-S3 · CAM</b><span>ภาพสดจากหุ่นยนต์</span></div>
    <div class="pill" id="pill" data-state="wait" role="status"><i></i><span id="pill-text">CONNECTING</span></div>
  </header>

  <div id="view">
    <canvas id="cam" role="img" aria-label="ภาพสดจากกล้อง ESP32-S3"></canvas>
    <img id="cam-img" alt="ภาพสดจากกล้อง ESP32-S3" hidden>
    <svg class="frame" viewBox="0 0 100 100" preserveAspectRatio="none" aria-hidden="true" fill="none"
         stroke="currentColor" stroke-width="2" vector-effect="non-scaling-stroke">
      <path vector-effect="non-scaling-stroke" d="M0 9V0H7 M93 0H100V9 M100 91V100H93 M7 100H0V91"/>
    </svg>
    <svg id="crosshair" viewBox="0 0 100 100" aria-hidden="true" focusable="false" fill="none" stroke-linecap="round">
      <defs>
        <g id="mark">
          <circle cx="50" cy="50" r="22" vector-effect="non-scaling-stroke"/>
          <path d="M9 50H36 M64 50H91 M50 9V36 M50 64V91 M50 50h0" vector-effect="non-scaling-stroke"/>
        </g>
      </defs>
      <use href="#mark" stroke="#101419" stroke-width="3.25"/>
      <use href="#mark" stroke="currentColor" stroke-width="1.5"/>
    </svg>
    <div class="hud">
      <div class="row">
        <div class="chip fps" id="fps-chip"><strong id="fps">--</strong><small>FPS</small></div>
        <div class="chip" id="meta">— × —</div>
      </div>
      <div class="row" style="align-items:flex-end">
        <div class="chip" id="gap">เฟรมช้าสุด — ms</div>
        <button class="icon-btn" id="fullscreen" type="button" aria-label="เต็มจอ">
          <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round">
            <path d="M4 9V4h5M20 9V4h-5M4 15v5h5M20 15v5h-5"/></svg>
        </button>
      </div>
    </div>
    <div id="overlay"><div><div class="spinner" id="spinner"></div><span id="overlay-text">กำลังเชื่อมต่อกล้อง…</span>
      <div><button type="button" class="ghost" id="resume" hidden>ดูที่เครื่องนี้</button></div></div></div>
  </div>

  <div class="toolbar">
    <div class="seg" id="modes" role="group" aria-label="ความละเอียดกล้อง">
      <button type="button" data-mode="qvga" aria-pressed="true">320×240<span>ลื่นสุด</span></button>
      <button type="button" data-mode="hvga" aria-pressed="false">480×320<span>ลื่น</span></button>
      <button type="button" data-mode="vga" aria-pressed="false">640×480<span>สมดุล</span></button>
      <button type="button" data-mode="svga" aria-pressed="false">800×600<span>ชัด</span></button>
    </div>
    <a class="link" href="/jpg" target="_blank" rel="noopener">ถ่ายภาพนิ่ง ↗</a>
  </div>
  <p id="status"></p>

  <details id="mark-panel">
    <summary>เป้าเล็งบนภาพ</summary>
    <div class="panel-body">
      <form id="controls" class="fields" aria-label="ตั้งค่าเป้าเล็ง">
        <label><span class="control-label">ขนาด <output id="size-value" for="mark-size"></output></span>
          <input type="range" id="mark-size" min="4" max="40" value="12" aria-label="ขนาดเป้า (% ของความกว้างภาพ)"></label>
        <label><span class="control-label">แนวนอน <output id="offset-value" for="mark-offset"></output></span>
          <input type="range" id="mark-offset" min="-44" max="44" value="0" aria-label="ระยะจากกึ่งกลาง (% ของความกว้างภาพ)"></label>
        <label><span class="control-label">แนวตั้ง <output id="y-value" for="mark-y"></output></span>
          <input type="range" id="mark-y" min="-42" max="42" value="0" aria-label="ตำแหน่งแนวตั้ง ค่าลบขึ้น ค่าบวกลง (% ของความสูงภาพ)"></label>
        <fieldset style="border:0;margin:0;padding:0;display:grid;gap:6px">
          <legend style="padding:0;margin-bottom:6px;font-size:14px;color:#c5ced2">สี</legend>
          <div class="swatches">
            <label><input type="radio" name="mark-color" value="#60ff84" checked aria-label="เขียว"><span style="--c:#60ff84"></span></label>
            <label><input type="radio" name="mark-color" value="#ff5252" aria-label="แดง"><span style="--c:#ff5252"></span></label>
            <label><input type="radio" name="mark-color" value="#ffffff" aria-label="ขาว"><span style="--c:#ffffff"></span></label>
          </div>
        </fieldset>
      </form>
      <div class="panel-foot"><button type="button" class="ghost" id="reset-mark">คืนค่าเริ่มต้น</button></div>
    </div>
  </details>
</main>
<script>
const $ = id => document.getElementById(id);
const canvas = $('cam'), view = $('view');
const context = canvas.getContext('2d', {alpha: false});

function setupCrosshair() {
  const controls = $('controls'), mark = $('crosshair');
  const size = $('mark-size'), offset = $('mark-offset'), vertical = $('mark-y');
  const sizeValue = $('size-value'), offsetValue = $('offset-value'), yValue = $('y-value');
  const colors = () => Array.from(controls.elements['mark-color']);
  const storageKey = 'esp32-s3-cam.crosshair.v1';
  const signed = v => (v > 0 ? '+' : '') + v + '%';

  function boundOffset() {
    const limit = Math.floor((100 - size.valueAsNumber) / 2);
    offset.min = -limit; offset.max = limit;
    const aspect = canvas.width && canvas.height ? canvas.width / canvas.height : 4 / 3;
    const yLimit = Math.max(0, Math.floor((100 - size.valueAsNumber * aspect) / 2));
    vertical.min = -yLimit; vertical.max = yLimit;
  }
  function render() {
    boundOffset();
    sizeValue.value = size.value + '%';
    offsetValue.value = signed(offset.valueAsNumber);
    yValue.value = signed(vertical.valueAsNumber);
    mark.style.setProperty('--mark-size', size.value + '%');
    mark.style.setProperty('--mark-x', (50 + offset.valueAsNumber) + '%');
    mark.style.setProperty('--mark-y', (50 + vertical.valueAsNumber) + '%');
    mark.style.setProperty('--mark-color', controls.elements['mark-color'].value);
  }
  function save() {
    try {
      localStorage.setItem(storageKey, JSON.stringify({size: size.valueAsNumber, offset: offset.valueAsNumber,
        y: vertical.valueAsNumber, color: controls.elements['mark-color'].value}));
    } catch { /* Storage may be disabled in this browser. */ }
  }
  try {
    const saved = JSON.parse(localStorage.getItem(storageKey));
    if (saved) {
      if (Number.isInteger(saved.size)) size.value = saved.size;
      boundOffset();
      if (Number.isInteger(saved.offset)) offset.value = saved.offset;
      if (Number.isInteger(saved.y)) vertical.value = saved.y;
      const match = colors().find(input => input.value === saved.color);
      if (match) match.checked = true;
    }
  } catch { /* Use the defaults if settings cannot be read. */ }
  render();
  controls.addEventListener('input', render);
  controls.addEventListener('change', save);
  $('reset-mark').onclick = () => { controls.reset(); render(); save(); };
  return render;
}
const updateCrosshair = setupCrosshair();

const streamUrl = 'http://' + location.hostname + ':81/stream';
const STALL_MS = 700;          // No frame for this long: drop the connection and reconnect at once.
const CONNECT_MS = 3000;       // Board not answering at all within this long: try again.
let controller = null, lastFrameAt = 0, connected = false, boardReachable = true, takenOver = false;
let frames = 0, worstGap = 0, sampleStart = performance.now(), decoding = false, pending = null;
let attemptFrames = 0, emptyAttempts = 0, imgMode = false;

function setState(state, text) {
  $('pill').dataset.state = state;
  $('pill-text').textContent = state === 'live' ? 'LIVE' : state === 'off' ? 'PAUSED' : 'CONNECTING';
  if (text !== undefined) $('status').textContent = text;
  view.classList.toggle('live', state === 'live');
  if (state !== 'live') $('overlay-text').textContent = text || 'กำลังเชื่อมต่อกล้อง…';
  $('resume').hidden = !takenOver;
  $('spinner').hidden = takenOver;
}
const NO_BOARD = 'ติดต่อบอร์ดไม่ได้ — เช็กว่าเครื่องนี้ต่อ Wi-Fi "ESP32-CAM" อยู่';

const decodeJpeg = window.createImageBitmap ? blob => createImageBitmap(blob) : blob => new Promise((resolve, reject) => {
  const image = new Image(), url = URL.createObjectURL(blob);
  image.onload = () => { URL.revokeObjectURL(url); resolve(image); };
  image.onerror = () => { URL.revokeObjectURL(url); reject(); };
  image.src = url;
});

async function draw(bytes) {
  decoding = true;
  try {
    const frame = await decodeJpeg(new Blob([bytes], {type: 'image/jpeg'}));
    if (canvas.width !== frame.width || canvas.height !== frame.height) {
      canvas.width = frame.width; canvas.height = frame.height;
      view.style.aspectRatio = frame.width + ' / ' + frame.height;
      updateCrosshair();
    }
    context.drawImage(frame, 0, 0);
    if (frame.close) frame.close();
    if (!view.classList.contains('live')) setState('live', '');
  } catch { /* A damaged JPEG: wait for the next one. */ }
  decoding = false;
  if (pending) { const next = pending; pending = null; draw(next); }
}

function onFrame(bytes) {
  const now = performance.now();
  if (lastFrameAt) worstGap = Math.max(worstGap, now - lastFrameAt);
  lastFrameAt = now;
  frames++;
  attemptFrames++;
  // Never queue: if the browser is still decoding, keep only the newest frame.
  if (decoding) pending = bytes; else draw(bytes);
}

const CRLF2 = [13, 10, 13, 10];
function findHeaderEnd(buf) {
  for (let i = 0; i + 3 < buf.length; i++)
    if (buf[i] === 13 && buf[i + 1] === 10 && buf[i + 2] === 13 && buf[i + 3] === 10) return i;
  return -1;
}
const ascii = new TextDecoder('ascii');

// Reads the MJPEG stream directly so a stalled TCP connection is noticed within 0.7 s
// instead of waiting through the board's retransmit timeouts.
async function runStream() {
  for (;;) {
    if (takenOver) { await new Promise(r => $('resume').addEventListener('click', r, {once: true})); takenOver = false; }
    if (document.hidden) { setState('off', 'หยุดสตรีมชั่วคราวขณะซ่อนแท็บ'); await new Promise(r => addEventListener('visibilitychange', r, {once: true})); continue; }
    controller = new AbortController();
    attemptFrames = 0;
    let buf = new Uint8Array(0);
    const connectTimer = setTimeout(() => controller.abort(), CONNECT_MS);
    try {
      const response = await fetch(streamUrl + '?t=' + Date.now(), {signal: controller.signal, cache: 'no-store'});
      clearTimeout(connectTimer);
      if (!response.ok || !response.body) throw new Error('HTTP ' + response.status);
      const reader = response.body.getReader();
      connected = true;
      lastFrameAt = performance.now();
      for (;;) {
        const {value, done} = await reader.read();
        if (done) break;
        const joined = new Uint8Array(buf.length + value.length);
        joined.set(buf); joined.set(value, buf.length); buf = joined;
        for (;;) {
          const end = findHeaderEnd(buf);
          if (end < 0) break;
          const header = ascii.decode(buf.subarray(0, end));
          const match = /Content-Length:\s*(\d+)/i.exec(header);
          if (!match) { buf = buf.subarray(end + 4); continue; }
          const start = end + 4, length = Number(match[1]);
          if (buf.length < start + length) break;
          // The board sends a short text part when another device takes over the camera.
          if (/text\/plain/i.test(header)) { takenOver = true; controller.abort(); break; }
          onFrame(buf.slice(start, start + length));
          buf = buf.subarray(start + length);
        }
      }
    } catch { /* Aborted by a watchdog or the board went away. */ }
    clearTimeout(connectTimer);
    connected = false;
    controller.abort();
    // The board answers but this browser never delivers frames to the page: let it play MJPEG itself.
    emptyAttempts = attemptFrames === 0 && boardReachable && !takenOver ? emptyAttempts + 1 : 0;
    if (emptyAttempts >= 2) return startImgMode();
    if (takenOver) setState('off', 'มีอีกเครื่องเปิดดูกล้องอยู่ (บอร์ดส่งภาพได้ทีละเครื่อง)');
    else if (!document.hidden) setState('wait', boardReachable ? 'สัญญาณสะดุด กำลังต่อใหม่…' : NO_BOARD);
    await new Promise(r => setTimeout(r, 250));
  }
}

// Fallback: the browser decodes the MJPEG stream in an <img>. No per-frame FPS is available here.
function startImgMode() {
  imgMode = true;
  const img = $('cam-img');
  canvas.hidden = true;
  img.hidden = false;
  setState('wait', 'กำลังเปิดวิดีโอแบบสำรอง…');
  $('fps').textContent = 'MJPEG';
  $('gap').textContent = 'โหมดสำรองของเบราว์เซอร์';
  const play = () => { if (!document.hidden) img.src = 'http://' + location.hostname + ':81/mjpeg?t=' + Date.now(); };
  img.onerror = () => { setState('wait', boardReachable ? 'สัญญาณสะดุด กำลังต่อใหม่…' : NO_BOARD); setTimeout(play, 1000); };
  document.addEventListener('visibilitychange', () => { if (document.hidden) img.removeAttribute('src'); else play(); });
  setInterval(() => {
    if (!img.naturalWidth) return;
    if (canvas.width !== img.naturalWidth || canvas.height !== img.naturalHeight) {
      canvas.width = img.naturalWidth; canvas.height = img.naturalHeight;
      view.style.aspectRatio = img.naturalWidth + ' / ' + img.naturalHeight;
      updateCrosshair();
    }
    if (!view.classList.contains('live')) setState('live', '');
  }, 300);
  play();
}

setInterval(() => {
  if (imgMode) return;
  const now = performance.now();
  if (connected && now - lastFrameAt > STALL_MS) controller.abort();
  if (now - sampleStart >= 1000) {
    const fps = frames * 1000 / (now - sampleStart);
    $('fps').textContent = connected ? fps.toFixed(fps < 10 ? 1 : 0) : '--';
    $('fps-chip').dataset.level = !connected ? '' : fps >= 28 ? 'ok' : fps >= 15 ? 'mid' : 'low';
    const gap = Math.round(worstGap);
    $('gap').textContent = frames ? 'เฟรมช้าสุด ' + gap + ' ms' : 'เฟรมช้าสุด — ms';
    if (gap > 120) $('gap').dataset.bad = ''; else delete $('gap').dataset.bad;
    frames = 0; worstGap = 0; sampleStart = now;
  }
}, 100);

// Board-side numbers: resolution, frame size and the quality auto mode picked.
async function pollStatus() {
  try {
    const abort = new AbortController(), timer = setTimeout(() => abort.abort(), 2500);
    const s = await (await fetch('/status', {cache: 'no-store', signal: abort.signal})).json();
    clearTimeout(timer);
    boardReachable = true;
    $('meta').textContent = s.w + '×' + s.h + ' · ' + s.kb.toFixed(1) + ' KB · Q' + s.q;
    if (s.error) $('status').textContent = s.error;
    for (const button of $('modes').children)
      if (!button.disabled) button.setAttribute('aria-pressed', button.dataset.mode === s.mode);
  } catch {
    boardReachable = false;
    if (!view.classList.contains('live') && !takenOver) setState('wait', NO_BOARD);
  }
  setTimeout(pollStatus, 2000);
}

$('modes').addEventListener('click', async event => {
  const button = event.target.closest('button');
  if (!button) return;
  const buttons = Array.from($('modes').children);
  buttons.forEach(b => { b.disabled = true; b.setAttribute('aria-pressed', b === button); });
  try {
    const response = await fetch('/control?size=' + button.dataset.mode, {cache: 'no-store'});
    if (!response.ok) throw new Error();
  } catch {
    $('status').textContent = 'เปลี่ยนความละเอียดไม่สำเร็จ';
  }
  buttons.forEach(b => { b.disabled = false; });
});

// Real fullscreen where the browser allows it; on iPhone Safari the view fills the page instead.
$('fullscreen').onclick = () => {
  if (document.fullscreenElement) return document.exitFullscreen();
  if (view.classList.contains('maxed')) return view.classList.remove('maxed');
  if (view.requestFullscreen && !/iPhone|iPod/.test(navigator.userAgent))
    view.requestFullscreen().catch(() => view.classList.add('maxed'));
  else view.classList.add('maxed');
};
document.addEventListener('visibilitychange', () => { if (document.hidden && controller) controller.abort(); });

runStream();
pollStatus();
</script>
</body>
</html>
)HTML";

bool isJpeg(const camera_fb_t *fb) {
  return fb->format == PIXFORMAT_JPEG && fb->buf && fb->len >= 4 &&
         fb->buf[0] == 0xFF && fb->buf[1] == 0xD8;
}

esp_err_t handleRoot(httpd_req_t *request) {
  httpd_resp_set_hdr(request, "Cache-Control", "no-store");
  httpd_resp_set_type(request, "text/html; charset=utf-8");
  return httpd_resp_send(request, PAGE, sizeof(PAGE) - 1);
}

esp_err_t handleJpeg(httpd_req_t *request) {
  httpd_resp_set_hdr(request, "Cache-Control", "no-store");
  camera_fb_t *fb = cameraInitError == ESP_OK ? esp_camera_fb_get() : nullptr;
  if (!fb) {
    httpd_resp_set_status(request, "503 Service Unavailable");
    return httpd_resp_sendstr(request, "camera unavailable");
  }
  httpd_resp_set_type(request, "image/jpeg");
  const esp_err_t result = httpd_resp_send(request, reinterpret_cast<const char *>(fb->buf), fb->len);
  esp_camera_fb_return(fb);
  return result;
}

esp_err_t handleControl(httpd_req_t *request) {
  char query[32], value[8];
  if (httpd_req_get_url_query_str(request, query, sizeof(query)) != ESP_OK ||
      httpd_query_key_value(query, "size", value, sizeof(value)) != ESP_OK)
    return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST, "size required");
  sensor_t *sensor = esp_camera_sensor_get();
  for (int i = 0; i < int(sizeof(MODES) / sizeof(MODES[0])); ++i) {
    if (strcmp(value, MODES[i].name) != 0) continue;
    // Start a bigger mode a few steps rougher; auto quality sharpens it if the link has room.
    const int quality = std::min(WORST_QUALITY, MODES[i].bestQuality + 6);
    if (!sensor || sensor->set_framesize(sensor, MODES[i].size) != 0 ||
        sensor->set_quality(sensor, quality) != 0)
      return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR, "camera rejected size");
    currentMode = i;
    liveQuality = quality;
    return httpd_resp_sendstr(request, "ok");
  }
  return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST, "unknown size");
}

esp_err_t handleStatus(httpd_req_t *request) {
  char json[200];
  sensor_t *sensor = esp_camera_sensor_get();
  const framesize_t size = sensor ? framesize_t(sensor->status.framesize) : FRAMESIZE_QVGA;
  snprintf(json, sizeof(json), "{\"fps\":%.1f,\"kb\":%.1f,\"q\":%d,\"w\":%u,\"h\":%u,\"mode\":\"%s\"%s}",
           shownFps, shownKb, liveQuality, resolution[size].width, resolution[size].height,
           MODES[currentMode].name,
           cameraInitError == ESP_OK ? "" : ",\"error\":\"เริ่มกล้องไม่สำเร็จ โปรดดู Serial Monitor\"");
  httpd_resp_set_hdr(request, "Cache-Control", "no-store");
  httpd_resp_set_type(request, "application/json");
  return httpd_resp_sendstr(request, json);
}

// Nudges JPEG quality so the average frame stays near TARGET_FRAME_BYTES.
void adaptQuality(uint32_t frameBytes) {
  static uint32_t sum = 0, count = 0;
  sum += frameBytes;
  if (++count < 6) return;
  const uint32_t average = sum / count;
  sum = count = 0;
  int quality = liveQuality;
  if (average > TARGET_FRAME_BYTES) quality += average > TARGET_FRAME_BYTES * 3 / 2 ? 3 : 1;
  else if (average < TARGET_FRAME_BYTES * 7 / 10) quality -= 1;
  quality = std::max(MODES[currentMode].bestQuality, std::min(WORST_QUALITY, quality));
  if (quality == liveQuality) return;
  sensor_t *sensor = esp_camera_sensor_get();
  if (sensor && sensor->set_quality(sensor, quality) == 0) liveQuality = quality;
}

#define PART_BOUNDARY "esp32camframe"

// Sends all of buf, or fails once SO_SNDTIMEO (1 s) expires on a stalled TCP connection.
bool sendAll(int fd, const void *buf, size_t len) {
  const uint8_t *p = static_cast<const uint8_t *>(buf);
  while (len) {
    const int n = send(fd, p, len, 0);
    if (n <= 0) return false;
    p += n;
    len -= n;
  }
  return true;
}

// Reads the viewer's HTTP request line and answers with the MJPEG response headers.
bool acceptViewer(int fd) {
  const int on = 1, off = 0;
  const timeval timeout = {1, 0};
  fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) & ~O_NONBLOCK);
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
  setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &on, sizeof(on));
  setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &off, sizeof(off));
  char request[512];
  size_t got = 0;
  while (got < sizeof(request) - 1) {
    const int n = recv(fd, request + got, sizeof(request) - 1 - got, 0);
    if (n <= 0) return false;
    got += n;
    request[got] = 0;
    if (strstr(request, "\r\n\r\n")) break;
  }
  // /stream is read by the page's own parser. It is labelled as plain bytes because Apple's
  // network stack (Safari on iPhone) splits multipart/x-mixed-replace into separate responses,
  // so fetch() never sees the frames. /mjpeg keeps the multipart label for an <img> fallback.
  const bool forImg = strncmp(request, "GET /mjpeg", 10) == 0;
  if (!forImg && strncmp(request, "GET /stream", 11) != 0) {
    static const char notFound[] = "HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
    sendAll(fd, notFound, sizeof(notFound) - 1);
    return false;
  }
  static const char common[] =
      "Access-Control-Allow-Origin: *\r\n"
      "Cache-Control: no-store\r\n"
      "X-Content-Type-Options: nosniff\r\n"
      "Connection: close\r\n\r\n";
  const char *type = forImg ? "HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace;boundary=" PART_BOUNDARY "\r\n"
                            : "HTTP/1.1 200 OK\r\nContent-Type: application/octet-stream\r\n";
  return sendAll(fd, type, strlen(type)) && sendAll(fd, common, sizeof(common) - 1);
}

// Tells a viewer that another device took over, so its page stops instead of fighting back.
void releaseViewer(int fd, bool takenOver) {
  if (takenOver) {
    static const char note[] = "\r\n--" PART_BOUNDARY "\r\nContent-Type: text/plain\r\nContent-Length: 5\r\n\r\ntaken";
    sendAll(fd, note, sizeof(note) - 1);
  }
  shutdown(fd, SHUT_RDWR);
  close(fd);
}

// Port 81 MJPEG server in its own task. One viewer at a time, and the newest connection always
// wins: a page that reconnects after a stall, or a second device, never waits behind a stale one.
// Each frame is the newest one the sensor finished (CAMERA_GRAB_LATEST), so nothing queues up.
void streamTask(void *) {
  const int listener = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
  const int on = 1;
  setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
  sockaddr_in address = {};
  address.sin_family = AF_INET;
  address.sin_port = htons(81);
  address.sin_addr.s_addr = htonl(INADDR_ANY);
  if (listener < 0 || bind(listener, (sockaddr *)&address, sizeof(address)) != 0 || listen(listener, 2) != 0) {
    Serial.println("Stream server failed to start on port 81");
    vTaskDelete(nullptr);
  }
  fcntl(listener, F_SETFL, O_NONBLOCK);

  int viewer = -1;
  char head[96];
  for (;;) {
    const int incoming = accept(listener, nullptr, nullptr);
    if (incoming >= 0) {
      if (acceptViewer(incoming)) {
        if (viewer >= 0) releaseViewer(viewer, true);
        viewer = incoming;
      } else {
        releaseViewer(incoming, false);
      }
    }
    if (viewer < 0 || cameraInitError != ESP_OK) {
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }

    const uint32_t t0 = micros();
    camera_fb_t *fb = esp_camera_fb_get();
    const uint32_t t1 = micros();
    if (!fb) {
      Serial.println("Camera capture timed out");
      continue;
    }
    if (!isJpeg(fb)) {
      esp_camera_fb_return(fb);
      continue;
    }
    const int headLen = snprintf(head, sizeof(head),
                                 "\r\n--" PART_BOUNDARY "\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                                 unsigned(fb->len));
    const bool sent = sendAll(viewer, head, headLen) && sendAll(viewer, fb->buf, fb->len);
    const uint32_t len = fb->len;
    esp_camera_fb_return(fb);
    if (!sent) {  // Viewer left, or TCP stalled for 1 s: drop it; the page reconnects at once.
      releaseViewer(viewer, false);
      viewer = -1;
      continue;
    }
    adaptQuality(len);
    statFrames = statFrames + 1;
    statBytes = statBytes + len;
    statWaitUs = statWaitUs + (t1 - t0);
    statSendUs = statSendUs + (micros() - t1);
  }
}

esp_err_t startServers() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.lru_purge_enable = true;
  config.max_uri_handlers = 8;
  httpd_handle_t web = nullptr;
  esp_err_t result = httpd_start(&web, &config);
  if (result != ESP_OK) return result;

  const httpd_uri_t routes[] = {
    {"/", HTTP_GET, handleRoot, nullptr},
    {"/jpg", HTTP_GET, handleJpeg, nullptr},
    {"/control", HTTP_GET, handleControl, nullptr},
    {"/status", HTTP_GET, handleStatus, nullptr},
  };
  for (const httpd_uri_t &route : routes) {
    result = httpd_register_uri_handler(web, &route);
    if (result != ESP_OK) return result;
  }

  // The MJPEG stream runs in its own task on port 81 (core 1; Wi-Fi runs on core 0).
  if (xTaskCreatePinnedToCore(streamTask, "stream", 6144, nullptr, 5, nullptr, 1) != pdPASS) return ESP_FAIL;
  return ESP_OK;
}

esp_err_t startCamera() {
  const bool hasPsram = psramFound();
  Serial.printf("Camera PSRAM: %s\n", hasPsram ? "enabled" : "unavailable (QVGA only)");
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = CAM_Y2;
  config.pin_d1 = CAM_Y3;
  config.pin_d2 = CAM_Y4;
  config.pin_d3 = CAM_Y5;
  config.pin_d4 = CAM_Y6;
  config.pin_d5 = CAM_Y7;
  config.pin_d6 = CAM_Y8;
  config.pin_d7 = CAM_Y9;
  config.pin_xclk = CAM_XCLK;
  config.pin_pclk = CAM_PCLK;
  config.pin_vsync = CAM_VSYNC;
  config.pin_href = CAM_HREF;
  config.pin_sccb_sda = CAM_SIOD;
  config.pin_sccb_scl = CAM_SIOC;
  config.pin_pwdn = CAM_PWDN;
  config.pin_reset = CAM_RESET;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  // Buffers sized for the largest selectable mode (SVGA); three of them so the sensor keeps
  // filling one while another is on the air.
  config.frame_size = hasPsram ? FRAMESIZE_SVGA : FRAMESIZE_QVGA;
  config.jpeg_quality = liveQuality;
  config.fb_count = hasPsram ? 3 : 1;
  config.fb_location = hasPsram ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  config.grab_mode = hasPsram ? CAMERA_GRAB_LATEST : CAMERA_GRAB_WHEN_EMPTY;

  esp_err_t result = esp_camera_init(&config);
  if (result != ESP_OK) return result;
  sensor_t *sensor = esp_camera_sensor_get();
  if (!sensor || sensor->set_framesize(sensor, MODES[0].size) != 0) {
    esp_camera_deinit();
    return ESP_FAIL;
  }
  sensor->set_quality(sensor, liveQuality);
  sensor->set_aec2(sensor, 0);  // No night mode: it stretches exposure and drops the frame rate.
  return ESP_OK;
}

// Says in one line why the board cannot join: hotspot not visible, antenna, or just connecting.
void reportWifiScan() {
  const int found = WiFi.scanNetworks();
  if (found < 0) return;  // Scan collided with a connect attempt; try again next time.
  int target = -1, strongest = -1;
  for (int i = 0; i < found; ++i) {
    if (WiFi.SSID(i) == WIFI_SSID) target = i;
    if (strongest < 0 || WiFi.RSSI(i) > WiFi.RSSI(strongest)) strongest = i;
  }
  if (target >= 0)
    Serial.printf("Wi-Fi: เจอ '%s' แล้ว (ch%d, %d dBm) กำลังเชื่อมต่อ…\n", WIFI_SSID,
                  WiFi.channel(target), WiFi.RSSI(target));
  else if (found == 0)
    Serial.println("Wi-Fi: สแกนไม่เจอ Wi-Fi สักวง — เช็กเสาอากาศของบอร์ด (ขั้ว IPEX ต้องต่อเสา หรือย้ายตัวต้านทานไปเสาบนบอร์ด)");
  else
    Serial.printf("Wi-Fi: ไม่เจอ '%s' (เห็น %d วง แรงสุด '%s' %d dBm) — เปิดหน้า 'ฮอตสปอตส่วนบุคคล' บน iPhone ค้างไว้ "
                  "เปิด 'อนุญาตให้ผู้อื่นเข้าร่วม' และ 'ขยายความเข้ากันได้สูงสุด'\n",
                  WIFI_SSID, found, WiFi.SSID(strongest).c_str(), WiFi.RSSI(strongest));
  WiFi.scanDelete();
}

void setup() {
  Serial.begin(115200);
  delay(300);
#if BLUETOOTH_ON
  // No gamepad here: stop Bluetooth scanning so Wi-Fi gets almost all of the shared radio.
  BP32.enableNewBluetoothConnections(false);
  Serial.println("Bluepad32 board: Bluetooth stays on, Wi-Fi modem sleep required. "
                 "For the smoothest video use Tools > Board > ESP32 Arduino > ESP32S3 Dev Module.");
#endif

  cameraInitError = startCamera();
  if (cameraInitError != ESP_OK) {
    Serial.printf("Camera init failed: %s (0x%x)\n", esp_err_to_name(cameraInitError),
                  static_cast<unsigned>(cameraInitError));
  }

  if (USE_SOFTAP) {
    startSoftAP();
  } else {
    joinWifi();
  }

  const esp_err_t serverError = startServers();
  if (serverError != ESP_OK) Serial.printf("HTTP server failed: %s\n", esp_err_to_name(serverError));
}

// Picks whichever of channels 1, 6 and 11 has the least nearby Wi-Fi energy.
int quietestChannel() {
  WiFi.mode(WIFI_STA);
  const int found = WiFi.scanNetworks();
  const int channels[] = {1, 6, 11};
  int best = 1;
  long bestLoad = LONG_MAX;
  for (int channel : channels) {
    long load = 0;
    for (int i = 0; i < found; ++i)
      if (abs(WiFi.channel(i) - channel) < 5) load += 100 + WiFi.RSSI(i);  // Stronger = busier.
    Serial.printf("Wi-Fi: ช่อง %d ความหนาแน่น %ld\n", channel, load);
    if (load < bestLoad) {
      bestLoad = load;
      best = channel;
    }
  }
  WiFi.scanDelete();
  return best;
}

void startSoftAP() {
  const int channel = quietestChannel();
  WiFi.mode(WIFI_AP);
  // An access point never sleeps, so this mode avoids the modem-sleep stalls even on Bluepad32.
  if (!WiFi.softAP(AP_SSID, AP_PASSWORD, channel, 0, 2)) {
    Serial.println("Wi-Fi: เปิด Wi-Fi ของบอร์ดไม่สำเร็จ (รหัสผ่านต้องยาวอย่างน้อย 8 ตัว)");
    return;
  }
  esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT20);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  MDNS.begin("esp32cam");
  MDNS.addService("http", "tcp", 80);
  Serial.printf("Wi-Fi ของบอร์ด: '%s' รหัส '%s' ช่อง %d\n", AP_SSID, AP_PASSWORD, channel);
  Serial.printf("ต่อ Wi-Fi นี้จาก Mac หรือมือถือ แล้วเปิด http://%s/\n", WiFi.softAPIP().toString().c_str());
}

void joinWifi() {
  WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t info) {
    // 201 (not found) is explained by reportWifiScan(); 3 is the board's own reconnect.
    const unsigned reason = info.wifi_sta_disconnected.reason;
    if (reason == 15 || reason == 202 || reason == 204)
      Serial.printf("Wi-Fi: รหัสผ่านผิด (reason %u) แก้ WIFI_PASSWORD ด้านบนของไฟล์\n", reason);
    else if (reason != 3 && reason != 201)
      Serial.printf("Wi-Fi disconnected, reason %u\n", reason);
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  WiFi.mode(WIFI_STA);
  reportWifiScan();
  // Modem sleep waits for beacons (100 ms+ hitches), but Bluepad32's Bluetooth requires it.
  WiFi.setSleep(BLUETOOTH_ON ? true : false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.println("Connecting to Wi-Fi");
}

void loop() {
  static IPAddress printedIp;
  static uint32_t lastStats = millis();
  if (USE_SOFTAP) {
    static int stations = -1;
    const int now = WiFi.softAPgetStationNum();
    if (now != stations) {
      Serial.printf("Wi-Fi ของบอร์ด: มี %d เครื่องต่ออยู่%s\n", now,
                    now ? " — เปิด http://192.168.4.1/" : "");
      stations = now;
    }
  } else if (WiFi.status() == WL_CONNECTED) {
    const IPAddress ip = WiFi.localIP();
    if (ip != printedIp) {
      esp_wifi_set_ps(BLUETOOTH_ON ? WIFI_PS_MIN_MODEM : WIFI_PS_NONE);
      MDNS.begin("esp32cam");
      MDNS.addService("http", "tcp", 80);
      Serial.printf("Open http://%s/  (or http://esp32cam.local/)  RSSI %d dBm\n",
                    ip.toString().c_str(), WiFi.RSSI());
      printedIp = ip;
    }
  } else {
    printedIp = IPAddress();
    static uint32_t lastScan = millis();
    if (millis() - lastScan >= 15000) {
      reportWifiScan();
      lastScan = millis();
    }
  }

  const uint32_t now = millis();
  if (now - lastStats >= 1000) {
    const uint32_t frames = statFrames, bytes = statBytes, waitUs = statWaitUs, sendUs = statSendUs;
    statFrames = statBytes = statWaitUs = statSendUs = 0;
    const float seconds = (now - lastStats) / 1000.0f;
    lastStats = now;
    shownFps = frames / seconds;
    shownKb = frames ? bytes / 1024.0f / frames : 0;
    if (frames) {
      // wait = time spent waiting for the sensor; send = time pushing the JPEG over Wi-Fi.
      Serial.printf("stream %.1f fps  %.1f KB/frame  Q%d  wait %lu ms  send %lu ms  RSSI %d\n",
                    shownFps, shownKb, liveQuality, (unsigned long)(waitUs / frames / 1000),
                    (unsigned long)(sendUs / frames / 1000), WiFi.RSSI());
    }
  }
  delay(20);
}
