/*
  BirdCam: a live camera for watching your bird, on the Freenove ESP32-S3 WROOM CAM.

  Install it from the web page (no Arduino IDE needed):  https://proxyproto66-boop.github.io/birdcam
  Right after installing, the page asks for your Wi-Fi name and password and sends them over USB.
  If it can't join Wi-Fi later, it opens its own hotspot "BirdCam-Setup": join it from your phone and pick your network.

  Then:  http://birdcam.local   (live view, snapshots, picture settings)
         http://birdcam.local/capture   (one still photo, for the DeskCYD and other gadgets)

  Only one browser can watch the live video at a time; others can still open the page and take snapshots.
*/

#ifndef FW_VERSION
#define FW_VERSION 0          // set by the GitHub build
#endif
const char* HOST_NAME = "birdcam";   // → http://birdcam.local

#include "esp_camera.h"
#include "img_converters.h"

// a JPEG to send: the camera's own buffer, or one compressed here (owned, freed after sending)
struct Jpeg { const uint8_t* buf = nullptr; size_t len = 0; uint8_t* owned = nullptr; };
#include "esp_http_server.h"
#include "esp_timer.h"
#include <WiFi.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <WiFiManager.h>
#include <ImprovWiFiLibrary.h>

// ---------------- camera pins (Freenove ESP32-S3 WROOM CAM, same as the ESP32-S3-EYE) ----------------
  #define PWDN_GPIO_NUM  -1
  #define RESET_GPIO_NUM -1
  #define XCLK_GPIO_NUM  15
  #define SIOD_GPIO_NUM   4
  #define SIOC_GPIO_NUM   5
  #define Y9_GPIO_NUM    16
  #define Y8_GPIO_NUM    17
  #define Y7_GPIO_NUM    18
  #define Y6_GPIO_NUM    12
  #define Y5_GPIO_NUM    10
  #define Y4_GPIO_NUM     8
  #define Y3_GPIO_NUM     9
  #define Y2_GPIO_NUM    11
  #define VSYNC_GPIO_NUM  6
  #define HREF_GPIO_NUM   7
  #define PCLK_GPIO_NUM  13
  #define LED_PIN         2     // small status LED


// Messages go to both USB ports (the ESP32-S3's own USB and the UART chip), whichever you're plugged into.
#define LOG(...) do { Serial.printf(__VA_ARGS__); Serial0.printf(__VA_ARGS__); } while (0)

Preferences prefs;
WiFiManager wm;
ImprovWiFi improvUsb(&Serial), improvUart(&Serial0);
bool online = false, portal = false;
httpd_handle_t pageServer = nullptr, streamServer = nullptr;
volatile uint32_t lastFrameMs = 0;      // when the camera last gave us a picture (for the self-check)
volatile bool streaming = false;
bool softJpeg = false, cameraOk = false;                  // the sensor can't make JPEGs itself, so the ESP32 compresses each frame
const char* sensorName = "unknown";

// ---------------- settings that are remembered ----------------
struct Settings {
  int size = FRAMESIZE_VGA;   // 640×480: the sweet spot for smooth video
  int quality = 12;           // JPEG quality, 4 (best) – 40 (smallest)
  int brightness = 0, contrast = 0, saturation = 0;   // -2 … 2
  bool hflip = false, vflip = false;
  bool led = true;            // blink the status LED while someone is watching
} S;

void loadSettings() {
  prefs.begin("birdcam", true);
  S.size = prefs.getInt("size", S.size);
  S.quality = prefs.getInt("quality", S.quality);
  S.brightness = prefs.getInt("bright", 0);
  S.contrast = prefs.getInt("contrast", 0);
  S.saturation = prefs.getInt("sat", 0);
  S.hflip = prefs.getBool("hflip", false);
  S.vflip = prefs.getBool("vflip", false);
  S.led = prefs.getBool("led", true);
  prefs.end();
}
void saveSettings() {
  prefs.begin("birdcam", false);
  prefs.putInt("size", S.size); prefs.putInt("quality", S.quality);
  prefs.putInt("bright", S.brightness); prefs.putInt("contrast", S.contrast); prefs.putInt("sat", S.saturation);
  prefs.putBool("hflip", S.hflip); prefs.putBool("vflip", S.vflip); prefs.putBool("led", S.led);
  prefs.end();
}
void applySettings() {
  sensor_t* s = esp_camera_sensor_get();
  if (!s) return;
  // not every sensor has every setting, so only call the ones it has
  int size = S.size;
  if (softJpeg && size > FRAMESIZE_SVGA) size = FRAMESIZE_SVGA;   // raw frames above 800x600 are too slow to compress
  if (s->set_framesize) s->set_framesize(s, (framesize_t)size);
  if (s->set_quality && !softJpeg) s->set_quality(s, S.quality);
  if (s->set_brightness) s->set_brightness(s, S.brightness);
  if (s->set_contrast) s->set_contrast(s, S.contrast);
  if (s->set_saturation) s->set_saturation(s, S.saturation);
  if (s->set_hmirror) s->set_hmirror(s, S.hflip);
  if (s->set_vflip) s->set_vflip(s, S.vflip);
}

// ---------------- camera ----------------
bool startCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM; c.pin_d1 = Y3_GPIO_NUM; c.pin_d2 = Y4_GPIO_NUM; c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM; c.pin_d5 = Y7_GPIO_NUM; c.pin_d6 = Y8_GPIO_NUM; c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM; c.pin_pclk = PCLK_GPIO_NUM; c.pin_vsync = VSYNC_GPIO_NUM; c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM; c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM; c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_UXGA;        // allocate for the biggest size so it can be changed later
  c.jpeg_quality = 10;
  c.fb_count = psramFound() ? 2 : 1;    // two buffers: one being filled while the other is sent
  c.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;     // always send the newest picture (low delay)
  if (!psramFound()) { c.frame_size = FRAMESIZE_SVGA; LOG("No PSRAM found. Limited to 800x600.\n"); }

  esp_err_t err = esp_camera_init(&c);
  if (err == ESP_ERR_NOT_SUPPORTED) {
    // this camera can't make JPEGs: take raw frames and compress them on the ESP32 instead
    LOG("This camera can't make JPEGs itself; compressing frames on the ESP32 instead.\n");
    esp_camera_deinit();
    c.pixel_format = PIXFORMAT_RGB565;
    c.frame_size = FRAMESIZE_SVGA;
    softJpeg = true;
    err = esp_camera_init(&c);
  }
  if (err != ESP_OK) { LOG("Camera did not start (error 0x%x). Check the camera ribbon cable.\n", err); return false; }
  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    camera_sensor_info_t* info = esp_camera_sensor_get_info(&s->id);
    if (info) sensorName = info->name;
    LOG("Camera: %s (id 0x%x)%s\n", sensorName, s->id.PID, softJpeg ? ", software JPEG" : "");
  }
  if (s && s->id.PID == OV3660_PID) { s->set_vflip(s, 1); s->set_brightness(s, 1); s->set_saturation(s, -2); }   // some boards ship with an OV3660
  applySettings();
  lastFrameMs = millis();
  return true;
}

// ---------------- the web page ----------------
static const char PAGE[] PROGMEM = R"HTML(<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>BirdCam</title>
<style>
:root{color-scheme:dark}*{box-sizing:border-box}body{margin:0;background:#111316;color:#e8eaed;font:15px system-ui,-apple-system,Segoe UI,sans-serif}
header{display:flex;align-items:center;gap:10px;padding:10px 14px;background:#1b1e22;border-bottom:1px solid #2a2e33}
header b{font-size:17px}.dot{width:9px;height:9px;border-radius:50%;background:#666}.dot.on{background:#3ecf6e;box-shadow:0 0 8px #3ecf6e}
#fps{margin-left:auto;color:#9aa0a6;font-variant-numeric:tabular-nums}
main{display:grid;grid-template-columns:minmax(0,1fr) 300px;gap:14px;padding:14px;max-width:1300px;margin:auto}
@media(max-width:860px){main{grid-template-columns:1fr}}
.view{position:relative;background:#000;border-radius:10px;overflow:hidden;aspect-ratio:4/3;display:grid;place-items:center}
.view img{width:100%;height:100%;object-fit:contain;display:block}
.msg{position:absolute;color:#9aa0a6;text-align:center;padding:20px}
.bar{display:flex;gap:8px;margin-top:10px;flex-wrap:wrap}
button,select{font:inherit;color:inherit;background:#2a2e33;border:1px solid #3a3f45;border-radius:8px;padding:8px 14px;cursor:pointer}
button:hover{border-color:#5a6068}button.pri{background:#0a84ff;border-color:#0a84ff;color:#fff}
.panel{background:#1b1e22;border:1px solid #2a2e33;border-radius:10px;padding:14px;display:flex;flex-direction:column;gap:12px}
.panel h2{margin:0;font-size:14px;color:#9aa0a6;font-weight:600;letter-spacing:.04em}
label{display:grid;grid-template-columns:100px 1fr 34px;align-items:center;gap:8px;font-size:14px}
label span:last-child{text-align:right;color:#9aa0a6}input[type=range]{width:100%}
.chk{grid-template-columns:1fr auto}
.note{font-size:12.5px;color:#9aa0a6;margin:0}
</style></head><body>
<header><span class="dot" id="dot"></span><b>BirdCam</b><span id="fps">–</span></header>
<main>
 <section>
  <div class="view" id="view"><img id="cam" alt="Live bird camera"><div class="msg" id="msg">Connecting…</div></div>
  <div class="bar">
   <button class="pri" id="play">Pause</button>
   <button id="snap">Snapshot</button>
   <button id="full">Full screen</button>
  </div>
 </section>
 <aside class="panel">
  <h2>PICTURE</h2>
  <label>Size<select id="size">
   <option value="5">320×240 (fastest)</option><option value="8">640×480 (smooth)</option>
   <option value="9">800×600</option><option value="10">1024×768</option><option value="11">1280×720</option><option value="13">1600×1200 (sharpest, slow)</option>
  </select><span></span></label>
  <label>Quality<input type="range" id="quality" min="4" max="40" step="1"><span id="qualityV"></span></label>
  <label>Brightness<input type="range" id="brightness" min="-2" max="2" step="1"><span id="brightnessV"></span></label>
  <label>Contrast<input type="range" id="contrast" min="-2" max="2" step="1"><span id="contrastV"></span></label>
  <label>Colour<input type="range" id="saturation" min="-2" max="2" step="1"><span id="saturationV"></span></label>
  <label class="chk">Flip left–right<input type="checkbox" id="hflip"></label>
  <label class="chk">Flip upside down<input type="checkbox" id="vflip"></label>
  <label class="chk">Blink the board's light while watching<input type="checkbox" id="led"></label>
  <p class="note">Lower quality numbers look better but stream slower. 640×480 is the best balance for smooth video.</p>
  <p class="note" id="sensor"></p>
  <p class="note">Still image for other gadgets: <a id="capLink" href="/capture" style="color:#4cb6ff">/capture</a></p>
 </aside>
</main>
<script>
const $=id=>document.getElementById(id), host=location.hostname, streamURL=`http://${host}:81/stream`;
let playing=true;
function start(){ $('cam').src=streamURL+'?t='+Date.now(); playing=true; $('play').textContent='Pause'; }
function stop(){ $('cam').src=''; playing=false; $('play').textContent='Play'; $('dot').classList.remove('on'); $('msg').textContent='Paused'; $('msg').hidden=false; }
$('cam').onload=()=>{ $('msg').hidden=true; $('dot').classList.add('on'); };
$('cam').onerror=()=>{ if(!playing) return; $('dot').classList.remove('on'); $('msg').hidden=false;
  $('msg').textContent='The live view is busy or dropped (only one viewer at a time). Retrying…'; setTimeout(()=>playing&&start(),3000); };
$('play').onclick=()=>playing?stop():start();
$('snap').onclick=()=>{ const a=document.createElement('a'); a.href='/capture?t='+Date.now(); a.download='birdcam-'+new Date().toISOString().replace(/[:.]/g,'-')+'.jpg'; a.click(); };
$('full').onclick=()=>{ const v=$('view'); (document.fullscreenElement?document.exitFullscreen():v.requestFullscreen?.()); };
async function load(){ const s=await (await fetch('/status')).json();
  $('sensor').textContent = s.sensor==='unknown' ? 'The camera did not start: check its ribbon cable.' : `Camera: ${s.sensor}${s.soft?' (compressed on the ESP32, up to 800×600)':''}`;
  $('size').value=s.size; for(const k of ['quality','brightness','contrast','saturation']){ $(k).value=s[k]; $(k+'V').textContent=s[k]; }
  for(const k of ['hflip','vflip','led']) $(k).checked=!!s[k]; }
function set(k,v){ fetch(`/set?${k}=${v}`).then(r=>{ if(!r.ok) throw 0; }).catch(()=>{}); }
$('size').onchange=e=>{ set('size',e.target.value); };
for(const k of ['quality','brightness','contrast','saturation']){ $(k).oninput=e=>$(k+'V').textContent=e.target.value; $(k).onchange=e=>set(k,e.target.value); }
for(const k of ['hflip','vflip','led']) $(k).onchange=e=>set(k,e.target.checked?1:0);
// frame counter from the board itself
setInterval(async()=>{ try{ const s=await (await fetch('/fps')).json(); $('fps').textContent=s.streaming?`${s.fps.toFixed(1)} fps · ${s.kb} KB/frame`:'not streaming'; }catch(e){ $('fps').textContent='offline'; } },1000);
load().then(start).catch(()=>{ $('msg').textContent='Could not reach the camera.'; });
</script></body></html>)HTML";

// ---------------- getting a JPEG ----------------
// Hands back a JPEG for this frame: the camera's own, or one compressed here. Call jpegDone afterwards.
bool toJpeg(camera_fb_t* fb, Jpeg& j) {
  if (fb->format == PIXFORMAT_JPEG) { j.buf = fb->buf; j.len = fb->len; return true; }
  uint8_t q = (uint8_t)constrain(100 - S.quality * 2, 30, 95);   // the page's quality (4 = best) on the 0-100 scale
  if (!frame2jpg(fb, q, &j.owned, &j.len)) return false;
  j.buf = j.owned;
  return true;
}
void jpegDone(Jpeg& j) { if (j.owned) free(j.owned); j.owned = nullptr; }

// ---------------- handlers ----------------
static esp_err_t pageHandler(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, PAGE, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t captureHandler(httpd_req_t* req) {
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) { httpd_resp_send_500(req); return ESP_FAIL; }
  lastFrameMs = millis();
  Jpeg j;
  if (!toJpeg(fb, j)) { esp_camera_fb_return(fb); httpd_resp_send_500(req); return ESP_FAIL; }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=birdcam.jpg");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  esp_err_t r = httpd_resp_send(req, (const char*)j.buf, j.len);
  jpegDone(j);
  esp_camera_fb_return(fb);
  return r;
}

static esp_err_t statusHandler(httpd_req_t* req) {
  char json[260];
  snprintf(json, sizeof(json), "{\"sensor\":\"%s\",\"soft\":%d,\"size\":%d,\"quality\":%d,\"brightness\":%d,\"contrast\":%d,\"saturation\":%d,\"hflip\":%d,\"vflip\":%d,\"led\":%d}",
           sensorName, softJpeg ? 1 : 0, S.size, S.quality, S.brightness, S.contrast, S.saturation, S.hflip, S.vflip, S.led);
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t setHandler(httpd_req_t* req) {
  char q[96], v[16];
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK) { httpd_resp_send_404(req); return ESP_FAIL; }
  auto get = [&](const char* k, int& out, int lo, int hi) {
    if (httpd_query_key_value(q, k, v, sizeof(v)) == ESP_OK) { out = constrain(atoi(v), lo, hi); return true; } return false; };
  auto getB = [&](const char* k, bool& out) {
    if (httpd_query_key_value(q, k, v, sizeof(v)) == ESP_OK) { out = atoi(v) != 0; return true; } return false; };
  bool ok = get("size", S.size, FRAMESIZE_QVGA, psramFound() ? FRAMESIZE_UXGA : FRAMESIZE_SVGA)
          | get("quality", S.quality, 4, 40) | get("brightness", S.brightness, -2, 2)
          | get("contrast", S.contrast, -2, 2) | get("saturation", S.saturation, -2, 2)
          | getB("hflip", S.hflip) | getB("vflip", S.vflip) | getB("led", S.led);
  if (!ok) { httpd_resp_send_404(req); return ESP_FAIL; }
  applySettings();
  saveSettings();
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, "OK", 2);
}

// frames per second, measured on the board while someone is watching
volatile float fpsNow = 0; volatile uint32_t frameBytes = 0;
static esp_err_t fpsHandler(httpd_req_t* req) {
  char json[80];
  snprintf(json, sizeof(json), "{\"streaming\":%d,\"fps\":%.1f,\"kb\":%u}", streaming ? 1 : 0, streaming ? fpsNow : 0.0f, (unsigned)(frameBytes / 1024));
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

#define BOUNDARY "birdcamframe"
static esp_err_t streamHandler(httpd_req_t* req) {
  httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=" BOUNDARY);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  char head[96];
  streaming = true;
  uint32_t t0 = millis(), n = 0;
  esp_err_t r = ESP_OK;
  while (r == ESP_OK) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { r = ESP_FAIL; break; }
    lastFrameMs = millis();
    Jpeg j;
    if (!toJpeg(fb, j)) { esp_camera_fb_return(fb); r = ESP_FAIL; break; }
    frameBytes = j.len;
    int hl = snprintf(head, sizeof(head), "\r\n--" BOUNDARY "\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)j.len);
    r = httpd_resp_send_chunk(req, head, hl);
    if (r == ESP_OK) r = httpd_resp_send_chunk(req, (const char*)j.buf, j.len);
    jpegDone(j);
    esp_camera_fb_return(fb);
    if (++n % 10 == 0) { uint32_t now = millis(), dt = now - t0; fpsNow = 10000.0f / (dt ? dt : 1); t0 = now; }
    if (S.led) digitalWrite(LED_PIN, (n / 8) % 2);
  }
  streaming = false;
  digitalWrite(LED_PIN, LOW);
  return r;
}

void startServers() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 80;
  cfg.ctrl_port = 32768;
  cfg.max_uri_handlers = 8;
  if (httpd_start(&pageServer, &cfg) == ESP_OK) {
    httpd_uri_t uris[] = {
      { "/", HTTP_GET, pageHandler, nullptr }, { "/capture", HTTP_GET, captureHandler, nullptr },
      { "/status", HTTP_GET, statusHandler, nullptr }, { "/set", HTTP_GET, setHandler, nullptr }, { "/fps", HTTP_GET, fpsHandler, nullptr } };
    for (auto& u : uris) httpd_register_uri_handler(pageServer, &u);
  }
  // the live stream runs on its own server (port 81) so the page and settings stay quick while it plays
  httpd_config_t scfg = HTTPD_DEFAULT_CONFIG();
  scfg.server_port = 81;
  scfg.ctrl_port = 32769;
  scfg.max_open_sockets = 2;
  scfg.lru_purge_enable = true;       // a new viewer takes over from a stale one
  if (httpd_start(&streamServer, &scfg) == ESP_OK) {
    httpd_uri_t s = { "/stream", HTTP_GET, streamHandler, nullptr };
    httpd_register_uri_handler(streamServer, &s);
  }
}

// ---------------- Wi-Fi ----------------
// Wi-Fi details come from the install page (over USB, "Improv") or from the BirdCam-Setup hotspot,
// and are kept by the ESP32 itself, so updates don't lose them.
void goOnline() {
  if (portal) { wm.stopConfigPortal(); portal = false; }
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                // no Wi-Fi power saving: much smoother video
  if (MDNS.begin(HOST_NAME)) MDNS.addService("http", "tcp", 80);
  startServers();
  online = true;
  digitalWrite(LED_PIN, LOW);
  LOG("BirdCam is online:  http://%s.local  or  http://%s\n", HOST_NAME, WiFi.localIP().toString().c_str());
}

void startPortal() {
  if (portal) return;
  LOG("No Wi-Fi yet. Join the hotspot \"BirdCam-Setup\" from your phone to pick your network,\n");
  LOG("or use the install page's \"Connect to Wi-Fi\" with the board plugged in.\n");
  wm.setConfigPortalBlocking(false);
  wm.setConfigPortalTimeout(0);
  wm.setTitle("BirdCam");
  wm.setHostname(HOST_NAME);
  wm.startConfigPortal("BirdCam-Setup");
  portal = true;
}

void onImprovConnected(const char* ssid, const char* password) {
  LOG("Wi-Fi details received for \"%s\".\n", ssid);
}

void setup() {
  Serial.begin(115200);
  Serial0.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);
  char ver[12]; snprintf(ver, sizeof(ver), "%d", FW_VERSION);
  for (ImprovWiFi* im : { &improvUsb, &improvUart }) {
    im->setDeviceInfo(ImprovTypes::ChipFamily::CF_ESP32_S3, "BirdCam", ver, "BirdCam", "http://{LOCAL_IPV4}");
    im->onImprovConnected(onImprovConnected);
  }
  LOG("\nBirdCam v%d starting\n", FW_VERSION);
  loadSettings();
  cameraOk = startCamera();
  if (!cameraOk) LOG("Carrying on without the camera so the page still works; it will show the problem.\n");

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOST_NAME);
  WiFi.setSleep(false);
  WiFi.begin();                        // the network saved last time, if any
  uint32_t t0 = millis();
  while (millis() - t0 < 15000 && WiFi.status() != WL_CONNECTED) {
    improvUsb.handleSerial(); improvUart.handleSerial();
    digitalWrite(LED_PIN, (millis() / 250) % 2);
    delay(10);
  }
  if (WiFi.status() == WL_CONNECTED) goOnline();
  else startPortal();
}

void loop() {
  improvUsb.handleSerial();
  improvUart.handleSerial();
  if (!online) {
    if (portal) wm.process();
    if (WiFi.status() == WL_CONNECTED) goOnline();
    else digitalWrite(LED_PIN, (millis() / 1000) % 2);
    delay(5);
    return;
  }
  static uint32_t lastCheck = 0, offSince = 0;
  if (millis() - lastCheck > 5000) {
    lastCheck = millis();
    // Wi-Fi dropped: reconnect; after 5 minutes without it, open the setup hotspot again
    if (WiFi.status() != WL_CONNECTED) {
      if (!offSince) offSince = millis();
      LOG("Wi-Fi lost, reconnecting...\n");
      WiFi.reconnect();
      if (millis() - offSince > 300000) ESP.restart();
    } else offSince = 0;
    // camera self-check when nobody is watching: grab a frame now and then; if it fails twice, restart
    if (cameraOk && !streaming && millis() - lastFrameMs > 60000) {
      camera_fb_t* fb = esp_camera_fb_get();
      if (fb) { esp_camera_fb_return(fb); lastFrameMs = millis(); }
      else { static int fails = 0; if (++fails >= 2) { LOG("Camera not answering, restarting.\n"); ESP.restart(); } }
    }
  }
  delay(20);
}
