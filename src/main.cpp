// RIFT RUNNER - a cockpit-view vector-graphics space shooter for the TENSTAR TS-ESP32-S3 (1.14"
// ST7789 240x135 + QMI8658C IMU). Hold the board like a handheld console (USB on the left) and
// tilt it to fly: bank left/right to slide sideways, tip the top edge away to dive and towards
// you to climb. The crosshair and your ship follow the tilt angle directly.
//
// Each wave has three phases:
//   1. SPACE   - Hornet fighters dive at you and spin snowflake bolts your way; the Citadel looms
//   2. SURFACE - skim the Citadel's surface, dodge the towers, shoot the turrets on top
//   3. CHANNEL - race down a narrow channel: duck under or hop over bridges, dodge pylons and walls,
//                fight off the Hornets that drop in ahead, then hit the reactor vent in the floor
//                at the end. Miss it and you come around for another run.
//
//  * Core 1 (loop): game logic at a fixed 120 steps/s, rendering at 60 fps into a double-buffered
//    framebuffer that is streamed to the LCD by SPI DMA while the next frame is drawn
//  * Core 0: IMU task, 500 Hz accelerometer reads -> roll + pitch -> One-Euro filters
//  * Graphics: everything is anti-aliased lines added onto black (saturating), like a vector CRT
//
// FIRE: BOOT button, or an optional pushbutton from PIN_FIRE_EXT to GND. Hold to auto-fire.
//   Starting a game makes the way you are holding the board the centre position.
// Serial (115200): p = print tilt, z = zero tilt, x / y = invert roll / pitch, a = autoplay,
//   b = FIRE press, n = skip phase, S = dump a screenshot ("FRAME\n" + 240*135 big-endian RGB565)

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_heap_caps.h"
#include "esp_task_wdt.h"

// ---------------- Board pins (Adafruit Feather ESP32-S3 TFT compatible) ----------------
#define PIN_MOSI   35
#define PIN_SCLK   36
#define PIN_CS     7
#define PIN_DC     39
#define PIN_RST    40
#define PIN_BL     45
#define PIN_PWR    21   // TFT + I2C power enable (active high)
#define PIN_SDA    42
#define PIN_SCL    41
#define PIN_PIXEL  33
#define PIN_BOOT   0
#ifndef PIN_FIRE_EXT
#define PIN_FIRE_EXT 5  // optional external FIRE button to GND (internal pull-up); -1 = none
#endif

#define SPI_HZ     80000000
#define LCD_MADCTL 0x60  // landscape, rotated 180 degrees: USB connector on the left
#define X_OFF      40
#define Y_OFF      52
#define SW  240
#define SH  135
#define CX0 120.0f       // screen centre / vanishing point
#define CY0 58.0f        // (raised: the cockpit dashboard covers the bottom)

// ---------------- Tuning ----------------
#define STEP_HZ     120        // game steps per second (2 per rendered frame)
#define FRAME_US    16667      // 60 fps
#define TILT_FULL   14.0f      // degrees of tilt for full deflection (both axes)
#define EURO_MINCUT 1.0f       // One-Euro filter: smoothing when still (Hz)
#define EURO_BETA   0.04f      //   ...and how quickly it opens up when you tilt fast
#define EURO_DCUT   1.0f
#define START_SHIELDS 6
#define MAX_SHIELDS 8
#define FIRE_COOL   14         // steps between shots (holding FIRE auto-repeats)
#define FOC         110.0f     // focal length in pixels
#define ZNEAR       1.5f
#define CRX         95.0f      // crosshair travel from the centre at full tilt (px)
#define CRY         44.0f
#define SHIP_R      1.8f       // ship collision half-size
#define CAN_W       26.0f      // rift half-width
#define CAN_H       44.0f      // rift depth
#define RIB         30.0f      // spacing of the rift's wall ribs
#define GATE_X      9.0f       // half-size of a gate opening
#define GATE_Y      8.0f
#define CORE_R      5.0f

struct Col { uint8_t r, g, b; };
static const Col WHITE = {255, 255, 255}, CYAN = {60, 220, 255}, GREEN = {70, 255, 120}, RED = {255, 50, 40},
                 ORANGE = {255, 140, 30}, YELLOW = {255, 230, 60}, BLUE = {70, 120, 255}, DIMBLUE = {35, 60, 150},
                 PURPLE = {170, 90, 255}, MAGENTA = {255, 60, 220}, GRIDG = {30, 170, 70}, LASER = {160, 255, 90},
                 STARC = {200, 210, 255};

static inline float clampf(float v, float a, float b) { return v < a ? a : v > b ? b : v; }
static uint32_t rngState = 0x9E3779B9;
static inline uint32_t xr() { uint32_t x = rngState; x ^= x << 13; x ^= x >> 17; x ^= x << 5; return rngState = x; }
static inline float frand() { return (xr() & 0xFFFFFF) * (1.0f / 16777216.0f); }
static inline float srand1() { return frand() * 2 - 1; }

// ---------------- Framebuffer: additive anti-aliased lines ----------------
static uint16_t *fb;   // current back buffer (native RGB565, byte-swapped just before sending)

static inline void addPix(int x, int y, int r, int g, int b) {   // channels 0..255 (more saturates)
  if ((unsigned)x >= SW || (unsigned)y >= SH) return;
  uint16_t *p = fb + y * SW + x; const uint16_t v = *p;
  const int R = (v >> 11) + ((r + 4) >> 3), G = ((v >> 5) & 63) + ((g + 2) >> 2), B = (v & 31) + ((b + 4) >> 3);
  *p = ((R > 31 ? 31 : R) << 11) | ((G > 63 ? 63 : G) << 5) | (B > 31 ? 31 : B);
}
static inline void plotW(int x, int y, int w, int R, int G, int B) { if (w > 0) addPix(x, y, (R * w) >> 8, (G * w) >> 8, (B * w) >> 8); }

// Xiaolin Wu line, pixel centres at integer coordinates. glow adds a soft 1px halo.
static void __attribute__((noinline)) wuRaw(float x0, float y0, float x1, float y1, Col c, float a, bool glow) {
  const bool steep = fabsf(y1 - y0) > fabsf(x1 - x0);
  if (steep) { float t = x0; x0 = y0; y0 = t; t = x1; x1 = y1; y1 = t; }
  if (x0 > x1) { float t = x0; x0 = x1; x1 = t; t = y0; y0 = y1; y1 = t; }
  const float dx = x1 - x0, grad = dx < 1e-4f ? 0.0f : (y1 - y0) / dx;
  const int R = (int)(c.r * a), G = (int)(c.g * a), B = (int)(c.b * a);
  const int xs = (int)floorf(x0 + 0.5f), xe = (int)floorf(x1 + 0.5f);
  float y = y0 + grad * (xs - x0);
  for (int x = xs; x <= xe; x++, y += grad) {
    const int yi = (int)floorf(y), f = (int)((y - yi) * 256.0f), f1 = 256 - f;
    if (steep) {
      plotW(yi, x, f1, R, G, B); plotW(yi + 1, x, f, R, G, B);
      if (glow) { plotW(yi - 1, x, f1 >> 2, R, G, B); plotW(yi + 2, x, f >> 2, R, G, B); }
    } else {
      plotW(x, yi, f1, R, G, B); plotW(x, yi + 1, f, R, G, B);
      if (glow) { plotW(x, yi - 1, f1 >> 2, R, G, B); plotW(x, yi + 2, f >> 2, R, G, B); }
    }
  }
}
// Liang-Barsky clip to the screen (plus a margin), then draw
static void __attribute__((noinline)) line2(float x0, float y0, float x1, float y1, Col c, float a, bool glow = false) {
  if (a < 0.02f) return;
  const float dx = x1 - x0, dy = y1 - y0;
  const float p[4] = {-dx, dx, -dy, dy}, q[4] = {x0 + 3, SW + 2 - x0, y0 + 3, SH + 2 - y0};
  float t0 = 0, t1 = 1;
  for (int i = 0; i < 4; i++) {
    if (p[i] == 0) { if (q[i] < 0) return; continue; }
    const float t = q[i] / p[i];
    if (p[i] < 0) { if (t > t1) return; if (t > t0) t0 = t; }
    else { if (t < t0) return; if (t < t1) t1 = t; }
  }
  wuRaw(x0 + t0 * dx, y0 + t0 * dy, x0 + t1 * dx, y0 + t1 * dy, c, a, glow);
}

// ---------------- Vector stroke font (4x6 grid, strokes of "xy" points, space = pen up) ----------------
static const char VF_CHARS[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-:.!+?/";
static const char *const VF[] = {
  "103041453616050110 4105", "112026 1636", "01103041420646", "01103041423313 334445361605",
  "300444 3236", "4000023243453606", "30100105163645443303", "004026",
  "13020110304142331304051636454433", "43130201103041453616",
  "0602204246 0343", "06003041423303 3344453606", "4130100105163645", "00304145360600",
  "40000646 0333", "400006 0333", "41301001051636454323", "0006 4046 0343", "1030 2026 1636",
  "4045361605", "0006 400346", "000646", "0600234046", "06004640", "103041453616050110",
  "06003041423303", "103041453616050110 2446", "06003041423303 3346", "413010010213334445361605",
  "0040 2026", "000516364540", "002640", "0016233640", "0046 4006", "002340 2326", "00400646",
  "0343", "2122 2425", "2526", "2024 2526", "2125 0343", "0110304142332324 2526", "4006",
};
static float textW(const char *s, float sc) { return ((int)strlen(s) * 6 - 2) * sc; }
static void __attribute__((noinline, optimize("O1"))) vtext(float x, float y, const char *s, float sc, Col c, float a, bool glow = false) {
  for (; *s; s++, x += 6 * sc) {
    char ch = *s; if (ch >= 'a' && ch <= 'z') ch -= 32;
    if (ch == ' ') continue;
    const char *hit = strchr(VF_CHARS, ch); if (!hit) continue;
    const char *g = VF[hit - VF_CHARS];
    float lx = 0, ly = 0; bool pen = false;
    while (*g) {
      if (*g == ' ') { pen = false; g++; continue; }
      const int gx = g[0] - '0', gy = g[1] - '0';
      const float px = x + (float)gx * sc, py = y + (float)gy * sc;
      if (pen) line2(lx, ly, px, py, c, a, glow);
      lx = px; ly = py; pen = true; g += 2;
    }
  }
}
static void vtextC(float cx, float y, const char *s, float sc, Col c, float a, bool glow = false) {
  vtext(roundf(cx - textW(s, sc) / 2), y, s, sc, c, a, glow);
}

// ---------------- 3D ----------------
struct V3 { float x, y, z; };
struct M3 { float a[9]; };
static M3 mmul(const M3 &A, const M3 &B) {
  M3 r;
  for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++)
    r.a[i * 3 + j] = A.a[i * 3] * B.a[j] + A.a[i * 3 + 1] * B.a[3 + j] + A.a[i * 3 + 2] * B.a[6 + j];
  return r;
}
static M3 rotY(float t) { const float c = cosf(t), s = sinf(t); return {{c, 0, s, 0, 1, 0, -s, 0, c}}; }
static M3 rotX(float t) { const float c = cosf(t), s = sinf(t); return {{1, 0, 0, 0, c, -s, 0, s, c}}; }
static M3 rotZ(float t) { const float c = cosf(t), s = sinf(t); return {{c, -s, 0, s, c, 0, 0, 0, 1}}; }
static inline V3 mv(const M3 &m, float x, float y, float z) {
  return {m.a[0] * x + m.a[1] * y + m.a[2] * z, m.a[3] * x + m.a[4] * y + m.a[5] * z, m.a[6] * x + m.a[7] * y + m.a[8] * z};
}

// camera: at (camX, camY, 0) looking down +z; world z is the distance ahead
static float camX = 0, camY = 0, bankA = 0, bankC = 1, bankS = 0, shakeX = 0, shakeY = 0, zFar = 420;

static inline void project(float x, float y, float z, float &sx, float &sy) {
  const float px = FOC * (x - camX) / z, py = -FOC * (y - camY) / z;
  sx = CX0 + px * bankC - py * bankS + shakeX;
  sy = CY0 + px * bankS + py * bankC + shakeY;
}
static void line3(V3 a, V3 b, Col c, float in, bool glow = false) {
  if (a.z < ZNEAR && b.z < ZNEAR) return;
  if (a.z > zFar && b.z > zFar) return;
  if (a.z < ZNEAR) { const float t = (ZNEAR - a.z) / (b.z - a.z); a = {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, ZNEAR}; }
  else if (b.z < ZNEAR) { const float t = (ZNEAR - b.z) / (a.z - b.z); b = {b.x + (a.x - b.x) * t, b.y + (a.y - b.y) * t, ZNEAR}; }
  const float d = (a.z + b.z) * 0.5f / zFar;          // depth cue: distant lines are dimmer
  in *= d > 0.75f ? (1 - d) * 2.2f : 1 - d * 0.6f;
  if (in < 0.03f) return;
  float x0, y0, x1, y1;
  project(a.x, a.y, a.z, x0, y0); project(b.x, b.y, b.z, x1, y1);
  line2(x0, y0, x1, y1, c, in, glow);
}
static void box3(float x0, float y0, float z0, float x1, float y1, float z1, Col c, float in, bool glow = false) {
  static const uint8_t E[12][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3}, {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
  V3 p[8];
  for (int i = 0; i < 8; i++) p[i] = {(i & 1) ? x1 : x0, (i & 2) ? y1 : y0, (i & 4) ? z1 : z0};
  for (auto &e : E) line3(p[e[0]], p[e[1]], c, in, glow);
}
static void rectZ(float x0, float y0, float x1, float y1, float z, Col c, float in, bool glow = false) {
  line3({x0, y0, z}, {x1, y0, z}, c, in, glow); line3({x1, y0, z}, {x1, y1, z}, c, in, glow);
  line3({x1, y1, z}, {x0, y1, z}, c, in, glow); line3({x0, y1, z}, {x0, y0, z}, c, in, glow);
}
// Honeycomb plating inside a rectangle at depth z. The flat-topped hexes sit on one fixed world
// grid, so neighbouring rectangles (the four pieces of a gate around its window) join seamlessly.
// Each hex draws only its three upper edges; its neighbours supply the rest, so no edge is drawn twice.
#define HEX_R 4.0f
static void hexRectZ(float x0, float y0, float x1, float y1, float z, Col c, float in) {
  if (x1 <= x0 || y1 <= y0 || z < ZNEAR) return;
  const float px = FOC * HEX_R / z;          // hex radius on screen; too small just turns to mush
  in *= clampf((px - 2.5f) / 1.5f, 0, 1);    // fade the pattern in as the wall comes closer
  if (in < 0.03f) return;
  const float dx = 1.5f * HEX_R, hh = 0.8660254f * HEX_R;   // column step, half hex height
  static const float VX[4] = {1, 0.5f, -0.5f, -1}, VY[4] = {0, 0.8660254f, 0.8660254f, 0};
  const int c0 = (int)floorf((x0 - HEX_R) / dx), c1 = (int)ceilf((x1 + HEX_R) / dx);
  for (int col = c0; col <= c1; col++) {
    const float cx = col * dx, oy = (col & 1) ? hh : 0;
    const int r0 = (int)floorf((y0 - hh - oy) / (2 * hh)), r1 = (int)ceilf((y1 + hh - oy) / (2 * hh));
    for (int row = r0; row <= r1; row++) {
      const float cy = row * 2 * hh + oy;
      for (int k = 0; k < 3; k++) {   // edge from vertex k to k+1, clipped to the rectangle
        float ax = cx + HEX_R * VX[k], ay = cy + HEX_R * VY[k], bx = cx + HEX_R * VX[k + 1], by = cy + HEX_R * VY[k + 1];
        const float ex = bx - ax, ey = by - ay, p[4] = {-ex, ex, -ey, ey}, q[4] = {ax - x0, x1 - ax, ay - y0, y1 - ay};
        float t0 = 0, t1 = 1; bool out = false;
        for (int i = 0; i < 4 && !out; i++) {
          if (p[i] == 0) { out = q[i] < 0; continue; }
          const float t = q[i] / p[i];
          if (p[i] < 0) { if (t > t1) out = true; else if (t > t0) t0 = t; }
          else { if (t < t0) out = true; else if (t < t1) t1 = t; }
        }
        if (out || t1 - t0 < 1e-3f) continue;
        bx = ax + ex * t1; by = ay + ey * t1; ax += ex * t0; ay += ey * t0;
        line3({ax, ay, z}, {bx, by, z}, c, in);
      }
    }
  }
}

// ---------------- Hidden-line removal ----------------
// Solid things are drawn far to near; each one first fills its camera-facing faces with black
// (erasing whatever is behind it), then draws only the edges of those faces.
static void fillPoly3(const V3 *in, int n) {   // convex polygon, clipped at the near plane
  V3 a[12]; int m = 0;
  for (int i = 0; i < n && m < 11; i++) {
    const V3 P = in[i], Q = in[(i + 1) % n];
    const bool pin = P.z >= ZNEAR, qin = Q.z >= ZNEAR;
    if (pin) a[m++] = P;
    if (pin != qin) { const float t = (ZNEAR - P.z) / (Q.z - P.z); a[m++] = {P.x + (Q.x - P.x) * t, P.y + (Q.y - P.y) * t, ZNEAR}; }
  }
  if (m < 3) return;
  float sx[12], sy[12], y0 = 1e9f, y1 = -1e9f;
  for (int i = 0; i < m; i++) { project(a[i].x, a[i].y, a[i].z, sx[i], sy[i]); y0 = fminf(y0, sy[i]); y1 = fmaxf(y1, sy[i]); }
  const int ya = max(0, (int)ceilf(y0)), yb = min(SH - 1, (int)floorf(y1));
  for (int y = ya; y <= yb; y++) {
    float xl = 1e9f, xr = -1e9f;
    for (int i = 0; i < m; i++) {
      const int j = (i + 1) % m;
      if ((sy[i] <= y && sy[j] > y) || (sy[j] <= y && sy[i] > y)) {
        const float x = sx[i] + (y - sy[i]) * (sx[j] - sx[i]) / (sy[j] - sy[i]);
        xl = fminf(xl, x); xr = fmaxf(xr, x);
      }
    }
    if (xr < xl) continue;
    const int xa = max(0, (int)ceilf(xl)), xb = min(SW - 1, (int)floorf(xr));
    if (xb >= xa) memset(fb + y * SW + xa, 0, (xb - xa + 1) * 2);
  }
}
static void fillQuad(V3 a, V3 b, V3 c, V3 d) { const V3 q[4] = {a, b, c, d}; fillPoly3(q, 4); }

static const uint8_t BOX_E[12][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3}, {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
// returns the visible-face mask (bit 2*axis + side) so callers can decorate visible faces
static uint8_t solidBox(float x0, float y0, float z0, float x1, float y1, float z1, Col c, float in, bool glow = false) {
  V3 p[8];
  for (int i = 0; i < 8; i++) p[i] = {(i & 1) ? x1 : x0, (i & 2) ? y1 : y0, (i & 4) ? z1 : z0};
  const float lo[3] = {x0, y0, z0}, hi[3] = {x1, y1, z1}, cam[3] = {camX, camY, 0};
  uint8_t vis = 0;
  for (int k = 0; k < 3; k++) { if (cam[k] < lo[k]) vis |= 1 << (k * 2); if (cam[k] > hi[k]) vis |= 1 << (k * 2 + 1); }
  for (int k = 0; k < 3; k++) for (int sd = 0; sd < 2; sd++) if (vis & (1 << (k * 2 + sd))) {
    const int u = (k + 1) % 3, v = (k + 2) % 3, b = sd << k;
    fillQuad(p[b], p[b | (1 << u)], p[b | (1 << u) | (1 << v)], p[b | (1 << v)]);
  }
  for (auto &e : BOX_E) {
    const int a = e[0], d = a ^ e[1];
    bool show = false;
    for (int k = 0; k < 3 && !show; k++) if (!(d & (1 << k))) show = vis & (1 << (k * 2 + ((a >> k) & 1)));
    if (show) line3(p[a], p[e[1]], c, in, glow);
  }
  return vis;
}

// ---------------- Models ----------------
// Hornet fighter: a diamond-section body with two forward pincer blades and twin tail fins, nose +z
static const float WRAITH_V[][3] = {{0, 0, 4}, {-1.5f, 0, 0}, {1.5f, 0, 0}, {0, 1.2f, 0}, {0, -1.2f, 0}, {0, 0, -3},
                                    {-5.5f, -0.5f, 5}, {-4, 0, -1.5f}, {5.5f, -0.5f, 5}, {4, 0, -1.5f}, {-2, 3, -3.5f}, {2, 3, -3.5f}};
static const uint8_t WRAITH_E[][2] = {{0, 1}, {0, 2}, {0, 3}, {0, 4}, {1, 3}, {3, 2}, {2, 4}, {4, 1}, {1, 5}, {2, 5},
                                      {3, 5}, {4, 5}, {1, 6}, {7, 6}, {1, 7}, {2, 8}, {9, 8}, {2, 9}, {3, 10}, {10, 5},
                                      {3, 11}, {11, 5}};
#define WRAITH_NV 12
#define WRAITH_NE 22
// faces for hidden-line removal: 8 closed body faces, then the blades and fins (two-sided)
static const uint8_t WRAITH_T[][3] = {{0, 1, 3}, {0, 3, 2}, {0, 2, 4}, {0, 4, 1}, {5, 3, 1}, {5, 2, 3}, {5, 4, 2}, {5, 1, 4},
                                      {1, 6, 7}, {2, 8, 9}, {3, 10, 5}, {3, 11, 5}};
#define WRAITH_NT 12
#define WRAITH_BODY 8
// icosahedron (built at startup; unused by the Citadel, kept for reference shapes)
static float ICO_V[12][3];
static uint8_t ICO_E[30][2];

static void buildIco() {
  const float p = 1.618034f, k = 1.0f / sqrtf(1 + p * p);
  int n = 0;
  for (int i = 0; i < 4; i++) {
    const float a = (i & 1) ? -1 : 1, b = (i & 2) ? -p : p;
    const float v[3][3] = {{0, a, b}, {a, b, 0}, {b, 0, a}};
    for (auto &q : v) { ICO_V[n][0] = q[0] * k; ICO_V[n][1] = q[1] * k; ICO_V[n][2] = q[2] * k; n++; }
  }
  int m = 0;
  for (int i = 0; i < 12; i++)
    for (int j = i + 1; j < 12; j++) {
      const float dx = ICO_V[i][0] - ICO_V[j][0], dy = ICO_V[i][1] - ICO_V[j][1], dz = ICO_V[i][2] - ICO_V[j][2];
      if (fabsf(dx * dx + dy * dy + dz * dz - 4 * k * k) < 0.05f && m < 30) { ICO_E[m][0] = i; ICO_E[m][1] = j; m++; }
    }
}

static void xformModel(const float (*v)[3], int nv, V3 pos, const M3 &R, float s, V3 *out) {
  for (int i = 0; i < nv; i++) { const V3 r = mv(R, v[i][0] * s, v[i][1] * s, v[i][2] * s); out[i] = {pos.x + r.x, pos.y + r.y, pos.z + r.z}; }
}
static void drawModel(const float (*v)[3], int nv, const uint8_t (*e)[2], int ne, V3 pos, const M3 &R, float s, Col c, float in, bool glow = false) {
  V3 t[16]; xformModel(v, nv, pos, R, s, t);
  for (int i = 0; i < ne; i++) line3(t[e[i][0]], t[e[i][1]], c, in, glow);
}
// the Citadel: a wire globe (latitude rings + meridians) inside three tilted orbital rings
#define NGLOBE 160
static float GLOBE[NGLOBE][2][3];
static int nGlobe = 0;
static void globeSeg(float x0, float y0, float z0, float x1, float y1, float z1) {
  if (nGlobe >= NGLOBE) return;
  float *a = GLOBE[nGlobe][0], *b = GLOBE[nGlobe][1];
  a[0] = x0; a[1] = y0; a[2] = z0; b[0] = x1; b[1] = y1; b[2] = z1; nGlobe++;
}
static void buildGlobe() {
  const int SEG = 16;
  for (int la = -2; la <= 2; la++) {                     // latitude rings
    const float phi = la * 0.52f, y = sinf(phi), r = cosf(phi);
    for (int i = 0; i < SEG; i++) {
      const float a0 = i * 6.2832f / SEG, a1 = (i + 1) * 6.2832f / SEG;
      globeSeg(cosf(a0) * r, y, sinf(a0) * r, cosf(a1) * r, y, sinf(a1) * r);
    }
  }
  for (int m = 0; m < 8; m++) {                          // meridians
    const float th = m * 3.1416f / 4;
    for (int i = 0; i < 8; i++) {
      const float p0 = -1.5708f + i * 3.1416f / 8, p1 = p0 + 3.1416f / 8;
      globeSeg(cosf(p0) * cosf(th), sinf(p0), cosf(p0) * sinf(th), cosf(p1) * cosf(th), sinf(p1), cosf(p1) * sinf(th));
    }
  }
}
static void drawBastion(V3 pos, float r, const M3 &R, Col c, float in) {
  for (int i = 0; i < nGlobe; i++) {
    const V3 a = mv(R, GLOBE[i][0][0] * r, GLOBE[i][0][1] * r, GLOBE[i][0][2] * r);
    const V3 b = mv(R, GLOBE[i][1][0] * r, GLOBE[i][1][1] * r, GLOBE[i][1][2] * r);
    line3({pos.x + a.x, pos.y + a.y, pos.z + a.z}, {pos.x + b.x, pos.y + b.y, pos.z + b.z}, c, in);
  }
  for (int k = 0; k < 3; k++) {                          // orbital rings
    const M3 T = mmul(R, mmul(rotZ(0.5f + k * 1.05f), rotX(0.25f * k)));
    V3 prev = {0, 0, 0};
    for (int i = 0; i <= 28; i++) {
      const float a = i * 6.2832f / 28;
      const V3 q = mv(T, cosf(a) * r * 1.5f, 0, sinf(a) * r * 1.5f), w = {pos.x + q.x, pos.y + q.y, pos.z + q.z};
      if (i) line3(prev, w, k == 1 ? CYAN : c, in * 0.7f);
      prev = w;
    }
  }
}

// ---------------- Effects: line debris and sparks ----------------
struct Deb { V3 p, h, v, w; float len; Col c; int16_t life, life0; };
#define MAXDEB 120
static Deb deb[MAXDEB];
static int debNext = 0;
struct Spark { V3 p, v; Col c; uint8_t life; };
#define MAXSPK 180
static Spark spk[MAXSPK];
static int spkNext = 0;
static uint32_t gameT = 0;     // steps since boot (animations)
static float worldSpeed = 0;   // how fast the world streams towards the camera (units/step)

static void addDeb(V3 a, V3 b, V3 ctr, float spd, Col c) {
  Deb &d = deb[debNext]; debNext = (debNext + 1) % MAXDEB;
  d.p = {(a.x + b.x) / 2, (a.y + b.y) / 2, (a.z + b.z) / 2};
  d.h = {(b.x - a.x) / 2, (b.y - a.y) / 2, (b.z - a.z) / 2};
  d.len = sqrtf(d.h.x * d.h.x + d.h.y * d.h.y + d.h.z * d.h.z) + 1e-3f;
  V3 o = {d.p.x - ctr.x, d.p.y - ctr.y, d.p.z - ctr.z};
  const float ol = sqrtf(o.x * o.x + o.y * o.y + o.z * o.z) + 0.5f;
  const float k = spd * (0.5f + frand()) / ol;
  d.v = {o.x * k + srand1() * spd * 0.5f, o.y * k + srand1() * spd * 0.5f, o.z * k + srand1() * spd * 0.5f};
  d.w = {srand1() * 0.15f, srand1() * 0.15f, srand1() * 0.15f};
  d.c = c; d.life = d.life0 = 70 + (xr() % 40);
}
static void sparks(V3 c, Col col, int n, float spd) {
  for (int i = 0; i < n; i++) {
    Spark &s = spk[spkNext]; spkNext = (spkNext + 1) % MAXSPK;
    V3 d = {srand1(), srand1(), srand1()};
    const float l = sqrtf(d.x * d.x + d.y * d.y + d.z * d.z) + 1e-3f, v = spd * (0.3f + frand()) / l;
    s.p = c; s.v = {d.x * v, d.y * v, d.z * v}; s.c = col; s.life = 30 + (xr() & 31);
  }
}
static void explodeModel(const float (*v)[3], int nv, const uint8_t (*e)[2], int ne, V3 pos, const M3 &R, float s, Col c) {
  V3 t[16]; xformModel(v, nv, pos, R, s, t);
  for (int i = 0; i < ne; i++) addDeb(t[e[i][0]], t[e[i][1]], pos, 0.45f, c);
}
static void explodeBox(float x0, float y0, float z0, float x1, float y1, float z1, Col c) {
  static const uint8_t E[12][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3}, {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
  V3 p[8];
  for (int i = 0; i < 8; i++) p[i] = {(i & 1) ? x1 : x0, (i & 2) ? y1 : y0, (i & 4) ? z1 : z0};
  const V3 ctr = {(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2};
  for (auto &e : E) addDeb(p[e[0]], p[e[1]], ctr, 0.4f, c);
}
static void stepEffects() {
  for (auto &d : deb) if (d.life > 0) {
    d.life--;
    d.p.x += d.v.x; d.p.y += d.v.y; d.p.z += d.v.z - worldSpeed;
    d.v.x *= 0.985f; d.v.y *= 0.985f; d.v.z *= 0.985f;
    const V3 h = d.h, w = d.w;   // spin: h += w x h, then restore the length
    d.h = {h.x + w.y * h.z - w.z * h.y, h.y + w.z * h.x - w.x * h.z, h.z + w.x * h.y - w.y * h.x};
    const float l = sqrtf(d.h.x * d.h.x + d.h.y * d.h.y + d.h.z * d.h.z) + 1e-4f, k = d.len / l;
    d.h.x *= k; d.h.y *= k; d.h.z *= k;
  }
  for (auto &s : spk) if (s.life) { s.life--; s.p.x += s.v.x; s.p.y += s.v.y; s.p.z += s.v.z - worldSpeed; s.v.y -= 0.004f; }
}
static void drawEffects() {
  for (auto &d : deb) if (d.life > 0)
    line3({d.p.x - d.h.x, d.p.y - d.h.y, d.p.z - d.h.z}, {d.p.x + d.h.x, d.p.y + d.h.y, d.p.z + d.h.z}, d.c, 1.3f * d.life / d.life0);
  for (auto &s : spk) if (s.life && s.p.z > ZNEAR && s.p.z < zFar) {
    float sx, sy; project(s.p.x, s.p.y, s.p.z, sx, sy);
    const float k = s.life / 40.0f;
    const int r = s.c.r * k + 60 * k, g = s.c.g * k + 60 * k, b = s.c.b * k + 40 * k, x = (int)sx, y = (int)sy;
    addPix(x, y, r, g, b);
    if (s.p.z < 40) { addPix(x + 1, y, r, g, b); addPix(x, y + 1, r, g, b); addPix(x + 1, y + 1, r, g, b); }
  }
}

// ---------------- Stars ----------------
#define NSTARS 64
#define NSKY 40
struct Star { float x, y, z; };
static Star stars[NSTARS];
static float skyX[NSKY], skyY[NSKY], starSpeed = 1.2f;

static void initStars() {
  for (auto &s : stars) { s.x = srand1() * 150; s.y = srand1() * 90; s.z = 2 + frand() * 418; }
  for (int i = 0; i < NSKY; i++) { skyX[i] = srand1() * 170; skyY[i] = -4 - frand() * frand() * 80; }
}
static void stepStars() {
  for (auto &s : stars) {
    s.z -= starSpeed;
    if (s.z < 2) { s.z += 418; s.x = srand1() * 150; s.y = srand1() * 90; }
  }
}
static void drawStars3D() {   // stars streaming past (space)
  for (auto &s : stars) {
    const float br = 1.05f - s.z / 440;
    float x0, y0, x1, y1;
    project(s.x, s.y, s.z, x0, y0); project(s.x, s.y, s.z + starSpeed * 5 + 0.5f, x1, y1);
    if (fabsf(x1 - x0) + fabsf(y1 - y0) < 1.2f) addPix((int)x0, (int)y0, 210 * br, 215 * br, 255 * br);
    else line2(x0, y0, x1, y1, STARC, br);
  }
}
static void drawSky(Col horizon) {        // fixed stars above the horizon + the horizon line
  for (int i = 0; i < NSKY; i++) {
    const float px = skyX[i], py = skyY[i];
    const int b = ((i * 37 + (int)(gameT / 6)) % 23) == 0 ? 220 : 110;
    addPix((int)(CX0 + px * bankC - py * bankS + shakeX), (int)(CY0 + px * bankS + py * bankC + shakeY), b, b, b + 30);
  }
  line2(CX0 - 220 * bankC + shakeX, CY0 - 220 * bankS + shakeY, CX0 + 220 * bankC + shakeX, CY0 + 220 * bankS + shakeY, horizon, 0.7f);
}

// ---------------- Game data ----------------
struct Enemy { bool on, chan; int delay, fireCool, life; float t, ax, ay, wx, wy, wz, phx, phy, leave, enter; V3 p, prev; };
#define MAXEN 5
static Enemy en[MAXEN];
struct Bolt { bool on; V3 p, v; float spin; };
#define MAXBOLT 8
static Bolt bolts[MAXBOLT];
// towers on the surface (body + optional turret) and turrets on the rift's rim (no body)
struct Tower { bool on, body, turret, checked; int fireCool; float x, z, hw, h; };
#define MAXTOW 14
static Tower tow[MAXTOW];
enum { O_BEAM, O_PYLON, O_GATE, O_HALF };
struct Obst { bool on, checked; uint8_t type; float z, a, b, sx, sy; };   // sx/sy: safe spot (autoplay)
#define MAXOBS 8
static Obst obs[MAXOBS];

enum { S_TITLE, S_SPACE, S_SURFACE, S_CANYON, S_MISS, S_BOOM, S_DEAD };
static int state = S_TITLE, scene = S_SPACE, stateT = 0;
static int score = 0, hiScore = 0, wave = 1, shields = START_SHIELDS, kills = 0, need = 8, bonus = 0, spaceEndT = -1;
static float dist = 0, phaseLen = 0, nextSpawn = 0, diff = 1, coreX = 0, coreY = 0;
static int chanSpawnT = 0;
static float mapRX = 40, mapBY = 0, mapRY = 25;   // tilt -> ship position for the current phase
static float kx = 0, ky = 0;                       // control deflection, -1..1
static int fireCool = 0, laserT = 0, hitT = 0, invulT = 0, whiteT = 0, bannerT = 0;
static float laserX = CX0, laserY = CY0;
static char banner1[28], banner2[28];
static bool autoplay = false, fireEvt = false, fireHeld = false, autoFire = false;
static float ledR = 0, ledG = 0, ledB = 0;

// tilt (written by the IMU task)
static volatile float rollDeg = 0, pitchDeg = 0, rollRawDeg = 0, pitchRawDeg = 0;
static float rollZero = 0, pitchZero = 30; static bool invX = false, invY = false;
static float rax = 0, ray = 0, raz = 0;
static Preferences prefs;

static void flashLed(Col c, float k) { ledR = c.r * k; ledG = c.g * k; ledB = c.b * k; }
static void setBanner(const char *a, const char *b, int t) {
  snprintf(banner1, sizeof banner1, "%s", a); snprintf(banner2, sizeof banner2, "%s", b); bannerT = t;
}
// ---------------- Levels ----------------
// `wave` is the level number. Everything that gets harder from level to level is set here.
static float waveSpeed() { return fminf(0.8f + 0.1f * (wave - 1), 1.6f); }        // enemy bolt speed factor
static float levelSpeed() { return fminf(0.7f + 0.15f * (wave - 1), 2.2f); }      // flying speed in the channel
static float levelLen() { return fminf(3200.0f + 500.0f * (wave - 1), 7200.0f); } // channel length (~35-40 s a level)
static float levelGap() { return fmaxf(70.0f, 190.0f - 15.0f * (wave - 1)); }     // spacing between obstacles
static float levelDiff() { return fminf(0.7f + 0.15f * (wave - 1), 2.0f); }       // enemy fire rate factor
static float levelTurrets() { return wave < 2 ? 0.0f : fminf(0.05f * wave, 0.35f); }   // rim turret chance
static int levelHornets() { return wave < 2 ? 1 : min(3, 1 + wave / 2); }          // Hornets in the air at once
static void clearEntities() {
  memset(en, 0, sizeof en); memset(bolts, 0, sizeof bolts); memset(tow, 0, sizeof tow); memset(obs, 0, sizeof obs);
}

// ---------------- Phases ----------------
static void startSpace() {
  state = scene = S_SPACE; stateT = 0; clearEntities();
  kills = 0; need = min(16, 6 + 2 * wave); worldSpeed = 0; spaceEndT = -1; starSpeed = 1.2f;
  mapRX = 40; mapBY = 0; mapRY = 25;
  for (int i = 0; i < MAXEN; i++) en[i].delay = 90 + i * 100;
  char a[28], b[28];
  snprintf(a, sizeof a, "WAVE %d", wave); snprintf(b, sizeof b, "DESTROY %d FIGHTERS", need);
  setBanner(a, b, 200);
}
static void startSurface() {
  state = scene = S_SURFACE; stateT = 0; clearEntities();
  dist = 0; phaseLen = fminf(2600 + 300 * wave, 4200); nextSpawn = 40; worldSpeed = 1.5f * waveSpeed();
  mapRX = 60; mapBY = 20; mapRY = 14;
  setBanner("SURFACE RUN", "DODGE THE TOWERS", 200);
}
static void startCanyon(bool retry) {
  state = scene = S_CANYON; stateT = 0; clearEntities();
  dist = 0; phaseLen = levelLen(); nextSpawn = 250; worldSpeed = levelSpeed(); diff = levelDiff();
  mapRX = CAN_W - 5; mapBY = CAN_H / 2; mapRY = CAN_H / 2 - 5;
  coreX = srand1() * (CAN_W - 9); coreY = 0; chanSpawnT = STEP_HZ * 4;
  char a[28]; snprintf(a, sizeof a, "LEVEL %d", wave);
  if (retry) setBanner("SECOND RUN", "HIT THE VENT", 200); else setBanner(a, "SHOOT THE VENT AT THE END", 220);
}
// level-complete fireworks: each rocket climbs from the bottom of the screen, then bursts into streaks
struct Firework { bool on; float x0, x, y; int t; Col c, c2; float r, spin; };
static Firework fw[8];
static bool shieldGained = false;
#define FW_RISE 28            // steps a rocket climbs before it bursts
#define FW_LIFE 110           // steps a burst lasts after that
#define BOOM_LEN 780          // level-complete sequence length in steps (6.5 s)
#define BOOM_NEXT 480         // when "GET READY / LEVEL n" replaces the score lines
static void launchFirework() {
  static const Col pal[] = {YELLOW, CYAN, MAGENTA, GREEN, ORANGE, WHITE, PURPLE, RED};
  for (auto &f : fw) if (!f.on) {
    f.on = true; f.t = 0; f.x = 30 + frand() * (SW - 60); f.x0 = f.x + srand1() * 25; f.y = 22 + frand() * 50;
    f.c = pal[xr() % 8]; f.c2 = pal[xr() % 8]; f.r = 18 + frand() * 16; f.spin = frand() * 6.2832f;
    return;
  }
}
static void stepFireworks() {
  for (auto &f : fw) if (f.on) {
    if (++f.t == FW_RISE) flashLed(f.c, 0.7f);   // the status LED pops with each burst
    if (f.t > FW_RISE + FW_LIFE) f.on = false;
  }
}
static void drawFireworks() {
  for (auto &f : fw) if (f.on) {
    if (f.t < FW_RISE) {   // rocket: a short bright trail climbing towards the burst point
      const float u = (float)f.t / FW_RISE, e = 1 - (1 - u) * (1 - u);
      const float x = f.x0 + (f.x - f.x0) * e, y = SH + 4 + (f.y - SH - 4) * e;
      line2(x, y, x - (f.x - f.x0) * 0.08f, y + 7, f.c, 0.9f, true);
      continue;
    }
    const float t = f.t - FW_RISE, k = 1 - t / FW_LIFE;            // k: 1 at the burst, 0 when gone
    const float rad = f.r * (1 - expf(-t / 14.0f)), drop = 0.0018f * t * t;
    for (int i = 0; i < 20; i++) {
      const float a = f.spin + i * (6.2832f / 20), ca = cosf(a), sa = sinf(a);
      const float r1 = rad * (i & 1 ? 0.8f : 1.0f), r0 = r1 * 0.72f;
      line2(f.x + ca * r0, f.y + sa * r0 + drop * 0.7f, f.x + ca * r1, f.y + sa * r1 + drop, (i & 1) ? f.c2 : f.c, 1.2f * k, t < 20);
    }
  }
}
static void startBoom() {
  state = scene = S_BOOM; stateT = 0; clearEntities();
  bonus = 5000 * wave + 1000 * shields; score += bonus;
  shieldGained = shields < MAX_SHIELDS;
  shields = min(MAX_SHIELDS, shields + 1);
  memset(fw, 0, sizeof fw);
  worldSpeed = 0; starSpeed = 0.5f; camX = camY = 0; whiteT = 40;
  sparks({0, 0, 240}, ORANGE, 90, 3.0f); sparks({0, 0, 240}, YELLOW, 60, 2.0f);
  flashLed(WHITE, 0.9f);
}
static void toTitle() {
  if (score > hiScore) { hiScore = score; prefs.putInt("hi", hiScore); }
  state = S_TITLE; stateT = 0; clearEntities(); camX = camY = 0; worldSpeed = 0; starSpeed = 1.0f; bannerT = 0;
}
static void newGame() {
  rollZero = rollDeg; pitchZero = pitchDeg;          // the current grip becomes the centre
  prefs.putFloat("zr", rollZero); prefs.putFloat("zp", pitchZero);
  score = 0; wave = 1; shields = START_SHIELDS; diff = levelDiff();
  memset(deb, 0, sizeof deb); memset(spk, 0, sizeof spk);
  startCanyon(false);   // the whole game is the channel run (space/surface phases are unused)
}

static void hitPlayer() {
  if (invulT > 0 || state == S_DEAD) return;
  shields--; invulT = 50; hitT = 36;
  flashLed(RED, 0.8f);
  sparks({camX, camY, 5}, RED, 25, 0.5f);
  if (shields <= 0) {
    state = S_DEAD; stateT = 0; worldSpeed = 0; hitT = 90;
    sparks({camX, camY, 8}, ORANGE, 80, 1.2f); sparks({camX, camY, 8}, RED, 60, 0.8f);
  }
}

// ---------------- Entities ----------------
static void fireBolt(V3 from, float closing) {
  for (auto &b : bolts) if (!b.on) {
    const float tx = camX + srand1() * 1.5f, ty = camY + srand1() * 1.5f, T = from.z / closing;
    b.on = true; b.p = from; b.v = {(tx - from.x) / T, (ty - from.y) / T, -closing}; b.spin = frand() * 6;
    return;
  }
}
static void enemyPos(Enemy &e) {
  if (e.chan) {   // channel Hornets fly with you, weaving ahead; they drop in from above and climb out
    e.p.x = e.ax * sinf(e.wx * e.t + e.phx);
    e.p.y = CAN_H * 0.62f + e.ay * sinf(e.wy * e.t + e.phy);
    e.p.z = 115 + 45 * sinf(e.wz * e.t) + e.enter + e.leave;
    return;
  }
  e.p.x = e.ax * sinf(e.wx * e.t + e.phx);
  e.p.y = e.ay * sinf(e.wy * e.t + e.phy);
  e.p.z = 225 + 175 * cosf(e.wz * e.t) + e.leave;
}
static void spawnChanEnemy(Enemy &e) {
  e = {};
  e.on = e.chan = true; e.enter = 300; e.life = STEP_HZ * 7;
  e.ax = CAN_W - 8; e.ay = 6; e.wx = 0.012f + frand() * 0.01f; e.wy = 0.015f + frand() * 0.01f; e.wz = 0.01f + frand() * 0.008f;
  e.phx = frand() * 6.28f; e.phy = frand() * 6.28f;
  enemyPos(e); e.prev = e.p;
  e.fireCool = 150 + xr() % 120;
}
static void spawnEnemy(Enemy &e) {
  e.chan = false; e.enter = 0;
  e.on = true; e.t = 0; e.leave = 0;
  e.ax = 35 + frand() * 45; e.ay = 12 + frand() * 28;
  e.wx = 0.005f + frand() * 0.007f; e.wy = 0.006f + frand() * 0.008f; e.wz = (0.0075f + frand() * 0.004f) * (0.9f + 0.1f * diff);
  e.phx = frand() * 6.28f; e.phy = frand() * 6.28f;
  enemyPos(e); e.prev = e.p; e.prev.z += 1;
  e.fireCool = 120 + xr() % 200;
}
static M3 enemyRot(const Enemy &e) {
  if (e.chan) return mmul(rotZ(clampf((e.p.x - e.prev.x) * -0.8f, -0.7f, 0.7f)), rotX(clampf((e.p.y - e.prev.y) * -0.5f, -0.5f, 0.5f)));
  const float vx = e.p.x - e.prev.x, vy = e.p.y - e.prev.y, vz = e.p.z - e.prev.z;
  const float yaw = atan2f(vx, vz), pitch = -atan2f(vy, sqrtf(vx * vx + vz * vz) + 1e-4f);
  return mmul(mmul(rotY(yaw), rotX(pitch)), rotZ(sinf(e.t * 0.03f) * 0.6f));
}
static void spawnTower() {
  for (auto &t : tow) if (!t.on) {
    t = {};
    t.on = t.body = true; t.z = zFar - 10;
    t.x = (frand() < 0.4f) ? camX + srand1() * 8 : srand1() * 80;
    t.x = clampf(t.x, -85, 85);
    t.hw = 3.5f + frand() * 3; t.h = 8 + frand() * 30;
    t.turret = frand() < 0.45f; t.fireCool = 60 + xr() % 200;
    return;
  }
}
static void spawnRimTurret(float z) {
  for (auto &t : tow) if (!t.on) {
    t = {};
    t.on = t.turret = true; t.body = false; t.z = z;
    t.x = (xr() & 1) ? CAN_W + 4 : -CAN_W - 4; t.hw = 2.5f; t.h = CAN_H; t.fireCool = 40 + xr() % 120;
    return;
  }
}
static void spawnObstacle(float z) {
  Obst *o = nullptr;
  for (auto &q : obs) if (!q.on) { o = &q; break; }
  if (!o) return;
  const float xMin = -mapRX, xMax = mapRX, yMin = mapBY - mapRY, yMax = mapBY + mapRY;
  const uint32_t roll = xr() % 10;
  // the mix gets harder by level: no gates on level 1, a few from level 2, more from level 4
  o->on = true; o->checked = false; o->z = z;
  if (wave <= 1)      o->type = roll < 4 ? O_BEAM : roll < 7 ? O_PYLON : O_HALF;
  else if (wave <= 3) o->type = roll < 5 ? O_BEAM : roll < 7 ? O_PYLON : roll < 8 ? O_GATE : O_HALF;
  else                o->type = roll < 4 ? O_BEAM : roll < 6 ? O_PYLON : roll < 8 ? O_GATE : O_HALF;
  o->sx = o->sy = 999;
  switch (o->type) {
    case O_BEAM: {   // bridge across the channel: duck under it or hop over it
      o->a = (xr() & 1) ? 7 + frand() * 8 : 24 + frand() * 8;
      const float below = o->a - SHIP_R - yMin, above = yMax - (o->a + 5 + SHIP_R);
      o->sy = below > above ? (yMin + o->a - SHIP_R) / 2 : (o->a + 5 + SHIP_R + yMax) / 2;
      break;
    }
    case O_PYLON: {  // vertical column: go around
      o->a = srand1() * 12;
      const float left = (o->a - 3.5f - SHIP_R) - xMin, right = xMax - (o->a + 3.5f + SHIP_R);
      o->sx = left > right ? (xMin + o->a - 3.5f - SHIP_R) / 2 : (o->a + 3.5f + SHIP_R + xMax) / 2;
      break;
    }
    case O_GATE:     // wall with a window: fly through it
      o->a = srand1() * (xMax - GATE_X); o->b = yMin + GATE_Y + frand() * (yMax - yMin - 2 * GATE_Y);
      o->sx = o->a; o->sy = o->b;
      break;
    default:         // half wall from one side
      o->a = (xr() & 1) ? 1 : -1;
      o->sx = o->a < 0 ? (1 + SHIP_R + xMax) / 2 : (xMin - 1 - SHIP_R) / 2;
      break;
  }
}
static bool obstHits(const Obst &o) {
  switch (o.type) {
    case O_BEAM:  return camY + SHIP_R > o.a && camY - SHIP_R < o.a + 5;
    case O_PYLON: return fabsf(camX - o.a) < 3.5f + SHIP_R;
    case O_GATE:  return fabsf(camX - o.a) > GATE_X - SHIP_R || fabsf(camY - o.b) > GATE_Y - SHIP_R;
    default:      return o.a < 0 ? camX < 1 + SHIP_R : camX > -1 - SHIP_R;
  }
}

// ---------------- Targeting / shooting ----------------
enum { T_NONE, T_ENEMY, T_BOLT, T_TURRET, T_CORE };
static float coreZ() { return phaseLen - dist; }
static int findTarget(float cx, float cy, int &idx) {
  int kind = T_NONE; float bestZ = 1e9f; idx = -1;
  auto test = [&](float x, float y, float z, float size, int k, int i) {
    if (z < 4 || z > zFar) return;
    float sx, sy; project(x, y, z, sx, sy);
    float r = FOC * size / z; if (r < 3) r = 3; r += 2;
    const float dx = sx - cx, dy = sy - cy;
    if (dx * dx + dy * dy < r * r && z < bestZ) { bestZ = z; kind = k; idx = i; }
  };
  for (int i = 0; i < MAXEN; i++) if (en[i].on) test(en[i].p.x, en[i].p.y, en[i].p.z, 6, T_ENEMY, i);
  for (int i = 0; i < MAXBOLT; i++) if (bolts[i].on) test(bolts[i].p.x, bolts[i].p.y, bolts[i].p.z, 2.5f, T_BOLT, i);
  for (int i = 0; i < MAXTOW; i++) if (tow[i].on && tow[i].turret) test(tow[i].x, tow[i].h + 1.5f, tow[i].z + tow[i].hw, 3, T_TURRET, i);
  if (state == S_CANYON && coreZ() < 300) test(coreX, 0.5f, coreZ(), CORE_R + 1.5f, T_CORE, 0);
  return kind;
}
static void shoot() {
  fireCool = FIRE_COOL; laserT = 10;
  laserX = CX0 + kx * CRX; laserY = CY0 - ky * CRY;
  int i; const int k = findTarget(laserX, laserY, i);
  if (k == T_ENEMY) {
    Enemy &e = en[i];
    explodeModel(WRAITH_V, WRAITH_NV, WRAITH_E, WRAITH_NE, e.p, enemyRot(e), 1, GREEN);
    sparks(e.p, YELLOW, 30, 0.8f);
    e.on = false; e.delay = 90 + xr() % 120; kills++; score += 1000;
    flashLed(GREEN, 0.5f);
  } else if (k == T_BOLT) {
    sparks(bolts[i].p, ORANGE, 16, 0.5f); bolts[i].on = false; score += 50;
    flashLed(ORANGE, 0.25f);
  } else if (k == T_TURRET) {
    Tower &t = tow[i];
    explodeBox(t.x - t.hw * 0.5f, t.h, t.z + t.hw * 0.5f, t.x + t.hw * 0.5f, t.h + 3, t.z + t.hw * 1.5f, YELLOW);
    sparks({t.x, t.h + 1.5f, t.z + t.hw}, YELLOW, 20, 0.6f);
    t.turret = false; if (!t.body) t.on = false; score += 250;
    flashLed(YELLOW, 0.4f);
  } else if (k == T_CORE) {
    score += 2000;
    startBoom();
  }
}

// ---------------- Autopilot (serial 'a', for demos and testing) ----------------
static void autoPilot() {
  float tx = kx, ty = ky; bool dodge = false;
  if (state == S_CANYON) {
    const Obst *best = nullptr;
    for (auto &o : obs) if (o.on && !o.checked && o.z > -1 && o.z < 170 && (!best || o.z < best->z)) best = &o;
    if (best) {
      if (best->sx < 900) tx = best->sx / mapRX;
      if (best->sy < 900) ty = (best->sy - mapBY) / mapRY;
      dodge = true;
    }
  } else if (state == S_SURFACE) {
    const Tower *best = nullptr;
    for (auto &t : tow) if (t.on && t.body && !t.checked && t.z > -2 && t.z < 150 &&
                            fabsf(camX - t.x) < t.hw + 7 && camY < t.h + 5 && (!best || t.z < best->z)) best = &t;
    if (best) {
      float s = camX >= best->x ? 1 : -1;
      if (fabsf(best->x + s * (best->hw + 9)) > mapRX) s = -s;
      tx = (best->x + s * (best->hw + 9)) / mapRX; ty = -0.3f; dodge = true;
    }
  }
  if (!dodge) {   // aim: the core, else the nearest bolt, else the nearest fighter / turret
    V3 p = {0, 0, -1};
    float bz = 1e9f;
    if (state == S_CANYON && coreZ() < 330) p = {coreX, 0.5f, coreZ()};
    else {
      for (auto &b : bolts) if (b.on && b.p.z > 20 && b.p.z < 200 && b.p.z < bz) { bz = b.p.z; p = b.p; }
      if (p.z < 0) {
        for (auto &e : en) if (e.on && e.p.z < 320 && e.p.z < bz) { bz = e.p.z; p = e.p; }
        for (auto &t : tow) if (t.on && t.turret && t.z > 30 && t.z < 260 && t.z < bz) { bz = t.z; p = {t.x, t.h + 1.5f, t.z + t.hw}; }
      }
    }
    if (p.z > 0) {
      tx = FOC * p.x / (p.z * CRX + FOC * mapRX);
      ty = FOC * (p.y - mapBY) / (p.z * CRY + FOC * mapRY);
    } else { tx = 0.3f * sinf(gameT * 0.01f); ty = 0; }
  }
  kx += clampf(clampf(tx, -1, 1) - kx, -0.03f, 0.03f);
  ky += clampf(clampf(ty, -1, 1) - ky, -0.03f, 0.03f);
  int i; autoFire = findTarget(CX0 + kx * CRX, CY0 - ky * CRY, i) != T_NONE;
}

// ---------------- Game step ----------------
static void gameStep() {
  gameT++; stateT++;
  const bool playing = state == S_SPACE || state == S_SURFACE || state == S_CANYON;

  // control: tilt (or autopilot) -> deflection -> ship position, with a little banking
  if (autoplay && playing) autoPilot();
  else {
    autoFire = false;
    kx = clampf((rollDeg - rollZero) * (invX ? -1 : 1) / TILT_FULL, -1, 1);
    ky = clampf((pitchDeg - pitchZero) * (invY ? -1 : 1) / TILT_FULL, -1, 1);
  }
  float vx = 0;
  if (playing) { const float nx = kx * mapRX; vx = nx - camX; camX = nx; camY = mapBY + ky * mapRY; }
  bankA += (clampf(-vx * 0.2f, -0.25f, 0.25f) - bankA) * 0.08f;
  bankC = cosf(bankA); bankS = sinf(bankA);
  shakeX = hitT > 0 ? srand1() * hitT * 0.12f : 0; shakeY = hitT > 0 ? srand1() * hitT * 0.12f : 0;

  if (fireCool) fireCool--;
  if (laserT) laserT--;
  if (hitT) hitT--;
  if (invulT) invulT--;
  if (whiteT) whiteT--;
  if (bannerT) bannerT--;
  stepStars();
  stepEffects();

  if (playing && fireCool == 0 && (fireEvt || fireHeld || autoFire)) shoot();
  const bool fe = fireEvt; fireEvt = false;

  for (auto &b : bolts) if (b.on && playing) {
    b.p.x += b.v.x; b.p.y += b.v.y; b.p.z += b.v.z; b.spin += 0.15f;
    if (b.p.z <= 0.5f) {
      b.on = false;
      if (fabsf(b.p.x - camX) < 5 && fabsf(b.p.y - camY) < 5) { if (invulT == 0) Serial.println("hit: bolt"); hitPlayer(); }
    }
  }

  switch (state) {
    case S_TITLE:
      if (fe) newGame();
      break;

    case S_SPACE: {
      const int maxOn = min(MAXEN, 2 + (wave + 1) / 2);
      int onCount = 0; for (auto &e : en) onCount += e.on;
      for (int i = 0; i < maxOn; i++) {
        Enemy &e = en[i];
        if (!e.on) {
          if (spaceEndT < 0 && --e.delay <= 0 && kills + onCount < need) { spawnEnemy(e); onCount++; }
          continue;
        }
        e.prev = e.p; e.t += 1;
        if (spaceEndT >= 0) e.leave += 3;
        enemyPos(e);
        if (e.p.z > zFar + 50) { e.on = false; continue; }
        if (spaceEndT < 0 && --e.fireCool <= 0) {
          if (e.p.z > 90 && e.p.z < 300 && e.p.z < e.prev.z) {
            fireBolt(e.p, 1.3f * waveSpeed());
            e.fireCool = (int)((170 + xr() % 220) / diff);
          } else e.fireCool = 20;
        }
      }
      if (kills >= need && spaceEndT < 0) { spaceEndT = stateT; setBanner("FIGHTERS CLEARED", "APPROACHING THE CITADEL", 260); }
      if (spaceEndT >= 0) {
        starSpeed = fminf(starSpeed + 0.04f, 7.0f);
        if (stateT - spaceEndT > STEP_HZ * 5 / 2) { whiteT = 16; startSurface(); }
      }
      break;
    }

    case S_SURFACE:
      dist += worldSpeed;
      if (dist < phaseLen && dist >= nextSpawn) { spawnTower(); nextSpawn = dist + (26 + frand() * 40) / fminf(1.6f, 0.85f + 0.15f * wave); }
      for (auto &t : tow) if (t.on) {
        t.z -= worldSpeed;
        if (t.z + 2 * t.hw < -3) { t.on = false; continue; }
        if (!t.checked && t.z < 0.5f) {
          t.checked = true;
          if (fabsf(camX - t.x) < t.hw + SHIP_R && camY < t.h + SHIP_R) {
            hitPlayer(); explodeBox(t.x - t.hw, 0, t.z, t.x + t.hw, t.h, t.z + 2 * t.hw, CYAN); t.on = false; continue;
          }
        }
        if (t.turret && t.z > 70 && t.z < 300 && --t.fireCool <= 0) {
          fireBolt({t.x, t.h + 2, t.z + t.hw}, worldSpeed + 0.7f);
          t.fireCool = (int)((240 + xr() % 300) / diff);
        }
      }
      if (dist >= phaseLen) {
        bool any = false; for (auto &t : tow) any |= t.on;
        if (!any) { whiteT = 16; startCanyon(false); }
      }
      break;

    case S_CANYON: {
      dist += worldSpeed;
      while (nextSpawn < phaseLen - 380 && nextSpawn - dist < zFar - 5) {
        spawnObstacle(nextSpawn - dist);
        if (frand() < levelTurrets()) spawnRimTurret(nextSpawn - dist + 40);
        nextSpawn += levelGap() + frand() * 50;
      }
      for (auto &o : obs) if (o.on) {
        o.z -= worldSpeed;
        if (!o.checked && o.z < 0.5f) {
          o.checked = true;
          if (obstHits(o)) { if (invulT == 0) Serial.printf("hit: obstacle type %d (ship %.1f, %.1f)\n", o.type, camX, camY); hitPlayer(); sparks({camX, camY, 4}, ORANGE, 30, 0.6f); }
        }
        if (o.z < -8) o.on = false;
      }
      for (auto &t : tow) if (t.on) {
        t.z -= worldSpeed;
        if (t.z < -8) { t.on = false; continue; }
        if (t.turret && t.z > 70 && t.z < 300 && --t.fireCool <= 0) {
          fireBolt({t.x, t.h + 2, t.z + t.hw}, worldSpeed + 0.6f);
          t.fireCool = (int)((200 + xr() % 260) / diff);
        }
      }
      // Hornets drop into the channel ahead of you
      if (coreZ() > 700 && --chanSpawnT <= 0) {
        chanSpawnT = (int)((STEP_HZ * 4 + xr() % (STEP_HZ * 3)) / diff);
        int n = 0; for (auto &e : en) n += e.on;
        if (n < levelHornets()) for (auto &e : en) if (!e.on) { spawnChanEnemy(e); break; }
      }
      for (auto &e : en) if (e.on) {
        e.prev = e.p; e.t += 1;
        if (e.enter > 0) e.enter = fmaxf(0, e.enter - 2.5f);
        if (--e.life < 0 || coreZ() < 450) e.leave += 2;
        enemyPos(e);
        if (e.leave > 200) { e.on = false; continue; }
        if (e.leave == 0 && e.enter == 0 && --e.fireCool <= 0) {
          fireBolt(e.p, 1.3f * waveSpeed());
          e.fireCool = (int)((200 + xr() % 200) / diff);
        }
      }
      if (state == S_CANYON && coreZ() < 3) {
        state = scene = S_MISS; stateT = 0; worldSpeed = 0; starSpeed = 2.0f; camX = camY = 0;
        clearEntities();
        setBanner("MISSED THE VENT", "COMING AROUND", 300);
      } else if (coreZ() < 300) {   // the vent pulses the status LED while it is in range
        const float k = 0.15f + 0.15f * sinf(gameT * 0.2f); flashLed(MAGENTA, k);
      }
      break;
    }

    case S_MISS:
      if (stateT > 300) startCanyon(true);
      break;

    case S_BOOM:
      stepFireworks();
      if (stateT >= 70 && stateT < BOOM_LEN - 150 && stateT % 26 == 0) launchFirework();
      if (stateT > BOOM_LEN) { wave++; startCanyon(false); }   // startCanyon sets the new level's difficulty
      break;

    case S_DEAD:
      if (stateT > 540) toTitle();
      break;
  }
}

// ---------------- Rendering ----------------
static void drawWraith(const Enemy &e, Col c, float in) {   // solid: fill visible faces, draw their edges
  V3 t[WRAITH_NV]; xformModel(WRAITH_V, WRAITH_NV, e.p, enemyRot(e), 1, t);
  bool vis[WRAITH_NT];
  for (int i = 0; i < WRAITH_NT; i++) {
    const V3 A = t[WRAITH_T[i][0]], B = t[WRAITH_T[i][1]], C = t[WRAITH_T[i][2]];
    if (i >= WRAITH_BODY) { vis[i] = true; }
    else {
      const V3 u = {B.x - A.x, B.y - A.y, B.z - A.z}, w = {C.x - A.x, C.y - A.y, C.z - A.z};
      V3 nrm = {u.y * w.z - u.z * w.y, u.z * w.x - u.x * w.z, u.x * w.y - u.y * w.x};
      const V3 g = {(A.x + B.x + C.x) / 3, (A.y + B.y + C.y) / 3, (A.z + B.z + C.z) / 3};
      if (nrm.x * (g.x - e.p.x) + nrm.y * (g.y - e.p.y) + nrm.z * (g.z - e.p.z) < 0) nrm = {-nrm.x, -nrm.y, -nrm.z};
      vis[i] = nrm.x * (camX - g.x) + nrm.y * (camY - g.y) + nrm.z * (0 - g.z) > 0;
    }
    if (vis[i]) { const V3 q[3] = {A, B, C}; fillPoly3(q, 3); }
  }
  for (int k = 0; k < WRAITH_NE; k++) {
    const int a = WRAITH_E[k][0], b = WRAITH_E[k][1];
    bool show = false;
    for (int i = 0; i < WRAITH_NT && !show; i++) {
      const uint8_t *f = WRAITH_T[i];
      show = vis[i] && (f[0] == a || f[1] == a || f[2] == a) && (f[0] == b || f[1] == b || f[2] == b);
    }
    if (show) line3(t[a], t[b], c, in);
  }
}
static void drawBolt(const Bolt &b);
static void drawBolts() { for (auto &b : bolts) if (b.on) drawBolt(b); }
static void drawBolt(const Bolt &b) {   // spinning snowflake: six spokes, each with a pair of side branches
  if (b.p.z > ZNEAR) {
    float sx, sy; project(b.p.x, b.p.y, b.p.z, sx, sy);
    const float r = clampf(FOC * 2.4f / b.p.z, 1.5f, 30), in = b.p.z > 300 ? 0.7f : 1.25f;
    for (int k = 0; k < 6; k++) {
      const float a = b.spin + k * 1.0472f, c = cosf(a), sn = sinf(a);
      line2(sx, sy, sx + c * r, sy + sn * r, k & 1 ? ORANGE : YELLOW, in, r > 4);
      if (r > 3.5f) {
        const float bx = sx + c * r * 0.55f, by = sy + sn * r * 0.55f, q = r * 0.35f;
        for (int s2 = -1; s2 <= 1; s2 += 2) {
          const float ab = a + s2 * 0.9f;
          line2(bx, by, bx + cosf(ab) * q, by + sinf(ab) * q, ORANGE, in * 0.9f);
        }
      }
    }
    if (r > 6) for (int k = 0; k < 6; k++) {
      const float a0 = -b.spin * 1.5f + k * 1.0472f, a1 = a0 + 1.0472f, q = r * 0.25f;
      line2(sx + cosf(a0) * q, sy + sinf(a0) * q, sx + cosf(a1) * q, sy + sinf(a1) * q, RED, in);
    }
  }
}
static void drawTower(const Tower &t) {
  const float blink = 0.8f + 0.4f * ((gameT / 10) & 1);
  if (t.body) solidBox(t.x - t.hw, 0, t.z, t.x + t.hw, t.h, t.z + 2 * t.hw, CYAN, 0.9f);
  if (t.turret) {
    const float q = t.hw * 0.5f;
    solidBox(t.x - q, t.h, t.z + t.hw - q, t.x + q, t.h + 3, t.z + t.hw + q, YELLOW, blink);
    line3({t.x, t.h + 1.5f, t.z + t.hw - q}, {t.x + (camX - t.x) * 0.05f, t.h + 1.5f, t.z + t.hw - q - 4}, YELLOW, blink);
  }
}
static void drawTowers() { for (auto &t : tow) if (t.on) drawTower(t); }

static void renderSpace() {
  drawStars3D();
  // the Citadel grows as you clear the fighters
  const float prog = fminf(1.0f, (float)kills / need), extra = spaceEndT >= 0 ? (stateT - spaceEndT) * 1.5f : 0;
  const float saveFar = zFar; zFar = 2500;
  drawBastion({0, 25, fmaxf(1150 - 550 * prog - extra, 200)}, 110, mmul(rotY(gameT * 0.003f), rotX(0.35f)), PURPLE, 0.8f);
  zFar = saveFar;
  for (auto &e : en) if (e.on) drawWraith(e, GREEN, e.p.z > zFar ? 0 : 1.1f);
  drawBolts();
}
static void renderSurface() {
  drawSky(GRIDG);
  for (int i = -6; i <= 6; i++) line3({i * 30.0f, 0, ZNEAR}, {i * 30.0f, 0, zFar}, GRIDG, 0.8f);
  for (int n = (int)ceilf((dist + ZNEAR) / 30); n * 30 - dist < zFar; n++) {
    const float z = n * 30 - dist;
    line3({-180, 0, z}, {180, 0, z}, GRIDG, 0.8f);
  }
  drawTowers();
  drawBolts();
}
static void drawObstacle(const Obst &o) {
  const float W = CAN_W, H = CAN_H, z = o.z, pulse = 1.0f + 0.25f * sinf(gameT * 0.15f);
  switch (o.type) {
    case O_BEAM: {   // bridge: solid deck with a zig-zag truss on its front face
      const uint8_t vis = solidBox(-W, o.a, z, W, o.a + 5, z + 3, RED, pulse, true);
      if (vis & (1 << 4)) for (int i = 0; i < 8; i++) {
        const float x0 = -W + i * (2 * W / 8), x1 = x0 + W / 8;
        line3({x0, o.a, z}, {x1, o.a + 5, z}, ORANGE, 0.8f); line3({x1, o.a + 5, z}, {x0 + 2 * W / 8, o.a, z}, ORANGE, 0.8f);
      }
      break;
    }
    case O_PYLON: {  // column with honeycomb plating on its front
      const uint8_t vis = solidBox(o.a - 3.5f, 0, z, o.a + 3.5f, H, z + 3, RED, pulse, true);
      if (vis & (1 << 4)) hexRectZ(o.a - 3.5f, 0, o.a + 3.5f, H, z, ORANGE, 0.5f);
      break;
    }
    case O_GATE: {   // a solid wall with a window: fill around the window, then outline it
      const float x0 = o.a - GATE_X, x1 = o.a + GATE_X, y0 = o.b - GATE_Y, y1 = o.b + GATE_Y;
      fillQuad({-W, 0, z}, {x0, 0, z}, {x0, H, z}, {-W, H, z}); fillQuad({x1, 0, z}, {W, 0, z}, {W, H, z}, {x1, H, z});
      fillQuad({x0, 0, z}, {x1, 0, z}, {x1, y0, z}, {x0, y0, z}); fillQuad({x0, y1, z}, {x1, y1, z}, {x1, H, z}, {x0, H, z});
      // honeycomb plating on the wall itself, so the open window stands out as the one clear spot
      hexRectZ(-W, 0, x0, H, z, ORANGE, 0.5f); hexRectZ(x1, 0, W, H, z, ORANGE, 0.5f);
      hexRectZ(x0, 0, x1, y0, z, ORANGE, 0.5f); hexRectZ(x0, y1, x1, H, z, ORANGE, 0.5f);
      rectZ(-W, 0, W, H, z, ORANGE, 0.9f);
      // the window is outlined in white
      rectZ(x0, y0, x1, y1, z, WHITE, pulse, true); rectZ(x0, y0, x1, y1, z + 3, WHITE, 0.6f);
      line3({x0, y0, z}, {x0, y0, z + 3}, WHITE, 0.6f); line3({x1, y0, z}, {x1, y0, z + 3}, WHITE, 0.6f);
      line3({x0, y1, z}, {x0, y1, z + 3}, WHITE, 0.6f); line3({x1, y1, z}, {x1, y1, z + 3}, WHITE, 0.6f);
      line3({-W, 0, z}, {x0, y0, z}, ORANGE, 0.6f); line3({W, 0, z}, {x1, y0, z}, ORANGE, 0.6f);
      line3({-W, H, z}, {x0, y1, z}, ORANGE, 0.6f); line3({W, H, z}, {x1, y1, z}, ORANGE, 0.6f);
      break;
    }
    default: {
      const float x0 = o.a < 0 ? -W : -1, x1 = o.a < 0 ? 1 : W;
      const uint8_t vis = solidBox(x0, 0, z, x1, H, z + 3, RED, pulse, true);
      if (vis & (1 << 4)) hexRectZ(x0, 0, x1, H, z, ORANGE, 0.5f);   // honeycomb plating on its front
    }
  }
}
static void renderCanyon() {
  drawSky(DIMBLUE);
  const float W = CAN_W, H = CAN_H, ez = coreZ(), zEnd = zFar;
  // the walls and floor are solid: they hide the stars below the rims
  fillQuad({-W, 0, ZNEAR}, {-W, H, ZNEAR}, {-W, H, zEnd}, {-W, 0, zEnd});
  fillQuad({W, 0, ZNEAR}, {W, H, ZNEAR}, {W, H, zEnd}, {W, 0, zEnd});
  fillQuad({-W, 0, ZNEAR}, {W, 0, ZNEAR}, {W, 0, zEnd}, {-W, 0, zEnd});
  const int i0 = (int)ceilf((dist + ZNEAR) / RIB) - 1;
  for (int i = i0; i * RIB - dist < zEnd; i++) {   // roofed stretches are solid too
    uint32_t g = (uint32_t)(i / 8) * 2246822519u; g ^= g >> 13;
    if ((g & 3) == 0 && i / 8 > 0) { const float z = i * RIB - dist, z1 = fminf(z + RIB, zEnd); fillQuad({-W, H, z}, {W, H, z}, {W, H, z1}, {-W, H, z1}); }
  }
  // long edges of the channel
  line3({-W, H, ZNEAR}, {-W, H, zEnd}, BLUE, 1.0f); line3({W, H, ZNEAR}, {W, H, zEnd}, BLUE, 1.0f);
  line3({-W, 0, ZNEAR}, {-W, 0, zEnd}, BLUE, 0.8f); line3({W, 0, ZNEAR}, {W, 0, zEnd}, BLUE, 0.8f);
  line3({-W, H / 2, ZNEAR}, {-W, H / 2, zEnd}, DIMBLUE, 0.6f); line3({W, H / 2, ZNEAR}, {W, H / 2, zEnd}, DIMBLUE, 0.6f);
  line3({0, 0, ZNEAR}, {0, 0, zEnd}, DIMBLUE, 0.4f);
  for (int i = i0; ; i++) {
    const float z = i * RIB - dist;
    if (z > zEnd) break;
    line3({-W, H, z}, {-W, 0, z}, BLUE, 0.9f);
    line3({-W, 0, z}, {W, 0, z}, DIMBLUE, 0.8f);
    line3({W, 0, z}, {W, H, z}, BLUE, 0.9f);
    uint32_t g = (uint32_t)(i / 8) * 2246822519u; g ^= g >> 13;   // covered stretches: a roof over 8 ribs
    if ((g & 3) == 0 && i / 8 > 0) {
      line3({-W, H, z}, {W, H, z}, BLUE, 0.9f);
      for (int k = -1; k <= 1; k += 2) line3({k * W / 3, H, z}, {k * W / 3, H, fminf(z + RIB, zEnd)}, DIMBLUE, 0.8f);
      line3({-W, H, z}, {-W / 3, H, fminf(z + RIB, zEnd)}, DIMBLUE, 0.4f); line3({W, H, z}, {W / 3, H, fminf(z + RIB, zEnd)}, DIMBLUE, 0.4f);
    }
    uint32_t h = (uint32_t)i * 2654435761u; h ^= h >> 15;   // wall panels, fixed per rib
    if ((h & 3) != 3) {
      const float x = (h & 4) ? W : -W, y0 = 5 + ((h >> 4) & 15) * 1.4f, y1 = fminf(y0 + 6 + ((h >> 8) & 7) * 1.5f, H - 3);
      const float z0 = z + 6, z1 = fminf(z + RIB - 6, zEnd);
      if (z1 > z0) {
        line3({x, y0, z0}, {x, y1, z0}, DIMBLUE, 0.8f); line3({x, y1, z0}, {x, y1, z1}, DIMBLUE, 0.8f);
        line3({x, y1, z1}, {x, y0, z1}, DIMBLUE, 0.8f); line3({x, y0, z1}, {x, y0, z0}, DIMBLUE, 0.8f);
      }
    }
  }
  // the reactor vent: rotating hex rings set into the floor, with guide chevrons leading to it
  if (ez < zFar && ez > ZNEAR) {
    const float pulse = 1.0f + 0.4f * sinf(gameT * 0.2f), rot = gameT * 0.03f, y = 0.1f;
    for (int k = 0; k < 6; k++) {
      const float a0 = rot + k * 1.0472f, a1 = a0 + 1.0472f, b0 = -rot * 2 + k * 1.0472f, b1 = b0 + 1.0472f, r2 = CORE_R * 0.5f;
      line3({coreX + cosf(a0) * CORE_R, y, ez + sinf(a0) * CORE_R}, {coreX + cosf(a1) * CORE_R, y, ez + sinf(a1) * CORE_R}, MAGENTA, pulse, true);
      line3({coreX + cosf(b0) * r2, y, ez + sinf(b0) * r2}, {coreX + cosf(b1) * r2, y, ez + sinf(b1) * r2}, MAGENTA, pulse);
      line3({coreX + cosf(b0) * r2, y, ez + sinf(b0) * r2}, {coreX + cosf(a0) * CORE_R, y, ez + sinf(a0) * CORE_R}, MAGENTA, 0.6f * pulse);
    }
    for (int c = 1; c <= 4; c++) {
      const float cz = ez - c * 14 - fmodf(gameT * 0.5f, 14.0f);
      line3({coreX - 4, y, cz - 3}, {coreX, y, cz + 2}, MAGENTA, 0.5f); line3({coreX, y, cz + 2}, {coreX + 4, y, cz - 3}, MAGENTA, 0.5f);
    }
  }
  // everything in the channel, far to near, so nearer solids hide what's behind them
  struct Item { float z; uint8_t kind, idx; };
  Item it[MAXOBS + MAXEN + MAXBOLT + MAXTOW]; int n = 0;
  for (int i = 0; i < MAXOBS; i++) if (obs[i].on) it[n++] = {obs[i].z, 0, (uint8_t)i};
  for (int i = 0; i < MAXEN; i++) if (en[i].on) it[n++] = {en[i].p.z, 1, (uint8_t)i};
  for (int i = 0; i < MAXBOLT; i++) if (bolts[i].on) it[n++] = {bolts[i].p.z, 2, (uint8_t)i};
  for (int i = 0; i < MAXTOW; i++) if (tow[i].on) it[n++] = {tow[i].z, 3, (uint8_t)i};
  for (int i = 1; i < n; i++) { const Item v = it[i]; int j = i - 1; while (j >= 0 && it[j].z < v.z) { it[j + 1] = it[j]; j--; } it[j + 1] = v; }
  for (int i = 0; i < n; i++) switch (it[i].kind) {
    case 0: drawObstacle(obs[it[i].idx]); break;
    case 1: drawWraith(en[it[i].idx], GREEN, 1.1f); break;
    case 2: drawBolt(bolts[it[i].idx]); break;
    default: drawTower(tow[it[i].idx]); break;
  }
}
static void renderBoom() {
  drawStars3D();
  const float t = stateT, fade = clampf(1 - t / 520, 0, 1), r = 70;
  const M3 R = rotY(gameT * 0.004f);
  for (int i = 0; i < nGlobe; i++) {
    const V3 a = mv(R, GLOBE[i][0][0] * r, GLOBE[i][0][1] * r, GLOBE[i][0][2] * r);
    const V3 b = mv(R, GLOBE[i][1][0] * r, GLOBE[i][1][1] * r, GLOBE[i][1][2] * r);
    V3 m = {(a.x + b.x) / 2, (a.y + b.y) / 2, (a.z + b.z) / 2};
    const float dl = sqrtf(m.x * m.x + m.y * m.y + m.z * m.z) + 1e-3f, push = t * (0.35f + 0.08f * (i % 5)) / dl;
    m = {m.x * (1 + push), m.y * (1 + push), 240 + m.z * (1 + push)};
    const float s = 0.5f * fmaxf(0.1f, 1 - t / 700), sp = t * 0.01f * ((i & 1) ? 1 : -1);
    const float hx = (b.x - a.x) * s, hy = (b.y - a.y) * s, hz = (b.z - a.z) * s;
    const float cs = cosf(sp), sn = sinf(sp);   // tumble each piece around the view axis
    const float rx = hx * cs - hy * sn, ry = hx * sn + hy * cs;
    line3({m.x - rx, m.y - ry, m.z - hz}, {m.x + rx, m.y + ry, m.z + hz}, (i % 3) ? PURPLE : ORANGE, 1.3f * fade);
  }
  for (int ring = 0; ring < 2; ring++) {          // shock waves
    const float rr = (t - ring * 40) * 1.6f; if (rr <= 0) continue;
    const float in = clampf(1 - rr / 500, 0, 1) * 1.2f;
    V3 prev = {0, 0, 0};
    for (int i = 0; i <= 32; i++) {
      const float a = i * 6.2832f / 32;
      const V3 w = {cosf(a) * rr, sinf(a) * rr * 0.25f * (ring ? -1 : 1), 240 + sinf(a) * rr};
      if (i) line3(prev, w, ring ? YELLOW : ORANGE, in);
      prev = w;
    }
  }
  drawFireworks();
  char buf[28];
  snprintf(buf, sizeof buf, "LEVEL %d COMPLETE", wave);
  vtextC(CX0, 14, buf, 2, YELLOW, 1.2f, true);
  if (stateT < BOOM_NEXT) {
    if (stateT > 90) {   // the bonus counts up
      const int shown = (int)(bonus * fminf(1.0f, (stateT - 90) / 100.0f));
      snprintf(buf, sizeof buf, "BONUS %d", shown);
      vtextC(CX0, 80, buf, 2, CYAN, 1.2f, true);
    }
    if (stateT > 200 && shieldGained) vtextC(CX0, 96, "SHIELD RESTORED", 1, GREEN, 1.2f);
  } else {
    const float a = fminf(1.0f, (stateT - BOOM_NEXT) / 30.0f), pulse = 1.0f + 0.3f * sinf(stateT * 0.12f);
    vtextC(CX0, 66, "GET READY", 1, WHITE, 1.2f * a);
    snprintf(buf, sizeof buf, "LEVEL %d", wave + 1);
    vtextC(CX0, 80, buf, 2, CYAN, 1.2f * a * pulse, true);
  }
}
static void renderTitle() {
  drawStars3D();
  drawBastion({0, -6, 150}, 30, mmul(rotY(gameT * 0.006f), rotX(0.35f)), PURPLE, 1.0f);
  // a fighter circling the fortress
  Enemy e = {}; const float a = gameT * 0.012f;
  e.p = {cosf(a) * 75, -8 + sinf(a * 1.7f) * 12, 150 + sinf(a) * 75};
  const float a2 = a - 0.05f; e.prev = {cosf(a2) * 75, -8 + sinf(a2 * 1.7f) * 12, 150 + sinf(a2) * 75}; e.t = gameT;
  drawWraith(e, GREEN, 1.0f);
  const float hue = 0.5f + 0.5f * sinf(gameT * 0.03f);
  const Col tc = {(uint8_t)(60 + 120 * hue), (uint8_t)(200 - 40 * hue), 255};
  vtextC(CX0, 8, "RIFT RUNNER", 3, tc, 1.3f, true);
  char buf[24]; snprintf(buf, sizeof buf, "HIGH %06d", hiScore);
  vtextC(CX0, 96, buf, 1, YELLOW, 1.2f);
  if ((gameT / 40) & 1) vtextC(CX0, 108, "PRESS FIRE", 2, WHITE, 1.1f);
  vtextC(CX0, 126, "TILT TO FLY", 1, CYAN, 1.0f);
}

static void drawCrosshair() {
  const float cx = CX0 + kx * CRX, cy = CY0 - ky * CRY;
  int i; const bool lock = findTarget(cx, cy, i) != T_NONE;
  const Col c = lock ? RED : YELLOW; const float in = lock ? 1.4f : 1.1f;
  line2(cx - 10, cy, cx - 4, cy, c, in, lock); line2(cx + 4, cy, cx + 10, cy, c, in, lock);
  line2(cx, cy - 8, cx, cy - 3, c, in, lock); line2(cx, cy + 3, cx, cy + 8, c, in, lock);
  addPix((int)cx, (int)cy, c.r, c.g, c.b);
}
static void drawLasers() {
  if (!laserT) return;
  const float k = 1 - laserT / 10.0f, a = 0.5f + laserT / 10.0f;   // bolts of light run up to the target
  const float ox[2] = {44, SW - 45}, oy = 104;
  for (int i = 0; i < 2; i++) {
    const float x0 = ox[i] + (laserX - ox[i]) * k, y0 = oy + (laserY - oy) * k;
    const float x1 = ox[i] + (laserX - ox[i]) * fminf(1, k + 0.35f), y1 = oy + (laserY - oy) * fminf(1, k + 0.35f);
    line2(x0, y0, x1, y1, LASER, a + 0.3f, true);
  }
}
// ---- cockpit: canopy pillars, a dashboard that masks the bottom, instruments on it ----
#define DASH_Y 104          // top of the dashboard (centre section)
#define DASH_SIDE 112       // where the dashboard meets the screen edges
#define DASH_X 46           // where the slanted sides meet the flat top
static const Col FRAME = {90, 115, 160}, FRAME2 = {50, 65, 100};
static void drawCockpit() {
  // mask: the dashboard is solid, the world doesn't show through it
  for (int y = DASH_Y; y < SH; y++) {
    int x0 = 0, x1 = SW;
    if (y < DASH_SIDE) { const int w = DASH_X * (DASH_SIDE - y) / (DASH_SIDE - DASH_Y); x0 = w; x1 = SW - w; }
    memset(fb + y * SW + x0, 0, (x1 - x0) * 2);
  }
  // dashboard outline + inner bevel
  line2(0, DASH_SIDE, DASH_X, DASH_Y, FRAME, 1.2f); line2(DASH_X, DASH_Y, SW - 1 - DASH_X, DASH_Y, FRAME, 1.2f);
  line2(SW - 1 - DASH_X, DASH_Y, SW - 1, DASH_SIDE, FRAME, 1.2f);
  line2(0, DASH_SIDE + 3, DASH_X + 2, DASH_Y + 3, FRAME2, 1.0f); line2(DASH_X + 2, DASH_Y + 3, SW - 3 - DASH_X, DASH_Y + 3, FRAME2, 1.0f);
  line2(SW - 3 - DASH_X, DASH_Y + 3, SW - 1, DASH_SIDE + 3, FRAME2, 1.0f);
  // canopy pillars rising from the dashboard corners to the top of the screen
  line2(0, 58, 30, 0, FRAME, 1.1f); line2(0, 70, 38, 0, FRAME2, 1.0f);
  line2(SW - 1, 58, SW - 31, 0, FRAME, 1.1f); line2(SW - 1, 70, SW - 39, 0, FRAME2, 1.0f);
  line2(0, 58, 0, DASH_SIDE, FRAME2, 0.8f); line2(SW - 1, 58, SW - 1, DASH_SIDE, FRAME2, 0.8f);
  for (int i = 0; i < 3; i++) {   // rivets along the pillars
    const float t = 0.2f + i * 0.3f;
    addPix((int)(4 + 30 * (1 - t) * 0.0f + 34 * t - 0), (int)(64 - 64 * t), 120, 140, 180);
    addPix((int)(SW - 1 - 34 * t), (int)(64 - 64 * t), 120, 140, 180);
  }
  // instrument panel dividers
  line2(84, DASH_Y + 3, 84, SH - 1, FRAME2, 1.0f); line2(SW - 85, DASH_Y + 3, SW - 85, SH - 1, FRAME2, 1.0f);
}
static void drawRadar() {   // top-down scope: you at the bottom centre, contacts ahead
  const float cx = CX0, by = SH - 3, w = 30, h = 24;
  line2(cx - w, by, cx + w, by, FRAME2, 0.8f);
  line2(cx, by, cx - w, by - h, FRAME2, 0.6f); line2(cx, by, cx + w, by - h, FRAME2, 0.6f);
  const float sweep = fmodf(gameT * 0.03f, 2.0f) - 1;
  line2(cx, by, cx + sweep * w, by - h, GREEN, 0.5f);
  auto blip = [&](float x, float z, Col c) {
    if (z < 0 || z > 420) return;
    const float px = cx + clampf((x - camX) / 90, -1, 1) * w * (0.3f + 0.7f * z / 420), py = by - z / 420 * h;
    addPix((int)px, (int)py, c.r, c.g, c.b); addPix((int)px + 1, (int)py, c.r, c.g, c.b);
  };
  for (auto &e : en) if (e.on) blip(e.p.x, e.p.z, GREEN);
  for (auto &b : bolts) if (b.on) blip(b.p.x, b.p.z, ORANGE);
  for (auto &t : tow) if (t.on && t.turret) blip(t.x, t.z, YELLOW);
  for (auto &o : obs) if (o.on) blip(o.type == O_PYLON ? o.a : 0, o.z, RED);
  if (scene == S_CANYON) blip(coreX, coreZ(), MAGENTA);
}
static void drawHud() {
  char buf[24];
  drawCockpit();
  drawRadar();
  // left panel: shields
  const bool low = shields <= 2;
  vtext(6, 117, "SHIELD", 1, FRAME, 1.3f);
  for (int i = 0; i < MAX_SHIELDS; i++) {
    const float x = 6 + i * 5;
    if (i < shields) {
      const Col c = low ? RED : GREEN; const float in = low && ((gameT / 15) & 1) ? 0.4f : 1.2f;
      line2(x, 126, x, 131, c, in); line2(x + 1, 126, x + 1, 131, c, in);
    } else addPix((int)x, 131, 60, 60, 60);
  }
  // right panel: score + wave
  snprintf(buf, sizeof buf, "%06d", score % 1000000); vtext(SW - 44, 117, buf, 1, GREEN, 1.2f);
  snprintf(buf, sizeof buf, "LVL %d", wave); vtext(SW - 44, 126, buf, 1, FRAME, 1.3f);
  // phase readout at the top
  if (scene == S_SPACE) { snprintf(buf, sizeof buf, "TARGETS %d", max(0, need - kills)); vtextC(CX0, 3, buf, 1, CYAN, 1.0f); }
  else if (scene == S_SURFACE) vtextC(CX0, 3, "SURFACE", 1, CYAN, 1.0f);
  else if (scene == S_CANYON) {
    const int rng = max(0, (int)coreZ());
    snprintf(buf, sizeof buf, "RANGE %04d", rng);
    vtextC(CX0, 3, buf, 1, rng < 300 ? MAGENTA : CYAN, rng < 300 ? 1.4f : 1.0f, rng < 300);
    if (rng < 300 && ((gameT / 12) & 1)) vtextC(CX0, 94, "FIRE", 1, MAGENTA, 1.3f, true);
  }
}

static void render() {
  if (whiteT > 0) {   // flash
    const int v = min(255, whiteT * 10);
    const uint16_t c = ((v >> 3) << 11) | ((v >> 2) << 5) | (v >> 3);
    for (int i = 0; i < SW * SH; i++) fb[i] = c;
  } else memset(fb, 0, SW * SH * 2);

  switch (state) {
    case S_TITLE: renderTitle(); break;
    case S_SPACE: renderSpace(); break;
    case S_SURFACE: renderSurface(); break;
    case S_CANYON: renderCanyon(); break;
    case S_MISS: drawStars3D(); break;
    case S_BOOM: renderBoom(); break;
    case S_DEAD:
      if (scene == S_SPACE) renderSpace(); else if (scene == S_SURFACE) renderSurface(); else renderCanyon();
      break;
  }
  drawEffects();
  const bool playing = state == S_SPACE || state == S_SURFACE || state == S_CANYON;
  if (playing) drawCrosshair();
  if (state != S_TITLE) drawHud();
  if (playing) drawLasers();
  if (bannerT > 0) {
    const float a = fminf(1.0f, bannerT / 30.0f);
    vtextC(CX0, 40, banner1, 2, WHITE, 1.2f * a, true);
    vtextC(CX0, 62, banner2, 1, CYAN, 1.2f * a);
  }
  if (state == S_DEAD) {
    char buf[24];
    vtextC(CX0, 42, "GAME OVER", 3, RED, 1.3f, true);
    snprintf(buf, sizeof buf, "SCORE %06d", score); vtextC(CX0, 74, buf, 1, WHITE, 1.2f);
  }
  if (hitT > 0) {     // red frame when hit
    const float a = hitT / 30.0f;
    for (int i = 0; i < 3; i++) {
      line2(i, i, SW - 1 - i, i, RED, a); line2(i, SH - 1 - i, SW - 1 - i, SH - 1 - i, RED, a);
      line2(i, i, i, SH - 1 - i, RED, a); line2(SW - 1 - i, i, SW - 1 - i, SH - 1 - i, RED, a);
    }
  }
  if (autoplay) vtext(SW - 28, 3, "AUTO", 1, YELLOW, 1.0f);
}

// ---------------- LCD (raw SPI + DMA) ----------------
static spi_device_handle_t lcd;
#define LINES_PER_CHUNK 27
#define NCHUNK (SH / LINES_PER_CHUNK)
static uint16_t *fbuf[2];
static spi_transaction_t ftr[NCHUNK];
static int pending = 0;

static void lcdCmd(uint8_t cmd, const uint8_t *data = nullptr, int len = 0) {
  spi_transaction_t t = {};
  gpio_set_level((gpio_num_t)PIN_DC, 0);
  t.length = 8; t.flags = SPI_TRANS_USE_TXDATA; t.tx_data[0] = cmd;
  spi_device_polling_transmit(lcd, &t);
  if (len) {
    gpio_set_level((gpio_num_t)PIN_DC, 1);
    spi_transaction_t d = {};
    d.length = len * 8;
    if (len <= 4) { d.flags = SPI_TRANS_USE_TXDATA; memcpy(d.tx_data, data, len); }
    else d.tx_buffer = data;
    spi_device_polling_transmit(lcd, &d);
  }
}
static void lcdWindow(int x0, int y0, int x1, int y1) {
  uint8_t ca[4] = {(uint8_t)(x0 >> 8), (uint8_t)x0, (uint8_t)(x1 >> 8), (uint8_t)x1};
  uint8_t ra[4] = {(uint8_t)(y0 >> 8), (uint8_t)y0, (uint8_t)(y1 >> 8), (uint8_t)y1};
  lcdCmd(0x2A, ca, 4); lcdCmd(0x2B, ra, 4);
}
static void lcdInit() {
  spi_bus_config_t bus = {};
  bus.mosi_io_num = PIN_MOSI; bus.miso_io_num = -1; bus.sclk_io_num = PIN_SCLK;
  bus.quadwp_io_num = -1; bus.quadhd_io_num = -1;
  bus.max_transfer_sz = SW * LINES_PER_CHUNK * 2 + 16;
  spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO);
  spi_device_interface_config_t dev = {};
  dev.clock_speed_hz = SPI_HZ; dev.mode = 0; dev.spics_io_num = PIN_CS;
  dev.queue_size = NCHUNK + 1; dev.flags = SPI_DEVICE_NO_DUMMY;
  spi_bus_add_device(SPI2_HOST, &dev, &lcd);

  pinMode(PIN_DC, OUTPUT);
  pinMode(PIN_RST, OUTPUT);
  digitalWrite(PIN_RST, 0); delay(10); digitalWrite(PIN_RST, 1); delay(120);
  lcdCmd(0x01); delay(150);                         // SWRESET
  lcdCmd(0x11); delay(120);                         // SLPOUT
  uint8_t v = 0x55; lcdCmd(0x3A, &v, 1);            // 16-bit colour
  v = LCD_MADCTL; lcdCmd(0x36, &v, 1);
  lcdCmd(0x21);                                     // INVON (IPS panel)
  lcdCmd(0x13);                                     // NORON

  for (int i = 0; i < 2; i++) {
    fbuf[i] = (uint16_t *)heap_caps_malloc(SW * SH * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    memset(fbuf[i], 0, SW * SH * 2);
  }
  // black out the controller's whole 320x240 memory once (pixels just outside our window)
  lcdWindow(0, 0, 319, 239);
  lcdCmd(0x2C);
  gpio_set_level((gpio_num_t)PIN_DC, 1);
  for (int left = 320 * 240 * 2; left > 0; ) {
    const int n = min(left, SW * LINES_PER_CHUNK * 2);
    spi_transaction_t t = {}; t.length = n * 8; t.tx_buffer = fbuf[0];
    spi_device_polling_transmit(lcd, &t);
    left -= n;
  }
  lcdWindow(X_OFF, Y_OFF, X_OFF + SW - 1, Y_OFF + SH - 1);
  lcdCmd(0x29); delay(20);                          // DISPON
  pinMode(PIN_BL, OUTPUT); digitalWrite(PIN_BL, 1);
}
static void waitFrame() {
  spi_transaction_t *done;
  while (pending) { spi_device_get_trans_result(lcd, &done, portMAX_DELAY); pending--; }
}
static void sendFrame(uint16_t *buf) {
  uint32_t *w = (uint32_t *)buf;   // byte-swap to the panel's big-endian order, two pixels at a time
  for (int i = 0; i < SW * SH / 2; i++) { const uint32_t v = w[i]; w[i] = ((v & 0x00FF00FF) << 8) | ((v >> 8) & 0x00FF00FF); }
  waitFrame();
  lcdCmd(0x2C);
  gpio_set_level((gpio_num_t)PIN_DC, 1);
  for (int ch = 0; ch < NCHUNK; ch++) {
    memset(&ftr[ch], 0, sizeof(spi_transaction_t));
    ftr[ch].length = SW * LINES_PER_CHUNK * 16;
    ftr[ch].tx_buffer = buf + ch * SW * LINES_PER_CHUNK;
    spi_device_queue_trans(lcd, &ftr[ch], portMAX_DELAY);
    pending++;
  }
}

// ---------------- QMI8658C IMU ----------------
static uint8_t imuAddr = 0;
static float ex[3] = {1, 0, 0}, ey[3] = {0, -1, 0}, ez[3];   // IMU-frame unit vectors of screen +x/+y, and the normal

static void imuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(imuAddr); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}
static bool imuInit() {
  for (uint8_t a : {0x6B, 0x6A}) {
    Wire.beginTransmission(a); Wire.write(0x00);
    if (Wire.endTransmission(false) != 0) continue;
    Wire.requestFrom(a, (uint8_t)1);
    if (Wire.available() && Wire.read() == 0x05) { imuAddr = a; break; }
  }
  if (!imuAddr) return false;
  imuWrite(0x60, 0xB0); delay(20);    // soft reset
  imuWrite(0x02, 0x40);               // CTRL1: address auto-increment, little endian
  imuWrite(0x03, 0x13);               // CTRL2: accel +-4g, ODR 1 kHz
  imuWrite(0x06, 0x00);               // CTRL5: no LPF (we filter ourselves)
  imuWrite(0x08, 0x01);               // CTRL7: accel enable
  delay(20);
  return true;
}
static bool imuRead(float &ax, float &ay, float &az) {
  Wire.beginTransmission(imuAddr); Wire.write(0x35);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(imuAddr, (uint8_t)6) != 6) return false;
  int16_t v[3];
  for (int i = 0; i < 3; i++) { uint8_t lo = Wire.read(), hi = Wire.read(); v[i] = (int16_t)(lo | (hi << 8)); }
  ax = v[0] / 8192.0f; ay = v[1] / 8192.0f; az = v[2] / 8192.0f;
  return true;
}

// One-Euro filter: heavy smoothing when the board is still, little lag when it moves fast
struct OneEuro {
  float x = 0, dx = 0; bool init = false;
  static float alpha(float cut, float dt) { const float tau = 1 / (6.2832f * cut); return 1 / (1 + tau / dt); }
  float filter(float v, float dt) {
    if (!init) { init = true; x = v; dx = 0; return v; }
    const float d = (v - x) / dt;
    dx += alpha(EURO_DCUT, dt) * (d - dx);
    x += alpha(EURO_MINCUT + EURO_BETA * fabsf(dx), dt) * (v - x);
    return x;
  }
};

static void imuTask(void *) {
  OneEuro fr, fp;
  uint32_t last = micros();
  for (;;) {
    float ax, ay, az;
    if (imuAddr && imuRead(ax, ay, az)) {
      rax = ax; ray = ay; raz = az;
      // gravity = -accel reading. roll = angle of screen +x below horizontal (bank),
      // pitch = angle of screen +y (towards the bottom edge) below horizontal
      const float gx = -(ax * ex[0] + ay * ex[1] + az * ex[2]);
      const float gy = -(ax * ey[0] + ay * ey[1] + az * ey[2]);
      const float gz = -(ax * ez[0] + ay * ez[1] + az * ez[2]);
      const float r = atan2f(gx, sqrtf(gy * gy + gz * gz)) * 57.2958f;
      const float p = atan2f(gy, sqrtf(gx * gx + gz * gz)) * 57.2958f;
      const uint32_t now = micros();
      const float dt = fmaxf(0.0005f, (now - last) * 1e-6f); last = now;
      rollRawDeg = r; pitchRawDeg = p;
      rollDeg = fr.filter(r, dt); pitchDeg = fp.filter(p, dt);
    }
    vTaskDelay(2);
  }
}

// ---------------- Screenshot ----------------
static void dumpFrame(const uint16_t *buf) {   // buf is already big-endian
  Serial.setTxTimeoutMs(2000);
  Serial.print("FRAME\n");
  const uint8_t *p = (const uint8_t *)buf;
  size_t left = SW * SH * 2;
  while (left) {
    const size_t n = Serial.write(p, min(left, (size_t)512));
    p += n; left -= n;
    if (!n) { esp_task_wdt_reset(); delay(1); }
  }
  Serial.flush();
  Serial.setTxTimeoutMs(5);
}

// ---------------- Buttons ----------------
static bool extFireOk = false;   // external button present and not stuck low
static inline bool fireDown() {
  bool d = !digitalRead(PIN_BOOT);
#if PIN_FIRE_EXT >= 0
  if (extFireOk && !digitalRead(PIN_FIRE_EXT)) d = true;
#endif
  return d;
}

// ---------------- Setup / loop ----------------
void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(5);
  pinMode(PIN_PWR, OUTPUT); digitalWrite(PIN_PWR, 0); delay(30); digitalWrite(PIN_PWR, 1);
  neopixelWrite(PIN_PIXEL, 0, 0, 0);
  pinMode(PIN_BOOT, INPUT_PULLUP);
#if PIN_FIRE_EXT >= 0
  pinMode(PIN_FIRE_EXT, INPUT_PULLUP);
#endif
  delay(50);
#if PIN_FIRE_EXT >= 0
  // if the pin reads low the whole time at boot, something is pulling it down: ignore it
  for (int i = 0; i < 20 && !extFireOk; i++) { extFireOk = digitalRead(PIN_FIRE_EXT); delay(5); }
#endif

  // screen-axis calibration shared with the tilt-toys builds (read-only)
  prefs.begin("sand", true);
  if (prefs.getBytesLength("ex") == sizeof(ex)) { prefs.getBytes("ex", ex, sizeof(ex)); prefs.getBytes("ey", ey, sizeof(ey)); }
  prefs.end();
  for (int i = 0; i < 3; i++) { ex[i] = -ex[i]; ey[i] = -ey[i]; }   // our screen is rotated 180 degrees
  ez[0] = ex[1] * ey[2] - ex[2] * ey[1]; ez[1] = ex[2] * ey[0] - ex[0] * ey[2]; ez[2] = ex[0] * ey[1] - ex[1] * ey[0];
  prefs.begin("riftrun", false);
  hiScore = prefs.getInt("hi", 0);
  rollZero = prefs.getFloat("zr", 0); pitchZero = prefs.getFloat("zp", 30);
  invX = prefs.getBool("ix", false); invY = prefs.getBool("iy", false);

  rngState ^= esp_random();
  buildIco();
  buildGlobe();
  initStars();
  lcdInit();

  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  const bool ok = imuInit();
  Serial.printf("RIFT RUNNER. QMI8658 %s (addr 0x%02X), external FIRE on GPIO %d: %s\n",
                ok ? "OK" : "NOT FOUND", imuAddr, PIN_FIRE_EXT, extFireOk ? "enabled" : "off");
  xTaskCreatePinnedToCore(imuTask, "imu", 4096, nullptr, 6, nullptr, 0);
  esp_task_wdt_init(3, true);
  esp_task_wdt_add(NULL);
}

void loop() {
  esp_task_wdt_reset();
  static uint32_t nextFrame = micros(), lastReport = millis(), frames = 0, renderUs = 0, releaseT = 0;
  static int cur = 0;
  static bool wasDown = false;

  const bool down = fireDown();
  if (down && !wasDown && millis() - releaseT > 30) fireEvt = true;   // debounced press
  if (!down && wasDown) releaseT = millis();
  wasDown = down; fireHeld = down;

  while (Serial.available()) {
    switch (Serial.read()) {
      case 'p': Serial.printf("accel (%.2f, %.2f, %.2f) roll %.1f (zero %.1f inv %d) pitch %.1f (zero %.1f inv %d)\n",
                              rax, ray, raz, rollDeg, rollZero, invX, pitchDeg, pitchZero, invY); break;
      case 'z': rollZero = rollDeg; pitchZero = pitchDeg; Serial.printf("zero = %.1f, %.1f\n", rollZero, pitchZero); break;
      case 'x': invX = !invX; prefs.putBool("ix", invX); Serial.printf("invert roll = %d\n", invX); break;
      case 'y': invY = !invY; prefs.putBool("iy", invY); Serial.printf("invert pitch = %d\n", invY); break;
      case 'a': autoplay = !autoplay; Serial.printf("autoplay = %d\n", autoplay); break;
      case 'b': fireEvt = true; break;
      case 'n':
        if (state == S_SPACE) kills = need;
        else if (state == S_SURFACE) { dist = phaseLen; memset(tow, 0, sizeof tow); }
        else if (state == S_CANYON) dist = phaseLen - 300;
        break;
      case 'S': waitFrame(); dumpFrame(fbuf[cur ^ 1]); break;
    }
  }

  // two fixed game steps per frame, then draw into the free buffer while the other one is on the wire
  gameStep(); gameStep();
  const uint32_t t0 = micros();
  fb = fbuf[cur];
  render();
  renderUs += micros() - t0;
  sendFrame(fb);
  cur ^= 1;
  frames++;

  // status LED: fade towards black
  static int ledDiv = 0;
  if (++ledDiv >= 2) {
    ledDiv = 0;
    static uint8_t lr = 1, lg = 1, lb = 1;
    const uint8_t r = (uint8_t)ledR, g = (uint8_t)ledG, b = (uint8_t)ledB;
    if (r != lr || g != lg || b != lb) { neopixelWrite(PIN_PIXEL, r, g, b); lr = r; lg = g; lb = b; }
    ledR *= 0.85f; ledG *= 0.85f; ledB *= 0.85f;
  }

  if (millis() - lastReport >= 5000) {
    lastReport = millis();
    if (Serial.availableForWrite() >= 120)
      Serial.printf("%u fps, render %u us | roll %.1f pitch %.1f | state %d wave %d score %d shields %d\n",
                    frames / 5, frames ? renderUs / frames : 0, rollDeg - rollZero, pitchDeg - pitchZero, state, wave, score, shields);
    frames = 0; renderUs = 0;
  }

  // 60 fps pacing
  nextFrame += FRAME_US;
  int32_t wait = (int32_t)(nextFrame - micros());
  if (wait < -FRAME_US * 3) { nextFrame = micros(); wait = 0; }
  if (wait > 1500) vTaskDelay((wait - 500) / 1000 / portTICK_PERIOD_MS);
  while ((int32_t)(nextFrame - micros()) > 0) {}
}
