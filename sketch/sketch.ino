// MPD controller + spectrum analyzer - MCU side.
//
// 1. LED matrix: a 13-band analyzer. Python sends the band levels, the
//    sketch animates the bars and peak dots.
// 2. 2.4" ST7789 TFT (320x240) + EC11 knob + K0 button: a physical remote
//    for MPD. Python sends what is playing, the volume, the clock and the
//    audio levels; the sketch draws the screens and sends the knob and
//    button actions back.
//
// Controls
//   Views (Now playing / Spectrum / VU meters / Magic eye):
//     turn            volume
//     press + turn    switch view
//     short press     play / pause
//     hold 1 s        next track, then one more every second while held
//     K0              open the menu
//   Menu:
//     turn            move
//     press + turn    jump a page
//     short press     open / play (an album or station replaces the queue)
//     hold 1 s        add to the end of the queue
//     K0              back (from the top level: back to the view)
//   After a minute without playback the screen shows the "digital rain".
//
// Messages (Router Bridge)
//   Python -> MCU: lv(levels) trk(...) st(...) clk(minutes) dev(mask)
//                  page(list, ctx, start, total) item(list, ctx, index, text)
//   MCU -> Python: vol(clicks) cmd(code) hello()
//                  get(list, ctx, start) sel(list, ctx, index, action)
// Menu lists live in Python; the sketch asks for one page (8 rows) at a time.
// Bridge callbacks run in the Bridge thread, not in loop(): they only copy
// the data into an inbox, and loop() draws it. Two threads must never
// talk to the display at the same time.
//
// Wiring (module -> UNO Q):
//   GND -> GND   VCC -> 3.3V   SCL -> D13   SDA -> D11
//   RES -> D9    DC -> D8      CS -> D10    BLK -> D6
//   A -> D2      B -> D3       PUSH -> D4   K0 -> D5

#include <Arduino_RouterBridge.h>
#include <Arduino_LED_Matrix.h>
#include <DIYables_TFT_SPI.h>
#include <math.h>
#include <string.h>
#include <ctype.h>
#include "font5x7.h"
#include "font5x7_cyr.h"
#include "font5x7_kana.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#ifndef digitalPinToInterrupt
#define digitalPinToInterrupt(p) (p)
#endif

#define TFT_CS   10
#define TFT_DC    8
#define TFT_RST   9
#define TFT_BLK   6
#define PIN_A     2
#define PIN_B     3
#define PIN_PUSH  4
#define PIN_K0    5

// ---- Settings ----------------------------------------------------------
const int STEPS_PER_DETENT = 4;
const bool REVERSE = false;
const unsigned long HOLD_MS = 1000;    // hold this long: next track (fires while held)
const unsigned long REPEAT_MS = 1000;  // ...and again every this long
const unsigned long DEBOUNCE_MS = 25;
const unsigned long FRAME_MS = 16;     // animation: ~60 fps (motion speeds don't depend on it)
const bool BUTTON_IRQ = true;          // false = poll buttons only
const bool SHOW_MS = true;             // redraw time in the corner
const bool SPI16 = true;               // 16-bit SPI words for pixels (when FAST_SPI is off)
const bool FAST_SPI = true;            // write SPI2's registers directly, skipping Zephyr's driver
const int FAST_SPI_DIV = 4;            // SPI clock = 160 MHz / this: 4 = 40 MHz, 8 = 20 MHz
const bool STRIPS_RTL = true;          // strips right to left: the panel's refresh direction (tested)
// Panel refresh (ST7789 FRCTRL2): 0x0F = 60 Hz, the default. 0x00 (119 Hz)
// left this panel black with two stripes; 0x0F is not even sent.
const uint8_t PANEL_FRCTRL2 = 0x0F;
const int VOLUME_STEP = 2;             // percent per click (must match Python)
// LED matrix spectrum (13 bands from Python; the bars are animated here)
const unsigned long MATRIX_MS = 20;    // matrix updates: 50 a second
const float MAT_FALL = 12.5f;          // bar fall, rows per second
const unsigned long MAT_PEAK_HOLD_MS = 500;   // a peak dot stays this long
const float MAT_PEAK_FALL = 3.75f;     // then falls, rows per second
// -------------------------------------------------------------------------

// ---- Settings: the Settings menu; Python keeps them in settings.json -------
// Each setting is an index into its list of values. Python sends them all
// with cfg(bytes) (on hello), the menu sends a change back with set(key, i).
enum { S_BRIGHT, S_SPEC, S_PEAKS, S_RAIN, S_MATBRI, S_SENS, S_START, S_CURSOR, S_COUNT };
const int S_LAST_VIEW = 100;           // not a menu row: the view to come back to
const char *const S_NAMES[S_COUNT] = {
  "Brightness", "Spectrum", "Peaks", "Rain after", "Matrix", "Sensitivity", "Start view", "Menu cursor"};
const uint8_t S_N[S_COUNT] = {10, 2, 2, 6, 7, 9, 5, 2};          // how many values each has
const uint8_t S_DEFAULT[S_COUNT] = {9, 1, 0, 1, 6, 4, 0, 0};     // 100 %, 32 bars, fade, 1 min, 7, -48 dB, Now, slide
const uint8_t RAIN_MIN[6] = {0, 1, 2, 5, 10, 30};                // minutes, 0 = never
uint8_t setv[S_COUNT] = {9, 1, 0, 1, 6, 4, 0, 0};
int lastView = -1;                      // from Python, for Start view = Last
bool cfgSeen = false;                   // the first cfg after boot picks the start view
unsigned long helloAt = 0;              // last hello sent (repeated until cfg comes)
// What the settings drive:
bool menuBarFade = false;               // menu cursor fades instead of sliding
unsigned long idleMs = 60000;           // no playback this long -> digital rain (0 = never)
uint8_t matBarB = 7, matPeakB = 4;      // LED matrix brightness, 0..7
bool spFall = false;                    // spectrum peaks fall instead of fading

// ---- Display driver ------------------------------------------------------
// Two speed-ups over the library:
// 1. The "set window" command goes out as 5 SPI transfers instead of 11.
// 2. Pixels go out as 16-bit SPI words (SPI16). The Zephyr SPI driver spends
//    a fixed time per word, not per bit, so 16-bit words should move pixels
//    about twice as fast as the library's 8-bit ones. Set SPI16 = false to
//    compare, or if the screen shows garbage.
// 3. FAST_SPI: the CPU writes SPI2's data register itself. Zephyr's driver
//    takes an interrupt per word and sets up every transfer from scratch,
//    which costs 55-75 % of the time at the same clock (tools/spi-bench:
//    full screen 494 ms through the library, 138 ms raw at the same 10 MHz,
//    47 ms raw at 40 MHz). Between startWrite() and endWrite() SPI2 is ours:
//    transmit-only, our clock, interrupts off; endWrite() gives it back to
//    Zephyr exactly as it was. Only drawing goes through here, and only
//    after setup(): the library's own commands (rotation...) use the driver.
#if defined(ARDUINO_ARCH_ZEPHYR) && !defined(UI_SIM)
#define HAVE_FAST_SPI 1
// SPI2 and GPIOB come from ST's CMSIS header for the STM32U585, which the
// core already includes. TFT DC is D8 = PB4. Everything is a member of
// RawSpi: the Arduino builder puts its function prototypes above the first
// free function, which must stay below the type declarations.
struct RawSpi {
  uint32_t cfg1, cfg2, ier;
  uint8_t bits;
  static void dc(bool high) { GPIOB->BSRR = high ? (1u << 4) : (1u << (4 + 16)); }
  static void put8(uint8_t v) {
    while (!(SPI2->SR & SPI_SR_TXP)) {}
    *(volatile uint8_t *)&SPI2->TXDR = v;
  }
  static void put16(uint16_t v) {
    while (!(SPI2->SR & SPI_SR_TXP)) {}
    *(volatile uint16_t *)&SPI2->TXDR = v;
  }
  // Waits until the last bit has left (before DC may change). Bounded, so a
  // surprise in the hardware can't hang the sketch.
  static void drain() {
    for (uint32_t i = 0; i < 100000 && !(SPI2->SR & SPI_SR_TXC); i++) {}
  }
  void begin() {
    cfg1 = SPI2->CFG1; cfg2 = SPI2->CFG2; ier = SPI2->IER;
    SPI2->CR1 &= ~SPI_CR1_SPE;                 // config only changes while off
    SPI2->IER = 0;                             // keep Zephyr's handler out
    SPI2->CFG2 = (cfg2 & ~SPI_CFG2_COMM) | SPI_CFG2_COMM_0;   // transmit only
    SPI2->CR2 = 0;                             // TSIZE 0: no fixed length
    bits = 0;
  }
  // 8-bit words for commands, 16-bit for pixels; switching needs SPE off.
  void setBits(uint8_t b) {
    if (b == bits) return;
    if (bits) { drain(); SPI2->CR1 &= ~SPI_CR1_SPE; }
    uint32_t mbr = 0;
    while ((2u << mbr) < (uint32_t)FAST_SPI_DIV && mbr < 7) mbr++;
    SPI2->CFG1 = (cfg1 & ~(SPI_CFG1_DSIZE | SPI_CFG1_FTHLV | SPI_CFG1_MBR)) |
                 (uint32_t)(b - 1) | (mbr << SPI_CFG1_MBR_Pos);
    SPI2->IFCR = 0x0BF8;
    SPI2->CR1 |= SPI_CR1_SPE;
    SPI2->CR1 |= SPI_CR1_CSTART;
    bits = b;
  }
  void end() {
    if (bits) drain();
    SPI2->CR1 &= ~SPI_CR1_SPE;
    SPI2->IFCR = 0x0BF8;
    SPI2->CFG1 = cfg1; SPI2->CFG2 = cfg2; SPI2->IER = ier;   // Zephyr's again
    bits = 0;
  }
};
#elif defined(UI_SIM)
// The emulator: same calls, straight into the emulated panel.
#define HAVE_FAST_SPI 1
extern void simRawByte(uint8_t v);
struct RawSpi {
  uint8_t bits;
  static void dc(bool high) { digitalWrite(8, high); }
  static void put8(uint8_t v) { simRawByte(v); }
  static void put16(uint16_t v) { simRawByte(v >> 8); simRawByte(v & 0xFF); }
  static void drain() {}
  void begin() { bits = 0; }
  void setBits(uint8_t b) { bits = b; }
  void end() { bits = 0; }
};
#endif

#if defined(ARDUINO_ARCH_ZEPHYR) && !defined(UI_SIM)
#define HAVE_SPI16 1
// Reads the Zephyr device out of the Arduino SPI object (protected member).
struct SpiPeek : public arduino::ZephyrSPI {
  static const struct device *dev(arduino::ZephyrSPI &s) { return static_cast<SpiPeek &>(s).spi_dev; }
};
#endif

class FastTFT : public DIYables_ST7789_SPI {
public:
  using DIYables_ST7789_SPI::DIYables_ST7789_SPI;
  bool spi16 = false;
  bool fast = false;

  void frameRate(uint8_t frctrl2) {             // through the driver, before beginFast()
    startWrite(); writeCommand(0xC6); writeData8(frctrl2); endWrite();
  }

  // After begin() and setRotation(): from here on drawing bypasses the driver.
  void beginFast(bool enable) {
#ifdef HAVE_FAST_SPI
    fast = enable;
#endif
  }

  void startWrite() override {
#ifdef HAVE_FAST_SPI
    if (fast) {
      if (depth++ == 0) { DIYables_ST7789_SPI::startWrite(); raw.begin(); }
      return;
    }
#endif
    DIYables_ST7789_SPI::startWrite();
  }
  void endWrite() override {
#ifdef HAVE_FAST_SPI
    if (fast) {
      if (depth > 0 && --depth == 0) { raw.end(); DIYables_ST7789_SPI::endWrite(); }
      return;
    }
#endif
    DIYables_ST7789_SPI::endWrite();
  }

  void begin16(bool enable, uint32_t freq) {
#ifdef HAVE_SPI16
    dev = SpiPeek::dev(SPI);
    memset(&cfg16, 0, sizeof(cfg16));
    cfg16.frequency = freq;
    cfg16.operation = SPI_OP_MODE_MASTER | SPI_TRANSFER_MSB | SPI_WORD_SET(16) | SPI_HOLD_ON_CS;
    spi16 = enable && dev != nullptr;
#endif
  }

  void window(int16_t x0, int16_t y0, int16_t x1, int16_t y1) {
#ifdef HAVE_FAST_SPI
    if (fast) {
      rawCmd(0x2A);
      RawSpi::put8(x0 >> 8); RawSpi::put8(x0); RawSpi::put8(x1 >> 8); RawSpi::put8(x1);
      rawCmd(0x2B);
      RawSpi::put8(y0 >> 8); RawSpi::put8(y0); RawSpi::put8(y1 >> 8); RawSpi::put8(y1);
      rawCmd(0x2C);                              // DC stays high: pixels follow
      return;
    }
#endif
    uint8_t b[4];
    writeCommand(0x2A);
    b[0] = x0 >> 8; b[1] = x0; b[2] = x1 >> 8; b[3] = x1;
    spiWriteBlock(b, 4);
    writeCommand(0x2B);
    b[0] = y0 >> 8; b[1] = y0; b[2] = y1 >> 8; b[3] = y1;
    spiWriteBlock(b, 4);
    writeCommand(0x2C);
  }

  // Pixels in native RGB565 order. The buffer may be modified.
  void sendPixels(uint16_t *px, size_t n) {
#ifdef HAVE_FAST_SPI
    if (fast) {
      raw.setBits(16);
      for (size_t i = 0; i < n; i++) RawSpi::put16(px[i]);
      return;
    }
#endif
#ifdef HAVE_SPI16
    if (spi16) {
      struct spi_buf b = {.buf = px, .len = n * 2};
      struct spi_buf_set set = {.buffers = &b, .count = 1};
      spi_write(dev, &cfg16, &set);
      return;
    }
#endif
    uint8_t *p = (uint8_t *)px;                  // 8-bit: big-endian bytes
    for (size_t i = 0; i < n; i++) { uint16_t c = px[i]; p[2 * i] = c >> 8; p[2 * i + 1] = c & 0xFF; }
    while (n) {
      size_t k = n > 2048 ? 2048 : n;
      spiWriteBlock(p, k * 2);
      p += k * 2;
      n -= k;
    }
  }

  void writePixel(int16_t x, int16_t y, uint16_t c) override {
    if (x < 0 || y < 0 || x >= width() || y >= height()) return;
    window(x, y, x, y);
    sendPixels(&c, 1);
  }
  void drawPixel(int16_t x, int16_t y, uint16_t c) override {
    startWrite(); writePixel(x, y, c); endWrite();
  }
  void writeFillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t c) override {
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > width()) w = width() - x;
    if (y + h > height()) h = height() - y;
    if (w <= 0 || h <= 0) return;
    window(x, y, x + w - 1, y + h - 1);
    fillColor(c, (uint32_t)w * h);
  }
  void fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t c) override {
    startWrite(); writeFillRect(x, y, w, h, c); endWrite();
  }

protected:
  void fillColor(uint16_t c, uint32_t count) override {
#ifdef HAVE_FAST_SPI
    if (fast) {
      raw.setBits(16);
      while (count--) RawSpi::put16(c);
      return;
    }
#endif
    static uint16_t buf[1024];
    while (count) {
      uint32_t n = count > 1024 ? 1024 : count;
      for (uint32_t i = 0; i < n; i++) buf[i] = c;   // refilled: the 8-bit path swaps it
      sendPixels(buf, n);
      count -= n;
    }
  }

private:
#ifdef HAVE_FAST_SPI
  RawSpi raw = {};
  int depth = 0;                                 // nested startWrite()s
  void rawCmd(uint8_t c) {
    raw.setBits(8);
    RawSpi::drain();                                  // the previous bytes are out
    RawSpi::dc(false);
    RawSpi::put8(c);
    RawSpi::drain();
    RawSpi::dc(true);
  }
#endif
#ifdef HAVE_SPI16
  const struct device *dev = nullptr;
  struct spi_config cfg16;
#endif
};

// ---- Types (declared before any function, see the Arduino builder) ------
struct Track {
  const char *artist, *title, *album;
  int16_t year, dur;
  uint8_t no, of;
};
struct Station { const char *name, *sub, *fmt; };
struct Album { const char *artist, *name; int16_t year; };
struct Level { uint8_t id; int ctx; int cursor; int total; char title[40]; int top; };   // total -1 = not known yet; top = first row on screen
struct InItem { int8_t kind; int list, ctx, index, total; char text[68]; };     // kind 0 page, 1 item
struct RainCol { int16_t head; uint8_t len, period, phase; };
struct Marquee { bool on; int x, y, w, h, padY; uint8_t size; int maxOff, off; uint8_t phase; unsigned long at; };
struct NowInfo {
  char artist[48], title[72], album[56], fmt[16], src[8];
  int year, no, of, dur;
  bool radio;
};

enum { L_ROOT, L_QUEUE, L_ARTISTS, L_ARTIST_ALBUMS, L_ALBUMS, L_RADIO, L_CD, L_USB, L_SETTINGS, L_FM,
       L_LIBRARY };
enum { V_NOW, V_SPECTRUM, V_VU, V_EYE };

// ---- Menu ----------------------------------------------------------------
// List ids, shared with Python: 1 queue, 2 artists, 3 an artist's albums,
// 4 albums, 5 radio, 6 CD, 7 USB, 9 FM, 10 library. The top level (0) and Settings (8)
// are drawn by the sketch itself.
const char *const ROOT_ITEMS[] = {"Queue", "Library", "Radio", "FM", "CD", "USB", "Settings"};
const uint8_t ROOT_LISTS[] = {L_QUEUE, L_LIBRARY, L_RADIO, L_FM, L_CD, L_USB, L_SETTINGS};
// Library (10, from Python): Albums, Artists, Update library.
const int LIB_UPDATE = 2;
const int ROOT_N = sizeof(ROOT_LISTS) / sizeof(ROOT_LISTS[0]);
// Devices Python reports with dev(mask); a root item whose device is missing
// is drawn dim and only shows a hint.
const int DEV_CD = 1, DEV_USB = 2, DEV_FM = 4;

// ---- Display, colours ----------------------------------------------------
FastTFT tft(240, 320, TFT_CS, TFT_DC, TFT_RST);

#define RGB(r, g, b) DIYables_TFT_SPI::colorRGB(r, g, b)
const uint16_t BLACK = 0;
const uint16_t VFD   = RGB(0, 255, 120);
const uint16_t MUTED = RGB(0, 153, 72);
const uint16_t DIM   = RGB(0, 46, 22);
const uint16_t LINE  = RGB(0, 64, 30);
const uint16_t AMB   = RGB(255, 170, 40);
const uint16_t RED   = RGB(250, 60, 40);
const uint16_t GRN   = RGB(60, 230, 40);
const uint16_t YEL   = RGB(250, 220, 40);
const uint16_t DGRN  = RGB(10, 45, 8);
const uint16_t DYEL  = RGB(50, 44, 8);
const uint16_t DRED  = RGB(55, 12, 8);
const uint16_t PANEL = RGB(24, 17, 6);
const uint16_t NEEDLE = RGB(240, 225, 200);
const uint16_t PIVOT = RGB(80, 62, 34);
const uint16_t EYE_G = RGB(150, 255, 30);
const uint16_t EYE_D = RGB(22, 34, 6);
const uint16_t EYE_RIM = RGB(30, 44, 10);
const uint16_t EYE_HUB = RGB(10, 14, 4);
// Rain shades: 0 empty, 1..7 the trail from dark to bright, 8 the head.
const uint16_t MX_SHADE[9] = {
  RGB(0, 0, 0), RGB(0, 40, 18), RGB(0, 62, 28), RGB(0, 88, 40), RGB(0, 118, 55),
  RGB(0, 152, 72), RGB(0, 195, 92), RGB(0, 255, 120), RGB(190, 255, 210),
};
const uint8_t MX_HEAD = 8;
const unsigned long RAIN_TICK_MS = 16;   // the rain's clock: ~60 ticks a second
const uint16_t EYE_DOT = RGB(90, 140, 20);

// ---- Layout --------------------------------------------------------------
const int HEAD_H = 21;           // header 0..20, line at 21
const int CONTENT_Y = 22;        // content 22..195
const int CONTENT_H = 174;
const int FOOT_LINE = 196;       // footer below
const int VOL_SEGS = 25, VOL_X = 48, VOL_Y = 212, VOL_SW = 9;
const int ROWS = 8, ROW_Y0 = 24, ROW_H = 21, ROW_W = 306;

// ---- State ---------------------------------------------------------------
NowInfo now;
int curSong = -1;                // queue position of the current song, from MPD
bool playing = false;
int mpdState = 0;                // 0 stop, 1 play, 2 pause, 3 play without sound yet
bool rptOn = false, rndOn = false;
int elapsed = 0;
unsigned long tickAt = 0;
int volume = 0;
bool volKnown = false;           // false: MPD has no mixer (sound card unplugged) -> "VOL --"
unsigned long volLocalAt = 0;    // last volume change made with the knob
int clockBase = -1;              // minutes since midnight from Python, -1 = unknown
unsigned long clockAt = 0;
unsigned long levelsAt = 0;
// lv message: 32 TFT bands, VU left, VU right, 13 matrix bands (each 0..255)
const int TFT_BANDS = 32;
const int LV_BYTES = TFT_BANDS + 2 + 13;

// Inbox: written by the Bridge thread, read by loop()
struct InTrack { char src[8], fmt[16], artist[48], title[72], album[56]; int year, no, of, dur, radio; };
InTrack inTrack;
volatile bool inTrackNew = false;
int inSt[6];
volatile bool inStNew = false;
uint8_t inLv[LV_BYTES];
volatile bool inLvNew = false;
volatile int inClk = -1;
volatile int inDev = -1;
uint8_t inCfg[S_COUNT + 1];             // cfg: the settings, then the last view
volatile bool inCfgNew = false;
int devMask = DEV_CD | DEV_USB | DEV_FM;   // until Python says otherwise
const int INQ = 40;              // a page is 9 messages; a prefetch can add another 9
InItem inQ[INQ];                 // menu page/item messages, a small ring buffer
volatile uint8_t inQHead = 0, inQTail = 0;
// Menu rows received from Python, kept by index (slot = index % ROW_CACHE).
const int ROW_CACHE = 32;
char rowText[ROW_CACHE][68];
int rowIdx[ROW_CACHE];           // which list index a slot holds, -1 = none
int reqStart[4];                 // pages asked for recently (start index)...
unsigned long reqAt[4];          // ...and when, so they aren't asked for again
uint8_t reqNext = 0;
// Cursor bar sliding between rows: drawn at barY (pixel y), heading for barTo.
int barY = -1, barTo = 0;
unsigned long barStepAt = 0;
Arduino_LED_Matrix matrix;
int view = V_NOW;
bool inMenu = false;
Level st[4];
int depth = 0;
int rowW[ROWS];
unsigned long toastUntil = 0;
int volSegsShown = -1;
int progPx = -1;
int clockShown = -1;
unsigned long lastFrame = 0;
bool onBlack = false;            // drawing on a cleared area: text boxes only as wide as the text

// Animation state
float lv[TFT_BANDS], lvL, lvR;
const int MAT_COLS = 13, MAT_ROWS = 8;
float matLv[MAT_COLS];               // targets from Python, 0..1
float matH[MAT_COLS], matPk[MAT_COLS];   // bar and peak heights in rows
unsigned long matPkAt[MAT_COLS], matAt = 0;
uint8_t matShown[MAT_COLS * MAT_ROWS];
float barH[TFT_BANDS], pkH[TFT_BANDS], pkA[TFT_BANDS];   // bar, peak (segments), peak brightness 0..1
unsigned long pkAt[TFT_BANDS];                          // when each peak was last pushed up
uint32_t segMask[TFT_BANDS];                            // bar segments lit on screen
int8_t pkSeg[TFT_BANDS];                                // peak segment on screen, -1 none
uint16_t pkCol[TFT_BANDS];                              // ...and its colour
float vuV[2], vuShown[2];
float eyeV;
int shK;
uint32_t rng = 0x12345678;

// Idle screen (digital rain)
const int MX_COLS = 26, MX_ROWS = 15, MX_CW = 12, MX_CH = 16, MX_X0 = 4;
bool idle = false;
bool swallowRelease = false;
unsigned long pausedSince = 0, lastInputAt = 0, rainFrameAt = 0;
RainCol rain[MX_COLS];
uint8_t mxGlyph[MX_ROWS][MX_COLS];
uint8_t mxLevel[MX_ROWS][MX_COLS];   // shade, see MX_SHADE

// Text renderer buffer: one strip of pixels
uint16_t pbuf[8192];

// ---- Input (interrupt driven) --------------------------------------------
const int8_t QUAD[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};
volatile uint8_t encState = 0;
uint8_t encRest = 3;                       // A/B levels when the knob sits in a detent
volatile int8_t qN = 0, qP = 0;            // edges since the last detent: plain / pressed
volatile int16_t detN = 0, detP = 0;       // whole clicks not yet handled
volatile bool pushDown = false, k0Down = false, turnedP = false;
volatile uint32_t pushEdgeAt = 0, k0EdgeAt = 0, pushPressAt = 0, pushReleaseAt = 0;
volatile uint16_t pushPresses = 0, pushReleases = 0, k0Presses = 0;

// Edges -> clicks, rounded to the nearest whole click.
int8_t clicksOf(int8_t q) {
  const int8_t h = STEPS_PER_DETENT / 2;
  return q >= 0 ? (q + h) / STEPS_PER_DETENT : -((-q + h) / STEPS_PER_DETENT);
}

// Edges are counted between detents, and the count is settled each time the
// knob comes to rest in a detent. A missed edge (contact bounce) then can't
// pile up: the next detent re-aligns the count.
void encoderISR() {
  encState = ((encState << 2) | (digitalRead(PIN_A) << 1) | digitalRead(PIN_B)) & 0x0F;
  int8_t d = QUAD[encState];
  if (REVERSE) d = -d;
  bool rest = (encState & 3) == encRest;
  if (pushDown) {                  // turning with the button held
    qP += d;
    if (rest) { int8_t c = clicksOf(qP); if (c) { detP += c; turnedP = true; } qP = 0; }
  } else {
    qN += d;
    if (rest) { detN += clicksOf(qN); qN = 0; }
  }
}

// Also called from loop(): catches anything an interrupt missed.
void pushISR() {
  uint32_t t = millis();
  bool down = !digitalRead(PIN_PUSH);
  if (down == pushDown || t - pushEdgeAt < DEBOUNCE_MS) return;
  pushEdgeAt = t;
  pushDown = down;
  if (down) { pushPressAt = t; turnedP = false; qP = 0; pushPresses++; }
  else      { pushReleaseAt = t; pushReleases++; }
}

void k0ISR() {
  uint32_t t = millis();
  bool down = !digitalRead(PIN_K0);
  if (down == k0Down || t - k0EdgeAt < DEBOUNCE_MS) return;
  k0EdgeAt = t;
  k0Down = down;
  if (down) k0Presses++;
}

// ---- Small helpers -------------------------------------------------------
int imin(int a, int b) { return a < b ? a : b; }
int imax(int a, int b) { return a > b ? a : b; }
float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }
// Colour between a (t = 0) and b (t = 1), in RGB565.
uint16_t mix565(uint16_t a, uint16_t b, float t) {
  if (t <= 0) return a;
  if (t >= 1) return b;
  int ra = a >> 11, ga = (a >> 5) & 63, ba = a & 31, rb = b >> 11, gb = (b >> 5) & 63, bb = b & 31;
  int rr = ra + (int)lroundf((rb - ra) * t), gg = ga + (int)lroundf((gb - ga) * t), b2 = ba + (int)lroundf((bb - ba) * t);
  return (uint16_t)((rr << 11) | (gg << 5) | b2);
}
float frand() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return (rng & 0xFFFF) / 65535.0f; }

// ---- UTF-8 text (Latin + Cyrillic) ----
// Characters in a UTF-8 string (continuation bytes are not counted).
int u8len(const char *s) {
  int n = 0;
  for (; *s; s++) if (((uint8_t)*s & 0xC0) != 0x80) n++;
  return n;
}

// Decodes UTF-8 into glyph pointers; returns the number of characters.
// ASCII and Cyrillic (А..я, Ё, ё) have glyphs, anything else shows as '?'.
int decodeGlyphs(const char *s, const uint8_t **out, int max) {
  const uint8_t *p = (const uint8_t *)s;
  int n = 0;
  while (*p && n < max) {
    uint32_t c = *p++;
    if (c >= 0xC0 && c < 0xE0 && (*p & 0xC0) == 0x80) c = ((c & 0x1F) << 6) | (*p++ & 0x3F);
    else if (c >= 0x80) { while ((*p & 0xC0) == 0x80) p++; c = '?'; }
    if (c < 0x80) out[n++] = &FONT5X7[c * 5];
    else if (c >= 0x410 && c < 0x450) out[n++] = &FONT5X7_CYR[(c - 0x410) * 5];
    else if (c == 0x401) out[n++] = &FONT5X7_CYR[64 * 5];
    else if (c == 0x451) out[n++] = &FONT5X7_CYR[65 * 5];
    else out[n++] = &FONT5X7['?' * 5];
  }
  return n;
}

// Upper case for Latin and Cyrillic, UTF-8 in and out.
void upper(const char *s, char *out, size_t n) {
  const uint8_t *p = (const uint8_t *)s;
  size_t i = 0;
  while (*p && i + 2 < n) {
    uint8_t a = *p++;
    if (a == 0xD0 && *p >= 0xB0 && *p <= 0xBF) { out[i++] = 0xD0; out[i++] = *p++ - 0x20; }      // а..п
    else if (a == 0xD1 && *p >= 0x80 && *p <= 0x8F) { out[i++] = 0xD0; out[i++] = *p++ + 0x20; } // р..я
    else if (a == 0xD1 && *p == 0x91) { out[i++] = 0xD0; out[i++] = 0x81; p++; }                  // ё
    else out[i++] = a < 0x80 ? toupper(a) : a;
  }
  out[i] = 0;
}

void fmtTime(int sec, char *out, size_t n) {
  snprintf(out, n, "%d:%02d", sec / 60, sec % 60);
}

// Split s into two lines of at most n characters, breaking at a space.
void wrap2(const char *s, int n, char *l1, char *l2, size_t cap) {
  if (u8len(s) <= n) { snprintf(l1, cap, "%s", s); l2[0] = 0; return; }
  int chars = 0, cut = 0, atN = 0;           // byte offsets
  for (int i = 0; s[i]; i++) {
    if (((uint8_t)s[i] & 0xC0) == 0x80) continue;
    if (chars == n) { atN = i; if (s[i] == ' ') cut = i; break; }
    if (s[i] == ' ') cut = i;
    chars++;
  }
  if (cut == 0) cut = atN;
  snprintf(l1, cap, "%.*s", cut, s);
  const char *rest = s + cut;
  while (*rest == ' ') rest++;
  snprintf(l2, cap, "%s", rest);
}

// ---- Text ----------------------------------------------------------------
// Draws a w x h box filled with bg, with the text at (padX, padY) inside it.
// The text is clipped to whole characters that fit. One SPI burst per strip.
// With `scroll` > 0 the text is shifted left by that many pixels and cut
// at the box edges mid-character (the marquee); otherwise only whole
// characters that fit are drawn.
void textBoxAt(int x, int y, int w, int h, int padX, int padY,
               const char *s, uint8_t size, uint16_t fg, uint16_t bg, int scroll) {
  if (w <= 0 || h <= 0) return;
  if (x + w > 320) w = 320 - x;
  if (y + h > 240) h = 240 - y;
  int cw = 6 * size;
  const uint8_t *gl[72];
  int len = decodeGlyphs(s, gl, 72);
  int fit = padX < w ? (w - padX) / cw : 0;
  if (scroll <= 0 && len > fit) len = fit;
  int stripRows = (int)(sizeof(pbuf) / sizeof(pbuf[0])) / w;

  tft.startWrite();
  tft.window(x, y, x + w - 1, y + h - 1);
  for (int row = 0; row < h; row += stripRows) {
    int n = imin(stripRows, h - row);
    uint16_t *p = pbuf;
    for (int r = row; r < row + n; r++) {
      int gy = r - padY;
      bool inY = gy >= 0 && gy < 8 * size;
      gy = inY ? gy / size : 0;
      for (int c = 0; c < w; c++) {
        bool on = false;
        if (inY) {
          int gx = c - padX + scroll;
          if (gx >= 0) {
            gx /= size;
            int ch = gx / 6, col = gx % 6;
            if (ch < len && col < 5)
              on = (gl[ch][col] >> gy) & 1;
          }
        }
        *p++ = on ? fg : bg;
      }
    }
    tft.sendPixels(pbuf, (size_t)n * w);
  }
  tft.endWrite();
}

void textBox(int x, int y, int w, int h, int padX, int padY,
             const char *s, uint8_t size, uint16_t fg, uint16_t bg) {
  textBoxAt(x, y, w, h, padX, padY, s, size, fg, bg, 0);
}

// Text exactly as wide as the box, starting at x.
void text(int x, int y, int w, const char *s, uint8_t size, uint16_t fg, uint16_t bg) {
  textBox(x, y, w, 8 * size, 0, 0, s, size, fg, bg);
}

// Right-aligned: text ends `margin` px before the box's right edge.
void textR(int x, int y, int w, int h, int padY, int margin,
           const char *s, uint8_t size, uint16_t fg, uint16_t bg) {
  int pad = imax(0, w - margin - u8len(s) * 6 * size);
  textBox(x, y, w, h, pad, padY, s, size, fg, bg);
}

// Box width for a text line: the full width when replacing older text,
// just the text itself when the area is known to be black already.
int fitW(int full, int padX, const char *s, uint8_t size) {
  return onBlack ? imin(full, padX + u8len(s) * 6 * size) : full;
}

void eraseText(int x, int y, int h, int padX, const char *s, uint8_t size, int maxW) {
  int w = imin(maxW, padX + u8len(s) * 6 * size);
  if (w > 0) tft.fillRect(x, y, w, h, BLACK);
}

void showMs(unsigned long ms) {
  if (!SHOW_MS) return;
  char b[10];
  snprintf(b, sizeof(b), "%lums", ms);
  textR(276, 230, 44, 8, 0, 2, b, 1, MUTED, BLACK);
}

// ---- Header and footer (views) -------------------------------------------
void headerLeft() {
  char b[16];
  snprintf(b, sizeof(b), "%s %s", now.src, playing ? "\x10" : mpdState == 2 ? "||" : "--");
  textBox(0, 0, 106, HEAD_H, 6, 3, b, 2, VFD, BLACK);
}

// Minutes since midnight, counted on from the last time Python sent it.
int clockNow() {
  if (clockBase < 0) return -1;
  return (clockBase + (millis() - clockAt) / 60000) % (24 * 60);
}

void headerClock() {
  int m = clockNow();
  clockShown = m;
  char b[8];
  if (m < 0) snprintf(b, sizeof(b), "--:--");
  else snprintf(b, sizeof(b), "%02d:%02d", m / 60, m % 60);
  textBox(106, 0, 74, HEAD_H, 7, 3, b, 2, MUTED, BLACK);
}

void headerRight() {
  textR(180, 0, 140, HEAD_H, 3, 4, now.fmt, 2, VFD, BLACK);
}

void drawHeader() {
  headerLeft();
  headerClock();
  headerRight();
  tft.fillRect(0, HEAD_H, 320, 1, LINE);
}

void drawVolume() {
  int lit = volKnown ? (volume * VOL_SEGS + 50) / 100 : 0;
  int from = 0, to = VOL_SEGS;
  if (volSegsShown >= 0) { from = imin(lit, volSegsShown); to = imax(lit, volSegsShown); }
  for (int i = from; i < to; i++)
    tft.fillRect(VOL_X + i * VOL_SW, VOL_Y, VOL_SW - 3, 12, i < lit ? VFD : DIM);
  volSegsShown = lit;
  char b[8];
  if (volKnown) snprintf(b, sizeof(b), "%3d", volume);
  else snprintf(b, sizeof(b), " --");
  textBox(278, 210, 42, 16, 2, 0, b, 2, volKnown ? VFD : MUTED, BLACK);
}

void drawFooter() {
  tft.fillRect(0, FOOT_LINE, 320, 1, LINE);
  textBox(0, 210, 44, 16, 4, 0, "VOL", 2, MUTED, BLACK);
  volSegsShown = -1;
  drawVolume();
}

void clearContent() {
  tft.fillRect(0, CONTENT_Y, 320, CONTENT_H, BLACK);
}

// Progress bar, only the changed part unless `full`.
void drawProgress(int x, int y, int w, bool full) {
  int px = now.dur > 0 ? (long)imin(elapsed, now.dur) * w / now.dur : 0;
  if (full || progPx < 0) {
    if (px > 0) tft.fillRect(x, y, px, 4, VFD);
    tft.fillRect(x + px, y, w - px, 4, DIM);
  } else if (px > progPx) {
    tft.fillRect(x + progPx, y, px - progPx, 4, VFD);
  } else if (px < progPx) {
    tft.fillRect(x + px, y, progPx - px, 4, DIM);
  }
  progPx = px;
}

// ---- View 1: Now playing -------------------------------------------------
void nowState() {
  textBox(0, 122, 200, 20, 8, 2,
          playing ? "\x10 PLAYING" : mpdState == 2 ? "|| PAUSED" : "-- STOPPED", 2, VFD, BLACK);
  char b[24];
  if (now.radio) snprintf(b, sizeof(b), "LIVE");
  else snprintf(b, sizeof(b), "RPT %s  RND %s", rptOn ? "on " : "off", rndOn ? "on " : "off");
  textR(200, 122, 120, 20, 7, 8, b, 1, MUTED, BLACK);
}

void nowTime(bool full) {
  char a[12], b[12];
  fmtTime(elapsed, a, sizeof(a));
  textBox(0, 162, 160, 16, 8, 0, a, 2, MUTED, BLACK);
  if (full) {
    if (now.dur > 0) fmtTime(now.dur, b, sizeof(b)); else snprintf(b, sizeof(b), "LIVE");
    textR(160, 162, 160, 16, 0, 8, b, 2, MUTED, BLACK);
  }
  drawProgress(8, 152, 304, full);
}

void nowMeta(char *b, size_t n) {
  char y[8] = "", t[16] = "";
  if (now.radio) { snprintf(b, n, strcmp(now.src, "FM") ? "internet radio" : "FM radio"); return; }
  if (now.year > 0) snprintf(y, sizeof(y), "%d   ", now.year);
  if (now.no > 0 && now.of > 0) snprintf(t, sizeof(t), "track %d/%d", now.no, now.of);
  else if (now.no > 0) snprintf(t, sizeof(t), "track %d", now.no);
  snprintf(b, n, "%s%s", y, t);
}

void nowStatic() {
  char b[64];
  upper(now.artist, b, sizeof(b));
  textBox(0, 26, fitW(320, 8, b, 2), 18, 8, 1, b, 2, MUTED, BLACK);
  textBox(0, 46, fitW(320, 8, now.title, 3), 28, 8, 2, now.title, 3, VFD, BLACK);
  textBox(0, 76, fitW(320, 8, now.album, 2), 18, 8, 1, now.album, 2, VFD, BLACK);
  nowMeta(b, sizeof(b));
  textBox(0, 96, fitW(320, 8, b, 2), 18, 8, 1, b, 2, MUTED, BLACK);
  nowState();
  progPx = -1;
  nowTime(true);
}

// ---- View 2: Spectrum ----------------------------------------------------
// 32 (or 16) bars of 16 segments, 31 Hz .. 16 kHz. A peak segment holds for
// a moment above its bar, then fades out where it is (a peak-hold display),
// or falls (Settings > Peaks). 16 bars: the 32 bands in pairs.
const int SP_SEGS = 16, SP_TOP = 28, SP_SH = 9;
int SP_BARS = 32, SP_X0 = 16, SP_BW = 9, SP_GAP = 2;     // set by specMode()
const unsigned long SP_PEAK_HOLD_MS = 600, SP_PEAK_FADE_MS = 450;

uint16_t segLit(int s) { return s < 11 ? GRN : s < 14 ? YEL : RED; }
uint16_t segDim(int s) { return s < 11 ? DGRN : s < 14 ? DYEL : DRED; }

void specSegC(int b, int s, uint16_t c) {
  tft.fillRect(SP_X0 + b * SP_BW, SP_TOP + (SP_SEGS - 1 - s) * SP_SH, SP_BW - SP_GAP, SP_SH - 2, c);
}
void specSeg(int b, int s, bool lit) { specSegC(b, s, lit ? segLit(s) : segDim(s)); }

void specStatic() {
  for (int b = 0; b < SP_BARS; b++) {
    for (int s = 0; s < SP_SEGS; s++) specSeg(b, s, false);
    barH[b] = pkH[b] = pkA[b] = 0;
    pkAt[b] = 0;
    segMask[b] = 0;
    pkSeg[b] = -1;
  }
  struct Lbl { int bar; const char *t; };
  static const Lbl l32[] = {
    {0, "31"}, {3, "63"}, {7, "125"}, {10, "250"}, {14, "500"},
    {17, "1k"}, {21, "2k"}, {24, "4k"}, {28, "8k"}, {31, "16k"},
  };
  static const Lbl l16[] = {
    {0, "31"}, {2, "70"}, {4, "160"}, {6, "380"}, {8, "870"},
    {10, "2k"}, {12, "4.5k"}, {15, "16k"},
  };
  const Lbl *labels = SP_BARS == 32 ? l32 : l16;
  int nl = SP_BARS == 32 ? 10 : 8;
  for (int i = 0; i < nl; i++) {
    const Lbl &l = labels[i];
    int w = strlen(l.t) * 6;
    int cx = SP_X0 + l.bar * SP_BW + (SP_BW - SP_GAP) / 2;
    int x = imax(0, imin(320 - w, cx - w / 2));
    text(x, SP_TOP + SP_SEGS * SP_SH + 4, w, l.t, 1, MUTED, BLACK);
  }
}

// The motion constants below were tuned at 30 fps (one frame = 33 ms). These
// rescale them to FRAME_MS, so a faster frame rate is smoother, not faster.
const float FRAME_K = FRAME_MS / 33.0f;
// Per-frame share of the way to the target (exponential smoothing).
float easeK(float a) { return 1 - powf(1 - a, FRAME_K); }

// 32 bars, or 16 (the bands in pairs): geometry and labels as before.
void specMode(bool bars32) {
  SP_BARS = bars32 ? 32 : 16;
  SP_X0 = bars32 ? 16 : 8;
  SP_BW = bars32 ? 9 : 19;
  SP_GAP = bars32 ? 2 : 3;
}

void specFrame() {
  static const float fall = 0.7f * FRAME_K, pkFall = 0.3f * FRAME_K;
  unsigned long t = millis();
  for (int b = 0; b < SP_BARS; b++) {
    float level = SP_BARS == 32 ? lv[b] : fmaxf(lv[2 * b], lv[2 * b + 1]);
    float target = level * SP_SEGS;
    barH[b] = fmaxf(target, barH[b] - fall);
    if (barH[b] >= pkH[b]) { pkH[b] = barH[b]; pkAt[b] = t; pkA[b] = 1; }
    else if (t - pkAt[b] > SP_PEAK_HOLD_MS) {
      if (spFall) pkH[b] = fmaxf(pkH[b] - pkFall, 0);       // drops, lit
      else {
        pkA[b] = 1 - (float)(t - pkAt[b] - SP_PEAK_HOLD_MS) / SP_PEAK_FADE_MS;
        if (pkA[b] <= 0) { pkA[b] = 0; pkH[b] = barH[b]; }  // gone: the next peak starts from the bar
      }
    }
    int h = (int)lroundf(barH[b]), p = (int)lroundf(pkH[b]);
    // The bar's segments: only the ones that change.
    uint32_t m = h > 0 ? (1UL << h) - 1 : 0;
    int ps = (p > h && p > 0 && pkA[b] > 0) ? p - 1 : -1;     // peak segment, above the bar
    uint32_t shown = segMask[b];
    if (pkSeg[b] >= 0) shown &= ~(1UL << pkSeg[b]);         // the old peak is redrawn below
    uint32_t diff = (m ^ shown) & ~(ps >= 0 ? 1UL << ps : 0);
    for (int s = 0; s < SP_SEGS; s++)
      if (diff & (1UL << s)) specSeg(b, s, m & (1UL << s));
    // The peak: a lit segment fading to the dark one.
    uint16_t pc = ps >= 0 ? mix565(segDim(ps), segLit(ps), pkA[b]) : 0;
    if (pkSeg[b] >= 0 && pkSeg[b] != ps && !(m & (1UL << pkSeg[b])))
      specSeg(b, pkSeg[b], false);                           // where the peak was
    if (ps >= 0 && (ps != pkSeg[b] || pc != pkCol[b])) specSegC(b, ps, pc);
    pkSeg[b] = ps; pkCol[b] = pc;
    segMask[b] = m;
  }
}

// ---- View 3: VU meters ---------------------------------------------------
const int VU_W = 148, VU_H = 118, VU_Y0 = 26, VU_R = 78;
int vuX0(int i) { return 8 + i * 156; }
int vuCx(int i) { return vuX0(i) + VU_W / 2; }
const int VU_CY = VU_Y0 + VU_H - 12;
const float VU_MIN = -45, VU_MAX = 45;

void vuLine(int i, float deg, int r0, int r1, uint16_t c) {
  float a = deg * (float)M_PI / 180;
  int cx = vuCx(i);
  int x0 = lroundf(cx + r0 * sinf(a)), y0 = lroundf(VU_CY - r0 * cosf(a));
  int x1 = lroundf(cx + r1 * sinf(a)), y1 = lroundf(VU_CY - r1 * cosf(a));
  tft.drawLine(x0, y0, x1, y1, c);
  tft.drawLine(x0 + 1, y0, x1 + 1, y1, c);
}

const char *vuLines(char *b, size_t n) {
  snprintf(b, n, "%s", now.artist[0] ? now.artist : now.album);
  return now.title;
}

void vuText() {
  char b[64];
  const char *a = vuLines(b, sizeof(b));
  textBox(0, 152, fitW(320, 8, a, 2), 18, 8, 1, a, 2, VFD, BLACK);
  textBox(0, 172, fitW(320, 8, b, 2), 18, 8, 1, b, 2, MUTED, BLACK);
}

void vuStatic() {
  struct { int k; const char *t; } marks[] = {{0, "-20"}, {4, "-10"}, {8, "-5"}, {13, "0"}, {20, "+3"}};
  for (int i = 0; i < 2; i++) {
    int x0 = vuX0(i), cx = vuCx(i);
    tft.fillRoundRect(x0, VU_Y0, VU_W, VU_H, 6, PANEL);
    for (int k = 0; k <= 20; k++)
      vuLine(i, VU_MIN + k * 4.5f, VU_R - (k % 2 ? 5 : 9), VU_R, k > 13 ? RED : AMB);
    for (auto &m : marks) {
      float a = (VU_MIN + m.k * 4.5f) * (float)M_PI / 180;
      int w = strlen(m.t) * 6;
      int x = lroundf(cx + (VU_R + 10) * sinf(a)) - w / 2;
      int y = lroundf(VU_CY - (VU_R + 10) * cosf(a)) - 4;
      text(x, y, w, m.t, 1, m.k > 13 ? RED : AMB, PANEL);
    }
    text(x0 + 8, VU_Y0 + VU_H - 22, 12, i ? "R" : "L", 2, AMB, PANEL);
    tft.fillCircle(cx, VU_CY, 5, PIVOT);
    vuV[i] = 0;
    vuShown[i] = VU_MIN;
    vuLine(i, VU_MIN, 8, VU_R - 12, NEEDLE);
  }
  vuText();
}

void vuFrame() {
  float target[2] = {lvL, lvR};
  for (int i = 0; i < 2; i++) {
    float t = clampf(target[i], 0, 1);
    static const float up = easeK(0.30f), down = easeK(0.10f);
    vuV[i] += (t - vuV[i]) * (t > vuV[i] ? up : down);
    float a = VU_MIN + vuV[i] * (VU_MAX - VU_MIN);
    if (fabsf(a - vuShown[i]) < 0.8f) continue;
    vuLine(i, vuShown[i], 8, VU_R - 12, PANEL);
    vuLine(i, a, 8, VU_R - 12, NEEDLE);
    vuShown[i] = a;
  }
}

// ---- View 4: Magic eye ---------------------------------------------------
const int EYE_CX = 82, EYE_CY = 110, EYE_R = 68, EYE_HUB_R = 20;
const int EYE_TX = 166, EYE_TW = 154;

// Paints the shadow (dark) or the glow (green) between steps k0..k1 on both
// sides of the top centre line; one step = 2 degrees. Only the ring between
// the hub and the rim is painted, so the hub and its dot are never touched.
// Each piece is at most 10 degrees (the chord stays within 0.3 px of the
// circle) and overlaps 1 degree into the area that already has its colour.
// A piece is drawn as 4 triangles (both diagonals), because Adafruit's
// triangles can leave hairline gaps along a shared edge.
void eyePoint(float deg, int r, int &x, int &y) {
  float a = deg * (float)M_PI / 180;
  x = lroundf(EYE_CX + r * sinf(a));
  y = lroundf(EYE_CY - r * cosf(a));
}

void eyeSector(int k0, int k1, uint16_t c) {
  bool dark = c == EYE_D;
  int ro = dark ? EYE_R + 1 : EYE_R, ri = EYE_HUB_R + 1;
  for (int k = k0; k < k1; k += 5) {
    int ke = imin(k + 5, k1);
    float d0 = k * 2 - (dark ? 1 : 0), d1 = ke * 2 + (dark ? 0 : 1);
    for (int side = -1; side <= 1; side += 2) {
      int ix0, iy0, ix1, iy1, ox0, oy0, ox1, oy1;
      eyePoint(side * d0, ri, ix0, iy0);
      eyePoint(side * d1, ri, ix1, iy1);
      eyePoint(side * d0, ro, ox0, oy0);
      eyePoint(side * d1, ro, ox1, oy1);
      tft.fillTriangle(ix0, iy0, ox0, oy0, ox1, oy1, c);
      tft.fillTriangle(ix0, iy0, ox1, oy1, ix1, iy1, c);
      tft.fillTriangle(ox0, oy0, ox1, oy1, ix1, iy1, c);
      tft.fillTriangle(ix0, iy0, ox0, oy0, ix1, iy1, c);
    }
  }
}

int eyeTargetK() {
  float half = 46 - clampf(eyeV, 0, 1) * 40;   // shadow half-angle, degrees
  return imax(3, imin(23, (int)lroundf(half / 2)));
}

// The title on the eye screen: one or two lines of 12; longer titles stay on
// one line and scroll (l1 = the whole title, l2 empty).
void eyeTitle(char *l1, char *l2, size_t cap) {
  wrap2(now.title, EYE_TW / 12, l1, l2, cap);
  if (u8len(l2) > EYE_TW / 12) { snprintf(l1, cap, "%s", now.title); l2[0] = 0; }
}

void eyeText() {
  char b[64], l1[80], l2[80];
  upper(now.artist, b, sizeof(b));
  textBox(EYE_TX, 32, fitW(EYE_TW, 0, b, 1), 10, 0, 1, b, 1, MUTED, BLACK);
  eyeTitle(l1, l2, sizeof(l1));
  textBox(EYE_TX, 46, fitW(EYE_TW, 0, l1, 2), 18, 0, 1, l1, 2, VFD, BLACK);
  textBox(EYE_TX, 64, fitW(EYE_TW, 0, l2, 2), 18, 0, 1, l2, 2, VFD, BLACK);
  wrap2(now.album, EYE_TW / 6, l1, l2, sizeof(l1));
  textBox(EYE_TX, 88, fitW(EYE_TW, 0, l1, 1), 10, 0, 1, l1, 1, VFD, BLACK);
  textBox(EYE_TX, 98, fitW(EYE_TW, 0, l2, 1), 10, 0, 1, l2, 1, VFD, BLACK);
}

void eyeTime(bool full) {
  char a[12], b[12];
  fmtTime(elapsed, a, sizeof(a));
  textBox(EYE_TX, 142, 72, 16, 0, 0, a, 2, MUTED, BLACK);
  if (full) {
    if (now.dur > 0) fmtTime(now.dur, b, sizeof(b)); else snprintf(b, sizeof(b), "LIVE");
    textR(EYE_TX + 72, 142, EYE_TW - 72, 16, 0, 8, b, 2, MUTED, BLACK);
  }
  drawProgress(EYE_TX, 132, EYE_TW - 8, full);
}

void eyeStatic() {
  tft.fillCircle(EYE_CX, EYE_CY, EYE_R + 4, EYE_RIM);
  tft.fillCircle(EYE_CX, EYE_CY, EYE_R, EYE_G);
  eyeV = 0;
  shK = eyeTargetK();
  eyeSector(0, shK, EYE_D);
  tft.fillCircle(EYE_CX, EYE_CY, EYE_HUB_R + 1, EYE_HUB);  // drawn once, never covered
  tft.fillCircle(EYE_CX, EYE_CY, 9, EYE_DOT);
  eyeText();
  progPx = -1;
  eyeTime(true);
}

void eyeFrame() {
  float t = clampf((lvL + lvR) / 2, 0, 1);
  static const float up = easeK(0.35f), down = easeK(0.12f);
  eyeV += (t - eyeV) * (t > eyeV ? up : down);
  int k = eyeTargetK();
  if (k == shK) return;
  if (k < shK) eyeSector(k, shK, EYE_G);
  else         eyeSector(shK, k, EYE_D);
  shK = k;
}

// ---- LED matrix -----------------------------------------------------------
// 13 bars, bass on the left: jump up at once, fall smoothly; a peak dot holds
// for a moment, then falls. Driven by time, not by messages, so the bars keep
// falling evenly when the music stops. Called from loop(); with FAST_SPI the
// longest TFT redraw is ~50 ms, short enough not to show on the matrix.
void matrixStep() {
  unsigned long t = millis();
  if (t - matAt < MATRIX_MS) return;
  float dt = fminf((t - matAt) / 1000.0f, 0.1f);
  matAt = t;
  bool fresh = t - levelsAt <= 300;            // nothing new for a while: let it fall
  uint8_t frame[MAT_COLS * MAT_ROWS];
  for (int b = 0; b < MAT_COLS; b++) {
    float target = fresh ? matLv[b] * MAT_ROWS : 0;
    matH[b] = fmaxf(target, matH[b] - MAT_FALL * dt);
    if (matH[b] >= matPk[b]) { matPk[b] = matH[b]; matPkAt[b] = t; }
    else if (t - matPkAt[b] > MAT_PEAK_HOLD_MS) matPk[b] = fmaxf(matPk[b] - MAT_PEAK_FALL * dt, 0);
    int h = (int)lroundf(matH[b]), p = (int)lroundf(matPk[b]);
    for (int r = 0; r < MAT_ROWS; r++)             // row 0 is the top
      frame[r * MAT_COLS + b] = r >= MAT_ROWS - h ? matBarB
                              : (r == MAT_ROWS - p && p > h) ? matPeakB : 0;
  }
  if (memcmp(frame, matShown, sizeof(frame))) {
    memcpy(matShown, frame, sizeof(frame));
    matrix.draw(frame);
  }
}

// ---- Audio levels from Python ---------------------------------------------
// lv message: 16 spectrum bands + left + right, each 0..255. If nothing has
// arrived for a while (paused, stopped, Python busy), everything falls to 0.
void takeLevels() {
  if (millis() - levelsAt > 300) {
    for (int b = 0; b < TFT_BANDS; b++) lv[b] = 0;
    lvL = lvR = 0;
  }
}

// ---- Marquee: a long title swings left to its end and back ---------------
// Stands 2 s at each end, moves 1 px every 20 ms (~50 px/s). One step
// redraws just the glyph rows of the title.
//
// Drawn in vertical strips, right to left. The panel is a portrait one
// turned on its side, so it refreshes our picture column by column. A box
// sent row by row (top to bottom) would cross that refresh: the top of the
// letters already moved, the bottom not yet - a comb through the text.
// Strips sent along the refresh direction (right to left, found by trying
// both on the menu) leave at most one vertical seam.
const unsigned long MQ_HOLD_MS = 2000, MQ_STEP_MS = 20;
const int MQ_PX = 1;                     // 1 px every 20 ms: the same ~50 px/s, smoother
Marquee mq;

void marqueeSetup() {
  mq.on = false;
  if (inMenu || idle) return;
  int x, y, w, h, padY, size;
  if (view == V_NOW) { x = 8; y = 48; w = 304; h = 24; padY = 0; size = 3; }
  else if (view == V_EYE) {
    char l1[80], l2[80];
    eyeTitle(l1, l2, sizeof(l1));
    if (l2[0]) return;                         // fits on two lines
    x = EYE_TX; y = 47; w = EYE_TW; h = 16; padY = 0; size = 2;
  } else if (view == V_VU) { x = 8; y = 153; w = 312; h = 16; padY = 0; size = 2; }   // the static title runs to the screen edge
  else return;
  int textW = u8len(now.title) * 6 * size - size;   // the last glyph column is blank
  if (textW <= w) return;
  mq = {true, x, y, w, h, padY, (uint8_t)size, textW - w, 0, 0, millis()};
}

void marqueeDraw();

void marqueeStep() {
  if (!mq.on) return;
  unsigned long t = millis();
  if (mq.phase == 0 || mq.phase == 2) {        // standing at an end
    if (t - mq.at >= MQ_HOLD_MS) { mq.phase++; mq.at = t; }
    return;
  }
  if (t - mq.at < MQ_STEP_MS) return;
  mq.at = t;
  if (mq.phase == 1) { mq.off = imin(mq.maxOff, mq.off + MQ_PX); if (mq.off == mq.maxOff) mq.phase = 2; }
  else               { mq.off = imax(0, mq.off - MQ_PX);         if (mq.off == 0) mq.phase = 0; }
  marqueeDraw();
}

void marqueeDraw() {
  const uint8_t *gl[72];
  int len = decodeGlyphs(now.title, gl, 72);
  const int SW = 8;                            // strip width, px
  int strips = (mq.w + SW - 1) / SW;
  for (int k = 0; k < strips; k++) {
    int sx = (STRIPS_RTL ? strips - 1 - k : k) * SW;
    int sw = imin(SW, mq.w - sx);
    uint16_t *p = pbuf;
    for (int r = 0; r < mq.h; r++) {
      int gy = (r - mq.padY) / mq.size;
      for (int c = sx; c < sx + sw; c++) {
        int gx = (c + mq.off) / mq.size;
        int ch = gx / 6, col = gx % 6;
        bool on = r >= mq.padY && gy < 8 && ch < len && col < 5 && ((gl[ch][col] >> gy) & 1);
        *p++ = on ? VFD : BLACK;
      }
    }
    tft.startWrite();
    tft.window(mq.x + sx, mq.y, mq.x + sx + sw - 1, mq.y + mq.h - 1);
    tft.sendPixels(pbuf, (size_t)sw * mq.h);
    tft.endWrite();
  }
}

// ---- Erasing a view: only what it drew, not the whole area ----------------
void eraseView(int v) {
  char b[64], l1[80], l2[80];
  switch (v) {
    case V_NOW:
      upper(now.artist, b, sizeof(b));
      eraseText(0, 26, 18, 8, b, 2, 320);
      eraseText(0, 46, 28, 8, now.title, 3, 320);
      eraseText(0, 76, 18, 8, now.album, 2, 320);
      nowMeta(b, sizeof(b));
      eraseText(0, 96, 18, 8, b, 2, 320);
      tft.fillRect(0, 122, 8 + 10 * 12, 20, BLACK);
      tft.fillRect(200, 122, 120, 20, BLACK);
      tft.fillRect(8, 152, 304, 4, BLACK);
      tft.fillRect(0, 162, 320, 16, BLACK);
      break;
    case V_SPECTRUM:
      for (int i = 0; i < SP_BARS; i++)
        tft.fillRect(SP_X0 + i * SP_BW, SP_TOP, SP_BW - SP_GAP, SP_SEGS * SP_SH, BLACK);
      tft.fillRect(0, SP_TOP + SP_SEGS * SP_SH + 4, 320, 8, BLACK);
      break;
    case V_VU: {
      for (int i = 0; i < 2; i++) tft.fillRect(vuX0(i), VU_Y0, VU_W, VU_H, BLACK);
      const char *a = vuLines(b, sizeof(b));
      eraseText(0, 152, 18, 8, a, 2, 320);
      eraseText(0, 172, 18, 8, b, 2, 320);
      break;
    }
    case V_EYE:
      tft.fillCircle(EYE_CX, EYE_CY, EYE_R + 4, BLACK);
      upper(now.artist, b, sizeof(b));
      eraseText(EYE_TX, 32, 10, 0, b, 1, EYE_TW);
      eyeTitle(l1, l2, sizeof(l1));
      eraseText(EYE_TX, 46, 18, 0, l1, 2, EYE_TW);
      eraseText(EYE_TX, 64, 18, 0, l2, 2, EYE_TW);
      wrap2(now.album, EYE_TW / 6, l1, l2, sizeof(l1));
      eraseText(EYE_TX, 88, 10, 0, l1, 1, EYE_TW);
      eraseText(EYE_TX, 98, 10, 0, l2, 1, EYE_TW);
      tft.fillRect(EYE_TX, 132, EYE_TW, 26, BLACK);
      break;
  }
}

// ---- Idle screen: digital rain --------------------------------------------
// Columns of glyphs fall at five different speeds, cell by cell as in the
// film: a pale head, a bright glyph behind it, then the trail fades evenly
// through six greens to dark. Only the cells whose shade changes are
// redrawn on a tick.
int irand(int n) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng % n; }

const uint8_t *rainGlyph(uint8_t id) {
  return id < KANA_COUNT ? &FONT5X7_KANA[id * 5] : &FONT5X7[('0' + id - KANA_COUNT) * 5];
}

void mxDraw(int r, int c) {
  int x = MX_X0 + c * MX_CW, y = r * MX_CH;
  uint8_t lv = mxLevel[r][c];
  if (lv == 0) { tft.fillRect(x, y, MX_CW, MX_CH, BLACK); return; }
  uint16_t fg = MX_SHADE[lv];
  const uint8_t *g = rainGlyph(mxGlyph[r][c]);
  uint16_t *p = pbuf;
  for (int py = 0; py < MX_CH; py++)
    for (int px = 0; px < MX_CW; px++) {
      int gx = px / 2, gy = py / 2;
      bool on = gx < 5 && ((g[4 - gx] >> gy) & 1);    // mirrored, as in the film
      *p++ = on ? fg : BLACK;
    }
  tft.startWrite();
  tft.window(x, y, x + MX_CW - 1, y + MX_CH - 1);
  tft.sendPixels(pbuf, MX_CW * MX_CH);
  tft.endWrite();
}

void mxSet(int r, int c, uint8_t lv) {
  if (r < 0 || r >= MX_ROWS) return;
  if (lv == MX_HEAD) mxGlyph[r][c] = irand(KANA_COUNT + 10);
  if (mxLevel[r][c] == lv && lv != MX_HEAD) return;
  mxLevel[r][c] = lv;
  mxDraw(r, c);
}

void rainReset(int c, bool first) {
  rain[c].head = first ? -irand(MX_ROWS * 2) : -irand(10);
  rain[c].len = 6 + irand(11);
  rain[c].period = 3 + irand(5);       // a row every 3..7 ticks: 48..112 ms
  rain[c].phase = irand(rain[c].period);
}

// Shade of the cell d rows behind the head of a trail len cells long: the
// head, one bright glyph, then the trail fades evenly to dark.
uint8_t rainShade(int d, int len) {
  if (d == 0) return MX_HEAD;
  if (d >= len) return 0;
  if (d == 1) return 7;
  return 1 + (5 * (len - 1 - d) + (len - 2) / 2) / (len - 2);   // 6 .. 1
}

void rainStep(int c) {
  RainCol &k = rain[c];
  int h = ++k.head;
  for (int d = 0; d <= k.len; d++) mxSet(h - d, c, rainShade(d, k.len));   // only changes are drawn
  if (h - k.len >= MX_ROWS) rainReset(c, false);
}

void rainFrame() {
  for (int c = 0; c < MX_COLS; c++)
    if (++rain[c].phase >= rain[c].period) { rain[c].phase = 0; rainStep(c); }
  {                                                   // glyphs flicker in the trails
    int r = irand(MX_ROWS), c = irand(MX_COLS);
    if (mxLevel[r][c] >= 4 && mxLevel[r][c] < MX_HEAD) {
      mxGlyph[r][c] = irand(KANA_COUNT + 10);
      mxDraw(r, c);
    }
  }
}

void enterIdle() {
  idle = true;
  mq.on = false;
  inMenu = false;
  memset(mxLevel, 0, sizeof(mxLevel));
  for (int c = 0; c < MX_COLS; c++) rainReset(c, true);
  tft.fillScreen(BLACK);
}

// ---- Views ---------------------------------------------------------------
void drawViewContent() {
  switch (view) {
    case V_NOW: nowStatic(); break;
    case V_SPECTRUM: specStatic(); break;
    case V_VU: vuStatic(); break;
    case V_EYE: eyeStatic(); break;
  }
}

// Header, view and footer, drawn onto a content area that is already black.
void drawViewFull() {
  drawHeader();
  onBlack = true;
  drawViewContent();
  onBlack = false;
  drawFooter();
  marqueeSetup();
}

void menuRows();
void fadeCancel();
void settingSet(int k, int v);

void switchView(int d) {
  unsigned long t0 = millis();
  eraseView(view);
  view = ((view + d) % 4 + 4) % 4;
  onBlack = true;
  drawViewContent();
  onBlack = false;
  marqueeSetup();
  Bridge.notify("set", S_LAST_VIEW, view);      // for Start view = Last
  showMs(millis() - t0);
}

// Straight to view v (the start view).
void showView(int v) {
  if (v == view) return;
  if (inMenu || idle) { view = v; return; }    // drawn when the menu / rain ends
  eraseView(view);
  view = v;
  onBlack = true;
  drawViewContent();
  onBlack = false;
  marqueeSetup();
}

// A setting changed: make it so.
void applySetting(int k) {
  int v = setv[k];
  switch (k) {
    case S_BRIGHT: tft.setBacklight(v >= 9 ? 255 : (v + 1) * 255 / 10); break;
    case S_SPEC: {
      bool vis = !inMenu && !idle && view == V_SPECTRUM;
      if (vis) eraseView(V_SPECTRUM);
      specMode(v == 1);
      if (vis) { onBlack = true; specStatic(); onBlack = false; }
      break;
    }
    case S_PEAKS:  spFall = v == 1; break;
    case S_RAIN:   idleMs = RAIN_MIN[v] * 60000UL; break;
    case S_MATBRI: matBarB = v + 1; matPeakB = imax(1, (v + 1) * 4 / 7); break;
    case S_CURSOR: menuBarFade = v == 1; fadeCancel(); break;
    default: break;                              // sensitivity: Python; start view: at boot
  }
}

void applyCfg() {
  uint8_t c[S_COUNT + 1];
  noInterrupts();
  memcpy(c, inCfg, sizeof(c));
  inCfgNew = false;
  interrupts();
  for (int k = 0; k < S_COUNT; k++) {
    uint8_t v = c[k] < S_N[k] ? c[k] : S_DEFAULT[k];
    if (v != setv[k] || !cfgSeen) { setv[k] = v; applySetting(k); }
  }
  lastView = c[S_COUNT] < 4 ? c[S_COUNT] : -1;
  if (!cfgSeen) {                              // first one after boot: the start view
    cfgSeen = true;
    int sv = setv[S_START] == 4 ? lastView : setv[S_START];
    if (sv >= 0) showView(sv);
  }
  if (inMenu && !idle && st[depth].id == L_SETTINGS) menuRows();
}

// The visible view's track text, erased before a new track is drawn: with
// boxes only as wide as the text, a shorter title must not leave the end of
// the old one on screen.
void eraseTrackText() {
  if (view == V_NOW || view == V_EYE || view == V_VU) {
    // Same as erasing the view, but keep graphics (eye, meters) in place.
    char b[64], l1[80], l2[80];
    if (view == V_NOW) {
      upper(now.artist, b, sizeof(b));
      eraseText(0, 26, 18, 8, b, 2, 320);
      eraseText(0, 46, 28, 8, now.title, 3, 320);
      eraseText(0, 76, 18, 8, now.album, 2, 320);
      nowMeta(b, sizeof(b));
      eraseText(0, 96, 18, 8, b, 2, 320);
    } else if (view == V_EYE) {
      upper(now.artist, b, sizeof(b));
      eraseText(EYE_TX, 32, 10, 0, b, 1, EYE_TW);
      eyeTitle(l1, l2, sizeof(l1));
      eraseText(EYE_TX, 46, 18, 0, l1, 2, EYE_TW);
      eraseText(EYE_TX, 64, 18, 0, l2, 2, EYE_TW);
      wrap2(now.album, EYE_TW / 6, l1, l2, sizeof(l1));
      eraseText(EYE_TX, 88, 10, 0, l1, 1, EYE_TW);
      eraseText(EYE_TX, 98, 10, 0, l2, 1, EYE_TW);
    } else {
      const char *a = vuLines(b, sizeof(b));
      eraseText(0, 152, 18, 8, a, 2, 320);
      eraseText(0, 172, 18, 8, b, 2, 320);
    }
  }
  textR(180, 0, 140, HEAD_H, 3, 4, "", 2, VFD, BLACK);   // format in the header
}

void onTrackChanged() {
  if (inMenu || idle) return;
  headerLeft();
  headerRight();
  onBlack = true;                  // old text was just erased
  if (view == V_NOW) nowStatic();
  else if (view == V_EYE) { eyeText(); progPx = -1; eyeTime(true); }
  else if (view == V_VU) vuText();
  onBlack = false;
  marqueeSetup();
}

void onStateChanged() {
  if (inMenu || idle) return;
  headerLeft();
  if (view == V_NOW) nowState();
}

void onTimeTick() {
  if (inMenu || idle) return;
  if (view == V_NOW) nowTime(false);
  else if (view == V_EYE) eyeTime(false);
}

void exitIdle() {
  idle = false;
  tft.fillScreen(BLACK);
  drawViewFull();
}

// ---- Messages from Python (Bridge thread: copy only, never draw) ----------
void copyStr(char *dst, size_t n, const String &s) {
  snprintf(dst, n, "%s", s.c_str());
}

void onTrk(String src, String fmt, String artist, String title, String album,
           int year, int no, int of, int dur, int radio) {
  noInterrupts();
  copyStr(inTrack.src, sizeof(inTrack.src), src);
  copyStr(inTrack.fmt, sizeof(inTrack.fmt), fmt);
  copyStr(inTrack.artist, sizeof(inTrack.artist), artist);
  copyStr(inTrack.title, sizeof(inTrack.title), title);
  copyStr(inTrack.album, sizeof(inTrack.album), album);
  inTrack.year = year; inTrack.no = no; inTrack.of = of; inTrack.dur = dur; inTrack.radio = radio;
  inTrackNew = true;
  interrupts();
}

// state 0 stop / 1 play / 2 pause, elapsed seconds, volume 0..100 (-1 = none),
// repeat, random, queue position of the current song (-1 = none)
void onSt(int state, int el, int vol, int rpt, int rnd, int song) {
  noInterrupts();
  inSt[0] = state; inSt[1] = el; inSt[2] = vol; inSt[3] = rpt; inSt[4] = rnd; inSt[5] = song;
  inStNew = true;
  interrupts();
}

void onLv(std::vector<uint8_t> v) {
  if (v.size() != sizeof(inLv)) return;           // an older main.py: ignore
  noInterrupts();
  memcpy(inLv, v.data(), sizeof(inLv));
  inLvNew = true;
  interrupts();
}

void onClk(int minutes) { inClk = minutes; }
void onDev(int mask) { inDev = mask; }
void onCfg(std::vector<uint8_t> v) {           // the settings, then the last view
  if (v.size() != sizeof(inCfg)) return;
  noInterrupts();
  memcpy(inCfg, v.data(), sizeof(inCfg));
  inCfgNew = true;
  interrupts();
}

void pushItem(int8_t kind, int list, int ctx, int index, int total, const char *text) {
  noInterrupts();
  uint8_t next = (inQHead + 1) % INQ;
  if (next != inQTail) {                       // full: drop (the page is re-requested on demand)
    InItem &it = inQ[inQHead];
    it.kind = kind; it.list = list; it.ctx = ctx; it.index = index; it.total = total;
    snprintf(it.text, sizeof(it.text), "%s", text);
    inQHead = next;
  }
  interrupts();
}

void onPage(int list, int ctx, int start, int total) { pushItem(0, list, ctx, start, total, ""); }
void onItem(int list, int ctx, int index, String text) { pushItem(1, list, ctx, index, 0, text.c_str()); }


// ---- Applying the inbox (loop) ---------------------------------------------
void applyTrack() {
  InTrack t;
  noInterrupts();
  t = inTrack;
  inTrackNew = false;
  interrupts();
  if (!inMenu && !idle) eraseTrackText();
  snprintf(now.src, sizeof(now.src), "%s", t.src);
  snprintf(now.fmt, sizeof(now.fmt), "%s", t.fmt);
  snprintf(now.artist, sizeof(now.artist), "%s", t.artist);
  snprintf(now.title, sizeof(now.title), "%s", t.title);
  snprintf(now.album, sizeof(now.album), "%s", t.album);
  now.year = t.year; now.no = t.no; now.of = t.of; now.dur = t.dur; now.radio = t.radio;
  onTrackChanged();
}

void applyStatus() {
  int s[6];
  noInterrupts();
  memcpy(s, inSt, sizeof(s));
  inStNew = false;
  interrupts();
  bool stateChanged = s[0] != mpdState || (s[3] != 0) != rptOn || (s[4] != 0) != rndOn;
  bool was = playing;
  mpdState = s[0];
  playing = mpdState == 1 || mpdState == 3;
  if (was && !playing) pausedSince = millis();
  rptOn = s[3]; rndOn = s[4];
  curSong = s[5];
  elapsed = s[1];
  tickAt = millis();
  if (playing && idle) exitIdle();
  // The knob wins for a moment: replies to our own changes arrive late.
  if (s[2] < 0) {                              // no mixer
    if (volKnown) { volKnown = false; if (!inMenu && !idle) drawVolume(); }
  } else if (!volKnown || (s[2] != volume && millis() - volLocalAt > 800)) {
    volKnown = true;
    volume = s[2];
    if (!inMenu && !idle) drawVolume();
  }
  if (stateChanged) onStateChanged();
  onTimeTick();
}

void applyMenuItem(const InItem &it);
void menuDevicesChanged();
void applyCfg();

void applyInbox() {
  while (inQTail != inQHead) {
    InItem it;
    noInterrupts();
    it = inQ[inQTail];
    inQTail = (inQTail + 1) % INQ;
    interrupts();
    applyMenuItem(it);
  }
  if (inTrackNew) applyTrack();
  if (inStNew) applyStatus();
  if (inLvNew) {
    noInterrupts();
    for (int b = 0; b < TFT_BANDS; b++) lv[b] = inLv[b] / 255.0f;
    lvL = inLv[TFT_BANDS] / 255.0f;
    lvR = inLv[TFT_BANDS + 1] / 255.0f;
    for (int b = 0; b < MAT_COLS; b++) matLv[b] = inLv[TFT_BANDS + 2 + b] / 255.0f;
    inLvNew = false;
    interrupts();
    levelsAt = millis();
  }
  if (inClk >= 0) {
    clockBase = inClk; clockAt = millis(); inClk = -1;
    if (!inMenu && !idle) headerClock();
  }
  if (inCfgNew) applyCfg();
  if (inDev >= 0) {
    int m = inDev; inDev = -1;
    if (m != devMask) { devMask = m; menuDevicesChanged(); }
  }
}

// ---- Commands to Python ------------------------------------------------------
const int CMD_TOGGLE = 1, CMD_NEXT = 2, CMD_PREV = 3;

void sendCmd(int code) { Bridge.notify("cmd", code); }

// ---- Menu data -----------------------------------------------------------
int listCount(const Level &l) {
  if (l.id == L_ROOT) return ROOT_N;
  if (l.id == L_SETTINGS) return S_COUNT;
  return l.total;                              // -1 until Python answers
}

const char *cachedRow(int idx) {
  int s = idx % ROW_CACHE;
  return idx >= 0 && rowIdx[s] == idx ? rowText[s] : nullptr;
}

bool editing = false;                  // a Settings row is being changed
uint8_t editOrig = 0;                   // its value before, for K0

void settingText(int k, int v, char *out, size_t n) {
  static const char *const views[] = {"Now", "Spectrum", "VU", "Eye", "Last"};
  switch (k) {
    case S_BRIGHT: snprintf(out, n, "%d%%", (v + 1) * 10); break;
    case S_SPEC:   snprintf(out, n, "%s", v ? "32 bars" : "16 bars"); break;
    case S_PEAKS:  snprintf(out, n, "%s", v ? "fall" : "fade"); break;
    case S_RAIN:   if (RAIN_MIN[v]) snprintf(out, n, "%d min", RAIN_MIN[v]); else snprintf(out, n, "never"); break;
    case S_MATBRI: snprintf(out, n, "%d", v + 1); break;
    case S_SENS:   snprintf(out, n, "-%d dB", 36 + 3 * v); break;
    case S_START:  snprintf(out, n, "%s", views[v]); break;
    default:       snprintf(out, n, "%s", v ? "fade" : "slide"); break;
  }
}

void listLabel(const Level &l, int i, char *out, size_t n) {
  if (l.id == L_ROOT) { snprintf(out, n, "%s", ROOT_ITEMS[i]); return; }
  if (l.id == L_SETTINGS) {                    // name on the left, value on the right
    char v[20], w[24];
    settingText(i, setv[i], v, sizeof(v));
    if (editing && i == l.cursor) snprintf(w, sizeof(w), "<%s>", v);
    else snprintf(w, sizeof(w), "%s", v);
    const int cols = (ROW_W - 12 - 18) / 12;
    int pad = imax(1, cols - (int)strlen(S_NAMES[i]) - (int)strlen(w));
    snprintf(out, n, "%s%*s%s", S_NAMES[i], pad, "", w);
    return;
  }
  if (l.total == 0) { snprintf(out, n, l.id == L_CD ? "No disc" : "(empty)"); return; }
  if (l.total < 0 && l.id == L_CD) { snprintf(out, n, "Reading disc..."); return; }
  const char *t = cachedRow(i);
  snprintf(out, n, "%s", t ? t : "...");
}

const char *listTitle(const Level &l) {
  switch (l.id) {
    case L_ROOT: return "MENU";
    case L_QUEUE: return "QUEUE";
    case L_ARTISTS: return "ARTISTS";
    case L_ARTIST_ALBUMS: return l.title;
    case L_ALBUMS: return "ALBUMS";
    case L_RADIO: return "RADIO";
    case L_USB: return "USB";
    case L_FM: return "FM";
    case L_LIBRARY: return "LIBRARY";
    case L_SETTINGS: return "SETTINGS";
    default: return "CD";
  }
}

bool opensSubmenu(const Level &l) { return l.id == L_ROOT || l.id == L_ARTISTS || l.id == L_LIBRARY; }
bool fromPython(const Level &l) { return l.id != L_ROOT && l.id != L_SETTINGS; }

// Root items for devices that are not connected: drawn dim, no submenu.
bool rootAvailable(int i) {
  uint8_t id = ROOT_LISTS[i];
  if (id == L_CD) return devMask & DEV_CD;
  if (id == L_USB) return devMask & DEV_USB;
  if (id == L_FM) return devMask & DEV_FM;
  return true;
}

// ---- Menu rows: scrolled one at a time, fetched a page ahead ---------------
// The list scrolls by single rows, keeping one row of context above and
// below the cursor; press + turn still jumps a page. Rows come from Python
// a page (8) at a time into a small cache, and the next page is asked for
// before the cursor gets there. The cursor bar slides between rows.
// The bar moves at most BAR_MAX_PX a frame: a frame the panel catches mid-
// write then shows the bar off by a few pixels at a seam, not by a whole
// row. (The list itself only moves when it scrolls; the bar is what tears.)
const unsigned long BAR_STEP_MS = 16;
const int BAR_MAX_PX = 4, BAR_MIN_PX = 2;

void menuHeader() {
  Level &l = st[depth];
  char b[40];
  snprintf(b, sizeof(b), "< %s", listTitle(l));
  textBox(0, 0, 220, HEAD_H, 6, 3, b, 2, VFD, BLACK);
  int n = listCount(l);
  if (n > 0) snprintf(b, sizeof(b), "%d/%d", l.cursor + 1, n);
  else b[0] = 0;
  textR(220, 0, 100, HEAD_H, 3, 6, b, 2, MUTED, BLACK);
}

int rowY(int i) { return ROW_Y0 + i * ROW_H; }
int cursorY() { Level &l = st[depth]; return rowY(l.cursor - l.top); }

// Paints row slots i0..i1 (0..ROWS-1) with the cursor bar wherever barY
// says (while it slides it covers parts of two rows). Sent in vertical
// strips across all those rows at once, for the same reason as the
// marquee: the panel refreshes column by column, and rows sent one after
// another (each top to bottom) made the bar look cut along a diagonal.
// Fading cursor (menuBarFade): the bar doesn't move; the old row fades
// out while the new one fades in, over FADE_STEPS frames. A frame the panel
// catches halfway then shows two nearby shades, not the bar in two places.
const int FADE_STEPS = 4;
const unsigned long FADE_STEP_MS = 16;
bool fadeOn = false;
int fadeOld = -1, fadeNew = -1, fadeK = 0;     // list indexes, frame
float fadeOldFrom = 1;                         // the old row's level when it began fading
unsigned long fadeAt = 0;


void fadeCancel() { fadeOn = false; }

float barLevel(int idx) {
  Level &l = st[depth];
  if (!fadeOn) return idx == l.cursor ? 1 : 0;
  float f = (float)fadeK / FADE_STEPS;
  if (idx == fadeNew) return f;
  if (idx == fadeOld) return fadeOldFrom * (1 - f);
  return 0;
}

// The bar is dim on a root item whose device is missing.
uint16_t barColorShown = 0;
uint16_t barColor() {
  Level &l = st[depth];
  if (editing) return AMB;                     // changing a setting
  return l.id == L_ROOT && !rootAvailable(l.cursor) ? MUTED : VFD;
}

// Paints pixel bands [ys[2k], ys[2k+1]) of row slots i0..i1, columns xa..xb
// (xb < 0: as wide as needed). menuPaint() is the whole rows; a sliding bar
// only repaints the few pixel rows its edges crossed.
void menuPaintArea(int i0, int i1, const int *ys, int nb, int xa, int xb) {
  Level &l = st[depth];
  int n = listCount(l);
  if (n <= 0) n = 1;                           // loading ("...") or empty ("(empty)"): one row
  struct Slot { const uint8_t *gl[25]; int len; uint16_t fg, bfg, bbg; bool arrow, used, lit; };
  Slot sl[ROWS];
  const uint8_t *ar[1];
  decodeGlyphs(">", ar, 1);
  uint16_t bar = barColor();
  barColorShown = bar;
  int x1 = 0;                                  // paint only as wide as needed
  for (int i = i0; i <= i1; i++) {
    Slot &q = sl[i];
    int idx = l.top + i;
    q.used = idx < n;
    q.len = 0; q.arrow = false; q.fg = VFD; q.lit = false;
    bool off = l.id == L_ROOT && !rootAvailable(idx);
    if (q.used) {
      char b[64];
      listLabel(l, idx, b, sizeof(b));
      q.fg = off ? LINE : VFD;
      q.len = imin(decodeGlyphs(b, q.gl, 25), (ROW_W - 12 - 18) / 12);
      q.arrow = opensSubmenu(l) && !off && idx == l.cursor &&
                !(l.id == L_LIBRARY && idx == LIB_UPDATE) &&
                (menuBarFade ? !fadeOn : barY == rowY(i));
    }
    if (menuBarFade) {                       // this row's share of the bar, 0..1
      float lv = q.used ? barLevel(idx) : 0;
      uint16_t c = editing && idx == l.cursor ? AMB : off ? MUTED : VFD;
      q.lit = lv > 0;
      q.bbg = mix565(BLACK, c, lv);            // the bar fades in or out...
      q.bfg = mix565(q.fg, BLACK, lv);         // ...and its text with it
    }
    bool barHere = menuBarFade ? q.lit
                 : barY >= 0 && barY < rowY(i) + ROW_H && barY + ROW_H - 1 > rowY(i);
    x1 = imax(x1, barHere || q.used ? ROW_W : 0);
    x1 = imax(x1, rowW[i]);                     // what was drawn there before goes
  }
  if (xb >= 0) x1 = xb;
  if (x1 <= xa) return;
  const int SW = 8;                            // strip width, px
  int strips = (x1 - xa + SW - 1) / SW;
  tft.startWrite();
  for (int k = 0; k < strips; k++) for (int bnd = 0; bnd < nb; bnd++) {
    int sx = xa + (STRIPS_RTL ? strips - 1 - k : k) * SW;
    int w = imin(SW, x1 - sx);
    int y0 = ys[2 * bnd], h = ys[2 * bnd + 1] - y0;
    if (h <= 0) continue;
    uint16_t *p = pbuf;
    for (int yy = y0; yy < y0 + h; yy++) {
      int i = (yy - ROW_Y0) / ROW_H, r = (yy - ROW_Y0) % ROW_H;
      Slot &q = sl[i];
      bool inBar = menuBarFade ? q.lit && r < ROW_H - 1
                                 : barY >= 0 && yy >= barY && yy < barY + ROW_H - 1;
      int gy = r - 2;
      bool inY = q.used && gy >= 0 && gy < 16;
      gy /= 2;
      for (int c = sx; c < sx + w; c++) {
        bool on = false;
        if (inY) {
          int gx = c - 12;
          if (gx >= 0 && gx / 12 < q.len && (gx / 2) % 6 < 5) on = (q.gl[gx / 12][(gx / 2) % 6] >> gy) & 1;
          if (q.arrow && c >= ROW_W - 18 && c < ROW_W - 8) on = (ar[0][(c - (ROW_W - 18)) / 2] >> gy) & 1;
        }
        bool b2 = inBar && c >= 6;
        if (menuBarFade) *p++ = b2 ? (on ? q.bfg : q.bbg) : (on ? q.fg : BLACK);
        else *p++ = b2 ? (on ? BLACK : bar) : (on ? q.fg : BLACK);
      }
    }
    tft.window(sx, y0, sx + w - 1, y0 + h - 1);
    tft.sendPixels(pbuf, (size_t)w * h);
  }
  tft.endWrite();
}

void menuPaint(int i0, int i1) {
  int ys[2] = {rowY(i0), rowY(i1) + ROW_H};
  menuPaintArea(i0, i1, ys, 1, 0, -1);
  Level &l = st[depth];
  int n = imax(1, listCount(l));
  for (int i = i0; i <= i1; i++) rowW[i] = l.top + i < n ? ROW_W : 0;
}

void menuRow(int i) { menuPaint(i, i); }

void menuScrollbar() {
  Level &l = st[depth];
  int n = imax(0, listCount(l)), x = 310, y = ROW_Y0, h = ROWS * ROW_H - 1;
  tft.fillRect(ROW_W, y, 320 - ROW_W, h, BLACK);
  if (n <= ROWS) return;
  int th = imax(8, h * ROWS / n);
  int ty = y + (long)(h - th) * l.top / (n - ROWS);
  tft.fillRect(x, y, 3, h, DIM);
  tft.fillRect(x, ty, 3, th, MUTED);
}

void menuRows() {
  fadeOn = false;
  barY = cursorY();                            // a full redraw ends any slide
  barTo = barY;
  menuPaint(0, ROWS - 1);
  menuScrollbar();
}

// dev(mask) arrived: only the root page shows it.
void menuDevicesChanged() {
  if (inMenu && !idle && depth == 0) menuRows();
}

void menuHint() {
  const char *h = editing ? "press:keep  K0:undo"
                : st[depth].id == L_SETTINGS ? "press:change K0:back" : "press:open  K0:back";
  textBox(0, 204, 276, 22, 8, 2, h, 2, editing ? AMB : MUTED, BLACK);
}

void toast(const char *msg) {
  textBox(0, 204, 276, 22, 8, 2, msg, 2, AMB, BLACK);
  toastUntil = millis() + 1500;
}

// A new list: forget the rows and requests of the old one.
void menuForget() {
  for (int i = 0; i < ROW_CACHE; i++) rowIdx[i] = -1;
  for (int i = 0; i < 4; i++) reqAt[i] = 0, reqStart[i] = -1;
}

// Ask Python for the page starting at `start` unless we have it or just asked.
void requestChunk(int start) {
  Level &l = st[depth];
  if (!fromPython(l) || start < 0 || (l.total >= 0 && start >= imax(l.total, 1))) return;
  int end = l.total >= 0 ? imin(start + ROWS, l.total) : start + ROWS;
  bool missing = false;
  for (int i = start; i < end && !missing; i++) missing = !cachedRow(i);
  if (!missing && l.total >= 0) return;
  for (int k = 0; k < 4; k++)
    if (reqStart[k] == start && millis() - reqAt[k] < 1500) return;
  reqStart[reqNext] = start; reqAt[reqNext] = millis(); reqNext = (reqNext + 1) % 4;
  Bridge.notify("get", (int)l.id, l.ctx, start);
}

// The pages under the visible rows, plus the next one in the direction of travel.
void requestVisible(int dir) {
  Level &l = st[depth];
  int a = l.top / ROWS * ROWS, b = (l.top + ROWS - 1) / ROWS * ROWS;
  requestChunk(a);
  if (b != a) requestChunk(b);
  if (l.total < 0) return;                     // length unknown yet: no prefetch
  if (dir > 0) requestChunk(b + ROWS);
  if (dir < 0) requestChunk(a - ROWS);
}

void applyMenuItem(const InItem &it) {
  if (!inMenu || idle) return;
  Level &l = st[depth];
  if (it.list != l.id || it.ctx != l.ctx) return;           // an old answer
  // The FM scan's or library update's progress arrives every second: the
  // screen is in use, no rain.
  if (l.id == L_FM || l.id == L_LIBRARY) lastInputAt = millis();
  if (it.kind == 0) {
    bool changed = it.total != l.total;
    l.total = it.total;
    if (l.total > 0 && l.cursor >= l.total) l.cursor = l.total - 1;   // the list got shorter
    int maxTop = imax(0, l.total - ROWS);
    if (l.top > maxTop) l.top = maxTop;
    if (l.cursor < l.top) l.top = l.cursor;
    if (changed) { menuHeader(); menuRows(); requestVisible(0); }
  } else {
    int s = it.index % ROW_CACHE;
    snprintf(rowText[s], sizeof(rowText[s]), "%s", it.text);
    rowIdx[s] = it.index;
    int row = it.index - l.top;
    if (row >= 0 && row < ROWS) menuRow(row);
  }
}

void menuEnter() {
  unsigned long t0 = millis();
  inMenu = true;
  editing = false;
  mq.on = false;
  depth = 0;
  st[0] = {L_ROOT, 0, 0, ROOT_N, "", 0};
  menuForget();
  eraseView(view);
  for (int i = 0; i < ROWS; i++) rowW[i] = 0;       // rows area is black now
  tft.fillRect(276, 204, 44, 24, BLACK);           // volume number
  menuHeader();
  menuRows();
  menuHint();
  showMs(millis() - t0);
}

// A hint left over from the previous list would be misleading.
void clearToast() {
  if (toastUntil) { toastUntil = 0; menuHint(); }
}

void menuOpen(uint8_t id, int ctx, int cursor) {
  unsigned long t0 = millis();
  clearToast();
  depth++;
  st[depth] = {id, ctx, cursor, -1, "", imax(0, cursor - 3)};   // the cursor a bit below the top
  menuForget();
  requestVisible(1);
  menuHeader();
  menuRows();
  menuHint();
  showMs(millis() - t0);
}

void menuExit(int newView) {
  unsigned long t0 = millis();
  inMenu = false;
  toastUntil = 0;
  if (newView >= 0) view = newView;
  for (int i = 0; i < ROWS; i++)                  // menu rows: only what was drawn
    if (rowW[i] > 0) tft.fillRect(0, ROW_Y0 + i * ROW_H, rowW[i], ROW_H, BLACK);
  tft.fillRect(ROW_W, ROW_Y0, 320 - ROW_W, ROWS * ROW_H, BLACK);   // scrollbar
  tft.fillRect(0, 204, 276, 22, BLACK);            // menu hint
  drawViewFull();
  showMs(millis() - t0);
}

void menuBack() {
  if (editing) {                               // K0 while changing: put it back
    Level &l = st[depth];
    editing = false;
    if (setv[l.cursor] != editOrig) settingSet(l.cursor, editOrig);
    menuRow(l.cursor - l.top);
    menuHint();
    return;
  }
  if (depth == 0) { menuExit(-1); return; }
  unsigned long t0 = millis();
  clearToast();
  depth--;
  menuForget();                                // the cache held the deeper list
  requestVisible(0);
  menuHeader();
  menuRows();
  menuHint();
  showMs(millis() - t0);
}

// Redraws the rows the bar covered at `from` and covers now (at most 3).
// The bar moved from `from` to barY. A step shorter than the bar changes
// only the pixel rows its top and bottom edges crossed (and the ">" that
// goes or comes): a few rows instead of two whole ones, ~1 ms instead of
// ~8, so the panel rarely catches a write halfway.
void barRedraw(int from) {
  int lo = imin(from, barY), hi = imax(from, barY) + ROW_H;
  int i0 = ROWS, i1 = -1;
  for (int i = 0; i < ROWS; i++) {
    int y = rowY(i);
    if (y + ROW_H > lo && y < hi) { i0 = imin(i0, i); i1 = imax(i1, i); }
  }
  if (i1 < 0) return;
  int d = abs(barY - from);
  if (d >= ROW_H - 1 || from < 0 || barColor() != barColorShown) { menuPaint(i0, i1); return; }
  int a = imin(from, barY), b = imax(from, barY);
  int ys[4] = {a, b, a + ROW_H - 1, b + ROW_H - 1};   // top edge, bottom edge
  menuPaintArea(i0, i1, ys, 2, 0, ROW_W);
  int arrowYs[2] = {rowY(i0), rowY(i1) + ROW_H};
  menuPaintArea(i0, i1, arrowYs, 1, ROW_W - 18, ROW_W - 8);   // the ">" column
}

// One frame of the cursor bar's slide; called from loop(). Half the
// remaining way, between BAR_MIN_PX and BAR_MAX_PX (small steps: a torn
// frame shows a small step), faster when it falls behind on a fast spin.
void paintIdx(int idx) {
  Level &l = st[depth];
  if (idx >= l.top && idx < l.top + ROWS) menuRow(idx - l.top);
}

// The cursor moved from row `from` within the visible rows: start a fade.
void fadeStart(int from) {
  Level &l = st[depth];
  int stale = -1;
  float fromLevel = 1;
  if (fadeOn) {                                // a fade still running: hurry it along
    fromLevel = from == fadeNew ? (float)fadeK / FADE_STEPS : 0;
    if (fadeOld != l.cursor) stale = fadeOld;  // that one goes dark at once
  }
  fadeOn = true;
  fadeOld = from; fadeNew = l.cursor; fadeK = 1; fadeOldFrom = fromLevel;
  fadeAt = millis();
  if (stale >= 0 && stale != from) paintIdx(stale);
  paintIdx(fadeOld);
  paintIdx(fadeNew);
}

void fadeStep() {
  unsigned long t = millis();
  if (t - fadeAt < FADE_STEP_MS) return;
  fadeAt = t;
  if (++fadeK >= FADE_STEPS) fadeOn = false;   // the last frame also brings back the ">"
  paintIdx(fadeOld);
  paintIdx(fadeNew);
}

void menuBarStep() {
  if (menuBarFade) { if (fadeOn) fadeStep(); return; }
  if (barY == barTo) return;
  unsigned long t = millis();
  if (t - barStepAt < BAR_STEP_MS) return;
  barStepAt = t;
  int d = barTo - barY, a = abs(d);
  int step = imin(a, imax(BAR_MIN_PX, imin(BAR_MAX_PX, a / 2)));
  if (a > 2 * ROW_H) step = a / 3;             // far behind on a fast spin: catch up
  int from = barY;
  barY += d > 0 ? step : -step;
  barRedraw(from);
}

// Settings > a row: turn changes the value at once, press keeps it, K0 puts
// the old one back. Every change goes to Python, which applies its own
// (sensitivity) and saves them all.
void settingSet(int k, int v) {
  setv[k] = v;
  applySetting(k);
  Bridge.notify("set", k, v);
}

void menuMove(int d) {
  Level &l = st[depth];
  if (editing) {
    int k = l.cursor;
    int v = imax(0, imin(S_N[k] - 1, setv[k] + d));
    if (v != setv[k]) { settingSet(k, v); menuRow(k - l.top); }
    return;
  }
  int n = listCount(l);
  if (n <= 0) return;                          // still loading
  int c = imax(0, imin(n - 1, l.cursor + d));
  if (c == l.cursor) return;
  int oldCursor = l.cursor;
  l.cursor = c;
  int top = l.top;                             // keep a row of context above and below
  if (c < top + 1) top = c - 1;
  if (c > top + ROWS - 2) top = c - ROWS + 2;
  top = imax(0, imin(top, imax(0, n - ROWS)));
  if (top != l.top) {
    unsigned long t0 = millis();
    int dir = top > l.top ? 1 : -1;
    l.top = top;
    menuRows();                                // ~25 ms with FAST_SPI
    requestVisible(dir);
    showMs(millis() - t0);
  } else if (menuBarFade) {
    fadeStart(oldCursor);
  } else {
    barTo = cursorY();                         // slide from wherever the bar is now
    barStepAt = 0;
    menuBarStep();
  }
  char b[16];
  snprintf(b, sizeof(b), "%d/%d", c + 1, n);
  textR(220, 0, 100, HEAD_H, 3, 6, b, 2, MUTED, BLACK);
}

void menuSelect() {
  Level &l = st[depth];
  int i = l.cursor;
  switch (l.id) {
    case L_SETTINGS:
      editing = !editing;                      // press: start changing / keep it
      if (editing) editOrig = setv[i];
      barColorShown = 0;                       // the bar changes colour: repaint whole
      menuRow(i - l.top);
      toastUntil = 0;
      menuHint();
      break;
    case L_ROOT: {
      uint8_t id = ROOT_LISTS[i];
      if (!rootAvailable(i)) {
        toast(id == L_CD ? "No CD drive" : id == L_FM ? "No FM radio" : "No USB stick");
        break;
      }
      menuOpen(id, 0, id == L_QUEUE && curSong >= 0 ? curSong : 0);
      break;
    }
    case L_ARTISTS: {
      const char *t = cachedRow(i);
      if (!t) break;                           // not loaded yet
      char name[40];
      snprintf(name, sizeof(name), "%s", t);
      menuOpen(L_ARTIST_ALBUMS, i, 0);
      snprintf(st[depth].title, sizeof(st[depth].title), "%s", name);
      menuHeader();
      break;
    }
    case L_LIBRARY:
      if (i == 0) menuOpen(L_ALBUMS, 0, 0);
      else if (i == 1) menuOpen(L_ARTISTS, 0, 0);
      else if (i == LIB_UPDATE) {
        // Stay: Python shows the progress in this row.
        Bridge.notify("sel", (int)l.id, l.ctx, i, 0);
        toast("Updating library");
      }
      break;
    case L_FM:
      if (listCount(l) <= 0) break;
      Bridge.notify("sel", (int)l.id, l.ctx, i, 0);
      // The last row is "Scan": stay, Python shows the progress in the list.
      if (i == listCount(l) - 1) toast("Scanning, ~1 min");
      else menuExit(-1);
      break;
    default:                                   // queue, albums, radio: play it
      if (listCount(l) <= 0) break;
      Bridge.notify("sel", (int)l.id, l.ctx, i, 0);
      menuExit(-1);                          // back to the view the menu was opened from
      break;
  }
}

void menuLong() {
  Level &l = st[depth];
  if (l.id == L_ROOT || l.id == L_QUEUE || l.id == L_SETTINGS || l.id == L_FM || l.id == L_LIBRARY ||
      listCount(l) <= 0) return;
  Bridge.notify("sel", (int)l.id, l.ctx, l.cursor, 1);
  toast("Added to queue");
}

// ---- Input handling --------------------------------------------------------
bool logicDown = false;
uint16_t pressesDone = 0, releasesDone = 0, k0Done = 0;
int holdCount = 0;               // hold actions fired during the current press

void onShort() { if (inMenu) menuSelect(); else sendCmd(CMD_TOGGLE); }
// n = 1 after HOLD_MS, 2 after another REPEAT_MS, ...
void onHold(int n) {
  if (inMenu) { if (n == 1) menuLong(); }
  else sendCmd(CMD_NEXT);
}
void onK0()    { if (inMenu) menuBack();   else menuEnter(); }

void handleInput() {
  noInterrupts();
  pushISR();                       // polling backup for the interrupts
  k0ISR();
  int16_t dn = detN, dp = detP;
  detN = detP = 0;
  uint16_t pc = pushPresses, rc = pushReleases, kc = k0Presses;
  uint32_t pAt = pushPressAt, rAt = pushReleaseAt;
  bool turned = turnedP;
  interrupts();

  bool any = dn || dp || pc != pressesDone || rc != releasesDone || kc != k0Done;
  if (any) lastInputAt = millis();
  if (idle) {                      // any input only wakes the screen
    if (any) {
      // Take everything from the snapshot above, before the slow redraw: a
      // release during exitIdle() must still be seen as the end of this press.
      // (Reading pushDown after the redraw left releasesDone one behind for
      // good, and no click registered any more.)
      pressesDone = pc; releasesDone = rc; k0Done = kc;
      logicDown = pc != rc;
      swallowRelease = logicDown;  // the press that woke it is not a click
      exitIdle();
    }
    return;
  }

  // Turns first, so press + turn + release done during a slow redraw
  // still counts as a turn, not as a click.
  if (dp) { if (inMenu) menuMove(dp * ROWS); else switchView(dp); }
  if (dn) {
    if (inMenu) menuMove(dn);
    else if (volKnown) {
      // Shown at once; MPD's own value comes back in the next status.
      volume = imax(0, imin(100, volume + dn * VOLUME_STEP));
      volLocalAt = millis();
      drawVolume();
      Bridge.notify("vol", (int)dn);
    }
  }

  while (true) {
    if (!logicDown && pressesDone != pc) {
      pressesDone++;
      logicDown = true;
      holdCount = 0;
    } else if (logicDown && releasesDone != rc) {
      releasesDone++;
      logicDown = false;
      if (swallowRelease) swallowRelease = false;
      else if (!turned && holdCount == 0 && rAt - pAt < HOLD_MS) onShort();
    } else if (!logicDown && releasesDone != rc) {
      releasesDone = rc;           // a release without its press: resync
    } else break;
  }

  // Held down (and not turning): act while still held, then repeat.
  if (logicDown && pushDown && !turned && !swallowRelease &&
      millis() - pAt >= HOLD_MS + (unsigned long)holdCount * REPEAT_MS) {
    holdCount++;
    onHold(holdCount);
  }

  while (k0Done != kc) { k0Done++; onK0(); }
}

// ---- Setup / loop ----------------------------------------------------------
void setup() {
  pinMode(PIN_A, INPUT_PULLUP);
  pinMode(PIN_B, INPUT_PULLUP);
  pinMode(PIN_PUSH, INPUT_PULLUP);
  pinMode(PIN_K0, INPUT_PULLUP);
  encState = (digitalRead(PIN_A) << 1) | digitalRead(PIN_B);
  encRest = encState;    // the knob is in a detent at power-up
  attachInterrupt(digitalPinToInterrupt(PIN_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_B), encoderISR, CHANGE);
  if (BUTTON_IRQ) {
    attachInterrupt(digitalPinToInterrupt(PIN_PUSH), pushISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_K0), k0ISR, CHANGE);
  }

  matrix.begin();
  matrix.setGrayscaleBits(3);   // 3-bit grayscale: brightness 0..7
  matrix.clear();

  tft.begin();
  tft.initBacklight(TFT_BLK);
  tft.setBacklight(255);
  tft.begin16(SPI16, 16000000);
  tft.setRotation(1);
  if (PANEL_FRCTRL2 != 0x0F) tft.frameRate(PANEL_FRCTRL2);
  tft.beginFast(FAST_SPI);       // after the library's own setup commands
  tft.fillScreen(BLACK);

  snprintf(now.src, sizeof(now.src), "MPD");
  drawViewFull();

  Bridge.begin();
  Bridge.provide("trk", onTrk);
  Bridge.provide("st", onSt);
  Bridge.provide("lv", onLv);
  Bridge.provide("clk", onClk);
  Bridge.provide("dev", onDev);
  Bridge.provide("cfg", onCfg);
  Bridge.provide("page", onPage);
  Bridge.provide("item", onItem);
  Bridge.notify("hello");       // Python answers with the full state
  helloAt = millis();
  pausedSince = millis();
}

void loop() {
  handleInput();
  matrixStep();
  // At start-up the MCU and Python come up in either order, and a hello sent
  // before Python listens is lost (the settings then stayed at defaults).
  // Ask again every 2 s until the settings have arrived.
  if (!cfgSeen && millis() - helloAt > 2000) { Bridge.notify("hello"); helloAt = millis(); }

  applyInbox();

  // Time runs on locally between status messages.
  unsigned long t = millis();
  if (mpdState == 1 && t - tickAt >= 1000) {     // state 3: no sound yet, hold the time
    tickAt += 1000;
    if (now.dur == 0 || elapsed < now.dur) elapsed++;
    onTimeTick();
  }

  if (idle) {
    if (t - rainFrameAt >= RAIN_TICK_MS) { rainFrameAt = t; rainFrame(); }
    return;
  }
  if (idleMs && !playing && t - pausedSince >= idleMs && t - lastInputAt >= idleMs) { enterIdle(); return; }

  if (!inMenu && clockNow() != clockShown) headerClock();
  if (!inMenu) marqueeStep();

  if (inMenu && toastUntil && t > toastUntil) { toastUntil = 0; menuHint(); }
  if (inMenu) menuBarStep();

  if (!inMenu && view != V_NOW && t - lastFrame >= FRAME_MS) {
    lastFrame = t;
    takeLevels();
    if (view == V_SPECTRUM) specFrame();
    else if (view == V_VU) vuFrame();
    else eyeFrame();
  }
}
