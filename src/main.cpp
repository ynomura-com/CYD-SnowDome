// ESP32-2432S028R (CYD) Snow Scene
//  - 画面タップ            : 雪が舞い上がる
//  - 画面長押し(0.7秒)     : 背景画像の選択(microSD の jpg/png)
//  - 画面の下部 左側タップ : 雪の量切り替え (100 / 180 / 260)
//  - 画面の下部 右側タップ : 画面の明るさ切り替え
//  - (BOOTボタンも従来どおり使えます: 短く押す=雪の量 / 長押し=明るさ)
//  加速度センサが無いので、雪は常に画面の下方向へ落ちます。
//  タッチ位置は初回起動時に3点補正して保存します(やり直し: BOOT を押しながら電源投入)。
//  画面の種類(ILI9341/ST7789・色反転・RGB/BGR)は platformio.ini の build_flags で設定。
//
//  ※ CYD は PSRAM が無いため、画面全体のバッファは持たず、
//    背景(上下2枚)+ 40行ずつの帯で描画してメモリを節約しています。
#define LGFX_USE_V1
#include <Arduino.h>
#include <SD.h>
#include <SPI.h>
#include <Preferences.h>
#include <LovyanGFX.hpp>
#include <algorithm>
#include <vector>
#include "bg_image.h"

// ---------------- 設定 (platformio.ini で上書き) ----------------
#ifndef CYD_PANEL_ST7789
#define CYD_PANEL_ST7789 0
#endif
#ifndef CYD_INVERT
#define CYD_INVERT 0
#endif
#ifndef CYD_RGB_ORDER
#define CYD_RGB_ORDER 0
#endif
#ifndef CYD_ROTATION
#define CYD_ROTATION 1
#endif
#ifndef CYD_SPI_FREQ
#define CYD_SPI_FREQ 40000000
#endif
#ifndef CYD_TOUCH_DEBUG
#define CYD_TOUCH_DEBUG 0
#endif
// 表示位置のずれ補正(パネルのメモリオフセット)。通常は 0
#ifndef CYD_OFFSET_X
#define CYD_OFFSET_X 0
#endif
#ifndef CYD_OFFSET_Y
#define CYD_OFFSET_Y 0
#endif
// 1 = 画面に直接テストパターンを描く(ハード/設定の確認)
// 2 = 背景バッファ経由でテストパターンを描く(プログラム側の確認)
#ifndef CYD_TEST_PATTERN
#define CYD_TEST_PATTERN 0
#endif
// 1 = 起動時に必ずタッチ位置の補正(3点)を行う
#ifndef CYD_TOUCH_CALIBRATE
#define CYD_TOUCH_CALIBRATE 0
#endif

// ---------------- 画面 (LovyanGFX) ----------------
class LGFX : public lgfx::LGFX_Device {
#if CYD_PANEL_ST7789
  lgfx::Panel_ST7789 _panel;
#else
  lgfx::Panel_ILI9341 _panel;
#endif
  lgfx::Bus_SPI _bus;
  lgfx::Light_PWM _light;

 public:
  LGFX() {
    {
      auto c = _bus.config();
      c.spi_host = SPI2_HOST;
      c.spi_mode = 0;
      c.freq_write = CYD_SPI_FREQ;
      c.freq_read = 16000000;
      c.spi_3wire = false;
      c.use_lock = true;
      c.dma_channel = 1;
      c.pin_sclk = 14;
      c.pin_mosi = 13;
      c.pin_miso = 12;
      c.pin_dc = 2;
      _bus.config(c);
      _panel.setBus(&_bus);
    }
    {
      auto c = _panel.config();
      c.pin_cs = 15;
      c.pin_rst = -1;
      c.pin_busy = -1;
      c.memory_width = 240;
      c.memory_height = 320;
      c.panel_width = 240;
      c.panel_height = 320;
      c.offset_x = CYD_OFFSET_X;
      c.offset_y = CYD_OFFSET_Y;
      c.offset_rotation = 0;
      c.dummy_read_pixel = 8;
      c.dummy_read_bits = 1;
      c.readable = true;
      c.invert = CYD_INVERT;
      c.rgb_order = CYD_RGB_ORDER;
      c.dlen_16bit = false;
      c.bus_shared = false;
      _panel.config(c);
    }
    {
      auto c = _light.config();
      c.pin_bl = 21;
      c.invert = false;
      c.freq = 44100;
      c.pwm_channel = 7;
      _light.config(c);
      _panel.setLight(&_light);
    }
    setPanel(&_panel);
  }
};

namespace {

constexpr int   W = 320, H = 240;
constexpr int   BG_HALF = 120;                 // 背景は 320x120 を2枚
constexpr int   STRIP_H = 40;                  // 描画用の帯の高さ
constexpr int   GROUND_Y = 228;                // 雪が積もる高さ(画像に合わせて調整)
constexpr int   NUM_MAX = 260;
constexpr int   COL_W = 4;
constexpr int   COLS = W / COL_W;
constexpr int   MAX_STACK = 9;
constexpr int   SNOW_R_SMALL = 2;
constexpr int   SNOW_R_LARGE = 3;
constexpr uint32_t LONG_MS = 700;
constexpr size_t   MAX_IMG_BYTES = 3 * 1024 * 1024;
constexpr int   ROW_H = 22, ROWS = 8, LIST_Y = 22, FOOT_Y = 198;
constexpr uint8_t BRIGHT[] = {50, 100, 180, 255};
constexpr int   ZONE_Y = H - 50;               // この高さより下が操作ゾーン
constexpr int   ZONE_W = 90;                   // 左右ゾーンの幅

// タッチパネル(XPT2046)のピン: SD と SPI を共有しないようビットバンで読む
constexpr int T_CLK = 25, T_MOSI = 32, T_MISO = 39, T_CS = 33, T_IRQ = 36;
constexpr int BOOT_PIN = 0;
constexpr int SD_SCK = 18, SD_MISO = 19, SD_MOSI = 23, SD_CS = 5;

struct Flake {
  float x, y, vx, vy, ph, timer;
  uint8_t size;
  bool rest;
};

LGFX        tft;
LGFX_Sprite strip(&tft);
LGFX_Sprite bgTop(&tft);
LGFX_Sprite bgBot(&tft);

Flake    flakes[NUM_MAX];
uint8_t  pile[COLS];
int      numFlakes = 180;
int      brightIdx = 2;
float    dtSec = 0.033f, relaxK = 0.06f;
String   osdMsg = "";
uint32_t osdUntil = 0;

void showMsg(const String &m) { osdMsg = m; osdUntil = millis() + 1200; }

SPIClass sdSPI(VSPI);
bool     sdReady = false;
bool     picking = false;
bool     pickDirty = false;
int      pickTop = 0, pickIdx = 0;
String   curName = "";
String   pickMsg = "";
std::vector<String> files;
Preferences prefs;

float frand(float a, float b) { return a + (b - a) * (random(0, 10000) / 10000.0f); }

// ======================= 雪 =======================
void spawnTop(Flake &f) {
  f.x = frand(0, W);
  f.y = frand(0, 12);
  f.vx = f.vy = 0;
  f.ph = frand(0, 6.28f);
  f.size = random(0, 3) == 0 ? 2 : 1;
  f.rest = false;
  f.timer = 0;
}

void initFlakes(int n) {
  numFlakes = n;
  memset(pile, 0, sizeof(pile));
  for (int i = 0; i < numFlakes; i++) {
    spawnTop(flakes[i]);
    flakes[i].y = frand(0, GROUND_Y - 10);
  }
}

void shake(float power) {
  memset(pile, 0, sizeof(pile));
  for (int i = 0; i < numFlakes; i++) {
    Flake &f = flakes[i];
    if (f.rest) f.y -= 3;
    f.rest = false;
    f.vx += frand(-160, 160) * power;
    f.vy += frand(-170, 170) * power;
  }
}

void landFlake(Flake &f, int col) {
  int best = col;
  for (int d = -1; d <= 1; d++) {
    int c = constrain(col + d, 0, COLS - 1);
    if (pile[c] < pile[best]) best = c;
  }
  if (pile[best] < MAX_STACK) pile[best]++;
  f.x = best * COL_W + COL_W / 2 + frand(-1, 1);
  f.y = GROUND_Y - pile[best];
  f.vx = f.vy = 0;
  f.rest = true;
  f.timer = frand(2.0f, 7.0f);
}

void updateFlakes() {
  float t = millis() / 1000.0f;
  for (int i = 0; i < numFlakes; i++) {
    Flake &f = flakes[i];
    if (f.rest) {
      f.timer -= dtSec;
      if (f.timer <= 0) {
        int col = constrain((int)f.x / COL_W, 0, COLS - 1);
        if (pile[col] > 0) pile[col]--;
        spawnTop(f);
      }
      continue;
    }
    float tvx = sinf(t * 1.5f + f.ph) * 8.0f;
    float tvy = 14.0f + f.size * 8.0f;
    f.vx += (tvx - f.vx) * relaxK;
    f.vy += (tvy - f.vy) * relaxK;
    f.x += f.vx * dtSec;
    f.y += f.vy * dtSec;

    if (f.x < 0) f.x += W;
    if (f.x >= W) f.x -= W;
    if (f.y < 0) { f.y = 0; f.vy = 0; }
    if (f.y >= H) { f.y = H - 1; f.vy = 0; }

    int col = constrain((int)f.x / COL_W, 0, COLS - 1);
    if (f.y >= GROUND_Y - pile[col]) landFlake(f, col);
  }
}

// ======================= 描画 =======================
void drawFrame() {
  tft.startWrite();
  for (int y0 = 0; y0 < H; y0 += STRIP_H) {
    bgTop.pushSprite(&strip, 0, -y0);
    bgBot.pushSprite(&strip, 0, BG_HALF - y0);
    for (int i = 0; i < numFlakes; i++) {
      const Flake &f = flakes[i];
      if (f.y < y0 - 4 || f.y >= y0 + STRIP_H + 4) continue;
      strip.fillCircle((int)f.x, (int)f.y - y0, f.size == 1 ? SNOW_R_SMALL : SNOW_R_LARGE, TFT_WHITE);
    }
    if (y0 == 0 && millis() < osdUntil) {   // 操作メッセージ
      strip.setFont(&fonts::lgfxJapanGothic_12);
      strip.setTextDatum(middle_left);
      strip.fillRoundRect(4, 4, 140, 18, 4, TFT_BLACK);
      strip.setTextColor(TFT_WHITE, TFT_BLACK);
      strip.drawString(osdMsg, 10, 13);
    }
    strip.pushSprite(&tft, 0, y0);
    tft.waitDMA();   // DMA 転送が終わるまで待つ(strip を次の帯で上書きしないため)
  }
  tft.endWrite();
}

// ======================= タッチ (XPT2046 ビットバン) =======================
void touchInit() {
  pinMode(T_CLK, OUTPUT);
  pinMode(T_MOSI, OUTPUT);
  pinMode(T_CS, OUTPUT);
  pinMode(T_MISO, INPUT);
  pinMode(T_IRQ, INPUT);
  digitalWrite(T_CS, HIGH);
  digitalWrite(T_CLK, LOW);
}

uint16_t xptRead(uint8_t cmd) {
  digitalWrite(T_CS, LOW);
  for (int i = 7; i >= 0; i--) {
    digitalWrite(T_MOSI, (cmd >> i) & 1);
    digitalWrite(T_CLK, HIGH);
    delayMicroseconds(1);
    digitalWrite(T_CLK, LOW);
    delayMicroseconds(1);
  }
  digitalWrite(T_MOSI, LOW);
  uint16_t v = 0;
  for (int i = 0; i < 16; i++) {
    digitalWrite(T_CLK, HIGH);
    delayMicroseconds(1);
    v = (v << 1) | (digitalRead(T_MISO) ? 1 : 0);
    digitalWrite(T_CLK, LOW);
    delayMicroseconds(1);
  }
  digitalWrite(T_CS, HIGH);
  return (v >> 3) & 0x0FFF;
}

// 生値を読む(触れていなければ false)
bool readRaw(int &ax, int &ay) {
  if (digitalRead(T_IRQ)) return false;
  int sx = 0, sy = 0;
  const int N = 4;
  for (int i = 0; i < N; i++) {
    sx += xptRead(0xD0);
    sy += xptRead(0x90);
  }
  ax = sx / N;
  ay = sy / N;
  if (digitalRead(T_IRQ)) return false;
  return !(ax < 100 || ax > 4000 || ay < 100 || ay > 4000);
}

// 校正値: 画面x = CAL_X0 + (A - tx0) * tkx , 画面y = CAL_Y0 + (B - ty0) * tky
//   swap=false: A=生X, B=生Y / swap=true: A=生Y, B=生X
constexpr int CAL_X0 = 20, CAL_X1 = 300, CAL_Y0 = 20, CAL_Y1 = 220;
bool  calSwap = true;
float calX0 = 300, calKx = 280.0f / 3600, calY0 = 200, calKy = -200.0f / 3500;

// 触れていれば画面座標を返す
bool readTouch(int &sx, int &sy) {
  int ax, ay;
  if (!readRaw(ax, ay)) return false;
  float A = calSwap ? ay : ax;
  float B = calSwap ? ax : ay;
  sx = constrain((int)(CAL_X0 + (A - calX0) * calKx), 0, W - 1);
  sy = constrain((int)(CAL_Y0 + (B - calY0) * calKy), 0, H - 1);
#if CYD_TOUCH_DEBUG
  Serial.printf("touch raw(%d,%d) -> screen(%d,%d)\n", ax, ay, sx, sy);
#endif
  return true;
}

// 押して離すまでの生値の平均を返す
void waitRawPress(int &rx, int &ry) {
  while (!readRaw(rx, ry)) delay(10);
  long sx = 0, sy = 0;
  int n = 0, tx, ty;
  uint32_t t0 = millis();
  while (readRaw(tx, ty)) {
    if (millis() - t0 > 150) { sx += tx; sy += ty; n++; }
    delay(10);
  }
  if (n > 0) { rx = sx / n; ry = sy / n; }
  delay(300);
}

// 3点補正(左上 → 右上 → 左下)。結果は保存され、次回以降は自動で使われる
void calibrateTouch(Preferences &pf) {
  const int pts[3][2] = {{CAL_X0, CAL_Y0}, {CAL_X1, CAL_Y0}, {CAL_X0, CAL_Y1}};
  int raw[3][2];
  for (int k = 0; k < 3; k++) {
    tft.fillScreen(TFT_BLACK);
    tft.setFont(&fonts::lgfxJapanGothic_12);
    tft.setTextDatum(middle_center);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString("十字の中心を押して、少し押したまま離してください", W / 2, 110);
    tft.drawString(String("タッチ補正 ") + String(k + 1) + "/3", W / 2, 130);
    int px = pts[k][0], py = pts[k][1];
    tft.drawFastHLine(px - 12, py, 25, TFT_RED);
    tft.drawFastVLine(px, py - 12, 25, TFT_RED);
    tft.drawCircle(px, py, 7, TFT_RED);
    waitRawPress(raw[k][0], raw[k][1]);
  }
  // 右上へ動かしたとき、生Xと生Yのどちらが大きく変化したか → 軸の入れ替えを判定
  int dX = raw[1][0] - raw[0][0], dY = raw[1][1] - raw[0][1];
  bool swap = abs(dY) > abs(dX);
  int a0 = swap ? raw[0][1] : raw[0][0], a1 = swap ? raw[1][1] : raw[1][0];
  int b0 = swap ? raw[0][0] : raw[0][1], b1 = swap ? raw[2][0] : raw[2][1];
  if (abs(a1 - a0) < 500 || abs(b1 - b0) < 500) {
    tft.fillScreen(TFT_BLACK);
    tft.drawString("補正に失敗しました。もう一度行います", W / 2, 120);
    delay(1500);
    calibrateTouch(pf);
    return;
  }
  calSwap = swap;
  calX0 = a0;
  calKx = (float)(CAL_X1 - CAL_X0) / (a1 - a0);
  calY0 = b0;
  calKy = (float)(CAL_Y1 - CAL_Y0) / (b1 - b0);
  pf.putBool("tcal", true);
  pf.putInt("trot", CYD_ROTATION);
  pf.putBool("tsw", calSwap);
  pf.putFloat("tx0", calX0);
  pf.putFloat("tkx", calKx);
  pf.putFloat("ty0", calY0);
  pf.putFloat("tky", calKy);
  tft.fillScreen(TFT_BLACK);
  tft.drawString("補正を保存しました", W / 2, 120);
  delay(800);
}

bool loadTouchCal(Preferences &pf) {
  if (!pf.getBool("tcal", false) || pf.getInt("trot", -1) != CYD_ROTATION) return false;
  calSwap = pf.getBool("tsw", true);
  calX0 = pf.getFloat("tx0", calX0);
  calKx = pf.getFloat("tkx", calKx);
  calY0 = pf.getFloat("ty0", calY0);
  calKy = pf.getFloat("tky", calKy);
  return true;
}

enum TouchEvt { T_NONE, T_TAP, T_LONG };
bool     tDown = false, tLongFired = false;
uint32_t tStart = 0;
int      tX0 = 0, tY0 = 0;

TouchEvt pollTouch(int &ex, int &ey) {
  int sx, sy;
  bool d = readTouch(sx, sy);
  uint32_t now = millis();
  if (d) {
    if (!tDown) { tDown = true; tStart = now; tX0 = sx; tY0 = sy; tLongFired = false; }
    if (!tLongFired && now - tStart >= LONG_MS) {
      tLongFired = true;
      ex = tX0; ey = tY0;
      return T_LONG;
    }
  } else if (tDown) {
    tDown = false;
    if (!tLongFired && now - tStart >= 30) {
      ex = tX0; ey = tY0;
      return T_TAP;
    }
  }
  return T_NONE;
}

// ======================= BOOT ボタン =======================
enum BootEvt { B_NONE, B_CLICK, B_LONG };
bool     bDown = false, bLongFired = false;
uint32_t bStart = 0;

BootEvt pollBoot() {
  bool d = (digitalRead(BOOT_PIN) == LOW);
  uint32_t now = millis();
  if (d) {
    if (!bDown) { bDown = true; bStart = now; bLongFired = false; }
    else if (!bLongFired && now - bStart >= 600) { bLongFired = true; return B_LONG; }
  } else if (bDown) {
    bDown = false;
    if (!bLongFired && now - bStart >= 20) return B_CLICK;
  }
  return B_NONE;
}

// ======================= 背景画像 =======================
bool initSD() {
  sdSPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  return SD.begin(SD_CS, sdSPI, 25000000);
}

void loadBuiltinBg() {
  bgTop.fillScreen(TFT_BLACK);
  bgBot.fillScreen(TFT_BLACK);
  bgTop.drawJpg(BG_IMAGE_JPG, BG_IMAGE_JPG_LEN, 0, 0);
  bgBot.drawJpg(BG_IMAGE_JPG, BG_IMAGE_JPG_LEN, 0, -BG_HALF);
}

// ファイルから画像サイズを取得(JPEG はベースラインのみ対応)
bool imageSizeFromFile(const String &path, bool &png, int &w, int &h) {
  File f = SD.open(path, FILE_READ);
  if (!f) return false;
  uint8_t hd[24];
  if (f.read(hd, 24) < 24) { f.close(); return false; }
  if (hd[0] == 0x89 && hd[1] == 'P' && hd[2] == 'N' && hd[3] == 'G') {
    png = true;
    w = ((uint32_t)hd[16] << 24) | (hd[17] << 16) | (hd[18] << 8) | hd[19];
    h = ((uint32_t)hd[20] << 24) | (hd[21] << 16) | (hd[22] << 8) | hd[23];
    f.close();
    return true;
  }
  png = false;
  if (hd[0] != 0xFF || hd[1] != 0xD8) { f.close(); return false; }
  uint32_t pos = 2, size = f.size();
  while (pos + 9 < size) {
    f.seek(pos);
    uint8_t b[9];
    if (f.read(b, 9) < 9) break;
    if (b[0] != 0xFF) { pos++; continue; }
    uint8_t m = b[1];
    if (m == 0xFF) { pos++; continue; }
    if (m == 0xD8 || m == 0x01 || (m >= 0xD0 && m <= 0xD7)) { pos += 2; continue; }
    if (m == 0xC0 || m == 0xC1) {
      h = (b[5] << 8) | b[6];
      w = (b[7] << 8) | b[8];
      f.close();
      return true;
    }
    if (m >= 0xC2 && m <= 0xCF && m != 0xC4 && m != 0xC8 && m != 0xCC) { f.close(); return false; }  // progressive等
    pos += 2 + ((b[2] << 8) | b[3]);
  }
  f.close();
  return false;
}

bool loadBgFromSD(const String &name) {
  if (!sdReady) return false;
  String path = "/" + name;
  {
    File f = SD.open(path, FILE_READ);
    if (!f) return false;
    size_t size = f.size();
    f.close();
    if (size < 32 || size > MAX_IMG_BYTES) return false;
  }
  bool png = false;
  int iw = 0, ih = 0;
  if (!imageSizeFromFile(path, png, iw, ih)) return false;
  if (iw <= 0 || ih <= 0 || iw > 8192 || ih > 8192) return false;

  float sc = fmaxf((float)W / iw, (float)H / ih);   // 画面を覆うように拡大縮小
  int x = (int)((W - iw * sc) / 2);
  int y = (int)((H - ih * sc) / 2);
  bgTop.fillScreen(TFT_BLACK);
  bgBot.fillScreen(TFT_BLACK);
  bool ok;
  if (png) {
    ok = bgTop.drawPngFile(SD, path.c_str(), x, y, 0, 0, 0, 0, sc, sc) &&
         bgBot.drawPngFile(SD, path.c_str(), x, y - BG_HALF, 0, 0, 0, 0, sc, sc);
  } else {
    ok = bgTop.drawJpgFile(SD, path.c_str(), x, y, 0, 0, 0, 0, sc, sc) &&
         bgBot.drawJpgFile(SD, path.c_str(), x, y - BG_HALF, 0, 0, 0, 0, sc, sc);
  }
  return ok;
}

void scanFiles() {
  files.clear();
  if (!sdReady) return;
  File root = SD.open("/");
  if (!root) return;
  while (true) {
    File e = root.openNextFile();
    if (!e) break;
    if (!e.isDirectory()) {
      String n = e.name();
      int slash = n.lastIndexOf('/');
      if (slash >= 0) n = n.substring(slash + 1);
      String l = n;
      l.toLowerCase();
      if (!n.startsWith(".") && (l.endsWith(".jpg") || l.endsWith(".jpeg") || l.endsWith(".png")))
        files.push_back(n);
    }
    e.close();
    if (files.size() >= 60) break;
  }
  root.close();
  std::sort(files.begin(), files.end(), [](const String &a, const String &b) { return a.compareTo(b) < 0; });
}

bool applySelection(int idx) {
  if (idx == 0) {
    loadBuiltinBg();
    curName = "";
    prefs.putString("bg", "");
    return true;
  }
  String name = files[idx - 1];
  if (loadBgFromSD(name)) {
    curName = name;
    prefs.putString("bg", name);
    return true;
  }
  loadBuiltinBg();
  curName = "";
  pickMsg = "読み込み失敗(プログレッシブJPEG/大きすぎ?)";
  return false;
}

// ======================= 選択画面(タッチ操作) =======================
void keepCursorVisible() {
  if (pickIdx < pickTop) pickTop = pickIdx;
  if (pickIdx >= pickTop + ROWS) pickTop = pickIdx - ROWS + 1;
}

void drawPicker() {
  int total = files.size() + 1;
  keepCursorVisible();
  tft.fillScreen(TFT_BLACK);
  tft.setFont(&fonts::lgfxJapanGothic_12);
  tft.setTextDatum(middle_left);

  tft.setTextColor(tft.color565(255, 220, 120), TFT_BLACK);
  tft.drawString("背景を選択", 6, 11);
  if (pickMsg.length()) {
    tft.setTextColor(tft.color565(255, 120, 100), TFT_BLACK);
    tft.drawString(pickMsg, 90, 11);
  }

  for (int r = 0; r < ROWS; r++) {
    int i = pickTop + r;
    if (i >= total) break;
    int y = LIST_Y + r * ROW_H;
    uint16_t bgc = (i == pickIdx) ? tft.color565(30, 90, 190)
                 : (r % 2)        ? tft.color565(20, 28, 48)
                                  : tft.color565(30, 42, 72);
    tft.fillRect(0, y, W, ROW_H, bgc);
    String label = (i == 0) ? String("(内蔵画像)") : files[i - 1];
    if ((i == 0 && curName == "") || (i > 0 && files[i - 1] == curName)) label = "* " + label;
    tft.setTextColor(TFT_WHITE, bgc);
    tft.drawString(label, 8, y + ROW_H / 2);
  }

  // 右端にスクロール位置の目安
  if (total > ROWS) {
    int barH = ROWS * ROW_H * ROWS / total;
    int barY = LIST_Y + (ROWS * ROW_H - barH) * pickTop / (total - ROWS);
    tft.fillRect(W - 4, barY, 3, barH, tft.color565(160, 200, 255));
  }

  const char *labels[4] = {"上", "下", "決定", "戻る"};
  tft.setTextDatum(middle_center);
  for (int i = 0; i < 4; i++) {
    int bx = i * 80 + 3;
    uint16_t c = tft.color565(40, 90, 170);
    tft.fillRoundRect(bx, FOOT_Y + 4, 74, 34, 6, c);
    tft.setTextColor(TFT_WHITE, c);
    tft.drawString(labels[i], bx + 37, FOOT_Y + 21);
  }
  pickDirty = false;
}

void openPicker() {
  if (!sdReady) sdReady = initSD();
  scanFiles();
  pickMsg = sdReady ? (files.empty() ? "画像(jpg/png)が見つかりません" : "")
                    : "SDカードが見つかりません";
  pickIdx = 0;
  for (size_t i = 0; i < files.size(); i++)
    if (files[i] == curName) pickIdx = i + 1;
  pickTop = 0;
  keepCursorVisible();
  picking = true;
  pickDirty = true;
}

void loadSelected(int i) {
  tft.setFont(&fonts::lgfxJapanGothic_12);
  tft.setTextDatum(middle_left);
  tft.fillRect(0, 0, W, LIST_Y, TFT_BLACK);
  tft.setTextColor(tft.color565(255, 220, 120), TFT_BLACK);
  tft.drawString("読み込み中...", 6, 11);
  pickMsg = "";
  if (applySelection(i)) picking = false;
  else pickDirty = true;
}

void runPicker(TouchEvt ev, int x, int y) {
  int total = files.size() + 1;
  if (ev == T_TAP) {
    if (y >= FOOT_Y) {
      int z = constrain(x / 80, 0, 3);
      pickMsg = "";
      if (z == 0) { if (pickIdx > 0) pickIdx--; pickDirty = true; }            // 上
      else if (z == 1) { if (pickIdx < total - 1) pickIdx++; pickDirty = true; }  // 下
      else if (z == 2) { loadSelected(pickIdx); if (!picking) return; }         // 決定
      else { picking = false; return; }                                         // 戻る
    } else if (y >= LIST_Y) {
      int i = pickTop + (y - LIST_Y) / ROW_H;
      if (i < total) {
        pickIdx = i;
        loadSelected(i);                  // ファイル名をタップ: すぐに読み込む
        if (!picking) return;
      }
    }
  }
  if (pickDirty) drawPicker();
}

// ======================= テストパターン =======================
#if CYD_TEST_PATTERN
void patternOn(lgfx::LovyanGFX &g, int yoff) {
  g.fillRect(0, -yoff, W, H, g.color565(40, 40, 40));
  g.drawRect(0, -yoff, W, H, g.color565(255, 0, 0));
  g.drawRect(1, 1 - yoff, W - 2, H - 2, g.color565(255, 0, 0));
  g.setFont(&fonts::Font2);
  g.setTextColor(TFT_WHITE);
  for (int y = 0; y < H; y += 40) {
    g.drawFastHLine(0, y - yoff, W, g.color565(0, 200, 0));
    g.drawString(String(y), 6, y + 3 - yoff);
  }
  g.drawLine(0, -yoff, W - 1, H - 1 - yoff, g.color565(255, 220, 0));
  g.drawLine(0, H - 1 - yoff, W - 1, -yoff, g.color565(255, 220, 0));
  g.drawString("TOP", 150, 8 - yoff);
  g.drawString("BOTTOM", 140, H - 24 - yoff);
}
#endif

}  // namespace

void setup() {
  Serial.begin(115200);
  pinMode(BOOT_PIN, INPUT_PULLUP);
  touchInit();

  tft.init();
  tft.setRotation(CYD_ROTATION);
  tft.setBrightness(BRIGHT[brightIdx]);
  tft.fillScreen(TFT_BLACK);

  bgTop.setColorDepth(16);
  bgBot.setColorDepth(16);
  strip.setColorDepth(16);
  if (!bgTop.createSprite(W, BG_HALF) || !bgBot.createSprite(W, BG_HALF) || !strip.createSprite(W, STRIP_H)) {
    tft.setTextColor(TFT_WHITE);
    tft.drawString("sprite alloc failed", 10, 10);
    while (true) delay(1000);
  }

  randomSeed(esp_random());
  loadBuiltinBg();

#if CYD_TEST_PATTERN == 1
  // 画面へ直接描画。外枠(赤)が画面の四辺ぴったりに見えるか確認する
  patternOn(tft, 0);
  while (true) delay(1000);
#elif CYD_TEST_PATTERN == 2
  // 背景バッファ+帯描画のパイプライン経由で同じパターンを表示
  patternOn(bgTop, 0);
  patternOn(bgBot, BG_HALF);
  numFlakes = 0;
#endif

  prefs.begin("snowdome", false);

  // タッチ補正: 未実施 / 向きが変わった / BOOT を押しながら起動 / フラグ指定 のとき実行
  bool haveCal = loadTouchCal(prefs);
  if (!haveCal || digitalRead(BOOT_PIN) == LOW || CYD_TOUCH_CALIBRATE) calibrateTouch(prefs);
  sdReady = initSD();
  String saved = prefs.getString("bg", "");
  if (sdReady && saved.length()) {
    if (loadBgFromSD(saved)) curName = saved;
    else loadBuiltinBg();
  }
  initFlakes(CYD_TEST_PATTERN == 2 ? 0 : numFlakes);
  if (CYD_TEST_PATTERN == 2) numFlakes = 0;
}

void loop() {
  static uint32_t lastMs = millis();
  uint32_t start = millis();
  float dt = constrain((start - lastMs) / 1000.0f, 0.01f, 0.08f);
  lastMs = start;
  dtSec = dt;
  relaxK = 1.0f - powf(1.0f - 0.06f, dt / 0.033f);   // フレーム時間に依存しない緩和率

  int ex = 0, ey = 0;
  TouchEvt ev = pollTouch(ex, ey);
  BootEvt be = pollBoot();

  if (picking) {
    runPicker(ev, ex, ey);
    delay(15);
    return;
  }

  bool doAmount = (be == B_CLICK), doBright = (be == B_LONG);
  if (ev == T_TAP) {
    if (ey >= ZONE_Y && ex < ZONE_W) doAmount = true;                 // 下部 左: 雪の量
    else if (ey >= ZONE_Y && ex >= W - ZONE_W) doBright = true;       // 下部 右: 明るさ
    else shake(1.0f);                                                 // それ以外: 舞い上げ
  } else if (ev == T_LONG) {
    openPicker();
  }

  if (doAmount) {
    int n = (numFlakes == 100) ? 180 : (numFlakes == 180) ? 260 : 100;
    initFlakes(n);
    showMsg("雪の量: " + String(n));
  }
  if (doBright) {
    brightIdx = (brightIdx + 1) % 4;
    tft.setBrightness(BRIGHT[brightIdx]);
    showMsg("明るさ: " + String(brightIdx + 1) + "/4");
  }

  if (picking) return;
  updateFlakes();
  drawFrame();
}
