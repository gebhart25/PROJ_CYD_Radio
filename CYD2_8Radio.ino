#define LV_CONF_INCLUDE_SIMPLE
#include "lv_conf.h"
#include <lvgl.h>

#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <string.h>
#include <math.h>   // for fabsf, lroundf

// ESP8266Audio (works on ESP32)
#include <AudioFileSourceSD.h>
#include <AudioGeneratorMP3.h>
#include <AudioOutputI2S.h>

// -----------------------------------------------------------------------------
// Build info
// -----------------------------------------------------------------------------
static const char* BUILD_ID =
    "CYD LVGL MP3 UI v23 (Auto-Advance on Track End)";

// -----------------------------------------------------------------------------
// Forward declarations
// -----------------------------------------------------------------------------
static bool SelectRandomTrackForCurrentYear();
static void SeekToSeconds(int targetSec);
static void SeekRelativeSeconds(int deltaSec);
static void ApplyVolumeToOutput();
static void EnsureTrackTimingInfo();
static void HandleTrackFinished();

// -----------------------------------------------------------------------------
// Pin definitions
// -----------------------------------------------------------------------------

// Touch (XPT2046)
#define XPT2046_IRQ  36
#define XPT2046_MOSI 32
#define XPT2046_MISO 39
#define XPT2046_CLK  25
#define XPT2046_CS   33

// SD (HSPI)
static constexpr int SD_CS   = 5;
static constexpr int SD_SCK  = 18;
static constexpr int SD_MISO = 19;
static constexpr int SD_MOSI = 23;

// Backlight
static constexpr int TFT_BL_PIN = 21;

// Tuning potentiometer (P3 header)
static constexpr int POT_PIN = 35;   // ADC1_CH7

// -----------------------------------------------------------------------------
// I2S pins
// -----------------------------------------------------------------------------
static const int I2S_BCLK = 4;   // CYD mod pin
static const int I2S_LRCK = 22;  // CN1/P3
static const int I2S_DOUT = 27;  // CN1

// -----------------------------------------------------------------------------
// Display configuration (portrait)
// -----------------------------------------------------------------------------
static constexpr int SCREEN_W = 240;
static constexpr int SCREEN_H = 320;

// -----------------------------------------------------------------------------
// Year range
// -----------------------------------------------------------------------------
constexpr int YEAR_SCAN_MIN = 1900;   // allowed scan range (sanity bounds)
constexpr int YEAR_SCAN_MAX = 2100;

static int  g_yearMin         = YEAR_SCAN_MIN;  // min year actually found on SD
static int  g_yearMax         = YEAR_SCAN_MAX;  // max year actually found on SD
static bool g_yearRangeValid  = false;          // true once we find at least 1 track

// Current tuned/displayed year
static int        g_currentYear       = YEAR_SCAN_MIN;
static lv_obj_t*  g_yearLabel         = nullptr;

// -----------------------------------------------------------------------------
// Tuning state machine / filters
// -----------------------------------------------------------------------------
enum TuningState {
    TUNE_LOCKED,
    TUNE_TUNING
};

static TuningState g_tuneState = TUNE_LOCKED;

// The year we've "locked" onto (station year)
static int        g_lockedYear      = YEAR_SCAN_MIN;
static uint32_t   g_lastLockMs      = 0;

// Smoothed ADC reading (0..4095 domain)
static float      g_tuneFiltered    = -1.0f;  // <0 means "uninitialized"

// Last analog year value (for velocity / movement)
static float      g_lastAnalogYear  = 0.0f;

// Last time we detected a meaningful movement (kept for reference/debug)
static uint32_t   g_lastMovementMs  = 0;

// last time the discrete (majority) year changed while tuning
static uint32_t   g_lastMajYearChangeMs = 0;

// How long the year must be stable while TUNING before we lock it
static const uint32_t TUNE_SETTLE_MS        = 2500; // ms

// After locking, how long to ignore small movements (cooldown)
static const uint32_t LOCK_COOLDOWN_MS      = 5000; // ms

// Movement / exit thresholds (in "years" of analog space)
static const float MOVEMENT_DELTA_THRESHOLD = 0.3f;  // per-sample movement to treat as real change
static const float EXIT_LOCK_DELTA_COOLDOWN = 2.5f;  // min delta from locked year (during cooldown) to start tuning
static const float EXIT_LOCK_DELTA_NORMAL   = 0.8f;  // min delta from locked year (after cooldown) to start tuning

// Majority vote over recent year samples
static const int YEAR_HISTORY_LEN = 7; // must be odd
static int  g_yearHistory[YEAR_HISTORY_LEN];
static int  g_yearHistoryIndex   = 0;
static bool g_yearHistoryFilled  = false;

// -----------------------------------------------------------------------------
// App / playback state
// -----------------------------------------------------------------------------
static lv_obj_t*  g_playLabel         = nullptr;
static bool       g_isPlaying         = false;

static lv_obj_t*  g_fileLabel         = nullptr;
static lv_obj_t*  g_progressBar       = nullptr;
static lv_obj_t*  g_timeLabel         = nullptr;

static String     g_currentFileTitle;
static String     g_currentFilePath;

// Track info for *current* selected file
static int        g_trackDurationSeconds = 0;
static int        g_trackBitrateBps      = 0;
static uint32_t   g_currentFileSizeBytes = 0;

// ID3v2 data offset (bytes before first audio frame)
static uint32_t   g_id3v2DataOffsetBytes = 0;

// Last known UI time (for stable paused display)
static int        g_lastKnownSeconds = 0;

// Fallback if bitrate parsing fails
static const int  FALLBACK_MP3_BITRATE_BPS = 128000;

// Year of currently selected track (-1 if none selected)
static int        g_playbackYear       = -1;

// Index of the last track we actually selected (into g_tracks), or -1 if none.
static int        g_lastTrackIndex     = -1;

// -----------------------------------------------------------------------------
// Track index (root directory, filenames "YYYY_*.mp3")
// -----------------------------------------------------------------------------
struct TrackInfo {
    int    year;   // parsed from filename
    String path;   // e.g. "/1945_Jazz_Show.mp3"
};

// Allow a lot of tracks; shuffle tables were removed, so RAM is fine.
static const int  MAX_TRACKS   = 1024;
static TrackInfo  g_tracks[MAX_TRACKS];
static int        g_trackCount = 0;

// -----------------------------------------------------------------------------
// Hardware instances
// -----------------------------------------------------------------------------
TFT_eSPI tft = TFT_eSPI();

SPIClass touchSPI = SPIClass(VSPI);
XPT2046_Touchscreen ts(XPT2046_CS, XPT2046_IRQ);

SPIClass sdSPI = SPIClass(HSPI);

// -----------------------------------------------------------------------------
// LVGL draw buffer
// -----------------------------------------------------------------------------
static lv_disp_draw_buf_t draw_buf;
static lv_color_t buf1[SCREEN_W * 30];
static lv_color_t buf2[SCREEN_W * 30];

// -----------------------------------------------------------------------------
// Colors / styles
// -----------------------------------------------------------------------------
static const lv_color_t COLOR_BG          = lv_color_hex(0x000000);
static const lv_color_t COLOR_TEXT        = lv_color_hex(0xFFFFFF);
static const lv_color_t COLOR_BTN         = lv_color_hex(0x141414);
static const lv_color_t COLOR_BTN_PRESSED = lv_color_hex(0x2C2C2C);
static const lv_color_t COLOR_BTN_BORDER  = lv_color_hex(0x2A2A2A);
static const lv_color_t COLOR_BAR_BG      = lv_color_hex(0x222222);
static const lv_color_t COLOR_BAR_FILL    = lv_color_hex(0xFFFFFF);

// Touch calibration
static constexpr int TS_MINX = 200;
static constexpr int TS_MAXX = 3800;
static constexpr int TS_MINY = 200;
static constexpr int TS_MAXY = 3800;

static lv_style_t style_screen;
static lv_style_t style_label;
static lv_style_t style_btn;
static lv_style_t style_btn_pressed;
static lv_style_t style_bar;
static lv_style_t style_bar_indic;

static bool styles_inited = false;

// -----------------------------------------------------------------------------
// Button press timing state (for Back/Forward short vs long press)
// -----------------------------------------------------------------------------
struct ButtonPressState {
    uint32_t downTimeMs;
    bool     active;
};

static ButtonPressState g_backPress = {0, false};
static ButtonPressState g_fwdPress  = {0, false};

// Long press threshold (ms) for Back/Forward "held" behavior
static const uint32_t BUTTON_LONG_PRESS_MS = 750;

// -----------------------------------------------------------------------------
// Volume state
// -----------------------------------------------------------------------------
static int   g_volumePercent   = 30;   // 0–100
static const float MAX_OUTPUT_GAIN = 0.50f;

// -----------------------------------------------------------------------------
// Forward declarations for UI callbacks
// -----------------------------------------------------------------------------
static void media_button_event_cb(lv_event_t* e);

// -----------------------------------------------------------------------------
// Styles
// -----------------------------------------------------------------------------
static void init_styles_once() {
    if (styles_inited) return;

    lv_style_init(&style_screen);
    lv_style_set_bg_color(&style_screen, COLOR_BG);
    lv_style_set_bg_opa(&style_screen, LV_OPA_COVER);

    lv_style_init(&style_label);
    lv_style_set_text_color(&style_label, COLOR_TEXT);

    lv_style_init(&style_btn);
    lv_style_set_bg_color(&style_btn, COLOR_BTN);
    lv_style_set_bg_opa(&style_btn, LV_OPA_COVER);
    lv_style_set_border_color(&style_btn, COLOR_BTN_BORDER);
    lv_style_set_border_width(&style_btn, 1);
    lv_style_set_radius(&style_btn, 10);
    lv_style_set_shadow_width(&style_btn, 0);

    lv_style_init(&style_btn_pressed);
    lv_style_set_bg_color(&style_btn_pressed, COLOR_BTN_PRESSED);
    lv_style_set_bg_opa(&style_btn_pressed, LV_OPA_COVER);

    lv_style_init(&style_bar);
    lv_style_set_bg_color(&style_bar, COLOR_BAR_BG);
    lv_style_set_bg_opa(&style_bar, LV_OPA_COVER);
    lv_style_set_radius(&style_bar, 6);

    lv_style_init(&style_bar_indic);
    lv_style_set_bg_color(&style_bar_indic, COLOR_BAR_FILL);
    lv_style_set_bg_opa(&style_bar_indic, LV_OPA_COVER);
    lv_style_set_radius(&style_bar_indic, 6);

    styles_inited = true;
}

// -----------------------------------------------------------------------------
// Display flush
// -----------------------------------------------------------------------------
static void my_disp_flush(lv_disp_drv_t *disp,
                          const lv_area_t *area,
                          lv_color_t *color_p)
{
    uint32_t w = (area->x2 - area->x1 + 1);
    uint32_t h = (area->y2 - area->y1 + 1);

    tft.startWrite();
    tft.setAddrWindow(area->x1, area->y1, w, h);
    tft.pushColors((uint16_t*)color_p, w * h, true);
    tft.endWrite();

    lv_disp_flush_ready(disp);
}

// -----------------------------------------------------------------------------
// Touch read
// -----------------------------------------------------------------------------
static void my_touch_read(lv_indev_drv_t * indev_driver, lv_indev_data_t * data)
{
    (void) indev_driver;

    if (!(ts.tirqTouched() && ts.touched())) {
        data->state = LV_INDEV_STATE_REL;
        return;
    }

    TS_Point p = ts.getPoint();

    if (p.x >= 8000 || p.y >= 8000) {
        data->state = LV_INDEV_STATE_REL;
        return;
    }

    int16_t x = map(p.x, TS_MINX, TS_MAXX, 0, SCREEN_W - 1);
    int16_t y = map(p.y, TS_MINY, TS_MAXY, 0, SCREEN_H - 1);

    x = constrain(x, 0, SCREEN_W - 1);
    y = constrain(y, 0, SCREEN_H - 1);

    data->state   = LV_INDEV_STATE_PR;
    data->point.x = x;
    data->point.y = y;

    static uint32_t lastPrint = 0;
    uint32_t now = millis();
    if (now - lastPrint > 250) {
        lastPrint = now;
        Serial.printf("[TouchRaw] P=%d raw(%d,%d) mapped(%d,%d)\n",
                      p.z, p.x, p.y, x, y);
    }
}

// -----------------------------------------------------------------------------
// Helpers
// -----------------------------------------------------------------------------
static void FormatYear(char* buffer, size_t bufferSize) {
    snprintf(buffer, bufferSize, "%d", g_currentYear);
}

static void FormatTimeMMSS(int seconds, char* buf, size_t bufSize) {
    if (seconds < 0) seconds = 0;
    int minutes = seconds / 60;
    int secs    = seconds % 60;
    snprintf(buf, bufSize, "%d:%02d", minutes, secs);
}

static String MakeTitleFromPath(const String& path) {
    String name = path;
    int slash = name.lastIndexOf('/');
    if (slash >= 0) name = name.substring(slash + 1);

    int dot = name.lastIndexOf('.');
    if (dot >= 0) name.remove(dot);

    return name;
}

// -----------------------------------------------------------------------------
// ID3v2 detection
// -----------------------------------------------------------------------------
static uint32_t DetectId3v2OffsetBytes(const String& path) {
    File f = SD.open(path, FILE_READ);
    if (!f) return 0;

    uint8_t id3[10];
    if (f.read(id3, 10) != 10) {
        f.close();
        return 0;
    }

    if (id3[0] == 'I' && id3[1] == 'D' && id3[2] == '3') {
        uint32_t tagSize =
            ((uint32_t)(id3[6] & 0x7F) << 21) |
            ((uint32_t)(id3[7] & 0x7F) << 14) |
            ((uint32_t)(id3[8] & 0x7F) << 7)  |
            ((uint32_t)(id3[9] & 0x7F));
        f.close();
        return 10 + tagSize;
    }

    f.close();
    return 0;
}

// -----------------------------------------------------------------------------
// Duration from bitrate
// -----------------------------------------------------------------------------
static void RecalculateDurationFromBitrate() {
    if (g_trackBitrateBps <= 0 || g_currentFileSizeBytes == 0) {
        g_trackDurationSeconds = 0;
        return;
    }
    uint64_t bits = (uint64_t)g_currentFileSizeBytes * 8ULL;
    int secs = (int)(bits / (uint64_t)g_trackBitrateBps);
    if (secs <= 0) secs = 1;
    g_trackDurationSeconds = secs;
}

// -----------------------------------------------------------------------------
// MP3 header parsing for bitrate
// -----------------------------------------------------------------------------
static bool ParseMp3Header(uint32_t hdr, int &outBitrateBps) {
    if ((hdr & 0xFFE00000) != 0xFFE00000) return false;

    int versionID = (hdr >> 19) & 0x3; // 3=MPEG1, 2=MPEG2, 0=MPEG2.5
    int layerID   = (hdr >> 17) & 0x3; // 1=LayerIII
    int bitrateIndex = (hdr >> 12) & 0xF;
    int sampleIndex  = (hdr >> 10) & 0x3;

    if (versionID == 1) return false;
    if (layerID == 0) return false;
    if (bitrateIndex == 0 || bitrateIndex == 15) return false;
    if (sampleIndex == 3) return false;

    bool isLayerIII = (layerID == 1);

    static const int br_mpeg1_l3[16] = {
        0,32,40,48,56,64,80,96,112,128,160,192,224,256,320,0
    };
    static const int br_mpeg2_l3[16] = {
        0,8,16,24,32,40,48,56,64,80,96,112,128,144,160,0
    };

    int kbps = 0;

    if (isLayerIII) {
        if (versionID == 3) kbps = br_mpeg1_l3[bitrateIndex];
        else kbps = br_mpeg2_l3[bitrateIndex];
    } else {
        if (versionID == 3) kbps = 128;
        else kbps = 64;
    }

    if (kbps <= 0) return false;
    outBitrateBps = kbps * 1000;
    return true;
}

static bool ReadMp3BitrateFromFile(const String& path, int &outBitrateBps) {
    outBitrateBps = 0;

    File f = SD.open(path, FILE_READ);
    if (!f) {
        Serial.println("[MP3] Failed to open file for bitrate parse.");
        return false;
    }

    // Skip ID3v2 if present
    uint8_t id3[10];
    if (f.read(id3, 10) == 10) {
        if (id3[0] == 'I' && id3[1] == 'D' && id3[2] == '3') {
            uint32_t tagSize =
                ((uint32_t)(id3[6] & 0x7F) << 21) |
                ((uint32_t)(id3[7] & 0x7F) << 14) |
                ((uint32_t)(id3[8] & 0x7F) << 7)  |
                ((uint32_t)(id3[9] & 0x7F));
            uint32_t skip = 10 + tagSize;
            f.seek(skip);
        } else {
            f.seek(0);
        }
    } else {
        f.close();
        return false;
    }

    const uint32_t MAX_SCAN = 8192;
    uint32_t scanned = 0;

    uint8_t window[4];
    int r = f.read(window, 4);
    if (r != 4) {
        f.close();
        return false;
    }
    scanned += 4;

    while (scanned <= MAX_SCAN) {
        uint32_t hdr =
            ((uint32_t)window[0] << 24) |
            ((uint32_t)window[1] << 16) |
            ((uint32_t)window[2] << 8)  |
            ((uint32_t)window[3]);

        int br = 0;
        if (ParseMp3Header(hdr, br)) {
            outBitrateBps = br;
            f.close();
            return true;
        }

        int nextByte = f.read();
        if (nextByte < 0) break;

        window[0] = window[1];
        window[1] = window[2];
        window[2] = window[3];
        window[3] = (uint8_t)nextByte;
        scanned++;
    }

    f.close();
    return false;
}

// -----------------------------------------------------------------------------
// SD scan + track index builder (root directory, "YYYY_*.mp3")
// -----------------------------------------------------------------------------
static bool ScanSdAndBuildTrackIndex() {
    Serial.println("[SD] Initializing SD & scanning root...");

    g_trackCount      = 0;
    g_yearRangeValid  = false;
    g_yearMin         = YEAR_SCAN_MAX;
    g_yearMax         = YEAR_SCAN_MIN;
    g_lastTrackIndex  = -1;

    sdSPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);

    if (!SD.begin(SD_CS, sdSPI)) {
        Serial.println("[SD] Failed to mount SD card.");
        return false;
    }

    File root = SD.open("/");
    if (!root) {
        Serial.println("[SD] Failed to open root directory.");
        return false;
    }

    File entry = root.openNextFile();
    while (entry) {
        if (!entry.isDirectory()) {
            String fullName = entry.name();
            String lower    = fullName;
            lower.toLowerCase();

            if (lower.endsWith(".mp3")) {
                if (!fullName.startsWith("/")) {
                    fullName = "/" + fullName;
                }

                String baseName = fullName;
                if (baseName.startsWith("/")) {
                    baseName = baseName.substring(1);
                }

                if (baseName.length() >= 4 &&
                    isDigit(baseName[0]) &&
                    isDigit(baseName[1]) &&
                    isDigit(baseName[2]) &&
                    isDigit(baseName[3]))
                {
                    String yearStr = baseName.substring(0, 4);
                    int year = yearStr.toInt();

                    if (year >= YEAR_SCAN_MIN && year <= YEAR_SCAN_MAX) {
                        if (g_trackCount < MAX_TRACKS) {
                            g_tracks[g_trackCount].year = year;
                            g_tracks[g_trackCount].path = fullName;
                            g_trackCount++;

                            if (!g_yearRangeValid) {
                                g_yearRangeValid = true;
                                g_yearMin = year;
                                g_yearMax = year;
                            } else {
                                if (year < g_yearMin) g_yearMin = year;
                                if (year > g_yearMax) g_yearMax = year;
                            }

                            Serial.printf("[SD] Track: %s (year=%d)\n",
                                          fullName.c_str(), year);
                        } else {
                            Serial.println("[SD] Track index full, skipping additional files.");
                        }
                    } else {
                        Serial.printf("[SD] Skipping %s (year out of scan range)\n",
                                      fullName.c_str());
                    }
                } else {
                    Serial.printf("[SD] Skipping %s (no leading YYYY_)\n",
                                  fullName.c_str());
                }
            }
        }

        entry.close();
        entry = root.openNextFile();
    }

    root.close();

    if (g_trackCount > 0 && g_yearRangeValid) {
        Serial.printf("[SD] Track scan complete. %d valid tracks, year range %d..%d\n",
                      g_trackCount, g_yearMin, g_yearMax);
        return true;
    } else {
        Serial.println("[SD] No valid MP3 tracks found.");
        g_yearRangeValid = false;
        g_yearMin = YEAR_SCAN_MIN;
        g_yearMax = YEAR_SCAN_MAX;
        return false;
    }
}

// -----------------------------------------------------------------------------
// MP3 playback (ESP8266Audio)
// -----------------------------------------------------------------------------
static AudioFileSourceSD*  g_audioFile = nullptr;
static AudioGeneratorMP3*  g_mp3       = nullptr;
static AudioOutputI2S*     g_out       = nullptr;

static bool      g_audioStarted = false;
static bool      g_audioPaused  = false;
static uint32_t  g_pausePos     = 0;

static void ApplyVolumeToOutput() {
    if (!g_out) return;
    float gain = ((float)g_volumePercent / 100.0f) * MAX_OUTPUT_GAIN;
    if (gain < 0.0f) gain = 0.0f;
    if (gain > MAX_OUTPUT_GAIN) gain = MAX_OUTPUT_GAIN;
    g_out->SetGain(gain);
}

static void AudioCleanup() {
    if (g_mp3) {
        if (g_mp3->isRunning()) g_mp3->stop();
        delete g_mp3;
        g_mp3 = nullptr;
    }
    if (g_audioFile) {
        delete g_audioFile;
        g_audioFile = nullptr;
    }
    if (g_out) {
        delete g_out;
        g_out = nullptr;
    }
}

// -----------------------------------------------------------------------------
// Playbar UI helpers
// -----------------------------------------------------------------------------
static void SetTimeLabelText(int currentSeconds) {
    if (!g_timeLabel) return;

    char curBuf[16];
    char totalBuf[16];

    FormatTimeMMSS(currentSeconds, curBuf, sizeof(curBuf));
    FormatTimeMMSS(g_trackDurationSeconds, totalBuf, sizeof(totalBuf));

    char timeLabelText[40];
    snprintf(timeLabelText, sizeof(timeLabelText), "%s / %s", curBuf, totalBuf);
    lv_label_set_text(g_timeLabel, timeLabelText);
}

static void SyncDurationToBarRange() {
    if (!g_progressBar) return;
    int maxRange = (g_trackDurationSeconds > 0) ? g_trackDurationSeconds : 1;
    lv_bar_set_range(g_progressBar, 0, maxRange);
}

static void ResetPlaybarUi() {
    g_lastKnownSeconds = 0;

    if (g_progressBar) {
        int maxRange = (g_trackDurationSeconds > 0) ? g_trackDurationSeconds : 1;
        lv_bar_set_range(g_progressBar, 0, maxRange);
        lv_bar_set_value(g_progressBar, 0, LV_ANIM_OFF);
    }
    SetTimeLabelText(0);
}

static int SecondsFromFilePos(uint32_t filePos) {
    if (g_trackBitrateBps <= 0) g_trackBitrateBps = FALLBACK_MP3_BITRATE_BPS;

    uint32_t dataPos = 0;
    if (filePos > g_id3v2DataOffsetBytes) {
        dataPos = filePos - g_id3v2DataOffsetBytes;
    }

    int sec = (int)(((uint64_t)dataPos * 8ULL) / (uint64_t)g_trackBitrateBps);

    if (g_trackDurationSeconds > 0 && sec > g_trackDurationSeconds) {
        sec = g_trackDurationSeconds;
    }
    if (sec < 0) sec = 0;
    return sec;
}

static void RenderPlaybackUiAtSeconds(int seconds) {
    if (!g_timeLabel || !g_progressBar) return;

    if (g_trackDurationSeconds <= 0 && g_currentFileSizeBytes > 0 && g_trackBitrateBps > 0) {
        RecalculateDurationFromBitrate();
        SyncDurationToBarRange();
    }

    lv_bar_set_value(g_progressBar, seconds, LV_ANIM_OFF);
    SetTimeLabelText(seconds);
}

static void UpdatePlaybackUi() {
    if (!g_timeLabel || !g_progressBar) return;
    if (!g_audioStarted || !g_audioFile) return;

    if (g_audioPaused) {
        RenderPlaybackUiAtSeconds(g_lastKnownSeconds);
        return;
    }

    uint32_t pos = g_audioFile->getPos();
    int currentSec = SecondsFromFilePos(pos);

    g_lastKnownSeconds = currentSec;
    RenderPlaybackUiAtSeconds(currentSec);
}

// -----------------------------------------------------------------------------
// Ensure track timing info is available (bitrate, size, ID3 offset, duration)
// -----------------------------------------------------------------------------
static void EnsureTrackTimingInfo() {
    if (g_currentFilePath.length() == 0) return;

    if (g_id3v2DataOffsetBytes == 0) {
        g_id3v2DataOffsetBytes = DetectId3v2OffsetBytes(g_currentFilePath);
    }

    if (g_trackBitrateBps <= 0) {
        int br = 0;
        if (ReadMp3BitrateFromFile(g_currentFilePath, br)) {
            g_trackBitrateBps = br;
        } else {
            g_trackBitrateBps = FALLBACK_MP3_BITRATE_BPS;
        }
    }

    if (g_currentFileSizeBytes == 0) {
        File f = SD.open(g_currentFilePath.c_str(), FILE_READ);
        if (f) {
            g_currentFileSizeBytes = f.size();
            f.close();
        }
    }

    if (g_trackDurationSeconds <= 0 &&
        g_currentFileSizeBytes > 0 &&
        g_trackBitrateBps > 0)
    {
        RecalculateDurationFromBitrate();
        SyncDurationToBarRange();
    }
}

// -----------------------------------------------------------------------------
// Playback start/stop/pause
// -----------------------------------------------------------------------------
static bool StartPlaybackFromPos(uint32_t pos) {
    if (g_currentFilePath.length() == 0) {
        Serial.println("[Audio] No file selected.");
        return false;
    }

    if (g_id3v2DataOffsetBytes == 0) {
        g_id3v2DataOffsetBytes = DetectId3v2OffsetBytes(g_currentFilePath);
    }

    AudioCleanup();

    g_audioFile = new AudioFileSourceSD(g_currentFilePath.c_str());
    if (!g_audioFile) {
        Serial.println("[Audio] Failed to allocate AudioFileSourceSD.");
        return false;
    }

    if (pos > 0) {
        g_audioFile->seek(pos, SEEK_SET);
    }

    g_out = new AudioOutputI2S();
    if (!g_out) {
        Serial.println("[Audio] Failed to allocate AudioOutputI2S.");
        return false;
    }

    g_out->SetPinout(I2S_BCLK, I2S_LRCK, I2S_DOUT);
    ApplyVolumeToOutput();

    g_mp3 = new AudioGeneratorMP3();
    if (!g_mp3) {
        Serial.println("[Audio] Failed to allocate AudioGeneratorMP3.");
        return false;
    }

    Serial.printf("[Audio] Starting MP3: %s (pos=%lu)\n",
                  g_currentFilePath.c_str(), (unsigned long)pos);

    if (!g_mp3->begin(g_audioFile, g_out)) {
        Serial.println("[Audio] MP3 begin() failed.");
        AudioCleanup();
        return false;
    }

    g_audioStarted = true;
    g_audioPaused  = false;
    g_isPlaying    = true;

    EnsureTrackTimingInfo();

    if (g_playLabel) {
        lv_label_set_text(g_playLabel, LV_SYMBOL_PAUSE);
    }

    g_lastKnownSeconds = SecondsFromFilePos(g_audioFile->getPos());
    RenderPlaybackUiAtSeconds(g_lastKnownSeconds);

    return true;
}

static void PausePlayback() {
    if (!g_audioStarted || !g_mp3 || !g_audioFile) return;

    g_pausePos = g_audioFile->getPos();

    g_lastKnownSeconds = SecondsFromFilePos(g_pausePos);
    RenderPlaybackUiAtSeconds(g_lastKnownSeconds);

    if (g_mp3->isRunning()) {
        g_mp3->stop();
    }

    g_audioPaused = true;
    g_isPlaying   = false;

    if (g_playLabel) {
        lv_label_set_text(g_playLabel, LV_SYMBOL_PLAY);
    }

    Serial.printf("[Audio] Paused at byte pos %lu (UI sec=%d)\n",
                  (unsigned long)g_pausePos, g_lastKnownSeconds);
}

static void ResumePlayback() {
    if (!g_audioStarted) return;
    if (!g_audioPaused) return;

    StartPlaybackFromPos(g_pausePos);
    Serial.println("[Audio] Resumed");
}

// -----------------------------------------------------------------------------
// Random next track for the currently tuned year (avoid immediate repeat)
// -----------------------------------------------------------------------------
static bool SelectRandomTrackForCurrentYear() {
    if (g_trackCount == 0 || !g_yearRangeValid) return false;

    int year = g_currentYear;

    int chosenAny      = -1;
    int chosenNonLast  = -1;
    int countAny       = 0;
    int countNonLast   = 0;

    for (int i = 0; i < g_trackCount; ++i) {
        if (g_tracks[i].year != year) continue;

        countAny++;
        if (random(countAny) == 0) {
            chosenAny = i;
        }

        if (i != g_lastTrackIndex) {
            countNonLast++;
            if (random(countNonLast) == 0) {
                chosenNonLast = i;
            }
        }
    }

    if (countAny == 0) {
        Serial.printf("[Select] No tracks for year %d\n", year);
        if (g_fileLabel) {
            char buf[40];
            snprintf(buf, sizeof(buf), "No broadcast for %d", year);
            lv_label_set_text(g_fileLabel, buf);
        }
        g_playbackYear = -1;
        g_currentFilePath = "";
        g_currentFileTitle = "";
        g_trackDurationSeconds = 0;
        g_trackBitrateBps      = 0;
        g_currentFileSizeBytes = 0;
        g_id3v2DataOffsetBytes = 0;
        ResetPlaybarUi();
        return false;
    }

    int idxInTracks = (countNonLast > 0) ? chosenNonLast : chosenAny;

    TrackInfo &t = g_tracks[idxInTracks];

    g_currentFilePath  = t.path;
    g_currentFileTitle = MakeTitleFromPath(t.path);
    g_playbackYear     = year;
    g_lastTrackIndex   = idxInTracks;

    g_trackDurationSeconds = 0;
    g_trackBitrateBps      = 0;
    g_currentFileSizeBytes = 0;
    g_id3v2DataOffsetBytes = 0;
    g_lastKnownSeconds     = 0;

    if (g_fileLabel) {
        lv_label_set_text(g_fileLabel, g_currentFileTitle.c_str());
    }

    ResetPlaybarUi();
    if (g_playLabel) {
        lv_label_set_text(g_playLabel, LV_SYMBOL_PLAY);
    }

    Serial.printf("[Select] Year %d -> %s (selected, not playing, idx=%d)\n",
                  year, g_currentFilePath.c_str(), idxInTracks);

    return true;
}

// -----------------------------------------------------------------------------
// Track-finished behavior: auto-advance and autoplay from beginning
// -----------------------------------------------------------------------------
static void HandleTrackFinished() {
    Serial.println("[Audio] Track finished.");

    // Stop & cleanup decoder chain
    if (g_mp3 && g_mp3->isRunning()) {
        g_mp3->stop();
    }
    AudioCleanup();

    // We remain "playing radio" unless there are no tracks.
    g_audioStarted     = false;
    g_audioPaused      = false;
    g_isPlaying        = false;
    g_pausePos         = 0;
    g_lastKnownSeconds = 0;

    // Ensure current year is the locked year for selection
    g_currentYear = g_lockedYear;

    // Select a new track for this year, avoiding immediate repeat when possible
    if (g_yearRangeValid && g_trackCount > 0 && SelectRandomTrackForCurrentYear()) {
        Serial.println("[Audio] Auto-advancing to next random track for year (start at 0, autoplay).");
        StartPlaybackFromPos(0); // start at beginning
        return;
    }

    // Fallback: nothing to play; show stopped state
    Serial.println("[Audio] Auto-advance failed (no available track). Stopping.");
    ResetPlaybarUi();
    if (g_playLabel) {
        lv_label_set_text(g_playLabel, LV_SYMBOL_PLAY);
    }
}

// -----------------------------------------------------------------------------
// Play/Pause button behavior
// -----------------------------------------------------------------------------
static void TogglePlayPause() {
    if (!g_audioStarted) {
        if (!g_yearRangeValid || g_trackCount == 0) {
            Serial.println("[Audio] Play requested but no tracks indexed.");
            return;
        }

        if (g_currentFilePath.length() == 0 || g_playbackYear != g_currentYear) {
            if (!SelectRandomTrackForCurrentYear()) {
                Serial.println("[Audio] Play requested but no track available for this year.");
                return;
            }
        }

        uint32_t startPos = 0;
        if (g_audioPaused && g_pausePos > 0) {
            startPos = g_pausePos;
        }

        if (!StartPlaybackFromPos(startPos)) {
            Serial.println("[Audio] Failed to start playback.");
            return;
        }
        return;
    }

    if (g_audioPaused) {
        ResumePlayback();
    } else {
        PausePlayback();
    }
}

// -----------------------------------------------------------------------------
// Button callback
// -----------------------------------------------------------------------------
static void media_button_event_cb(lv_event_t* e) {
    const char* id = (const char*)lv_event_get_user_data(e);
    lv_event_code_t code = lv_event_get_code(e);

    if (!id) return;

    if (strcmp(id, "VolDown") == 0 || strcmp(id, "VolUp") == 0) {
        if (code == LV_EVENT_CLICKED) {
            if (strcmp(id, "VolDown") == 0) {
                if (g_volumePercent > 0) g_volumePercent -= 10;
                if (g_volumePercent < 0) g_volumePercent = 0;
                Serial.printf("[Volume] Down -> %d%%\n", g_volumePercent);
            } else {
                if (g_volumePercent < 100) g_volumePercent += 10;
                if (g_volumePercent > 100) g_volumePercent = 100;
                Serial.printf("[Volume] Up -> %d%%\n", g_volumePercent);
            }
            ApplyVolumeToOutput();
        }
        return;
    }

    if (strcmp(id, "Play/Pause") == 0) {
        if (code == LV_EVENT_CLICKED) {
            Serial.println("[Button] Play/Pause pressed");
            TogglePlayPause();
        }
        return;
    }

    ButtonPressState* st = nullptr;
    if (strcmp(id, "Back") == 0) {
        st = &g_backPress;
    } else if (strcmp(id, "Forward") == 0) {
        st = &g_fwdPress;
    } else {
        return;
    }

    if (code == LV_EVENT_PRESSED) {
        st->active = true;
        st->downTimeMs = millis();
    } else if (code == LV_EVENT_RELEASED) {
        if (!st->active) return;
        st->active = false;

        uint32_t dt = millis() - st->downTimeMs;
        bool isLong = (dt >= BUTTON_LONG_PRESS_MS);

        if (strcmp(id, "Forward") == 0) {
            if (isLong) {
                Serial.println("[Button] Forward long press -> random next track");
                if (!g_yearRangeValid || g_trackCount == 0) return;

                if (!SelectRandomTrackForCurrentYear()) return;

                if (g_audioStarted && !g_audioPaused) {
                    StartPlaybackFromPos(0);
                } else {
                    g_audioStarted      = false;
                    g_audioPaused       = true;
                    g_pausePos          = 0;
                    g_lastKnownSeconds  = 0;
                    ResetPlaybarUi();
                    if (g_playLabel) {
                        lv_label_set_text(g_playLabel, LV_SYMBOL_PLAY);
                    }
                }
            } else {
                Serial.println("[Button] Forward short press -> +30s");
                if (g_currentFilePath.length() > 0) {
                    SeekRelativeSeconds(30);
                }
            }
        } else if (strcmp(id, "Back") == 0) {
            if (isLong) {
                Serial.println("[Button] Back long press -> track start");
                if (g_currentFilePath.length() > 0) {
                    SeekToSeconds(0);
                }
            } else {
                Serial.println("[Button] Back short press -> -15s");
                if (g_currentFilePath.length() > 0) {
                    SeekRelativeSeconds(-15);
                }
            }
        }
    }
}

// -----------------------------------------------------------------------------
// Media + Volume button layout
// -----------------------------------------------------------------------------
static void create_media_buttons(lv_obj_t* parent) {
    int32_t scr_w = SCREEN_W;
    lv_disp_t* d = lv_disp_get_default();
    if (d) {
        scr_w = lv_disp_get_hor_res(d);
        if (scr_w <= 0) scr_w = SCREEN_W;
    }

    int32_t gap   = 10;
    int32_t btn_h = 60;
    int32_t btn_w = (scr_w - 4 * gap) / 3;
    if (btn_w < 60) btn_w = 60;

    lv_color_t btn_color   = lv_color_hex(0x222222);
    lv_color_t btn_pressed = lv_color_hex(0x444444);

    auto style_btn_simple = [&](lv_obj_t* btn) {
        lv_obj_set_style_bg_color(btn, btn_color, 0);
        lv_obj_set_style_bg_color(btn, btn_pressed, LV_STATE_PRESSED);
        lv_obj_set_style_radius(btn, 10, 0);
        lv_obj_set_style_border_width(btn, 1, 0);
        lv_obj_set_style_border_color(btn, lv_color_hex(0x2A2A2A), 0);
    };

    // Bottom row: Back / Play / Forward

    lv_obj_t* btn_back = lv_btn_create(parent);
    lv_obj_set_size(btn_back, btn_w, btn_h);
    lv_obj_align(btn_back, LV_ALIGN_BOTTOM_MID, -(btn_w + gap), -10);
    style_btn_simple(btn_back);
    lv_obj_add_event_cb(btn_back, media_button_event_cb, LV_EVENT_ALL, (void*)"Back");

    lv_obj_t* lbl_back = lv_label_create(btn_back);
    lv_label_set_text(lbl_back, LV_SYMBOL_PREV);
    lv_obj_set_style_text_color(lbl_back, lv_color_white(), 0);
    lv_obj_center(lbl_back);

    lv_obj_t* btn_play = lv_btn_create(parent);
    lv_obj_set_size(btn_play, btn_w, btn_h);
    lv_obj_align(btn_play, LV_ALIGN_BOTTOM_MID, 0, -10);
    style_btn_simple(btn_play);
    lv_obj_add_event_cb(btn_play, media_button_event_cb, LV_EVENT_ALL, (void*)"Play/Pause");

    lv_obj_t* lbl_play = lv_label_create(btn_play);
    lv_label_set_text(lbl_play, LV_SYMBOL_PLAY);    // Boot in "paused" state
    lv_obj_set_style_text_color(lbl_play, lv_color_white(), 0);
    lv_obj_center(lbl_play);

    g_playLabel    = lbl_play;
    g_isPlaying    = false;
    g_audioStarted = false;
    g_audioPaused  = false;
    g_pausePos     = 0;
    g_lastKnownSeconds = 0;

    lv_obj_t* btn_fwd = lv_btn_create(parent);
    lv_obj_set_size(btn_fwd, btn_w, btn_h);
    lv_obj_align(btn_fwd, LV_ALIGN_BOTTOM_MID, (btn_w + gap), -10);
    style_btn_simple(btn_fwd);
    lv_obj_add_event_cb(btn_fwd, media_button_event_cb, LV_EVENT_ALL, (void*)"Forward");

    lv_obj_t* lbl_fwd = lv_label_create(btn_fwd);
    lv_label_set_text(lbl_fwd, LV_SYMBOL_NEXT);
    lv_obj_set_style_text_color(lbl_fwd, lv_color_white(), 0);
    lv_obj_center(lbl_fwd);

    // Volume row (above Back/Forward)

    int32_t vol_btn_h = btn_h;

    lv_obj_t* btn_vol_down = lv_btn_create(parent);
    lv_obj_set_size(btn_vol_down, btn_w, vol_btn_h);
    lv_obj_align(btn_vol_down, LV_ALIGN_BOTTOM_MID,
                 -(btn_w + gap), -10 - (btn_h + 8));
    style_btn_simple(btn_vol_down);
    lv_obj_add_event_cb(btn_vol_down, media_button_event_cb, LV_EVENT_ALL, (void*)"VolDown");

    lv_obj_t* lbl_vol_down = lv_label_create(btn_vol_down);
    lv_label_set_text(lbl_vol_down, LV_SYMBOL_VOLUME_MID);
    lv_obj_set_style_text_color(lbl_vol_down, lv_color_white(), 0);
    lv_obj_center(lbl_vol_down);

    lv_obj_t* btn_vol_up = lv_btn_create(parent);
    lv_obj_set_size(btn_vol_up, btn_w, vol_btn_h);
    lv_obj_align(btn_vol_up, LV_ALIGN_BOTTOM_MID,
                 (btn_w + gap), -10 - (btn_h + 8));
    style_btn_simple(btn_vol_up);
    lv_obj_add_event_cb(btn_vol_up, media_button_event_cb, LV_EVENT_ALL, (void*)"VolUp");

    lv_obj_t* lbl_vol_up = lv_label_create(btn_vol_up);
    lv_label_set_text(lbl_vol_up, LV_SYMBOL_VOLUME_MAX);
    lv_obj_set_style_text_color(lbl_vol_up, lv_color_white(), 0);
    lv_obj_center(lbl_vol_up);
}

// -----------------------------------------------------------------------------
// Year history helpers (majority vote)
// -----------------------------------------------------------------------------
static void YearHistoryReset(int seedYear) {
    for (int i = 0; i < YEAR_HISTORY_LEN; ++i) {
        g_yearHistory[i] = seedYear;
    }
    g_yearHistoryIndex  = 0;
    g_yearHistoryFilled = true;
}

static void YearHistoryAdd(int year) {
    g_yearHistory[g_yearHistoryIndex] = year;
    g_yearHistoryIndex = (g_yearHistoryIndex + 1) % YEAR_HISTORY_LEN;
    if (!g_yearHistoryFilled && g_yearHistoryIndex == 0) {
        g_yearHistoryFilled = true;
    }
}

static int YearHistoryMajority() {
    int len = g_yearHistoryFilled ? YEAR_HISTORY_LEN : g_yearHistoryIndex;
    if (len <= 0) return g_currentYear;

    int bestYear  = g_yearHistory[0];
    int bestCount = 0;

    for (int i = 0; i < len; ++i) {
        int candidate = g_yearHistory[i];
        int cnt = 0;
        for (int j = 0; j < len; ++j) {
            if (g_yearHistory[j] == candidate) cnt++;
        }
        if (cnt > bestCount) {
            bestCount = cnt;
            bestYear  = candidate;
        }
    }
    return bestYear;
}

// -----------------------------------------------------------------------------
// UI construction
// -----------------------------------------------------------------------------
static void build_ui() {
    init_styles_once();

    lv_obj_t *scr = lv_scr_act();
    lv_obj_clean(scr);
    lv_obj_remove_style_all(scr);
    lv_obj_add_style(scr, &style_screen, 0);

    char yearText[8];
    FormatYear(yearText, sizeof(yearText));

    g_yearLabel = lv_label_create(scr);
    lv_obj_remove_style_all(g_yearLabel);
    lv_obj_add_style(g_yearLabel, &style_label, 0);
    lv_label_set_text(g_yearLabel, yearText);

    extern const lv_font_t lv_font_montserrat_48;
    lv_obj_set_style_text_font(g_yearLabel, &lv_font_montserrat_48, 0);
    lv_obj_align(g_yearLabel, LV_ALIGN_TOP_MID, 0, 10);

    g_fileLabel = lv_label_create(scr);
    lv_obj_remove_style_all(g_fileLabel);
    lv_obj_add_style(g_fileLabel, &style_label, 0);
    lv_obj_set_style_text_align(g_fileLabel, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_width(g_fileLabel, lv_pct(90));
    lv_label_set_long_mode(g_fileLabel, LV_LABEL_LONG_SCROLL_CIRCULAR);

    bool hasTracks = ScanSdAndBuildTrackIndex();

    if (hasTracks && g_yearRangeValid) {
        g_tuneFiltered = analogRead(POT_PIN);

        int minY = g_yearMin;
        int maxY = g_yearMax;
        if (maxY < minY) maxY = minY;
        float spanYearsF = (float)(maxY - minY);
        float x = g_tuneFiltered / 4095.0f;
        if (x < 0.0f) x = 0.0f;
        if (x > 1.0f) x = 1.0f;
        float yAnalog = (spanYearsF > 0.1f) ? ((float)minY + x * spanYearsF) : (float)minY;

        int initialYear = (int)lroundf(yAnalog);
        if (initialYear < minY) initialYear = minY;
        if (initialYear > maxY) initialYear = maxY;

        g_currentYear      = initialYear;
        g_lockedYear       = initialYear;
        g_tuneState        = TUNE_LOCKED;
        g_lastLockMs       = millis();
        g_lastAnalogYear   = yAnalog;
        g_lastMovementMs   = millis();
        g_lastMajYearChangeMs = millis();
        YearHistoryReset(g_currentYear);

        if (g_yearLabel) {
            char buf[8];
            FormatYear(buf, sizeof(buf));
            lv_label_set_text(g_yearLabel, buf);
        }

        lv_label_set_text(g_fileLabel, "Tune knob to select broadcast");
    } else {
        lv_label_set_text(g_fileLabel, "No MP3 files found / SD error");
        g_trackDurationSeconds = 0;
        g_trackBitrateBps      = 0;
        g_currentFileSizeBytes = 0;
        g_id3v2DataOffsetBytes = 0;
        g_yearRangeValid       = false;
    }

    g_progressBar = lv_bar_create(scr);
    lv_obj_remove_style_all(g_progressBar);
    lv_obj_set_size(g_progressBar, lv_pct(80), 10);

    int maxRange = (g_trackDurationSeconds > 0) ? g_trackDurationSeconds : 1;
    lv_bar_set_range(g_progressBar, 0, maxRange);
    lv_bar_set_value(g_progressBar, 0, LV_ANIM_OFF);
    lv_obj_align(g_progressBar, LV_ALIGN_CENTER, 0, 0);

    lv_obj_add_style(g_progressBar, &style_bar, 0);
    lv_obj_add_style(g_progressBar, &style_bar_indic, LV_PART_INDICATOR);

    g_timeLabel = lv_label_create(scr);
    lv_obj_remove_style_all(g_timeLabel);
    lv_obj_add_style(g_timeLabel, &style_label, 0);
    lv_obj_set_style_text_align(g_timeLabel, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_width(g_timeLabel, lv_pct(80));  // fixed width prevents shifting

    ResetPlaybarUi();

    lv_obj_align_to(g_timeLabel, g_progressBar, LV_ALIGN_OUT_BOTTOM_MID, 0, 6);
    lv_obj_align_to(g_fileLabel, g_progressBar, LV_ALIGN_OUT_TOP_MID, 0, -6);

    create_media_buttons(scr);

    Serial.println("[UI] MP3 UI built (v23: Auto-Advance)");
}

// -----------------------------------------------------------------------------
// Seek helpers
// -----------------------------------------------------------------------------
static int GetCurrentPlaybackSeconds() {
    if (g_audioStarted && !g_audioPaused && g_audioFile) {
        return SecondsFromFilePos(g_audioFile->getPos());
    }
    return g_lastKnownSeconds;
}

static void SeekToSeconds(int targetSec) {
    if (g_currentFilePath.length() == 0) return;
    if (!g_yearRangeValid || g_trackCount == 0) return;

    EnsureTrackTimingInfo();

    int sec = targetSec;
    if (sec < 0) sec = 0;
    if (g_trackDurationSeconds > 0 && sec > g_trackDurationSeconds) {
        sec = g_trackDurationSeconds;
    }

    uint64_t audioBits  = (uint64_t)sec * (uint64_t)g_trackBitrateBps;
    uint64_t audioBytes = audioBits / 8ULL;
    uint64_t pos64      = (uint64_t)g_id3v2DataOffsetBytes + audioBytes;

    if (g_currentFileSizeBytes > 0 && pos64 >= g_currentFileSizeBytes) {
        pos64 = (g_currentFileSizeBytes > 1) ? (g_currentFileSizeBytes - 1) : 0;
    }

    uint32_t pos = (uint32_t)pos64;
    bool wasPlaying = (g_audioStarted && !g_audioPaused);

    if (wasPlaying) {
        StartPlaybackFromPos(pos);
    } else {
        g_pausePos         = pos;
        g_audioPaused      = true;
        g_audioStarted     = false;
        g_lastKnownSeconds = sec;
        RenderPlaybackUiAtSeconds(sec);
        if (g_playLabel) {
            lv_label_set_text(g_playLabel, LV_SYMBOL_PLAY);
        }
    }

    Serial.printf("[Seek] targetSec=%d -> sec=%d, pos=%lu, wasPlaying=%d\n",
                  targetSec, sec, (unsigned long)pos, (int)wasPlaying);
}

static void SeekRelativeSeconds(int deltaSec) {
    int base = GetCurrentPlaybackSeconds();
    int target = base + deltaSec;
    SeekToSeconds(target);
}

// -----------------------------------------------------------------------------
// Tuning helpers (analog read + mapping + FSM)
// -----------------------------------------------------------------------------
static void ReadPotAndUpdateFilteredAdc() {
    int raw = analogRead(POT_PIN);

    if (g_tuneFiltered < 0.0f) {
        g_tuneFiltered = (float)raw;
    } else {
        const float alpha = 0.2f;
        g_tuneFiltered += alpha * ((float)raw - g_tuneFiltered);
    }
}

static float MapFilteredToAnalogYear() {
    int minY, maxY;
    if (g_yearRangeValid && g_yearMin <= g_yearMax) {
        minY = g_yearMin;
        maxY = g_yearMax;
    } else {
        minY = YEAR_SCAN_MIN;
        maxY = YEAR_SCAN_MAX;
    }

    float spanYearsF = (float)(maxY - minY);
    if (spanYearsF <= 0.1f) return (float)minY;

    float x = g_tuneFiltered / 4095.0f;
    if (x < 0.0f) x = 0.0f;
    if (x > 1.0f) x = 1.0f;

    return (float)minY + x * spanYearsF;
}

static void BeginTuning() {
    g_tuneState      = TUNE_TUNING;
    g_lastMovementMs = millis();
    g_lastMajYearChangeMs = millis();
    Serial.println("[Tuning] Enter TUNE_TUNING state");
}

static void CommitLockedYear(int newYear) {
    int oldYear = g_lockedYear;

    g_lockedYear  = newYear;
    g_currentYear = newYear;
    g_lastLockMs  = millis();
    g_tuneState   = TUNE_LOCKED;

    if (g_yearLabel) {
        char buf[8];
        FormatYear(buf, sizeof(buf));
        lv_label_set_text(g_yearLabel, buf);
    }

    Serial.printf("[Tuning] Locked year=%d (old=%d)\n", newYear, oldYear);

    YearHistoryReset(newYear);

    if (newYear == oldYear) {
        Serial.println("[Tuning] Same year as previous lock, preserving track and playback.");
        return;
    }

    // Stop playback on year change
    if (g_audioStarted || g_audioPaused) {
        if (g_mp3 && g_mp3->isRunning()) {
            g_mp3->stop();
        }
        AudioCleanup();

        g_audioStarted      = false;
        g_audioPaused       = false;
        g_isPlaying         = false;
        g_pausePos          = 0;
        g_lastKnownSeconds  = 0;
        g_trackDurationSeconds = 0;
        g_trackBitrateBps      = 0;
        g_currentFileSizeBytes = 0;
        g_id3v2DataOffsetBytes = 0;

        ResetPlaybarUi();

        if (g_playLabel) {
            lv_label_set_text(g_playLabel, LV_SYMBOL_PLAY);
        }

        Serial.println("[Tuning] Year changed, playback stopped and state reset.");
    }

    // Auto-select + radio-style start (0..80% random)
    if (SelectRandomTrackForCurrentYear()) {
        EnsureTrackTimingInfo();

        uint32_t startPos = 0;

        if (g_trackDurationSeconds > 0 && g_trackBitrateBps > 0) {
            int maxRandSec = (g_trackDurationSeconds * 8) / 10;
            if (maxRandSec < 1) maxRandSec = 1;

            int randSec = random(0, maxRandSec);
            Serial.printf("[Tuning] Radio-style start: random second=%d of %d (maxRandSec=%d)\n",
                          randSec, g_trackDurationSeconds, maxRandSec);

            uint64_t audioBits  = (uint64_t)randSec * (uint64_t)g_trackBitrateBps;
            uint64_t audioBytes = audioBits / 8ULL;
            uint64_t pos64      = (uint64_t)g_id3v2DataOffsetBytes + audioBytes;

            if (g_currentFileSizeBytes > 0 && pos64 >= g_currentFileSizeBytes) {
                pos64 = (g_currentFileSizeBytes > 1) ? (g_currentFileSizeBytes - 1) : 0;
            }

            startPos = (uint32_t)pos64;
        } else {
            Serial.println("[Tuning] Radio-style start fallback: duration/bitrate unknown, starting at 0");
            startPos = 0;
        }

        StartPlaybackFromPos(startPos);
    } else {
        Serial.println("[Tuning] No track available for locked year; remaining silent.");
    }
}

static void UpdateTuning() {
    static bool first = true;
    uint32_t now = millis();

    ReadPotAndUpdateFilteredAdc();
    float yAnalog = MapFilteredToAnalogYear();

    if (first) {
        g_lastAnalogYear = yAnalog;
        first = false;
    }

    float diff = fabsf(yAnalog - g_lastAnalogYear);
    g_lastAnalogYear = yAnalog;

    int minY, maxY;
    if (g_yearRangeValid && g_yearMin <= g_yearMax) {
        minY = g_yearMin;
        maxY = g_yearMax;
    } else {
        minY = YEAR_SCAN_MIN;
        maxY = YEAR_SCAN_MAX;
    }
    if (maxY < minY) maxY = minY;

    float yClamped = yAnalog;
    if (yClamped < (float)minY) yClamped = (float)minY;
    if (yClamped > (float)maxY) yClamped = (float)maxY;
    int candidateYear = (int)lroundf(yClamped);

    switch (g_tuneState) {
    case TUNE_LOCKED: {
        if (!g_yearRangeValid) return;

        YearHistoryAdd(candidateYear);
        int majYear = YearHistoryMajority();

        float deltaFromLock = fabsf(yAnalog - (float)g_lockedYear);
        uint32_t sinceLock  = now - g_lastLockMs;
        float exitDelta     = (sinceLock < LOCK_COOLDOWN_MS)
                              ? EXIT_LOCK_DELTA_COOLDOWN
                              : EXIT_LOCK_DELTA_NORMAL;

        if (majYear != g_lockedYear &&
            deltaFromLock >= exitDelta &&
            diff          >= MOVEMENT_DELTA_THRESHOLD)
        {
            Serial.printf("[Tuning] Exit LOCKED (delta=%.2f, diff=%.2f, maj=%d, locked=%d)\n",
                          deltaFromLock, diff, majYear, g_lockedYear);

            g_currentYear = majYear;
            if (g_yearLabel) {
                char buf[8];
                FormatYear(buf, sizeof(buf));
                lv_label_set_text(g_yearLabel, buf);
            }

            BeginTuning();
        } else {
            if (g_currentYear != g_lockedYear && g_yearLabel) {
                g_currentYear = g_lockedYear;
                char buf[8];
                FormatYear(buf, sizeof(buf));
                lv_label_set_text(g_yearLabel, buf);
            }
        }

        break;
    }
    case TUNE_TUNING: {
        if (diff >= MOVEMENT_DELTA_THRESHOLD * 0.5f) {
            g_lastMovementMs = now;
        }

        YearHistoryAdd(candidateYear);
        int majYear = YearHistoryMajority();

        if (majYear != g_currentYear) {
            g_currentYear = majYear;
            g_lastMajYearChangeMs = now;

            if (g_yearLabel) {
                char buf[8];
                FormatYear(buf, sizeof(buf));
                lv_label_set_text(g_yearLabel, buf);
            }
            Serial.printf("[Tuning] MajYear=%d (candidate=%d)\n", majYear, candidateYear);
        }

        if (now - g_lastMajYearChangeMs >= TUNE_SETTLE_MS) {
            CommitLockedYear(g_currentYear);
        }

        break;
    }
    }
}

// -----------------------------------------------------------------------------
// Setup / Loop
// -----------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    delay(200);

    Serial.println();
    Serial.println("======================================");
    Serial.println(BUILD_ID);
    Serial.printf("Touch pins MOSI=%d MISO=%d CLK=%d CS=%d IRQ=%d\n",
                  XPT2046_MOSI, XPT2046_MISO, XPT2046_CLK, XPT2046_CS, XPT2046_IRQ);
    Serial.printf("SD pins SCK=%d MISO=%d MOSI=%d CS=%d (HSPI)\n",
                  SD_SCK, SD_MISO, SD_MOSI, SD_CS);
    Serial.printf("I2S pins BCLK=%d LRCK=%d DOUT=%d\n",
                  I2S_BCLK, I2S_LRCK, I2S_DOUT);
    Serial.printf("Pot pin=%d (ADC1_CH7)\n", POT_PIN);
    Serial.printf("Initial volume=%d%% (max gain=%.2f)\n",
                  g_volumePercent, MAX_OUTPUT_GAIN);
    Serial.println("======================================");

    touchSPI.begin(XPT2046_CLK, XPT2046_MISO, XPT2046_MOSI, XPT2046_CS);
    ts.begin(touchSPI);
    ts.setRotation(0);

    tft.init();
    tft.setRotation(0);

    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.setTextSize(1);
    tft.setCursor(4, 4);
    tft.println(BUILD_ID);
    tft.setCursor(4, 18);
    tft.println("Loading LVGL UI...");

    pinMode(TFT_BL_PIN, OUTPUT);
    digitalWrite(TFT_BL_PIN, HIGH);

    pinMode(POT_PIN, INPUT);

    randomSeed(analogRead(POT_PIN) + millis());

    lv_init();

    lv_disp_draw_buf_init(&draw_buf, buf1, buf2, SCREEN_W * 30);

    static lv_disp_drv_t disp_drv;
    lv_disp_drv_init(&disp_drv);
    disp_drv.hor_res  = SCREEN_W;
    disp_drv.ver_res  = SCREEN_H;
    disp_drv.flush_cb = my_disp_flush;
    disp_drv.draw_buf = &draw_buf;
    lv_disp_drv_register(&disp_drv);

    static lv_indev_drv_t indev_drv;
    lv_indev_drv_init(&indev_drv);
    indev_drv.type    = LV_INDEV_TYPE_POINTER;
    indev_drv.read_cb = my_touch_read;
    lv_indev_drv_register(&indev_drv);

    build_ui();
    lv_timer_handler();

    Serial.println("[CYD] Init done (v23).");
}

void loop() {
    uint32_t now = millis();

    if (g_mp3 && g_mp3->isRunning()) {
        if (!g_mp3->loop()) {
            HandleTrackFinished();  // NEW behavior: auto-advance + autoplay
        }
    }

    static uint32_t lastUiUpdate = 0;
    if (now - lastUiUpdate >= 250) {
        lastUiUpdate = now;
        UpdatePlaybackUi();
    }

    static uint32_t lastTuneReadMs = 0;
    if (now - lastTuneReadMs >= 50) {
        lastTuneReadMs = now;
        UpdateTuning();
    }

    lv_timer_handler();

    delay(2);
}
