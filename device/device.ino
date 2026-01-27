/*
  SmartVocalCheck (ESP32 CYD Display)
  - LVGL UI only (BOOT / Start / Recording / Processing / Feedback / Error)
  - Sends touch events to ESP32-S3 via UART:
      EVT:START / EVT:STOP / EVT:CANCEL / EVT:BACK / EVT:RETRY
  - Receives commands from S3 via UART:
      SCR:BOOT / SCR:START / SCR:RECORDING / SCR:PROCESSING / SCR:FEEDBACK / SCR:ERROR
      SET:KEY=VALUE  (TITLE, STATUS, REC_SEC, SCORE, MSG, ERR_TITLE)

  FIXES INCLUDED:
  ✅ Boot/Splash screen shown by default until S3 sends SCR:START (or other screen)
  ✅ Feedback MSG is SCROLLABLE (panel + vertical scrollbar)
  ✅ Error MSG is SCROLLABLE too
  ✅ Separate vars for Feedback vs Error so text never cross-leaks
  ✅ On SCR:FEEDBACK / SCR:ERROR, clears that screen’s message first (prevents stale display)
  ✅ After setting a new message, scroll resets to top

  NEW MESSAGE HANDLING (ONLY CODE CHANGED):
  ✅ Supports chunked protocol from S3:
       MSG:BEGIN=<len>
       MSG:ADD=<text...>
       MSG:END=1
  ✅ Backward compatible with old:
       SET:MSG=<short text>
  ✅ Does NOT trim MSG:ADD lines (preserves spaces)
  ✅ Avoids blank/garbled text by assembling full message before applying to label
*/

#include <Arduino.h>
#include <TFT_eSPI.h>
#include <lvgl.h>
#include <XPT2046_Touchscreen.h>

/* ========= CYD TOUCH PINS ========= */
#define TOUCH_CS   33
#define TOUCH_IRQ  36
#define TOUCH_SCK  25
#define TOUCH_MISO 39
#define TOUCH_MOSI 32

/* ========= UART LINK (CYD <-> S3) ========= */
static const uint32_t LINK_BAUD = 115200;
// CYD extended pins (recommended)
static const int LINK_RX = 35; // CYD RX (input-only)
static const int LINK_TX = 27; // CYD TX
HardwareSerial Link(2);

/* ========= TFT + Touch ========= */
TFT_eSPI tft;
SPIClass touchSPI(HSPI);
XPT2046_Touchscreen ts(TOUCH_CS, TOUCH_IRQ);

static lv_disp_draw_buf_t draw_buf;
static lv_color_t buf1[320 * 20];
static lv_color_t buf2[320 * 20];

static int X_MIN = 200, X_MAX = 3800, Y_MIN = 200, Y_MAX = 3800;
static uint32_t lastTickMs = 0;

/* ========= Screens + Widgets ========= */
static lv_obj_t *scr_boot=nullptr, *scr_start=nullptr, *scr_rec=nullptr, *scr_proc=nullptr, *scr_fb=nullptr, *scr_err=nullptr;

static lv_obj_t *lbl_boot_title=nullptr, *lbl_boot_status=nullptr;

static lv_obj_t *lbl_start_title=nullptr, *lbl_start_status=nullptr;
static lv_obj_t *lbl_rec_time=nullptr, *lbl_rec_status=nullptr;
static lv_obj_t *lbl_proc_status=nullptr;

static lv_obj_t *lbl_fb_score=nullptr;
static lv_obj_t *fb_msg_panel=nullptr;      // ✅ scroll container
static lv_obj_t *lbl_fb_msg=nullptr;

static lv_obj_t *lbl_err_title=nullptr;
static lv_obj_t *err_msg_panel=nullptr;     // ✅ scroll container
static lv_obj_t *lbl_err_msg=nullptr;

/* ========= Per-screen state values ========= */
static String g_title = "SmartVocalCheck";

// shared status + recording time
static String g_status  = "Ready";
static String g_rec_sec = "0";

// feedback-only
static String g_fb_score = "0";
static String g_fb_msg   = "";

// error-only
static String g_err_title = "ERROR";
static String g_err_msg   = "";

/* =========================================================
   NEW: Chunked message assembly
   ========================================================= */
static bool   msgBuilding = false;
static size_t msgExpectLen = 0;
static String msgBuildBuf = "";

static void msgBegin(size_t len) {
  msgBuilding = true;
  msgExpectLen = len;
  msgBuildBuf = "";
  // Reserve to reduce fragmentation; cap to avoid huge allocations
  size_t cap = (len > 0 && len < 6000) ? (len + 16) : 1024;
  msgBuildBuf.reserve(cap);
}

static void msgAddRaw(const String& part) {
  if (!msgBuilding) return;
  msgBuildBuf += part;
}

static void msgCommitToCurrentScreen() {
  // Put message into FEEDBACK or ERROR depending on active screen
  lv_obj_t* cur = lv_scr_act();
  if (cur == scr_err) {
    g_err_msg = msgBuildBuf;
    // apply will also reset scroll to top
    // (keeps your UI behavior)
    // NOTE: applyErrorLabels uses err_msg_panel scroll_to_y(0)
    // so it always shows start of message
    // even after new chunks arrive.
    // But we only apply once at END to avoid flicker/blank.
    // ----
    // apply:
    if (lbl_err_msg) lv_label_set_text(lbl_err_msg, g_err_msg.c_str());
    if (err_msg_panel) lv_obj_scroll_to_y(err_msg_panel, 0, LV_ANIM_OFF);
  } else {
    g_fb_msg = msgBuildBuf;
    if (lbl_fb_msg) lv_label_set_text(lbl_fb_msg, g_fb_msg.c_str());
    if (fb_msg_panel) lv_obj_scroll_to_y(fb_msg_panel, 0, LV_ANIM_OFF);
  }
}

static void msgEnd() {
  if (!msgBuilding) return;
  msgBuilding = false;

  // Commit once to avoid LVGL blank/flicker during partial UTF-8 fragments
  msgCommitToCurrentScreen();
}

/* =========================================================
   LVGL display flush
   ========================================================= */
static void my_disp_flush(lv_disp_drv_t *disp, const lv_area_t *area, lv_color_t *color_p)
{
  uint32_t w = area->x2 - area->x1 + 1;
  uint32_t h = area->y2 - area->y1 + 1;

  tft.startWrite();
  tft.setAddrWindow(area->x1, area->y1, w, h);
  tft.pushColors((uint16_t *)&color_p->full, w * h, true);
  tft.endWrite();

  lv_disp_flush_ready(disp);
}

/* =========================================================
   Touch read
   ========================================================= */
static void my_touch_read(lv_indev_drv_t *indev, lv_indev_data_t *data)
{
  (void)indev;
  TS_Point p = ts.getPoint();
  bool pressed = (p.z > 50 && p.z < 4000);

  if (!pressed) {
    data->state = LV_INDEV_STATE_RELEASED;
    return;
  }

  int x = map(p.x, X_MIN, X_MAX, 0, 319);
  int y = map(p.y, Y_MIN, Y_MAX, 0, 239);

  x = constrain(x, 0, 319);
  y = constrain(y, 0, 239);

  data->state = LV_INDEV_STATE_PRESSED;
  data->point.x = x;
  data->point.y = y;
}

/* =========================================================
   UART helpers
   ========================================================= */
static void linkSendEvt(const char* evt) {
  Link.print("EVT:");
  Link.print(evt);
  Link.print("\n");
}

static String lineBuf;

/* =========================================================
   Label apply helpers
   ========================================================= */
static void applyBootLabels() {
  if (lbl_boot_title)  lv_label_set_text(lbl_boot_title, g_title.c_str());
  if (lbl_boot_status) lv_label_set_text(lbl_boot_status, g_status.c_str());
}

static void applyStartLabels() {
  if (lbl_start_title)  lv_label_set_text(lbl_start_title, g_title.c_str());
  if (lbl_start_status) lv_label_set_text(lbl_start_status, g_status.c_str());
}

static void applyRecLabels() {
  if (lbl_rec_time) {
    String t = "Time: " + g_rec_sec + " sec";
    lv_label_set_text(lbl_rec_time, t.c_str());
  }
  if (lbl_rec_status) lv_label_set_text(lbl_rec_status, g_status.c_str());
}

static void applyProcLabels() {
  if (lbl_proc_status) lv_label_set_text(lbl_proc_status, g_status.c_str());
}

static void applyFeedbackLabels() {
  if (lbl_fb_score) {
    String s = "Score: " + g_fb_score;
    lv_label_set_text(lbl_fb_score, s.c_str());
  }
  if (lbl_fb_msg) lv_label_set_text(lbl_fb_msg, g_fb_msg.c_str());
  // ✅ reset scroll to top when updated
  if (fb_msg_panel) lv_obj_scroll_to_y(fb_msg_panel, 0, LV_ANIM_OFF);
}

static void applyErrorLabels() {
  if (lbl_err_title) lv_label_set_text(lbl_err_title, g_err_title.c_str());
  if (lbl_err_msg)   lv_label_set_text(lbl_err_msg, g_err_msg.c_str());
  // ✅ reset scroll to top when updated
  if (err_msg_panel) lv_obj_scroll_to_y(err_msg_panel, 0, LV_ANIM_OFF);
}

/* =========================================================
   Screen switching (clears stale fields on SCR:)
   ========================================================= */
static void handleScr(const String& scr) {
  // If a screen changes while building a message, stop building
  // (prevents committing message into wrong screen)
  if (msgBuilding) {
    msgBuilding = false;
    msgBuildBuf = "";
    msgExpectLen = 0;
  }

  if (scr == "BOOT") {
    lv_scr_load(scr_boot);
    applyBootLabels();
    return;
  }

  if (scr == "START") {
    lv_scr_load(scr_start);
    applyStartLabels();
    return;
  }

  if (scr == "RECORDING") {
    lv_scr_load(scr_rec);
    applyRecLabels();
    return;
  }

  if (scr == "PROCESSING") {
    lv_scr_load(scr_proc);
    applyProcLabels();
    return;
  }

  if (scr == "FEEDBACK") {
    // ✅ clear feedback fields right on screen switch
    g_fb_score = "0";
    g_fb_msg = "";
    lv_scr_load(scr_fb);
    applyFeedbackLabels();
    return;
  }

  if (scr == "ERROR") {
    // ✅ clear error fields right on screen switch
    g_err_title = "ERROR";
    g_err_msg = "";
    lv_scr_load(scr_err);
    applyErrorLabels();
    return;
  }
}

/* =========================================================
   SET parser (routes MSG to correct vars)
   ========================================================= */
static void handleSet(const String& kv) {
  int eq = kv.indexOf('=');
  if (eq < 0) return;

  String key = kv.substring(0, eq);
  String val = kv.substring(eq + 1);

  if (key == "TITLE") {
    g_title = val;
    applyBootLabels();
    applyStartLabels();
  }
  else if (key == "STATUS") {
    g_status = val;
    applyBootLabels();
    applyStartLabels();
    applyRecLabels();
    applyProcLabels();
  }
  else if (key == "REC_SEC") {
    g_rec_sec = val;
    applyRecLabels();
  }
  else if (key == "SCORE") {
    g_fb_score = val;
    applyFeedbackLabels();
  }
  else if (key == "ERR_TITLE") {
    g_err_title = val;
    applyErrorLabels();
  }
  else if (key == "MSG") {
    // Backward compatible single-line message
    // (S3 should prefer MSG:BEGIN/ADD/END for long text)
    lv_obj_t* cur = lv_scr_act();
    if (cur == scr_err) {
      g_err_msg = val;
      applyErrorLabels();
    } else if (cur == scr_fb) {
      g_fb_msg = val;
      applyFeedbackLabels();
    } else {
      g_fb_msg = val;
      applyFeedbackLabels();
    }
  }
}

/* =========================================================
   Line handler (UPDATED: handles MSG:BEGIN/ADD/END)
   ========================================================= */
static void handleLine(const String& s) {
  // Chunked message protocol from S3
  if (s.startsWith("MSG:BEGIN=")) {
    String n = s.substring(strlen("MSG:BEGIN="));
    n.trim();
    msgBegin((size_t)n.toInt());
    return;
  }
  if (s.startsWith("MSG:ADD=")) {
    // IMPORTANT: do NOT trim - preserve spaces exactly
    String part = s.substring(strlen("MSG:ADD="));
    msgAddRaw(part);
    return;
  }
  if (s.startsWith("MSG:END=")) {
    msgEnd();
    return;
  }

  if (s.startsWith("SCR:")) {
    String scr = s.substring(4);
    String tmp = scr;
    tmp.trim();
    handleScr(tmp);
    return;
  }
  if (s.startsWith("SET:")) {
    String kv = s.substring(4);
    String tmp = kv;
    tmp.trim();
    handleSet(tmp);
    return;
  }
}

/* =========================================================
   UART polling (UPDATED: do NOT lineBuf.trim() for message safety)
   ========================================================= */
static void linkPoll() {
  while (Link.available()) {
    char c = (char)Link.read();
    if (c == '\n') {
      // DO NOT trim() entire line: it can erase leading/trailing spaces in MSG:ADD parts
      // Only strip a single trailing '\r' if present.
      if (lineBuf.endsWith("\r")) lineBuf.remove(lineBuf.length() - 1);

      if (lineBuf.length()) handleLine(lineBuf);
      lineBuf = "";
    } else {
      // keep everything including '\r' (we'll remove at end), except avoid overflow
      if (lineBuf.length() < 240) lineBuf += c;
      else lineBuf = ""; // overflow protection
    }
  }
}

/* =========================================================
   UI helpers
   ========================================================= */
static void top_bar(lv_obj_t *scr, const char *title)
{
  lv_obj_t *bar = lv_obj_create(scr);
  lv_obj_set_size(bar, 320, 40);
  lv_obj_align(bar, LV_ALIGN_TOP_MID, 0, 0);
  lv_obj_clear_flag(bar, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_style_pad_all(bar, 6, 0);

  lv_obj_t *lbl = lv_label_create(bar);
  lv_label_set_text(lbl, title);
  lv_obj_center(lbl);
}

static lv_obj_t* make_btn(lv_obj_t* parent, const char* txt, lv_align_t align, int x, int y,
                          int w, int h, void(*onClick)(lv_event_t*)) {
  lv_obj_t* btn = lv_btn_create(parent);
  lv_obj_set_size(btn, w, h);
  lv_obj_align(btn, align, x, y);
  lv_obj_clear_flag(btn, LV_OBJ_FLAG_SCROLLABLE);

  lv_obj_t* lbl = lv_label_create(btn);
  lv_label_set_text(lbl, txt);
  lv_obj_center(lbl);

  lv_obj_add_event_cb(btn, onClick, LV_EVENT_CLICKED, NULL);
  return btn;
}

/* =========================================================
   Screens
   ========================================================= */
static void onStart(lv_event_t*)  { linkSendEvt("START"); }
static void onStop(lv_event_t*)   { linkSendEvt("STOP"); }
static void onCancel(lv_event_t*) { linkSendEvt("CANCEL"); }
static void onBack(lv_event_t*)   { linkSendEvt("BACK"); }
static void onRetry(lv_event_t*)  { linkSendEvt("RETRY"); }

/* ---- BOOT / Splash ---- */
static void create_boot() {
  scr_boot = lv_obj_create(NULL);
  lv_obj_clear_flag(scr_boot, LV_OBJ_FLAG_SCROLLABLE);
  top_bar(scr_boot, "Starting...");

  lbl_boot_title = lv_label_create(scr_boot);
  lv_label_set_text(lbl_boot_title, g_title.c_str());
  lv_obj_align(lbl_boot_title, LV_ALIGN_TOP_MID, 0, 70);

  lbl_boot_status = lv_label_create(scr_boot);
  lv_label_set_text(lbl_boot_status, "Waiting for ESP32-S3...");
  lv_obj_align(lbl_boot_status, LV_ALIGN_TOP_MID, 0, 100);

  lv_obj_t *hint = lv_label_create(scr_boot);
  lv_label_set_text(hint, "Please wait");
  lv_obj_align(hint, LV_ALIGN_TOP_MID, 0, 130);
}

static void create_start() {
  scr_start = lv_obj_create(NULL);
  lv_obj_clear_flag(scr_start, LV_OBJ_FLAG_SCROLLABLE);
  top_bar(scr_start, "SmartVocalCheck");

  lbl_start_title = lv_label_create(scr_start);
  lv_label_set_text(lbl_start_title, g_title.c_str());
  lv_obj_align(lbl_start_title, LV_ALIGN_TOP_MID, 0, 60);

  lbl_start_status = lv_label_create(scr_start);
  lv_label_set_text(lbl_start_status, g_status.c_str());
  lv_obj_align(lbl_start_status, LV_ALIGN_TOP_MID, 0, 90);

  make_btn(scr_start, "START", LV_ALIGN_CENTER, 0, 30, 220, 70, onStart);
}

static void create_recording() {
  scr_rec = lv_obj_create(NULL);
  lv_obj_clear_flag(scr_rec, LV_OBJ_FLAG_SCROLLABLE);
  top_bar(scr_rec, "Recording");

  lbl_rec_time = lv_label_create(scr_rec);
  lv_label_set_text(lbl_rec_time, "Time: 0 sec");
  lv_obj_align(lbl_rec_time, LV_ALIGN_TOP_MID, 0, 70);

  lbl_rec_status = lv_label_create(scr_rec);
  lv_label_set_text(lbl_rec_status, "Recording...");
  lv_obj_align(lbl_rec_status, LV_ALIGN_TOP_MID, 0, 100);

  make_btn(scr_rec, "STOP", LV_ALIGN_BOTTOM_MID, 0, -18, 220, 60, onStop);
}

static void create_processing() {
  scr_proc = lv_obj_create(NULL);
  lv_obj_clear_flag(scr_proc, LV_OBJ_FLAG_SCROLLABLE);
  top_bar(scr_proc, "Processing");

  lbl_proc_status = lv_label_create(scr_proc);
  lv_label_set_text(lbl_proc_status, "Uploading...");
  lv_obj_align(lbl_proc_status, LV_ALIGN_CENTER, 0, -10);

  make_btn(scr_proc, "CANCEL", LV_ALIGN_BOTTOM_MID, 0, -18, 220, 60, onCancel);
}

static void create_feedback() {
  scr_fb = lv_obj_create(NULL);
  lv_obj_clear_flag(scr_fb, LV_OBJ_FLAG_SCROLLABLE);
  top_bar(scr_fb, "Feedback");

  lbl_fb_score = lv_label_create(scr_fb);
  lv_label_set_text(lbl_fb_score, "Score: 0");
  lv_obj_align(lbl_fb_score, LV_ALIGN_TOP_LEFT, 12, 55);

  // ✅ Scrollable panel for long message
  fb_msg_panel = lv_obj_create(scr_fb);
  lv_obj_set_size(fb_msg_panel, 296, 105);
  lv_obj_align(fb_msg_panel, LV_ALIGN_TOP_LEFT, 12, 80);
  lv_obj_set_scroll_dir(fb_msg_panel, LV_DIR_VER);
  lv_obj_set_scrollbar_mode(fb_msg_panel, LV_SCROLLBAR_MODE_AUTO);
  lv_obj_clear_flag(fb_msg_panel, LV_OBJ_FLAG_SCROLL_CHAIN);
  lv_obj_set_style_pad_all(fb_msg_panel, 6, 0);

  lbl_fb_msg = lv_label_create(fb_msg_panel);
  lv_label_set_long_mode(lbl_fb_msg, LV_LABEL_LONG_WRAP);
  lv_obj_set_width(lbl_fb_msg, 280);
  lv_label_set_text(lbl_fb_msg, "");
  lv_obj_align(lbl_fb_msg, LV_ALIGN_TOP_LEFT, 0, 0);

  make_btn(scr_fb, "RETRY", LV_ALIGN_BOTTOM_LEFT, 12, -2, 140, 35, onRetry);
  make_btn(scr_fb, "BACK",  LV_ALIGN_BOTTOM_RIGHT, -12, -2, 140, 35, onBack);
}

static void create_error() {
  scr_err = lv_obj_create(NULL);
  lv_obj_clear_flag(scr_err, LV_OBJ_FLAG_SCROLLABLE);
  top_bar(scr_err, "Error");

  lbl_err_title = lv_label_create(scr_err);
  lv_label_set_text(lbl_err_title, "ERROR");
  lv_obj_align(lbl_err_title, LV_ALIGN_TOP_LEFT, 12, 55);

  // ✅ Scrollable panel for long error details
  err_msg_panel = lv_obj_create(scr_err);
  lv_obj_set_size(err_msg_panel, 296, 105);
  lv_obj_align(err_msg_panel, LV_ALIGN_TOP_LEFT, 12, 80);
  lv_obj_set_scroll_dir(err_msg_panel, LV_DIR_VER);
  lv_obj_set_scrollbar_mode(err_msg_panel, LV_SCROLLBAR_MODE_AUTO);
  lv_obj_clear_flag(err_msg_panel, LV_OBJ_FLAG_SCROLL_CHAIN);
  lv_obj_set_style_pad_all(err_msg_panel, 6, 0);

  lbl_err_msg = lv_label_create(err_msg_panel);
  lv_label_set_long_mode(lbl_err_msg, LV_LABEL_LONG_WRAP);
  lv_obj_set_width(lbl_err_msg, 280);
  lv_label_set_text(lbl_err_msg, "");
  lv_obj_align(lbl_err_msg, LV_ALIGN_TOP_LEFT, 0, 0);

  make_btn(scr_err, "BACK", LV_ALIGN_BOTTOM_MID, 0, -18, 220, 60, onBack);
}

/* =========================================================
   Setup/Loop
   ========================================================= */
void setup()
{
  Serial.begin(115200);
  delay(200);

  // Link UART
  Link.begin(LINK_BAUD, SERIAL_8N1, LINK_RX, LINK_TX);

  tft.init();
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);

  touchSPI.begin(TOUCH_SCK, TOUCH_MISO, TOUCH_MOSI, TOUCH_CS);
  ts.begin(touchSPI);
  ts.setRotation(1);

  lv_init();
  lv_disp_draw_buf_init(&draw_buf, buf1, buf2, 320 * 20);

  static lv_disp_drv_t disp_drv;
  lv_disp_drv_init(&disp_drv);
  disp_drv.hor_res = 320;
  disp_drv.ver_res = 240;
  disp_drv.flush_cb = my_disp_flush;
  disp_drv.draw_buf = &draw_buf;
  lv_disp_drv_register(&disp_drv);

  static lv_indev_drv_t indev_drv;
  lv_indev_drv_init(&indev_drv);
  indev_drv.type = LV_INDEV_TYPE_POINTER;
  indev_drv.read_cb = my_touch_read;
  lv_indev_drv_register(&indev_drv);

  create_boot();
  create_start();
  create_recording();
  create_processing();
  create_feedback();
  create_error();

  // ✅ Default to BOOT until S3 says SCR:START
  g_status = "Waiting for ESP32-S3...";
  applyBootLabels();
  lv_scr_load(scr_boot);

  lastTickMs = millis();
}

void loop()
{
  // LVGL tick
  uint32_t now = millis();
  uint32_t diff = now - lastTickMs;
  if (diff) { lv_tick_inc(diff); lastTickMs = now; }

  lv_timer_handler();
  linkPoll();

  delay(5);
}
