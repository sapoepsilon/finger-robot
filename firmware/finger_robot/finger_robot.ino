#include <Arduino.h>
#include "esp_camera.h"
#include "img_converters.h"
#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "USB.h"
#include "USBHID.h"
#include "USBHIDKeyboard.h"
#include "USBHIDMouse.h"
#include "USBHIDConsumerControl.h"
#include "tusb.h"
#include "device/dcd.h"

#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

// ============================================================================
// Finger Robot — Unified Single-MCU Firmware (Freenove ESP32-S3-WROOM CAM)
// ============================================================================
// Combines:
//   1. Camera capture (OV2640/OV3660 HW JPEG, GC0308 RGB565 + SW JPEG q=85)
//   2. SG90 servo presser on GPIO 14 via hardware MCPWM (1 MHz, 50 Hz)
//   3. Native USB-OTG composite HID (GPIO 19/20): Keyboard + AbsMouse + Media
//   4. Dual control transport: USB-UART Serial0 (115200) + optional BLE NUS
//
// Compile with FQBN:
//   esp32:esp32:esp32s3:USBMode=default,CDCOnBoot=default,PSRAM=opi,FlashSize=8M,PartitionScheme=huge_app
// ============================================================================

#if !SOC_USB_OTG_SUPPORTED || !CONFIG_TINYUSB_HID_ENABLED || ARDUINO_USB_MODE != 0 || ARDUINO_USB_CDC_ON_BOOT != 0
#error "Build with USBMode=default,CDCOnBoot=default (USB-OTG TinyUSB HID only, Serial on UART0)"
#endif

// SECURITY NOTE:
// The BLE Nordic UART Service ("finger-robot") is UNAUTHENTICATED: any nearby
// BLE central in radio range can connect and inject HID keystrokes, mouse
// clicks, or servo button presses. Set ENABLE_BLE to 0 (or pass --no-ble to
// flash.sh) in shared or untrusted physical spaces to restrict control to the
// wired USB-UART port.
#ifndef ENABLE_BLE
#define ENABLE_BLE 1
#endif

#if ENABLE_BLE
#include <BLE.h>
#endif

#define FW_VERSION "1.1.0"

// ----------------------------------------------------------------------------
// Freenove ESP32-S3-WROOM CAM (FNK0085) Camera Pinout (LEDC_TIMER_0 / CH0)
// ----------------------------------------------------------------------------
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

// ----------------------------------------------------------------------------
// SG90 Servo on GPIO 14 via ESP32-S3 Hardware MCPWM (NOT LEDC, NO bit-bang)
// ----------------------------------------------------------------------------
// LEDC shares a global clock source on ESP32-S3 with esp_camera's 20 MHz XCLK,
// which corrupts 50 Hz servo pulse widths. Critical-section bit-banging blocks
// TinyUSB's 1 ms SOF interrupts. Hardware MCPWM runs completely independently at
// 1 MHz (1 tick = 1 us, 20000 ticks = 50 Hz) with zero interrupt masking.
#define SERVO_GPIO_NUM      14
#define SERVO_MCPWM_GROUP   0
#define SERVO_TIMER_RES_HZ  1000000
#define SERVO_PERIOD_US     20000

// Hard safety limits
#define SERVO_MIN_US        550
#define SERVO_MAX_US        2450
#define REST_US             550
#define DEFAULT_PRESS_US    2100
#define MIN_HOLD_MS         100
#define MAX_HOLD_MS         15000
#define RAMP_STEP_US        22
#define SETTLE_START_FRAMES 25
#define SETTLE_END_FRAMES   35

#define HID_ABS_MAX         32767
#define LINE_BUF_SIZE       1024
#define USB_WAKE_WAIT_MS    1000
#define USB_DETACH_MS       500
#define USB_ENUM_WAIT_MS    3000

// ----------------------------------------------------------------------------
// Native USB-OTG HID Objects (Keyboard first to advertise Boot Keyboard)
// ----------------------------------------------------------------------------
static USBHIDKeyboard Keyboard;
static USBHIDAbsoluteMouse Mouse;
static USBHIDConsumerControl ConsumerControl;
static USBHID HID;

static volatile bool usb_mounted_event = false;
static volatile bool usb_suspended_event = false;
static volatile bool usb_disconnect_pending = false;
static volatile bool usb_wake_allowed = false;

static int16_t mouse_x = 0;
static int16_t mouse_y = 0;
static uint8_t mouse_buttons = 0;

// ----------------------------------------------------------------------------
// Camera & Transport State
// ----------------------------------------------------------------------------
static bool cam_ok = false;
static bool use_sw_jpeg = false;
static bool flip_state = false;
static uint16_t sensor_pid = 0;
static char sensor_name[24] = "none";

static bool ble_ok = false;
#if ENABLE_BLE
static BLEStream bleSerial(1024);
static const char *BLE_DEVICE_NAME = "finger-robot";
static volatile bool ble_disconnect_pending = false;
#endif

enum Transport {
  TRANSPORT_SERIAL = 0,
  TRANSPORT_BLE = 1,
};

static char serial_line_buf[LINE_BUF_SIZE];
static size_t serial_line_len = 0;
static bool serial_line_overflow = false;

#if ENABLE_BLE
static char ble_line_buf[LINE_BUF_SIZE];
static size_t ble_line_len = 0;
static bool ble_line_overflow = false;
#endif

// ----------------------------------------------------------------------------
// Hardware MCPWM Servo State
// ----------------------------------------------------------------------------
static mcpwm_timer_handle_t servo_timer = NULL;
static mcpwm_oper_handle_t servo_oper = NULL;
static mcpwm_cmpr_handle_t servo_cmpr = NULL;
static mcpwm_gen_handle_t servo_gen = NULL;
static bool servo_attached = false;
static int servo_current_us = REST_US;

// ----------------------------------------------------------------------------
// Transport Output Helpers (USB-UART Serial0 + Optional BLE NUS)
// ----------------------------------------------------------------------------
#if ENABLE_BLE
static bool ble_write_reliable(const uint8_t *buf, size_t len) {
  if (!ble_ok || !bleSerial.isConnected()) {
    return false;
  }

  uint16_t mtu = BLE.getMTU();
  auto peers = bleSerial.peers();
  for (const auto &p : peers) {
    uint16_t pm = p.getMTU();
    if (pm >= 23 && pm < mtu) {
      mtu = pm;
    }
  }
  size_t max_chunk = (mtu > 3) ? (size_t)(mtu - 3) : 20;
  if (max_chunk > 180) {
    max_chunk = 180;
  }

  size_t sent = 0;
  uint32_t stall_start = millis();
  while (sent < len) {
    if (!bleSerial.isConnected()) {
      return false;
    }
    size_t chunk = len - sent;
    if (chunk > max_chunk) {
      chunk = max_chunk;
    }
    size_t n = bleSerial.write(buf + sent, chunk);
    if (n > 0) {
      sent += n;
      stall_start = millis();
      if (sent < len) {
        delay(28);
      }
    } else {
      if (millis() - stall_start > 5000) {
        return false;
      }
      delay(25);
    }
  }
  return true;
}
#endif

static void write_serial_bytes(const uint8_t *buf, size_t len) {
  size_t remaining = len;
  while (remaining > 0) {
    size_t chunk = remaining > 512 ? 512 : remaining;
    size_t written = Serial.write(buf, chunk);
    Serial.flush();
    buf += written;
    remaining -= written;
  }
}

static bool tx_write_bytes(Transport tx, const uint8_t *buf, size_t len) {
#if ENABLE_BLE
  if (tx == TRANSPORT_BLE) {
    return ble_write_reliable(buf, len);
  }
#else
  (void)tx;
#endif
  write_serial_bytes(buf, len);
  return true;
}

static void tx_println(Transport tx, const char *s) {
#if ENABLE_BLE
  if (tx == TRANSPORT_BLE) {
    size_t len = strlen(s);
    uint8_t tmp[256];
    if (len + 1 <= sizeof(tmp)) {
      memcpy(tmp, s, len);
      tmp[len] = '\n';
      ble_write_reliable(tmp, len + 1);
    } else {
      ble_write_reliable((const uint8_t *)s, len);
      const uint8_t nl = '\n';
      ble_write_reliable(&nl, 1);
    }
    return;
  }
#else
  (void)tx;
#endif
  Serial.println(s);
  Serial.flush();
}

static void tx_printf(Transport tx, const char *fmt, ...) {
  char buf[384];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  size_t len = (size_t)n;
  if (len >= sizeof(buf)) len = sizeof(buf) - 1;
#if ENABLE_BLE
  if (tx == TRANSPORT_BLE) {
    ble_write_reliable((const uint8_t *)buf, len);
    return;
  }
#else
  (void)tx;
#endif
  Serial.write((const uint8_t *)buf, len);
  Serial.flush();
}

// ----------------------------------------------------------------------------
// USB Event & HID Helpers
// ----------------------------------------------------------------------------
static void usb_event_cb(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data) {
  (void)arg;
  if (event_base == ARDUINO_USB_EVENTS) {
    switch (event_id) {
      case ARDUINO_USB_STARTED_EVENT:
        usb_mounted_event = true;
        usb_suspended_event = false;
        usb_wake_allowed = false;
        break;
      case ARDUINO_USB_STOPPED_EVENT:
        usb_mounted_event = false;
        usb_suspended_event = false;
        usb_wake_allowed = false;
        usb_disconnect_pending = true;
        break;
      case ARDUINO_USB_SUSPEND_EVENT:
        usb_suspended_event = true;
        usb_wake_allowed = ((arduino_usb_event_data_t *)event_data)->suspend.remote_wakeup_en;
        break;
      case ARDUINO_USB_RESUME_EVENT:
        usb_suspended_event = false;
        usb_wake_allowed = false;
        break;
      default:
        break;
    }
  }
}

// Use TinyUSB's own state, not (bool)USB: the Arduino flag stays true after a bus
// reset. The board has no VBUS sensing, so an unplugged or powered-off target
// still reads as mounted, but suspended.
static bool hid_is_ready() {
  return tud_mounted() && HID.ready();
}

// Mounted and awake, but the host has not collected the last report yet.
static bool hid_is_busy() {
  return tud_ready() && !HID.ready();
}

// Ask a suspended host to resume, as a key press on any keyboard does.
static bool hid_wake_host() {
  uint32_t start = millis();
  while (tud_mounted() && tud_suspended()) {
    // tud_remote_wakeup() refuses unless the host allowed it before suspending.
    if ((!tud_remote_wakeup() && tud_suspended()) || (millis() - start) >= USB_WAKE_WAIT_MS) {
      return false;
    }
    // The host drives resume for 20 ms or more; signal again if it did not notice.
    for (int i = 0; i < 100 && tud_suspended(); i++) {
      delay(1);
    }
  }
  return tud_mounted();
}

static bool hid_wait_ready(uint32_t max_wait_ms = 20) {
  // Never block when the host is powered off, disconnected, or pre-xHCI.
  if (!tud_mounted() || !hid_wake_host()) {
    return false;
  }
  uint32_t start = millis();
  while (!HID.ready()) {
    if (!tud_mounted() || (millis() - start) >= max_wait_ms) {
      return false;
    }
    delay(1);
  }
  return true;
}

static void tx_usb_not_ready(Transport tx) {
  tx_printf(tx, "ERR usb_not_ready usb_mounted=%d suspended=%d wake=%d busy=%d\n",
            tud_mounted() ? 1 : 0,
            tud_suspended() ? 1 : 0,
            usb_wake_allowed ? 1 : 0,
            hid_is_busy() ? 1 : 0);
}

static bool hid_in_boot_protocol() {
  return tud_hid_n_get_protocol(0) == HID_PROTOCOL_BOOT;
}

static void hid_release_all() {
  Keyboard.releaseAll();
  mouse_buttons = 0;
  Mouse.release(MOUSE_ALL);
  if (hid_is_ready() && !hid_in_boot_protocol()) {
    ConsumerControl.release();
  }
}

static void service_disconnect_releases() {
  bool release_needed = false;
  if (usb_disconnect_pending) {
    usb_disconnect_pending = false;
    release_needed = true;
  }
#if ENABLE_BLE
  if (ble_disconnect_pending) {
    ble_disconnect_pending = false;
    release_needed = true;
  }
#endif
  if (release_needed) {
    hid_release_all();
  }
}

// ----------------------------------------------------------------------------
// Hardware MCPWM Servo Control (GPIO 14)
// ----------------------------------------------------------------------------
static int clamp_servo_us(long us) {
  if (us < SERVO_MIN_US) return SERVO_MIN_US;
  if (us > SERVO_MAX_US) return SERVO_MAX_US;
  return (int)us;
}

static void servo_detach() {
  if (servo_timer) {
    mcpwm_timer_start_stop(servo_timer, MCPWM_TIMER_STOP_EMPTY);
  }
  if (servo_gen) {
    mcpwm_generator_set_force_level(servo_gen, 0, true);
    mcpwm_del_generator(servo_gen);
    servo_gen = NULL;
  }
  if (servo_cmpr) {
    mcpwm_del_comparator(servo_cmpr);
    servo_cmpr = NULL;
  }
  if (servo_oper) {
    mcpwm_del_operator(servo_oper);
    servo_oper = NULL;
  }
  if (servo_timer) {
    mcpwm_timer_disable(servo_timer);
    mcpwm_del_timer(servo_timer);
    servo_timer = NULL;
  }
  gpio_reset_pin((gpio_num_t)SERVO_GPIO_NUM);
  pinMode(SERVO_GPIO_NUM, INPUT);
  servo_attached = false;
}

static bool servo_attach(int initial_us) {
  initial_us = clamp_servo_us(initial_us);
  if (servo_attached) {
    mcpwm_comparator_set_compare_value(servo_cmpr, (uint32_t)initial_us);
    servo_current_us = initial_us;
    return true;
  }

  mcpwm_timer_config_t timer_cfg = {};
  timer_cfg.group_id = SERVO_MCPWM_GROUP;
  timer_cfg.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
  timer_cfg.resolution_hz = SERVO_TIMER_RES_HZ;
  timer_cfg.count_mode = MCPWM_TIMER_COUNT_MODE_UP;
  timer_cfg.period_ticks = SERVO_PERIOD_US;
  if (mcpwm_new_timer(&timer_cfg, &servo_timer) != ESP_OK) {
    servo_detach();
    return false;
  }

  mcpwm_operator_config_t oper_cfg = {};
  oper_cfg.group_id = SERVO_MCPWM_GROUP;
  if (mcpwm_new_operator(&oper_cfg, &servo_oper) != ESP_OK) {
    servo_detach();
    return false;
  }
  if (mcpwm_operator_connect_timer(servo_oper, servo_timer) != ESP_OK) {
    servo_detach();
    return false;
  }

  mcpwm_comparator_config_t cmpr_cfg = {};
  cmpr_cfg.flags.update_cmp_on_tez = true;
  if (mcpwm_new_comparator(servo_oper, &cmpr_cfg, &servo_cmpr) != ESP_OK) {
    servo_detach();
    return false;
  }
  if (mcpwm_comparator_set_compare_value(servo_cmpr, (uint32_t)initial_us) != ESP_OK) {
    servo_detach();
    return false;
  }

  mcpwm_generator_config_t gen_cfg = {};
  gen_cfg.gen_gpio_num = SERVO_GPIO_NUM;
  if (mcpwm_new_generator(servo_oper, &gen_cfg, &servo_gen) != ESP_OK) {
    servo_detach();
    return false;
  }

  mcpwm_gen_timer_event_action_t empty_act = {};
  empty_act.direction = MCPWM_TIMER_DIRECTION_UP;
  empty_act.event = MCPWM_TIMER_EVENT_EMPTY;
  empty_act.action = MCPWM_GEN_ACTION_HIGH;
  if (mcpwm_generator_set_action_on_timer_event(servo_gen, empty_act) != ESP_OK) {
    servo_detach();
    return false;
  }

  mcpwm_gen_compare_event_action_t cmp_act = {};
  cmp_act.direction = MCPWM_TIMER_DIRECTION_UP;
  cmp_act.comparator = servo_cmpr;
  cmp_act.action = MCPWM_GEN_ACTION_LOW;
  if (mcpwm_generator_set_action_on_compare_event(servo_gen, cmp_act) != ESP_OK) {
    servo_detach();
    return false;
  }

  if (mcpwm_timer_enable(servo_timer) != ESP_OK) {
    servo_detach();
    return false;
  }
  if (mcpwm_timer_start_stop(servo_timer, MCPWM_TIMER_START_NO_STOP) != ESP_OK) {
    servo_detach();
    return false;
  }

  servo_current_us = initial_us;
  servo_attached = true;
  return true;
}

static void servo_set_us(int us) {
  us = clamp_servo_us(us);
  if (servo_cmpr) {
    mcpwm_comparator_set_compare_value(servo_cmpr, (uint32_t)us);
  }
  servo_current_us = us;
}

static bool check_abort_stream(Stream &s) {
  while (s.available() > 0) {
    int ch = s.peek();
    if (ch == 'R' || ch == 'r') {
      while (s.available() > 0) {
        int c = s.read();
        if (c == '\n') break;
      }
      return true;
    }
    if (ch == '\r' || ch == '\n' || ch == ' ' || ch == '\t') {
      s.read();
    } else {
      break;
    }
  }
  return false;
}

static bool check_abort_any() {
  if (check_abort_stream(Serial)) return true;
#if ENABLE_BLE
  if (ble_ok && check_abort_stream(bleSerial)) return true;
#endif
  return false;
}

static bool servo_wait_frame(bool check_abort) {
  if (check_abort && check_abort_any()) {
    return true;
  }
  delay(20);
  if (check_abort && check_abort_any()) {
    return true;
  }
  return false;
}

static bool servo_hold_frames(int us, int frames, bool check_abort) {
  servo_set_us(us);
  for (int i = 0; i < frames; i++) {
    if (servo_wait_frame(check_abort)) {
      return true;
    }
  }
  return false;
}

static bool servo_ramp(int from_us, int to_us, bool check_abort) {
  int cur = clamp_servo_us(from_us);
  int dst = clamp_servo_us(to_us);
  while (cur != dst) {
    if (check_abort && check_abort_any()) {
      return true;
    }
    int diff = dst - cur;
    if (diff > RAMP_STEP_US) {
      cur += RAMP_STEP_US;
    } else if (diff < -RAMP_STEP_US) {
      cur -= RAMP_STEP_US;
    } else {
      cur = dst;
    }
    servo_set_us(cur);
    if (servo_wait_frame(check_abort)) {
      return true;
    }
  }
  return false;
}

static void servo_rest(Transport tx) {
  if (!servo_attach(servo_current_us)) {
    tx_println(tx, "ERR servo_mcpwm_init");
    return;
  }
  if (servo_current_us != REST_US) {
    servo_ramp(servo_current_us, REST_US, false);
  }
  servo_hold_frames(REST_US, SETTLE_END_FRAMES, false);
  servo_detach();
  tx_printf(tx, "OK rest us=%d\n", REST_US);
}

static void servo_move(long target_us_in, Transport tx) {
  int target_us = clamp_servo_us(target_us_in);
  if (!servo_attach(target_us)) {
    tx_println(tx, "ERR servo_mcpwm_init");
    return;
  }
  bool aborted = servo_hold_frames(target_us, SETTLE_END_FRAMES, true);
  if (aborted) {
    servo_ramp(servo_current_us, REST_US, false);
    servo_hold_frames(REST_US, SETTLE_END_FRAMES, false);
  }
  servo_detach();
  if (aborted) {
    tx_printf(tx, "OK move us=%d aborted=1\n", REST_US);
  } else {
    tx_printf(tx, "OK move us=%d\n", target_us);
  }
}

static void servo_press(long hold_ms_in, long press_us_in, long rest_us_in, Transport tx) {
  if (hold_ms_in < MIN_HOLD_MS) hold_ms_in = MIN_HOLD_MS;
  if (hold_ms_in > MAX_HOLD_MS) hold_ms_in = MAX_HOLD_MS;
  uint32_t hold_ms = (uint32_t)hold_ms_in;
  int press_us = clamp_servo_us(press_us_in);
  int rest_us = clamp_servo_us(rest_us_in);

  if (!servo_attach(rest_us)) {
    tx_println(tx, "ERR servo_mcpwm_init");
    return;
  }

  tx_printf(tx, "OK press_start hold_ms=%lu press_us=%d rest_us=%d\n",
            (unsigned long)hold_ms, press_us, rest_us);

  // 1. Settle at rest_us before ramping
  bool aborted = servo_hold_frames(rest_us, SETTLE_START_FRAMES, true);

  // 2. Smooth ramp from rest_us to press_us (<= 22 us / 20 ms frame)
  if (!aborted) {
    aborted = servo_ramp(rest_us, press_us, true);
  }

  // 3. Hold press_us with hard 15 s watchdog + live 'R' abort
  if (!aborted) {
    servo_set_us(press_us);
    uint32_t t0 = millis();
    while (true) {
      uint32_t elapsed = millis() - t0;
      if (elapsed >= hold_ms || elapsed >= MAX_HOLD_MS) {
        break;
      }
      if (servo_wait_frame(true)) {
        aborted = true;
        break;
      }
    }
  }

  // 4. Always smooth-ramp back from current pose to rest_us (never check abort on return)
  servo_ramp(servo_current_us, rest_us, false);

  // 5. Hold rest_us briefly then tri-state GPIO 14 so servo draws zero holding current
  servo_hold_frames(rest_us, SETTLE_END_FRAMES, false);
  servo_detach();

  tx_printf(tx, "OK press_done aborted=%d\n", aborted ? 1 : 0);
}

// ----------------------------------------------------------------------------
// Camera Helpers
// ----------------------------------------------------------------------------
static void fill_base_config(camera_config_t &config) {
  memset(&config, 0, sizeof(config));
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.grab_mode = CAMERA_GRAB_LATEST;
}

static bool init_camera() {
  camera_config_t config;
  fill_base_config(config);
  config.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    config.frame_size = FRAMESIZE_UXGA;
    config.jpeg_quality = 10;
    config.fb_count = 2;
    config.fb_location = CAMERA_FB_IN_PSRAM;
  } else {
    config.frame_size = FRAMESIZE_SVGA;
    config.jpeg_quality = 12;
    config.fb_count = 1;
    config.fb_location = CAMERA_FB_IN_DRAM;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err == ESP_ERR_NOT_SUPPORTED) {
    // Sensors without HW JPEG (e.g. GC0308) fall back to RGB565 + SW JPEG
    esp_camera_deinit();
    fill_base_config(config);
    config.pixel_format = PIXFORMAT_RGB565;
    config.fb_count = psramFound() ? 2 : 1;
    config.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;

    // GC0308 and other RGB565-only sensors fall back to VGA (640x480)
    config.frame_size = FRAMESIZE_VGA;
    err = esp_camera_init(&config);
    if (err == ESP_OK) {
      use_sw_jpeg = true;
    }
  }

  if (err != ESP_OK) {
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    sensor_pid = s->id.PID;
    camera_sensor_info_t *info = esp_camera_sensor_get_info(&s->id);
    if (info && info->name) {
      snprintf(sensor_name, sizeof(sensor_name), "%s", info->name);
    } else {
      snprintf(sensor_name, sizeof(sensor_name), "0x%04x", sensor_pid);
    }
    s->set_vflip(s, 0);
    s->set_hmirror(s, 0);
    s->set_exposure_ctrl(s, 1);
    s->set_aec2(s, 1);
    s->set_gain_ctrl(s, 1);
    s->set_whitebal(s, 1);
    s->set_awb_gain(s, 1);
  }
  return true;
}

static void capture_and_send(Transport tx) {
  if (!cam_ok) {
    tx_println(tx, "ERR cam_not_ready");
    return;
  }

  // Discard 2 warm-up frames so AEC / AWB settle
  for (int i = 0; i < 2; i++) {
    camera_fb_t *warm = esp_camera_fb_get();
    if (warm) {
      esp_camera_fb_return(warm);
    }
    delay(80);
  }

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    tx_println(tx, "ERR cam_fb_null");
    return;
  }

  uint8_t *jpg_buf = NULL;
  size_t jpg_len = 0;
  bool free_jpg = false;

  if (fb->format == PIXFORMAT_JPEG) {
    jpg_buf = fb->buf;
    jpg_len = fb->len;
  } else {
    if (!frame2jpg(fb, 85, &jpg_buf, &jpg_len)) {
      esp_camera_fb_return(fb);
      tx_println(tx, "ERR cam_encode_failed");
      return;
    }
    free_jpg = true;
  }

  tx_printf(tx, "CAM_FRAME w=%u h=%u fmt=%d\n",
            (unsigned)fb->width, (unsigned)fb->height, (int)fb->format);
  if (tx == TRANSPORT_BLE) delay(10);
  tx_printf(tx, "JPEG_BEGIN %u\n", (unsigned)jpg_len);
  if (tx == TRANSPORT_BLE) delay(10);
  bool ok = tx_write_bytes(tx, jpg_buf, jpg_len);
  if (ok) {
    if (tx == TRANSPORT_BLE) delay(10);
    tx_printf(tx, "\nJPEG_END\n");
  }

  if (free_jpg && jpg_buf) {
    free(jpg_buf);
  }
  esp_camera_fb_return(fb);
}

static void handle_exposure(const char *args, Transport tx) {
  if (!cam_ok) {
    tx_println(tx, "ERR cam_not_ready");
    return;
  }
  int aec_en = 1, aec_val = 300, agc_en = 1, agc_gain = 0;
  if (sscanf(args, "%d %d %d %d", &aec_en, &aec_val, &agc_en, &agc_gain) != 4) {
    tx_println(tx, "ERR bad_args");
    return;
  }
  sensor_t *s = esp_camera_sensor_get();
  if (!s) {
    tx_println(tx, "ERR no_sensor");
    return;
  }
  s->set_exposure_ctrl(s, aec_en ? 1 : 0);
  s->set_aec2(s, aec_en ? 1 : 0);
  if (!aec_en) {
    if (aec_val < 0) aec_val = 0;
    if (aec_val > 1200) aec_val = 1200;
    s->set_aec_value(s, aec_val);
  }
  s->set_gain_ctrl(s, agc_en ? 1 : 0);
  if (!agc_en) {
    if (agc_gain < 0) agc_gain = 0;
    if (agc_gain > 30) agc_gain = 30;
    s->set_agc_gain(s, agc_gain);
  }
  tx_printf(tx, "OK exposure aec_en=%d aec_val=%d agc_en=%d agc_gain=%d\n",
            aec_en ? 1 : 0, aec_val, agc_en ? 1 : 0, agc_gain);
}

// ----------------------------------------------------------------------------
// HID Keycode / Mouse / Media Parsers & Handlers
// ----------------------------------------------------------------------------
struct KeyAlias {
  const char *name;
  uint8_t code;
};

static const KeyAlias KEY_ALIASES[] = {
  {"cmd", HID_KEY_GUI_LEFT},
  {"command", HID_KEY_GUI_LEFT},
  {"gui", HID_KEY_GUI_LEFT},
  {"win", HID_KEY_GUI_LEFT},
  {"meta", HID_KEY_GUI_LEFT},
  {"super", HID_KEY_GUI_LEFT},
  {"lcmd", HID_KEY_GUI_LEFT},
  {"lgui", HID_KEY_GUI_LEFT},
  {"lwin", HID_KEY_GUI_LEFT},
  {"rcmd", HID_KEY_GUI_RIGHT},
  {"rgui", HID_KEY_GUI_RIGHT},
  {"rwin", HID_KEY_GUI_RIGHT},
  {"opt", HID_KEY_ALT_LEFT},
  {"option", HID_KEY_ALT_LEFT},
  {"alt", HID_KEY_ALT_LEFT},
  {"lopt", HID_KEY_ALT_LEFT},
  {"lalt", HID_KEY_ALT_LEFT},
  {"ropt", HID_KEY_ALT_RIGHT},
  {"ralt", HID_KEY_ALT_RIGHT},
  {"altgr", HID_KEY_ALT_RIGHT},
  {"ctrl", HID_KEY_CONTROL_LEFT},
  {"control", HID_KEY_CONTROL_LEFT},
  {"lctrl", HID_KEY_CONTROL_LEFT},
  {"rctrl", HID_KEY_CONTROL_RIGHT},
  {"shift", HID_KEY_SHIFT_LEFT},
  {"lshift", HID_KEY_SHIFT_LEFT},
  {"rshift", HID_KEY_SHIFT_RIGHT},
  {"enter", HID_KEY_ENTER},
  {"return", HID_KEY_ENTER},
  {"ret", HID_KEY_ENTER},
  {"esc", HID_KEY_ESCAPE},
  {"escape", HID_KEY_ESCAPE},
  {"tab", HID_KEY_TAB},
  {"space", HID_KEY_SPACE},
  {"spacebar", HID_KEY_SPACE},
  {"backspace", HID_KEY_BACKSPACE},
  {"bksp", HID_KEY_BACKSPACE},
  {"bs", HID_KEY_BACKSPACE},
  {"delete", HID_KEY_DELETE},
  {"del", HID_KEY_DELETE},
  {"fwddel", HID_KEY_DELETE},
  {"up", HID_KEY_ARROW_UP},
  {"up_arrow", HID_KEY_ARROW_UP},
  {"down", HID_KEY_ARROW_DOWN},
  {"down_arrow", HID_KEY_ARROW_DOWN},
  {"left", HID_KEY_ARROW_LEFT},
  {"left_arrow", HID_KEY_ARROW_LEFT},
  {"right", HID_KEY_ARROW_RIGHT},
  {"right_arrow", HID_KEY_ARROW_RIGHT},
  {"pgup", HID_KEY_PAGE_UP},
  {"pageup", HID_KEY_PAGE_UP},
  {"page_up", HID_KEY_PAGE_UP},
  {"pgdn", HID_KEY_PAGE_DOWN},
  {"pagedown", HID_KEY_PAGE_DOWN},
  {"page_down", HID_KEY_PAGE_DOWN},
  {"home", HID_KEY_HOME},
  {"end", HID_KEY_END},
  {"ins", HID_KEY_INSERT},
  {"insert", HID_KEY_INSERT},
  {"caps", HID_KEY_CAPS_LOCK},
  {"capslock", HID_KEY_CAPS_LOCK},
  {"caps_lock", HID_KEY_CAPS_LOCK},
  {"numlock", HID_KEY_NUM_LOCK},
  {"num_lock", HID_KEY_NUM_LOCK},
  {"scrolllock", HID_KEY_SCROLL_LOCK},
  {"scroll_lock", HID_KEY_SCROLL_LOCK},
  {"printscreen", HID_KEY_PRINT_SCREEN},
  {"print_screen", HID_KEY_PRINT_SCREEN},
  {"prtsc", HID_KEY_PRINT_SCREEN},
  {"pause", HID_KEY_PAUSE},
  {"menu", HID_KEY_APPLICATION},
  {"app", HID_KEY_APPLICATION},
  {"application", HID_KEY_APPLICATION},
  {"power", HID_KEY_POWER},
  {"-", HID_KEY_MINUS},
  {"minus", HID_KEY_MINUS},
  {"=", HID_KEY_EQUAL},
  {"equal", HID_KEY_EQUAL},
  {"equals", HID_KEY_EQUAL},
  {"[", HID_KEY_BRACKET_LEFT},
  {"lbracket", HID_KEY_BRACKET_LEFT},
  {"]", HID_KEY_BRACKET_RIGHT},
  {"rbracket", HID_KEY_BRACKET_RIGHT},
  {"\\", HID_KEY_BACKSLASH},
  {"backslash", HID_KEY_BACKSLASH},
  {";", HID_KEY_SEMICOLON},
  {"semicolon", HID_KEY_SEMICOLON},
  {"'", HID_KEY_APOSTROPHE},
  {"quote", HID_KEY_APOSTROPHE},
  {"apostrophe", HID_KEY_APOSTROPHE},
  {"`", HID_KEY_GRAVE},
  {"grave", HID_KEY_GRAVE},
  {",", HID_KEY_COMMA},
  {"comma", HID_KEY_COMMA},
  {".", HID_KEY_PERIOD},
  {"period", HID_KEY_PERIOD},
  {"/", HID_KEY_SLASH},
  {"slash", HID_KEY_SLASH},
  {"forward_slash", HID_KEY_SLASH},
  {"kp_enter", HID_KEY_KEYPAD_ENTER},
  {"kp_plus", HID_KEY_KEYPAD_ADD},
  {"kp_minus", HID_KEY_KEYPAD_SUBTRACT},
};

static uint8_t lookup_hid_key(const char *tok) {
  if (!tok || !tok[0]) return 0;
  if (tok[1] == '\0') {
    char c = (char)tolower((unsigned char)tok[0]);
    if (c >= 'a' && c <= 'z') return (uint8_t)(HID_KEY_A + (c - 'a'));
    if (c >= '1' && c <= '9') return (uint8_t)(HID_KEY_1 + (c - '1'));
    if (c == '0') return HID_KEY_0;
  }
  if ((tok[0] == 'f' || tok[0] == 'F') && isdigit((unsigned char)tok[1])) {
    char *endp = NULL;
    long fnum = strtol(tok + 1, &endp, 10);
    if (endp && *endp == '\0') {
      if (fnum >= 1 && fnum <= 12) return (uint8_t)(HID_KEY_F1 + (fnum - 1));
      if (fnum >= 13 && fnum <= 24) return (uint8_t)(HID_KEY_F13 + (fnum - 13));
    }
  }
  for (size_t i = 0; i < sizeof(KEY_ALIASES) / sizeof(KEY_ALIASES[0]); i++) {
    if (strcasecmp(tok, KEY_ALIASES[i].name) == 0) {
      return KEY_ALIASES[i].code;
    }
  }
  return 0;
}

static bool parse_combo(const char *combo_str, uint8_t *codes, size_t max_codes, size_t *out_count) {
  *out_count = 0;
  if (!combo_str || !combo_str[0]) return false;

  if (strcmp(combo_str, "+") == 0) {
    if (max_codes < 2) return false;
    codes[0] = HID_KEY_SHIFT_LEFT;
    codes[1] = HID_KEY_EQUAL;
    *out_count = 2;
    return true;
  }

  char buf[128];
  if (strlen(combo_str) >= sizeof(buf)) return false;
  strcpy(buf, combo_str);

  char *saveptr = NULL;
  char *tok = strtok_r(buf, "+", &saveptr);
  while (tok != NULL) {
    if (strcasecmp(tok, "plus") == 0) {
      if (*out_count + 2 > max_codes) return false;
      codes[(*out_count)++] = HID_KEY_SHIFT_LEFT;
      codes[(*out_count)++] = HID_KEY_EQUAL;
    } else {
      uint8_t code = lookup_hid_key(tok);
      if (code == 0 || *out_count >= max_codes) return false;
      codes[(*out_count)++] = code;
    }
    tok = strtok_r(NULL, "+", &saveptr);
  }
  return *out_count > 0;
}

static bool is_supported_type_char(uint8_t c) {
  return c == '\b' || c == '\t' || c == '\n' || (c >= 0x20 && c <= 0x7E);
}

static void handle_hid_type(const char *escaped, Transport tx) {
  if (!escaped || escaped[0] == '\0') {
    tx_println(tx, "ERR empty_text");
    return;
  }
  if (!hid_wait_ready()) {
    tx_usb_not_ready(tx);
    return;
  }

  static char decoded[LINE_BUF_SIZE];
  size_t out_len = 0;
  for (size_t i = 0; escaped[i] != '\0'; i++) {
    char c = escaped[i];
    if (c == '\\' && escaped[i + 1] != '\0') {
      char nx = escaped[i + 1];
      if (nx == 'n') {
        c = '\n';
        i++;
      } else if (nx == 't') {
        c = '\t';
        i++;
      } else if (nx == '\\') {
        c = '\\';
        i++;
      }
    }
    if (!is_supported_type_char((uint8_t)c)) {
      tx_println(tx, "ERR unsupported_char");
      return;
    }
    decoded[out_len++] = c;
  }

  for (size_t i = 0; i < out_len; i++) {
    if (!hid_wait_ready()) {
      Keyboard.releaseAll();
      tx_usb_not_ready(tx);
      return;
    }
    Keyboard.write((uint8_t)decoded[i]);
    delay(1);
  }
  if (!hid_wait_ready()) {
    tx_usb_not_ready(tx);
    return;
  }
  tx_printf(tx, "OK type len=%u\n", (unsigned)out_len);
}

static void handle_hid_key(const char *args, int mode, Transport tx) {
  // mode: 0=tap (HK), 1=down (HD), 2=up (HU), 3=hold (HH)
  char combo_tok[128];
  long hold_ms = 1000;
  if (mode == 3) {
    int matched = sscanf(args, "%127s %ld", combo_tok, &hold_ms);
    if (matched < 1) {
      tx_println(tx, "ERR missing_combo");
      return;
    }
    if (hold_ms < 10) hold_ms = 10;
    if (hold_ms > MAX_HOLD_MS) hold_ms = MAX_HOLD_MS;
  } else {
    if (sscanf(args, "%127s", combo_tok) != 1) {
      tx_println(tx, "ERR missing_combo");
      return;
    }
  }

  uint8_t codes[10];
  size_t count = 0;
  if (!parse_combo(combo_tok, codes, sizeof(codes), &count)) {
    tx_println(tx, "ERR unknown_key");
    return;
  }
  if (!hid_wait_ready()) {
    tx_usb_not_ready(tx);
    return;
  }

  if (mode == 1) {
    for (size_t i = 0; i < count; i++) Keyboard.pressRaw(codes[i]);
    if (!hid_wait_ready()) {
      tx_usb_not_ready(tx);
      return;
    }
    tx_printf(tx, "OK keydown %s\n", combo_tok);
    return;
  }
  if (mode == 2) {
    for (size_t i = count; i > 0; i--) Keyboard.releaseRaw(codes[i - 1]);
    if (!hid_wait_ready()) {
      tx_usb_not_ready(tx);
      return;
    }
    tx_printf(tx, "OK keyup %s\n", combo_tok);
    return;
  }

  // Tap (HK) or Hold (HH)
  for (size_t i = 0; i < count; i++) Keyboard.pressRaw(codes[i]);
  bool aborted = false;
  uint32_t held_ms = 20;
  if (mode == 0) {
    delay(20);
  } else {
    uint32_t t0 = millis();
    while (true) {
      uint32_t elapsed = millis() - t0;
      if (elapsed >= (uint32_t)hold_ms || elapsed >= MAX_HOLD_MS) {
        held_ms = elapsed;
        break;
      }
      if (!tud_mounted() || check_abort_any()
#if ENABLE_BLE
          || ble_disconnect_pending
#endif
      ) {
        aborted = true;
        held_ms = elapsed;
        break;
      }
      delay(10);
    }
  }

  bool delivered = hid_wait_ready();
  if (delivered) {
    for (size_t i = count; i > 0; i--) Keyboard.releaseRaw(codes[i - 1]);
  } else {
    Keyboard.releaseAll();
  }

  // Busy or gone: the target did not collect every report. Run HR to clear it.
  if (!aborted && (!hid_wait_ready() || !delivered)) {
    tx_usb_not_ready(tx);
    return;
  }

  if (mode == 0) {
    tx_printf(tx, "OK key %s\n", combo_tok);
  } else {
    tx_printf(tx, "OK hold %s ms=%lu aborted=%d\n", combo_tok, (unsigned long)held_ms, aborted ? 1 : 0);
  }
}

static uint8_t parse_mouse_btn(const char *s) {
  if (!s) return 0;
  if (strcasecmp(s, "left") == 0 || strcasecmp(s, "l") == 0 || strcmp(s, "1") == 0) return MOUSE_LEFT;
  if (strcasecmp(s, "right") == 0 || strcasecmp(s, "r") == 0 || strcmp(s, "2") == 0) return MOUSE_RIGHT;
  if (strcasecmp(s, "middle") == 0 || strcasecmp(s, "m") == 0 || strcmp(s, "4") == 0) return MOUSE_MIDDLE;
  if (strcasecmp(s, "back") == 0 || strcasecmp(s, "backward") == 0) return MOUSE_BACKWARD;
  if (strcasecmp(s, "forward") == 0) return MOUSE_FORWARD;
  return 0;
}

static int16_t clamp_abs_coord(long v) {
  if (v < 0) return 0;
  if (v > HID_ABS_MAX) return HID_ABS_MAX;
  return (int16_t)v;
}

static bool check_mouse_ready(Transport tx) {
  if (!hid_wait_ready()) {
    tx_usb_not_ready(tx);
    return false;
  }
  if (hid_in_boot_protocol()) {
    tx_println(tx, "ERR boot_protocol_active");
    return false;
  }
  return true;
}

static void mouse_move_abs(int16_t x, int16_t y, int8_t wheel = 0) {
  mouse_x = x;
  mouse_y = y;
  Mouse.move(x, y, wheel, 0);
}

static void mouse_set_button(uint8_t btn, bool down) {
  if (down) {
    mouse_buttons |= btn;
    Mouse.press(btn);
  } else {
    mouse_buttons &= (uint8_t)~btn;
    Mouse.release(btn);
  }
}

static void handle_hid_move(const char *args, Transport tx) {
  long x = 0, y = 0;
  if (sscanf(args, "%ld %ld", &x, &y) != 2) {
    tx_println(tx, "ERR bad_args");
    return;
  }
  if (!check_mouse_ready(tx)) return;
  int16_t ax = clamp_abs_coord(x);
  int16_t ay = clamp_abs_coord(y);
  mouse_move_abs(ax, ay);
  tx_printf(tx, "OK move x=%d y=%d\n", ax, ay);
}

static void handle_hid_click(const char *args, Transport tx) {
  char btn_tok[32];
  int count = 1;
  long x = 0, y = 0;
  int n = sscanf(args, "%31s %d %ld %ld", btn_tok, &count, &x, &y);
  if (n < 2) {
    tx_println(tx, "ERR bad_args");
    return;
  }
  uint8_t btn = parse_mouse_btn(btn_tok);
  if (btn == 0 || count < 1 || count > 3 || (n == 3)) {
    tx_println(tx, "ERR bad_args");
    return;
  }
  if (!check_mouse_ready(tx)) return;

  if (n == 4) {
    mouse_move_abs(clamp_abs_coord(x), clamp_abs_coord(y));
    delay(30);
  }
  for (int i = 0; i < count; i++) {
    if (!hid_wait_ready()) {
      mouse_set_button(btn, false);
      tx_usb_not_ready(tx);
      return;
    }
    mouse_set_button(btn, true);
    delay(30);
    if (!hid_wait_ready()) {
      mouse_buttons &= (uint8_t)~btn;
      Mouse.release(btn);
      tx_usb_not_ready(tx);
      return;
    }
    mouse_set_button(btn, false);
    delay(50);
  }
  tx_printf(tx, "OK click btn=%s count=%d x=%d y=%d\n", btn_tok, count, mouse_x, mouse_y);
}

static void handle_hid_btn_op(const char *args, bool down, Transport tx) {
  char btn_tok[32];
  long x = 0, y = 0;
  int n = sscanf(args, "%31s %ld %ld", btn_tok, &x, &y);
  if (n < 1 || n == 2) {
    tx_println(tx, "ERR bad_args");
    return;
  }
  uint8_t btn = parse_mouse_btn(btn_tok);
  if (btn == 0) {
    tx_println(tx, "ERR unknown_button");
    return;
  }
  if (!check_mouse_ready(tx)) return;

  if (n == 3) {
    mouse_move_abs(clamp_abs_coord(x), clamp_abs_coord(y));
    delay(20);
  }
  mouse_set_button(btn, down);
  tx_printf(tx, "OK %s btn=%s x=%d y=%d\n", down ? "mousedown" : "mouseup", btn_tok, mouse_x, mouse_y);
}

static void handle_hid_drag(const char *args, Transport tx) {
  long x1 = 0, y1 = 0, x2 = 0, y2 = 0, steps = 20;
  int n = sscanf(args, "%ld %ld %ld %ld %ld", &x1, &y1, &x2, &y2, &steps);
  if (n < 4) {
    tx_println(tx, "ERR bad_args");
    return;
  }
  if (steps < 1) steps = 1;
  if (steps > 200) steps = 200;
  if (!check_mouse_ready(tx)) return;

  int16_t sx = clamp_abs_coord(x1);
  int16_t sy = clamp_abs_coord(y1);
  int16_t ex = clamp_abs_coord(x2);
  int16_t ey = clamp_abs_coord(y2);

  mouse_move_abs(sx, sy);
  delay(50);
  mouse_set_button(MOUSE_LEFT, true);
  delay(30);

  for (long i = 1; i <= steps; i++) {
    if (!hid_wait_ready()
#if ENABLE_BLE
        || ble_disconnect_pending
#endif
    ) {
      mouse_set_button(MOUSE_LEFT, false);
      tx_usb_not_ready(tx);
      return;
    }
    int16_t cx = (int16_t)(sx + ((int32_t)(ex - sx) * i) / steps);
    int16_t cy = (int16_t)(sy + ((int32_t)(ey - sy) * i) / steps);
    mouse_move_abs(cx, cy);
    delay(10);
  }

  mouse_set_button(MOUSE_LEFT, false);
  tx_printf(tx, "OK drag x1=%d y1=%d x2=%d y2=%d steps=%ld\n", sx, sy, ex, ey, steps);
}

static void handle_hid_scroll(const char *args, Transport tx) {
  long delta = 0;
  if (sscanf(args, "%ld", &delta) != 1) {
    tx_println(tx, "ERR bad_args");
    return;
  }
  if (!check_mouse_ready(tx)) return;

  long rem = delta;
  while (rem != 0) {
    if (!hid_wait_ready()) {
      tx_usb_not_ready(tx);
      return;
    }
    int8_t step = (rem > 127) ? 127 : ((rem < -127) ? -127 : (int8_t)rem);
    mouse_move_abs(mouse_x, mouse_y, step);
    rem -= step;
    delay(10);
  }
  tx_printf(tx, "OK scroll delta=%ld\n", delta);
}

static uint16_t lookup_media_code(const char *name) {
  if (!name) return 0;
  if (strcasecmp(name, "volup") == 0) return CONSUMER_CONTROL_VOLUME_INCREMENT;
  if (strcasecmp(name, "voldown") == 0) return CONSUMER_CONTROL_VOLUME_DECREMENT;
  if (strcasecmp(name, "mute") == 0) return CONSUMER_CONTROL_MUTE;
  if (strcasecmp(name, "play") == 0) return CONSUMER_CONTROL_PLAY_PAUSE;
  if (strcasecmp(name, "next") == 0) return CONSUMER_CONTROL_SCAN_NEXT;
  if (strcasecmp(name, "prev") == 0) return CONSUMER_CONTROL_SCAN_PREVIOUS;
  if (strcasecmp(name, "brightup") == 0) return CONSUMER_CONTROL_BRIGHTNESS_INCREMENT;
  if (strcasecmp(name, "brightdown") == 0) return CONSUMER_CONTROL_BRIGHTNESS_DECREMENT;
  return 0;
}

static void handle_hid_media(const char *args, Transport tx) {
  char name[32];
  if (sscanf(args, "%31s", name) != 1) {
    tx_println(tx, "ERR bad_args");
    return;
  }
  uint16_t code = lookup_media_code(name);
  if (code == 0) {
    tx_println(tx, "ERR unknown_media");
    return;
  }
  if (!check_mouse_ready(tx)) return;

  ConsumerControl.press(code);
  delay(25);
  ConsumerControl.release();
  tx_printf(tx, "OK media %s\n", name);
}

// Detach from the USB bus and attach again, like replugging the data lines.
static void handle_hid_reset(Transport tx) {
  tud_disconnect();
  delay(50);
  // Without VBUS sensing TinyUSB cannot see the detach. Tell it, so it drops any
  // stuck report and usb_mounted stays 0 until a host enumerates us again.
  dcd_event_bus_signal(0, DCD_EVENT_UNPLUGGED, false);
  delay(USB_DETACH_MS);
  usb_disconnect_pending = false;
  hid_release_all();  // Sends nothing while detached; clears our held-key state
  tud_connect();

  uint32_t start = millis();
  while (!tud_mounted() && (millis() - start) < USB_ENUM_WAIT_MS) {
    delay(10);
  }
  if (!tud_mounted()) {
    tx_println(tx, "ERR usb_no_host");
    return;
  }
  tx_printf(tx, "OK reset usb_ready=%d\n", hid_is_ready() ? 1 : 0);
}

// ----------------------------------------------------------------------------
// Status & Command Dispatcher
// ----------------------------------------------------------------------------
static void print_status(Transport tx) {
  bool ready = hid_is_ready();
  bool mounted = tud_mounted();
  bool ble_conn = false;
#if ENABLE_BLE
  ble_conn = ble_ok && bleSerial.isConnected();
#endif
  tx_printf(tx,
            "OK status fw=%s cam=%d sensor=%s pid=0x%04x sw_jpeg=%d psram=%u "
            "flip=%d servo_rest=%d servo_press=%d usb_hid=%d usb_mounted=%d ble=%d ble_conn=%d\n",
            FW_VERSION,
            cam_ok ? 1 : 0,
            sensor_name,
            sensor_pid,
            use_sw_jpeg ? 1 : 0,
            (unsigned)ESP.getPsramSize(),
            flip_state ? 1 : 0,
            REST_US,
            DEFAULT_PRESS_US,
            ready ? 1 : 0,
            mounted ? 1 : 0,
            ble_ok ? 1 : 0,
            ble_conn ? 1 : 0);
}

static bool tok_eq(const char *tok, size_t tok_len, const char *lit) {
  return strlen(lit) == tok_len && strncasecmp(tok, lit, tok_len) == 0;
}

static void handle_line(char *line, Transport tx) {
  // Strip trailing '\r' only first so HT preserves intentional trailing spaces
  size_t raw_len = strlen(line);
  while (raw_len > 0 && line[raw_len - 1] == '\r') {
    line[--raw_len] = '\0';
  }
  while (*line == ' ' || *line == '\t') line++;
  if (*line == '\0') return;

  const char *cmd = line;
  const char *p = line;
  while (*p && *p != ' ' && *p != '\t') p++;
  size_t cmd_len = (size_t)(p - cmd);

  // HT <escaped_text> keeps exact whitespace after single separator space
  if (tok_eq(cmd, cmd_len, "HT")) {
    if (*p == '\0') {
      tx_println(tx, "ERR empty_text");
      return;
    }
    handle_hid_type(p + 1, tx);
    return;
  }

  // Trim trailing whitespace for all other commands
  size_t tail = strlen(p);
  char *mut_p = (char *)p;
  while (tail > 0 && (mut_p[tail - 1] == ' ' || mut_p[tail - 1] == '\t')) {
    mut_p[--tail] = '\0';
  }
  const char *rest = p;
  while (*rest == ' ' || *rest == '\t') rest++;

  if (tok_eq(cmd, cmd_len, "S") || tok_eq(cmd, cmd_len, "STATUS")) {
    print_status(tx);
  } else if (tok_eq(cmd, cmd_len, "C") || tok_eq(cmd, cmd_len, "SNAP")) {
    capture_and_send(tx);
  } else if (tok_eq(cmd, cmd_len, "F") || tok_eq(cmd, cmd_len, "FLIP")) {
    if (!cam_ok) {
      tx_println(tx, "ERR cam_not_ready");
      return;
    }
    flip_state = !flip_state;
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
      s->set_vflip(s, flip_state ? 1 : 0);
      s->set_hmirror(s, flip_state ? 1 : 0);
    }
    tx_printf(tx, "OK flip=%d\n", flip_state ? 1 : 0);
  } else if (tok_eq(cmd, cmd_len, "E") || tok_eq(cmd, cmd_len, "EXP")) {
    handle_exposure(rest, tx);
  } else if (tok_eq(cmd, cmd_len, "P") || tok_eq(cmd, cmd_len, "PRESS")) {
    long hold_ms = 0;
    long press_us = DEFAULT_PRESS_US;
    long rest_us = REST_US;
    int matched = sscanf(rest, "%ld %ld %ld", &hold_ms, &press_us, &rest_us);
    if (matched < 1) {
      tx_println(tx, "ERR missing_hold_ms");
      return;
    }
    if (matched == 1) {
      press_us = DEFAULT_PRESS_US;
      rest_us = REST_US;
    } else if (matched == 2) {
      rest_us = REST_US;
    }
    servo_press(hold_ms, press_us, rest_us, tx);
  } else if (tok_eq(cmd, cmd_len, "M") || tok_eq(cmd, cmd_len, "MOVE")) {
    long target_us = 0;
    if (sscanf(rest, "%ld", &target_us) < 1) {
      tx_println(tx, "ERR missing_us");
      return;
    }
    servo_move(target_us, tx);
  } else if (tok_eq(cmd, cmd_len, "R") || tok_eq(cmd, cmd_len, "REST")) {
    servo_rest(tx);
  } else if (tok_eq(cmd, cmd_len, "HS")) {
    tx_printf(tx, "OK usb_ready=%d usb_mounted=%d hid_ready=%d suspended=%d wake=%d busy=%d\n",
              hid_is_ready() ? 1 : 0,
              tud_mounted() ? 1 : 0,
              HID.ready() ? 1 : 0,
              tud_suspended() ? 1 : 0,
              usb_wake_allowed ? 1 : 0,
              hid_is_busy() ? 1 : 0);
  } else if (tok_eq(cmd, cmd_len, "HK")) {
    handle_hid_key(rest, 0, tx);
  } else if (tok_eq(cmd, cmd_len, "HD")) {
    handle_hid_key(rest, 1, tx);
  } else if (tok_eq(cmd, cmd_len, "HU")) {
    handle_hid_key(rest, 2, tx);
  } else if (tok_eq(cmd, cmd_len, "HH")) {
    handle_hid_key(rest, 3, tx);
  } else if (tok_eq(cmd, cmd_len, "HM")) {
    handle_hid_move(rest, tx);
  } else if (tok_eq(cmd, cmd_len, "HC")) {
    handle_hid_click(rest, tx);
  } else if (tok_eq(cmd, cmd_len, "HMD")) {
    handle_hid_btn_op(rest, true, tx);
  } else if (tok_eq(cmd, cmd_len, "HMU")) {
    handle_hid_btn_op(rest, false, tx);
  } else if (tok_eq(cmd, cmd_len, "HMG")) {
    handle_hid_drag(rest, tx);
  } else if (tok_eq(cmd, cmd_len, "HW")) {
    handle_hid_scroll(rest, tx);
  } else if (tok_eq(cmd, cmd_len, "HMED")) {
    handle_hid_media(rest, tx);
  } else if (tok_eq(cmd, cmd_len, "HR")) {
    hid_release_all();
    tx_printf(tx, "OK release usb_ready=%d\n", hid_is_ready() ? 1 : 0);
  } else if (tok_eq(cmd, cmd_len, "HX")) {
    handle_hid_reset(tx);
  } else {
    tx_printf(tx, "ERR unknown_cmd=%.*s\n", (int)cmd_len, cmd);
  }
}

static void pump_stream(Stream &s, char *buf, size_t buf_size, size_t &len, bool &overflow, Transport tx) {
  while (s.available() > 0) {
    int c = s.read();
    if (c < 0) break;
    if (c == '\n') {
      if (overflow) {
        overflow = false;
        len = 0;
        tx_println(tx, "ERR line_too_long");
      } else {
        buf[len] = '\0';
        handle_line(buf, tx);
        len = 0;
      }
    } else if (c != '\r') {
      if (len < buf_size - 1) {
        buf[len++] = (char)c;
      } else {
        overflow = true;
      }
    }
  }
}

// ----------------------------------------------------------------------------
// Setup & Loop
// ----------------------------------------------------------------------------
void setup() {
  // Safety: leave GPIO 14 floating/detached on boot; never pulse servo at startup.
  Serial.begin(115200);
  Serial.setTxBufferSize(4096);
  delay(200);

  // Native USB-OTG HID ONLY (no CDC/MSC/DFU interfaces on GPIO 19/20)
  USB.productName("finger-robot");
  USB.manufacturerName("finger-robot");
  // Advertise remote wakeup, so the host lets this keyboard wake a suspended bus.
  USB.usbAttributes(TUSB_DESC_CONFIG_ATT_SELF_POWERED | TUSB_DESC_CONFIG_ATT_REMOTE_WAKEUP);
  USB.onEvent(usb_event_cb);
  Keyboard.begin();
  Mouse.begin();
  ConsumerControl.begin();
  HID.begin();
  USB.begin();

  cam_ok = init_camera();
  if (cam_ok) {
    for (int i = 0; i < 3; i++) {
      camera_fb_t *fb = esp_camera_fb_get();
      if (fb) esp_camera_fb_return(fb);
      delay(60);
    }
  }

#if ENABLE_BLE
  if (BLE.begin(BLE_DEVICE_NAME)) {
    BLE.setMTU(517);
    ble_ok = (bool)bleSerial.begin(BLE_DEVICE_NAME);
    if (ble_ok) {
      bleSerial.onDisconnect([](const BLEConnInfo &, uint8_t) {
        ble_line_len = 0;
        ble_line_overflow = false;
        ble_disconnect_pending = true;
      });
    }
  }
#endif

  Serial.printf(
      "OK READY fw=%s cam=%d sensor=%s pid=0x%04x sw_jpeg=%d psram=%u "
      "servo_rest=%d servo_press=%d usb_hid=%d ble=%d\n",
      FW_VERSION,
      cam_ok ? 1 : 0,
      sensor_name,
      sensor_pid,
      use_sw_jpeg ? 1 : 0,
      (unsigned)ESP.getPsramSize(),
      REST_US,
      DEFAULT_PRESS_US,
      hid_is_ready() ? 1 : 0,
      ble_ok ? 1 : 0);
  Serial.flush();
}

void loop() {
  // Belt-and-suspenders watchdog: servo must never remain attached while idle
  if (servo_attached) {
    servo_rest(TRANSPORT_SERIAL);
  }

  service_disconnect_releases();

  pump_stream(Serial, serial_line_buf, sizeof(serial_line_buf), serial_line_len,
              serial_line_overflow, TRANSPORT_SERIAL);
#if ENABLE_BLE
  if (ble_ok) {
    pump_stream(bleSerial, ble_line_buf, sizeof(ble_line_buf), ble_line_len,
                ble_line_overflow, TRANSPORT_BLE);
  }
#endif
  delay(2);
}
