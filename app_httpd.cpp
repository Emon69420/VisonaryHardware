// Copyright 2015-2016 Espressif Systems (Shanghai) PTE LTD
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
#include "esp_http_server.h"
#include "esp_timer.h"
#include "esp_camera.h"
#include "img_converters.h"
#include "fb_gfx.h"
#include "esp32-hal-ledc.h"
#include "sdkconfig.h"
#include "camera_index.h"
#include "board_config.h"
#include "esp32-hal-psram.h"

#if defined(ARDUINO_ARCH_ESP32) && defined(CONFIG_ARDUHAL_ESP_LOG)
#include "esp32-hal-log.h"
#endif

#include <WiFi.h>

// Quality clamp helper: many sensors behave poorly with quality < 10.
static inline int clamp_quality(int q) {
    if (q < 4) return 4; // safe minimum to avoid stalls; 0..3 may be unstable
    if (q > 63) return 63;
    return q;
}

// Function to apply contrast stretching (normalization)
static void normalize_image(camera_fb_t *fb) {
    if (!fb || !fb->buf || fb->format != PIXFORMAT_GRAYSCALE) {
        return;
    }
    uint8_t min = 255, max = 0;
    // First pass: find min and max pixel values
    for (size_t i = 0; i < fb->len; i++) {
        if (fb->buf[i] < min) min = fb->buf[i];
        if (fb->buf[i] > max) max = fb->buf[i];
    }
    // Avoid division by zero if the image is flat
    if (min == max) {
        return;
    }
    // Second pass: apply normalization
    float range = max - min;
    for (size_t i = 0; i < fb->len; i++) {
        fb->buf[i] = (uint8_t)(255.0f * (fb->buf[i] - min) / range);
    }
}

// Function to apply a simple binary threshold
static void threshold_image(camera_fb_t *fb, uint8_t threshold) {
    if (!fb || !fb->buf || fb->format != PIXFORMAT_GRAYSCALE) {
        return;
    }
    for (size_t i = 0; i < fb->len; i++) {
        fb->buf[i] = (fb->buf[i] < threshold) ? 0 : 255;
    }
}

// LED FLASH setup
#if defined(LED_GPIO_NUM)
#define CONFIG_LED_MAX_INTENSITY 255

int led_duty = 0;
bool isStreaming = false;

#endif

// Prevent concurrent sensor reconfiguration while streaming
static volatile bool camera_busy = false;

typedef struct {
  httpd_req_t *req;
  size_t len;
} jpg_chunking_t;

#define PART_BOUNDARY "123456789000000000000987654321"
static const char *_STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *_STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *_STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\nX-Timestamp: %d.%06d\r\n\r\n";

httpd_handle_t stream_httpd = NULL;
httpd_handle_t camera_httpd = NULL;

// Port where the MJPEG stream server will listen (set in startCameraServer)
static int stream_server_port = 0;

typedef struct {
  size_t size;   //number of values used for filtering
  size_t index;  //current value index
  size_t count;  //value count
  int sum;
  int *values;  //array to be filled with values
} ra_filter_t;

static ra_filter_t ra_filter;

static ra_filter_t *ra_filter_init(ra_filter_t *filter, size_t sample_size) {
  memset(filter, 0, sizeof(ra_filter_t));

  filter->values = (int *)malloc(sample_size * sizeof(int));
  if (!filter->values) {
    return NULL;
  }
  memset(filter->values, 0, sample_size * sizeof(int));

  filter->size = sample_size;
  return filter;
}

#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
static int ra_filter_run(ra_filter_t *filter, int value) {
  if (!filter->values) {
    return value;
  }
  filter->sum -= filter->values[filter->index];
  filter->values[filter->index] = value;
  filter->sum += filter->values[filter->index];
  filter->index++;
  filter->index = filter->index % filter->size;
  if (filter->count < filter->size) {
    filter->count++;
  }
  return filter->sum / filter->count;
}
#endif

#if defined(LED_GPIO_NUM)
void enable_led(bool en) {  // Turn LED On or Off
  int duty = en ? led_duty : 0;
  if (en && isStreaming && (led_duty > CONFIG_LED_MAX_INTENSITY)) {
    duty = CONFIG_LED_MAX_INTENSITY;
  }
  ledcWrite(LED_GPIO_NUM, duty);
  //ledc_set_duty(CONFIG_LED_LEDC_SPEED_MODE, CONFIG_LED_LEDC_CHANNEL, duty);
  //ledc_update_duty(CONFIG_LED_LEDC_SPEED_MODE, CONFIG_LED_LEDC_CHANNEL);
  log_i("Set LED intensity to %d", duty);
}
#endif

static esp_err_t bmp_handler(httpd_req_t *req) {
  camera_fb_t *fb = NULL;
  esp_err_t res = ESP_OK;
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
  uint64_t fr_start = esp_timer_get_time();
#endif
  fb = esp_camera_fb_get();
  if (!fb) {
    log_e("Camera capture failed");
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  httpd_resp_set_type(req, "image/x-windows-bmp");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.bmp");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  char ts[32];
  snprintf(ts, 32, "%lld.%06ld", fb->timestamp.tv_sec, fb->timestamp.tv_usec);
  httpd_resp_set_hdr(req, "X-Timestamp", (const char *)ts);

  uint8_t *buf = NULL;
  size_t buf_len = 0;
  bool converted = frame2bmp(fb, &buf, &buf_len);
  esp_camera_fb_return(fb);
  if (!converted) {
    log_e("BMP Conversion failed");
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  res = httpd_resp_send(req, (const char *)buf, buf_len);
  free(buf);
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
  uint64_t fr_end = esp_timer_get_time();
#endif
  log_i("BMP: %llums, %uB", (uint64_t)((fr_end - fr_start) / 1000), buf_len);
  return res;
}

static size_t jpg_encode_stream(void *arg, size_t index, const void *data, size_t len) {
  jpg_chunking_t *j = (jpg_chunking_t *)arg;
  if (!index) {
    j->len = 0;
  }
  if (httpd_resp_send_chunk(j->req, (const char *)data, len) != ESP_OK) {
    return 0;
  }
  j->len += len;
  return len;
}

static esp_err_t capture_handler(httpd_req_t *req) {
  camera_fb_t *fb = NULL;
  esp_err_t res = ESP_OK;
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
  int64_t fr_start = esp_timer_get_time();
#endif

  // Temporarily force JPEG quality=0 for this capture (clamped for stability)
  sensor_t *s = esp_camera_sensor_get();
  int original_quality = -1;
  int requested_quality = 0;
  int effective_quality = clamp_quality(requested_quality);
  if (s) {
    original_quality = s->status.quality;
  }
  camera_busy = true;
  if (s) {
    s->set_quality(s, effective_quality);
  }

#if defined(LED_GPIO_NUM)
  enable_led(true);
  vTaskDelay(150 / portTICK_PERIOD_MS);  // The LED needs to be turned on ~150ms before the call to esp_camera_fb_get()
  fb = esp_camera_fb_get();              // or it won't be visible in the frame. A better way to do this is needed.
  enable_led(false);
#else
  fb = esp_camera_fb_get();
#endif

  if (!fb) {
    log_e("Camera capture failed");
    if (s && original_quality >= 0) { s->set_quality(s, original_quality); }
    camera_busy = false;
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.jpg");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "X-Quality", "0");
  {
    char buf[8];
    snprintf(buf, sizeof(buf), "%d", effective_quality);
    httpd_resp_set_hdr(req, "X-Quality-Effective", buf);
  }

  char ts[32];
  snprintf(ts, 32, "%lld.%06ld", fb->timestamp.tv_sec, fb->timestamp.tv_usec);
  httpd_resp_set_hdr(req, "X-Timestamp", (const char *)ts);

#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
  size_t fb_len = 0;
#endif
  if (fb->format == PIXFORMAT_JPEG) {
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
    fb_len = fb->len;
#endif
    res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  } else {
    jpg_chunking_t jchunk = {req, 0};
    // Use quality=0 for software JPEG conversion as well (clamped)
    res = frame2jpg_cb(fb, effective_quality, jpg_encode_stream, &jchunk) ? ESP_OK : ESP_FAIL;
    httpd_resp_send_chunk(req, NULL, 0);
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
    fb_len = jchunk.len;
#endif
  }
  esp_camera_fb_return(fb);

  // Restore original quality and release busy flag
  if (s && original_quality >= 0) { s->set_quality(s, original_quality); }
  camera_busy = false;
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
  int64_t fr_end = esp_timer_get_time();
#endif
  log_i("JPG: %uB %ums", (uint32_t)(fb_len), (uint32_t)((fr_end - fr_start) / 1000));
  return res;
}

// High-contrast, high-sharpness capture with JPEG quality=0
static esp_err_t textcapture_handler(httpd_req_t *req) {
  camera_fb_t *fb = NULL;
  esp_err_t res = ESP_OK;

  sensor_t *s = esp_camera_sensor_get();
  if (!s) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  // Only OV2640 reliably supports FRAMESIZE_HD (1280x720)
  if (s->id.PID != OV2640_PID) {
    httpd_resp_set_status(req, "409 Conflict");
    httpd_resp_set_type(req, "text/plain");
    const char *msg = "HD (1280x720) capture is only supported on OV2640.";
    httpd_resp_send(req, msg, strlen(msg));
    return ESP_FAIL;
  }

  // Require PSRAM for HD capture to avoid OOM on DRAM-only boards
  if (!psramFound()) {
    httpd_resp_set_status(req, "409 Conflict");
    httpd_resp_set_type(req, "text/plain");
    const char *msg = "HD capture requires PSRAM. Reduce resolution or enable PSRAM.";
    httpd_resp_send(req, msg, strlen(msg));
    return ESP_FAIL;
  }

  // Save originals
  int original_quality = s->status.quality;
  int original_contrast = s->status.contrast;
  int original_brightness = s->status.brightness;
  int original_saturation = s->status.saturation;
  pixformat_t original_format = s->pixformat;
  framesize_t original_size = s->status.framesize;

  camera_busy = true; // Block streaming loop while we reconfigure and capture

  // Apply requested settings just for this capture
  // Ensure JPEG at 1280x720 (HD) with max saturation/contrast, min brightness, highest quality
  if (s->set_pixformat(s, PIXFORMAT_JPEG) != 0) {
    res = ESP_FAIL;
    goto restore_and_fail;
  }
  if (s->set_framesize(s, FRAMESIZE_HD) != 0) { // 1280x720
    res = ESP_FAIL;
    goto restore_and_fail;
  }
  {
    int requested_quality = 0;
    int effective_quality = clamp_quality(requested_quality);
    s->set_quality(s, effective_quality);      // Highest JPEG quality (lower number = better)
  }
  s->set_contrast(s, 2);     // Max contrast
  s->set_saturation(s, 2);   // Max saturation
  s->set_brightness(s, -2);  // Min brightness

#if defined(LED_GPIO_NUM)
  enable_led(true);
  vTaskDelay(150 / portTICK_PERIOD_MS);
  fb = esp_camera_fb_get();
  enable_led(false);
#else
  fb = esp_camera_fb_get();
#endif

  if (!fb) {
    log_e("Camera capture failed at HD");
    res = ESP_FAIL;
    goto restore_and_fail;
  }

  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=textcapture.jpg");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "X-Quality", "0");
  {
    int effective_quality = clamp_quality(0);
    char buf[8];
    snprintf(buf, sizeof(buf), "%d", effective_quality);
    httpd_resp_set_hdr(req, "X-Quality-Effective", buf);
  }

  {
    char ts[32];
    snprintf(ts, 32, "%lld.%06ld", fb->timestamp.tv_sec, fb->timestamp.tv_usec);
    httpd_resp_set_hdr(req, "X-Timestamp", (const char *)ts);
  }

  // fb should already be JPEG due to enforced pixformat
  if (fb->format == PIXFORMAT_JPEG) {
    res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  } else {
    uint8_t *jpg_buf = NULL; size_t jpg_len = 0;
    bool ok = frame2jpg(fb, clamp_quality(0), &jpg_buf, &jpg_len); // clamped quality
    if (!ok) {
      log_e("JPEG conversion failed");
      res = ESP_FAIL;
      httpd_resp_send_500(req);
    } else {
      res = httpd_resp_send(req, (const char *)jpg_buf, jpg_len);
      free(jpg_buf);
    }
  }

  esp_camera_fb_return(fb);

restore_and_finish:
  // Restore original settings
  s->set_quality(s, original_quality);
  s->set_contrast(s, original_contrast);
  s->set_brightness(s, original_brightness);
  s->set_saturation(s, original_saturation);
  s->set_framesize(s, original_size);
  s->set_pixformat(s, original_format);
  camera_busy = false;
  return res;

restore_and_fail:
  // Restore on failure and respond with error
  s->set_quality(s, original_quality);
  s->set_contrast(s, original_contrast);
  s->set_brightness(s, original_brightness);
  s->set_saturation(s, original_saturation);
  s->set_framesize(s, original_size);
  s->set_pixformat(s, original_format);
  camera_busy = false;
  httpd_resp_send_500(req);
  return ESP_FAIL;
}

static esp_err_t ocr_capture_handler(httpd_req_t *req){
    camera_fb_t * fb = NULL;
    esp_err_t res = ESP_OK;

    // Temporarily change sensor settings for a single grayscale capture
    sensor_t * s = esp_camera_sensor_get();
    if (!s) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    // Store original settings
    pixformat_t original_format = s->pixformat;
    framesize_t original_size = s->status.framesize;

    // Set to VGA Grayscale for processing
    if(s->set_pixformat(s, PIXFORMAT_GRAYSCALE) != 0){
        ESP_LOGE(TAG, "Failed to set pixformat to grayscale");
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    if(s->set_framesize(s, FRAMESIZE_VGA) != 0){
        ESP_LOGE(TAG, "Failed to set framesize to VGA");
        httpd_resp_send_500(req);
        // Restore original pixformat
        s->set_pixformat(s, original_format);
        return ESP_FAIL;
    }

    fb = esp_camera_fb_get();
    if (!fb) {
        ESP_LOGE(TAG, "Camera capture failed");
        httpd_resp_send_500(req);
        // Restore original settings
        s->set_pixformat(s, original_format);
        s->set_framesize(s, original_size);
        return ESP_FAIL;
    }

    // --- IMAGE PROCESSING PIPELINE ---
    // 1. Resize: Done by capturing directly in VGA.
    // 2. Grayscale: Done by capturing directly in PIXFORMAT_GRAYSCALE.
    // 3. Median Filter: Skipped due to high performance cost.
    // 4. Normalize: Stretch contrast to use the full dynamic range.
    normalize_image(fb);
    // 5. Threshold: Convert to pure black and white.
    threshold_image(fb, 127); // Using a midpoint threshold

    // Convert the processed grayscale buffer to a JPEG
    uint8_t * jpg_buf = NULL;
    size_t jpg_buf_len = 0;
    bool converted = frame2jpg(fb, 80, &jpg_buf, &jpg_buf_len); // 80 is quality

    // Restore original sensor settings for streaming
    s->set_pixformat(s, original_format);
    s->set_framesize(s, original_size);
    esp_camera_fb_return(fb); // Return the original frame buffer

    if(!converted){
        ESP_LOGE(TAG, "JPEG conversion failed");
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    // Send the processed JPEG image
    res = httpd_resp_set_type(req, "image/jpeg");
    if(res == ESP_OK){
        res = httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=processed.jpg");
    }
    if(res == ESP_OK){
        res = httpd_resp_send(req, (const char *)jpg_buf, jpg_buf_len);
    }

    free(jpg_buf); // Free the JPEG buffer
    return res;
}

// Minimal-change HD capture: force 1280x720 JPEG just for this request, restore immediately.
static esp_err_t hdcapture_handler(httpd_req_t *req) {
  camera_fb_t *fb = NULL;
  esp_err_t res = ESP_OK;

  sensor_t *s = esp_camera_sensor_get();
  if (!s) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  // Guard: require OV2640 and PSRAM for HD to prevent OOM
  if (s->id.PID != OV2640_PID) {
    httpd_resp_set_status(req, "409 Conflict");
    httpd_resp_set_type(req, "text/plain");
    const char *msg = "HD (1280x720) capture is supported on OV2640 only.";
    httpd_resp_send(req, msg, strlen(msg));
    return ESP_FAIL;
  }
  if (!psramFound()) {
    httpd_resp_set_status(req, "409 Conflict");
    httpd_resp_set_type(req, "text/plain");
    const char *msg = "HD capture requires PSRAM. Reduce resolution or enable PSRAM.";
    httpd_resp_send(req, msg, strlen(msg));
    return ESP_FAIL;
  }

  // Save only what we will touch
  pixformat_t original_format = s->pixformat;
  framesize_t original_size = s->status.framesize;
  int original_awb = s->status.awb;
  int original_agc = s->status.agc;
  int original_aec = s->status.aec;
  int original_quality = s->status.quality;

  // Fast path: if already JPEG+HD, capture immediately
  if (s->pixformat == PIXFORMAT_JPEG && s->status.framesize == FRAMESIZE_HD) {
    camera_busy = true;
    fb = esp_camera_fb_get();
    if (!fb) {
      camera_busy = false;
      httpd_resp_send_500(req);
      return ESP_FAIL;
    }

    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=hd.jpg");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "X-Hd-Fast-Path", "1");

    char ts[32];
    snprintf(ts, 32, "%lld.%06ld", fb->timestamp.tv_sec, fb->timestamp.tv_usec);
    httpd_resp_set_hdr(req, "X-Timestamp", (const char *)ts);

    res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    camera_busy = false;
    return res;
  }

  camera_busy = true; // Pause streaming loop briefly for reconfiguration

  // Enable AE/AGC/AWB only if they were off, so we don't fight user preferences unnecessarily
  bool awb_changed = false, agc_changed = false, aec_changed = false;
  if (!original_awb) { s->set_whitebal(s, 1); awb_changed = true; }
  if (!original_agc) { s->set_gain_ctrl(s, 1); agc_changed = true; }
  if (!original_aec) { s->set_exposure_ctrl(s, 1); aec_changed = true; }

  // Ensure JPEG + 1280x720
  if (s->pixformat != PIXFORMAT_JPEG && s->set_pixformat(s, PIXFORMAT_JPEG) != 0) {
    // Restore flags
    if (awb_changed) s->set_whitebal(s, original_awb);
    if (agc_changed) s->set_gain_ctrl(s, original_agc);
    if (aec_changed) s->set_exposure_ctrl(s, original_aec);
    camera_busy = false;
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  if (s->set_framesize(s, FRAMESIZE_HD) != 0) { // 1280x720
    // Restore and inform client
    s->set_pixformat(s, original_format);
    if (awb_changed) s->set_whitebal(s, original_awb);
    if (agc_changed) s->set_gain_ctrl(s, original_agc);
    if (aec_changed) s->set_exposure_ctrl(s, original_aec);
    camera_busy = false;
    httpd_resp_set_status(req, "409 Conflict");
    httpd_resp_set_type(req, "text/plain");
    const char *msg = "HD (1280x720) capture not supported by current sensor/config.";
    httpd_resp_send(req, msg, strlen(msg));
    return ESP_FAIL;
  }

  // Optionally relax JPEG quality so encoding is faster (restore later)
  s->set_quality(s, 12);

  // Kick the pipeline once, then wait a fixed 2 seconds for AE/AGC/AWB to stabilize
  camera_fb_t *kick = esp_camera_fb_get();
  if (kick) { esp_camera_fb_return(kick); }
  vTaskDelay(2000 / portTICK_PERIOD_MS); // stabilization delay requested

#if defined(LED_GPIO_NUM)
  // Short pre-flash before final capture
  enable_led(true);
  vTaskDelay(150 / portTICK_PERIOD_MS);
#endif

  // Final capture with short timeout
  int64_t cap_t0 = esp_timer_get_time();
  fb = NULL;
  while (true) {
    fb = esp_camera_fb_get();
    if (fb) break;
    if ((esp_timer_get_time() - cap_t0) > 500000) { // 0.5s timeout after stabilization
      break;
    }
    vTaskDelay(10 / portTICK_PERIOD_MS);
  }

#if defined(LED_GPIO_NUM)
  enable_led(false);
#endif

  if (!fb) {
    // Restore immediately
    s->set_quality(s, original_quality);
    s->set_framesize(s, original_size);
    s->set_pixformat(s, original_format);
    if (awb_changed) s->set_whitebal(s, original_awb);
    if (agc_changed) s->set_gain_ctrl(s, original_agc);
    if (aec_changed) s->set_exposure_ctrl(s, original_aec);
    camera_busy = false;
    httpd_resp_set_status(req, "503 Service Unavailable");
    httpd_resp_set_type(req, "text/plain");
    const char *msg = "Failed to capture HD frame after stabilization.";
    httpd_resp_send(req, msg, strlen(msg));
    return ESP_FAIL;
  }

  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=hd.jpg");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "X-Hd-Fast-Path", "0");
  httpd_resp_set_hdr(req, "X-Hd-Stabilize", "2000ms");

  {
    char ts[32];
    snprintf(ts, 32, "%lld.%06ld", fb->timestamp.tv_sec, fb->timestamp.tv_usec);
    httpd_resp_set_hdr(req, "X-Timestamp", (const char *)ts);
  }

  // Send captured JPEG
  res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  esp_camera_fb_return(fb);

  // Restore original capture settings
  s->set_quality(s, original_quality);
  s->set_framesize(s, original_size);
  s->set_pixformat(s, original_format);
  if (awb_changed) s->set_whitebal(s, original_awb);
  if (agc_changed) s->set_gain_ctrl(s, original_agc);
  if (aec_changed) s->set_exposure_ctrl(s, original_aec);
  camera_busy = false;
  return res;
}

static esp_err_t stream_handler(httpd_req_t *req) {
  camera_fb_t *fb = NULL;
  struct timeval _timestamp;
  esp_err_t res = ESP_OK;
  size_t _jpg_buf_len = 0;
  uint8_t *_jpg_buf = NULL;
  char part_buf[128];

  static int64_t last_frame = 0;
  if (!last_frame) {
    last_frame = esp_timer_get_time();
  }

  res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
  if (res != ESP_OK) {
    return res;
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "X-Framerate", "60");

#if defined(LED_GPIO_NUM)
  isStreaming = true;
  enable_led(true);
#endif

  while (true) {
    if (camera_busy) { vTaskDelay(1); continue; }
    fb = esp_camera_fb_get();
    if (!fb) {
      log_e("Camera capture failed");
      res = ESP_FAIL;
    } else {
      _timestamp.tv_sec = fb->timestamp.tv_sec;
      _timestamp.tv_usec = fb->timestamp.tv_usec;
      if (fb->format != PIXFORMAT_JPEG) {
        bool jpeg_converted = frame2jpg(fb, clamp_quality(0), &_jpg_buf, &_jpg_buf_len); // clamped quality for stream
        esp_camera_fb_return(fb);
        fb = NULL;
        if (!jpeg_converted) {
          log_e("JPEG compression failed");
          res = ESP_FAIL;
        }
      } else {
        _jpg_buf_len = fb->len;
        _jpg_buf = fb->buf;
      }
    }
    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, _STREAM_BOUNDARY, strlen(_STREAM_BOUNDARY));
    }
    if (res == ESP_OK) {
      size_t hlen = snprintf((char *)part_buf, sizeof(part_buf), _STREAM_PART, _jpg_buf_len, _timestamp.tv_sec, _timestamp.tv_usec);
      res = httpd_resp_send_chunk(req, (const char *)part_buf, hlen);
    }
    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, (const char *)_jpg_buf, _jpg_buf_len);
    }
    if (fb) {
      esp_camera_fb_return(fb);
      fb = NULL;
      _jpg_buf = NULL;
    } else if (_jpg_buf) {
      free(_jpg_buf);
      _jpg_buf = NULL;
    }
    if (res != ESP_OK) {
      log_e("Send frame failed");
      break;
    }
    int64_t fr_end = esp_timer_get_time();

    int64_t frame_time = fr_end - last_frame;
    last_frame = fr_end;

    frame_time /= 1000;
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
    uint32_t avg_frame_time = ra_filter_run(&ra_filter, frame_time);
#endif
    log_i(
      "MJPG: %uB %ums (%.1ffps), AVG: %ums (%.1ffps)", (uint32_t)(_jpg_buf_len), (uint32_t)frame_time, 1000.0 / (uint32_t)frame_time, avg_frame_time,
      1000.0 / avg_frame_time
    );
  }

#if defined(LED_GPIO_NUM)
  isStreaming = false;
  enable_led(false);
#endif

  return res;
}

static esp_err_t parse_get(httpd_req_t *req, char **obuf) {
  char *buf = NULL;
  size_t buf_len = 0;

  buf_len = httpd_req_get_url_query_len(req) + 1;
  if (buf_len > 1) {
    buf = (char *)malloc(buf_len);
    if (!buf) {
      httpd_resp_send_500(req);
      return ESP_FAIL;
    }
    if (httpd_req_get_url_query_str(req, buf, buf_len) == ESP_OK) {
      *obuf = buf;
      return ESP_OK;
    }
    free(buf);
  }
  httpd_resp_send_404(req);
  return ESP_FAIL;
}

static esp_err_t cmd_handler(httpd_req_t *req) {
  char *buf = NULL;
  char variable[32];
  char value[32];

  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }
  if (httpd_query_key_value(buf, "var", variable, sizeof(variable)) != ESP_OK || httpd_query_key_value(buf, "val", value, sizeof(value)) != ESP_OK) {
    free(buf);
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  free(buf);

  int val = atoi(value);
  log_i("%s = %d", variable, val);
  sensor_t *s = esp_camera_sensor_get();
  int res = 0;

  if (!strcmp(variable, "framesize")) {
    if (s->pixformat == PIXFORMAT_JPEG) {
      res = s->set_framesize(s, (framesize_t)val);
    }
  } else if (!strcmp(variable, "quality")) {
    res = s->set_quality(s, clamp_quality(val));
  } else if (!strcmp(variable, "contrast")) {
    res = s->set_contrast(s, val);
  } else if (!strcmp(variable, "brightness")) {
    res = s->set_brightness(s, val);
  } else if (!strcmp(variable, "saturation")) {
    res = s->set_saturation(s, val);
  } else if (!strcmp(variable, "gainceiling")) {
    res = s->set_gainceiling(s, (gainceiling_t)val);
  } else if (!strcmp(variable, "colorbar")) {
    res = s->set_colorbar(s, val);
  } else if (!strcmp(variable, "awb")) {
    res = s->set_whitebal(s, val);
  } else if (!strcmp(variable, "agc")) {
    res = s->set_gain_ctrl(s, val);
  } else if (!strcmp(variable, "aec")) {
    res = s->set_exposure_ctrl(s, val);
  } else if (!strcmp(variable, "hmirror")) {
    res = s->set_hmirror(s, val);
  } else if (!strcmp(variable, "vflip")) {
    res = s->set_vflip(s, val);
  } else if (!strcmp(variable, "awb_gain")) {
    res = s->set_awb_gain(s, val);
  } else if (!strcmp(variable, "agc_gain")) {
    res = s->set_agc_gain(s, val);
  } else if (!strcmp(variable, "aec_value")) {
    res = s->set_aec_value(s, val);
  } else if (!strcmp(variable, "aec2")) {
    res = s->set_aec2(s, val);
  } else if (!strcmp(variable, "dcw")) {
    res = s->set_dcw(s, val);
  } else if (!strcmp(variable, "bpc")) {
    res = s->set_bpc(s, val);
  } else if (!strcmp(variable, "wpc")) {
    res = s->set_wpc(s, val);
  } else if (!strcmp(variable, "raw_gma")) {
    res = s->set_raw_gma(s, val);
  } else if (!strcmp(variable, "lenc")) {
    res = s->set_lenc(s, val);
  } else if (!strcmp(variable, "special_effect")) {
    res = s->set_special_effect(s, val);
  } else if (!strcmp(variable, "wb_mode")) {
    res = s->set_wb_mode(s, val);
  } else if (!strcmp(variable, "ae_level")) {
    res = s->set_ae_level(s, val);
  }
#if defined(LED_GPIO_NUM)
  else if (!strcmp(variable, "led_intensity")) {
    led_duty = val;
    if (isStreaming) {
      enable_led(true);
    }
  }
#endif
  else {
    log_i("Unknown command: %s", variable);
    res = -1;
  }

  if (res < 0) {
    return httpd_resp_send_500(req);
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, NULL, 0);
}

static int print_reg(char *p, sensor_t *s, uint16_t reg, uint32_t mask) {
  return sprintf(p, "\"0x%x\":%u,", reg, s->get_reg(s, reg, mask));
}

static esp_err_t status_handler(httpd_req_t *req) {
  static char json_response[1024];

  sensor_t *s = esp_camera_sensor_get();
  char *p = json_response;
  *p++ = '{';

  if (s->id.PID == OV5640_PID || s->id.PID == OV3660_PID) {
    for (int reg = 0x3400; reg < 0x3406; reg += 2) {
      p += print_reg(p, s, reg, 0xFFF);  //12 bit
    }
    p += print_reg(p, s, 0x3406, 0xFF);

    p += print_reg(p, s, 0x3500, 0xFFFF0);  //16 bit
    p += print_reg(p, s, 0x3503, 0xFF);
    p += print_reg(p, s, 0x350a, 0x3FF);   //10 bit
    p += print_reg(p, s, 0x350c, 0xFFFF);  //16 bit

    for (int reg = 0x5480; reg <= 0x5490; reg++) {
      p += print_reg(p, s, reg, 0xFF);
    }

    for (int reg = 0x5380; reg <= 0x538b; reg++) {
      p += print_reg(p, s, reg, 0xFF);
    }

    for (int reg = 0x5580; reg < 0x558a; reg++) {
      p += print_reg(p, s, reg, 0xFF);
    }
    p += print_reg(p, s, 0x558a, 0x1FF);  //9 bit
  } else if (s->id.PID == OV2640_PID) {
    p += print_reg(p, s, 0xd3, 0xFF);
    p += print_reg(p, s, 0x111, 0xFF);
    p += print_reg(p, s, 0x132, 0xFF);
  }

  p += sprintf(p, "\"xclk\":%u,", s->xclk_freq_hz / 1000000);
  p += sprintf(p, "\"pixformat\":%u,", s->pixformat);
  p += sprintf(p, "\"framesize\":%u,", s->status.framesize);
  p += sprintf(p, "\"quality\":%u,", s->status.quality);
  p += sprintf(p, "\"brightness\":%d,", s->status.brightness);
  p += sprintf(p, "\"contrast\":%d,", s->status.contrast);
  p += sprintf(p, "\"saturation\":%d,", s->status.saturation);
  p += sprintf(p, "\"sharpness\":%d,", s->status.sharpness);
  p += sprintf(p, "\"special_effect\":%u,", s->status.special_effect);
  p += sprintf(p, "\"wb_mode\":%u,", s->status.wb_mode);
  p += sprintf(p, "\"awb\":%u,", s->status.awb);
  p += sprintf(p, "\"awb_gain\":%u,", s->status.awb_gain);
  p += sprintf(p, "\"aec\":%u,", s->status.aec);
  p += sprintf(p, "\"aec2\":%u,", s->status.aec2);
  p += sprintf(p, "\"ae_level\":%d,", s->status.ae_level);
  p += sprintf(p, "\"aec_value\":%u,", s->status.aec_value);
  p += sprintf(p, "\"agc\":%u,", s->status.agc);
  p += sprintf(p, "\"agc_gain\":%u,", s->status.agc_gain);
  p += sprintf(p, "\"gainceiling\":%u,", s->status.gainceiling);
  p += sprintf(p, "\"bpc\":%u,", s->status.bpc);
  p += sprintf(p, "\"wpc\":%u,", s->status.wpc);
  p += sprintf(p, "\"raw_gma\":%u,", s->status.raw_gma);
  p += sprintf(p, "\"lenc\":%u,", s->status.lenc);
  p += sprintf(p, "\"hmirror\":%u,", s->status.hmirror);
  p += sprintf(p, "\"vflip\":%u,", s->status.vflip);
  p += sprintf(p, "\"dcw\":%u,", s->status.dcw);
  p += sprintf(p, "\"colorbar\":%u", s->status.colorbar);
#if defined(LED_GPIO_NUM)
  p += sprintf(p, ",\"led_intensity\":%u", led_duty);
#else
  p += sprintf(p, ",\"led_intensity\":%d", -1);
#endif
  *p++ = '}';
  *p++ = 0;
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, json_response, strlen(json_response));
}

static esp_err_t xclk_handler(httpd_req_t *req) {
  char *buf = NULL;
  char _xclk[32];

  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }
  if (httpd_query_key_value(buf, "xclk", _xclk, sizeof(_xclk)) != ESP_OK) {
    free(buf);
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  free(buf);

  int xclk = atoi(_xclk);
  log_i("Set XCLK: %d MHz", xclk);

  sensor_t *s = esp_camera_sensor_get();
  int res = s->set_xclk(s, LEDC_TIMER_0, xclk);
  if (res) {
    return httpd_resp_send_500(req);
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, NULL, 0);
}

static esp_err_t reg_handler(httpd_req_t *req) {
  char *buf = NULL;
  char _reg[32];
  char _mask[32];
  char _val[32];

  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }
  if (httpd_query_key_value(buf, "reg", _reg, sizeof(_reg)) != ESP_OK || httpd_query_key_value(buf, "mask", _mask, sizeof(_mask)) != ESP_OK
      || httpd_query_key_value(buf, "val", _val, sizeof(_val)) != ESP_OK) {
    free(buf);
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  free(buf);

  int reg = atoi(_reg);
  int mask = atoi(_mask);
  int val = atoi(_val);
  log_i("Set Register: reg: 0x%02x, mask: 0x%02x, value: 0x%02x", reg, mask, val);

  sensor_t *s = esp_camera_sensor_get();
  int res = s->set_reg(s, reg, mask, val);
  if (res) {
    return httpd_resp_send_500(req);
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, NULL, 0);
}

static esp_err_t greg_handler(httpd_req_t *req) {
  char *buf = NULL;
  char _reg[32];
  char _mask[32];

  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }
  if (httpd_query_key_value(buf, "reg", _reg, sizeof(_reg)) != ESP_OK || httpd_query_key_value(buf, "mask", _mask, sizeof(_mask)) != ESP_OK) {
    free(buf);
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  free(buf);

  int reg = atoi(_reg);
  int mask = atoi(_mask);
  sensor_t *s = esp_camera_sensor_get();
  int res = s->get_reg(s, reg, mask);
  if (res < 0) {
    return httpd_resp_send_500(req);
  }
  log_i("Get Register: reg: 0x%02x, mask: 0x%02x, value: 0x%02x", reg, mask, res);

  char buffer[20];
  const char *val = itoa(res, buffer, 10);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, val, strlen(val));
}

static int parse_get_var(char *buf, const char *key, int def) {
  char _int[16];
  if (httpd_query_key_value(buf, key, _int, sizeof(_int)) != ESP_OK) {
    return def;
  }
  return atoi(_int);
}

static esp_err_t pll_handler(httpd_req_t *req) {
  char *buf = NULL;

  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }

  int bypass = parse_get_var(buf, "bypass", 0);
  int mul = parse_get_var(buf, "mul", 0);
  int sys = parse_get_var(buf, "sys", 0);
  int root = parse_get_var(buf, "root", 0);
  int pre = parse_get_var(buf, "pre", 0);
  int seld5 = parse_get_var(buf, "seld5", 0);
  int pclken = parse_get_var(buf, "pclken", 0);
  int pclk = parse_get_var(buf, "pclk", 0);
  free(buf);

  log_i("Set Pll: bypass: %d, mul: %d, sys: %d, root: %d, pre: %d, seld5: %d, pclken: %d, pclk: %d", bypass, mul, sys, root, pre, seld5, pclken, pclk);
  sensor_t *s = esp_camera_sensor_get();
  int res = s->set_pll(s, bypass, mul, sys, root, pre, seld5, pclken, pclk);
  if (res) {
    return httpd_resp_send_500(req);
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, NULL, 0);
}

static esp_err_t win_handler(httpd_req_t *req) {
  char *buf = NULL;

  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }

  int startX = parse_get_var(buf, "sx", 0);
  int startY = parse_get_var(buf, "sy", 0);
  int endX = parse_get_var(buf, "ex", 0);
  int endY = parse_get_var(buf, "ey", 0);
  int offsetX = parse_get_var(buf, "offx", 0);
  int offsetY = parse_get_var(buf, "offy", 0);
  int totalX = parse_get_var(buf, "tx", 0);
  int totalY = parse_get_var(buf, "ty", 0);  // codespell:ignore totaly
  int outputX = parse_get_var(buf, "ox", 0);
  int outputY = parse_get_var(buf, "oy", 0);
  bool scale = parse_get_var(buf, "scale", 0) == 1;
  bool binning = parse_get_var(buf, "binning", 0) == 1;
  free(buf);

  log_i(
    "Set Window: Start: %d %d, End: %d %d, Offset: %d %d, Total: %d %d, Output: %d %d, Scale: %u, Binning: %u", startX, startY, endX, endY, offsetX, offsetY,
    totalX, totalY, outputX, outputY, scale, binning  // codespell:ignore totaly
  );
  sensor_t *s = esp_camera_sensor_get();
  int res = s->set_res_raw(s, startX, startY, endX, endY, offsetX, offsetY, totalX, totalY, outputX, outputY, scale, binning);  // codespell:ignore totaly
  if (res) {
    return httpd_resp_send_500(req);
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, NULL, 0);
}

static esp_err_t index_handler(httpd_req_t *req) {
  // Redirect root requests to the dedicated stream server so the main camera HTTP server
  // stays responsive for REST endpoints (e.g. /api/stream).
  // Use the configured stream_server_port. If it's not set, fall back to serving the stream directly.
  if (stream_server_port > 0) {
    char url[64];
    IPAddress ip = WiFi.localIP();
    // Build URL like: http://<ip>:<port>/stream
    snprintf(url, sizeof(url), "http://%s:%d/stream", ip.toString().c_str(), stream_server_port);
    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", url);
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, NULL, 0);
  }

  // If stream_server_port isn't set yet, fall back to streaming directly
  return stream_handler(req);
}

static esp_err_t api_stream_handler(httpd_req_t *req) {
  static const char resp[] = "{\"stream\": \"/stream\"}";
  size_t len = sizeof(resp) - 1;
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  // Explicit headers to ensure the client knows the response is complete
  char clen[16];
  snprintf(clen, sizeof(clen), "%u", (unsigned)len);
  httpd_resp_set_hdr(req, "Content-Length", clen);
  httpd_resp_set_hdr(req, "Connection", "close");
  return httpd_resp_send(req, resp, len);
}

// Toggle the stream to HD (1280x720) or back to VGA so future /hd-capture is instant
static esp_err_t stream_hd_handler(httpd_req_t *req) {
  char *buf = NULL;
  char on_param[8];
  bool turn_on = true; // default to on if not provided

  if (parse_get(req, &buf) == ESP_OK) {
    if (httpd_query_key_value(buf, "on", on_param, sizeof(on_param)) == ESP_OK) {
      turn_on = atoi(on_param) != 0;
    }
    free(buf);
  }

  sensor_t *s = esp_camera_sensor_get();
  if (!s) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  if (turn_on) {
    // Guard HD streaming on devices without PSRAM or without OV2640
    if (!psramFound() || s->id.PID != OV2640_PID) {
      httpd_resp_set_status(req, "409 Conflict");
      httpd_resp_set_type(req, "text/plain");
      const char *msg = "HD streaming requires OV2640 with PSRAM.";
      httpd_resp_send(req, msg, strlen(msg));
      return ESP_FAIL;
    }
  }

  camera_busy = true;
  if (s->pixformat != PIXFORMAT_JPEG) {
    s->set_pixformat(s, PIXFORMAT_JPEG);
  }
  int r = 0;
  if (turn_on) {
    r = s->set_framesize(s, FRAMESIZE_HD);
  } else {
    r = s->set_framesize(s, FRAMESIZE_VGA);
  }
  camera_busy = false;

  if (r != 0) {
    return httpd_resp_send_500(req);
  }

  char resp[64];
  snprintf(resp, sizeof(resp), "{\"hd\":%s,\"framesize\":%u}", turn_on ? "true" : "false", (unsigned)s->status.framesize);
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, resp, strlen(resp));
}

void startCameraServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.max_uri_handlers = 16;

  httpd_uri_t index_uri = {
    .uri = "/",
    .method = HTTP_GET,
    .handler = index_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  httpd_uri_t status_uri = {
    .uri = "/status",
    .method = HTTP_GET,
    .handler = status_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  // API endpoint that returns the stream path for REST clients
  httpd_uri_t api_stream_uri = {
    .uri = "/api/stream",
    .method = HTTP_GET,
    .handler = api_stream_handler,
    .user_ctx = NULL
  };

  httpd_uri_t cmd_uri = {
    .uri = "/control",
    .method = HTTP_GET,
    .handler = cmd_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  httpd_uri_t capture_uri = {
    .uri = "/capture",
    .method = HTTP_GET,
    .handler = capture_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  httpd_uri_t textcapture_uri = {
    .uri = "/textcapture",
    .method = HTTP_GET,
    .handler = textcapture_handler,
    .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    ,
    .is_websocket = true,
    .handle_ws_control_frames = false,
    .supported_subprotocol = NULL
#endif
  };

  httpd_uri_t ocr_capture_uri = {
      .uri       = "/ocr-capture",
      .method    = HTTP_GET,
      .handler   = ocr_capture_handler,
      .user_ctx  = NULL
  };

  // New endpoint: HD capture without altering other settings
  httpd_uri_t hd_capture_uri = {
    .uri = "/hd-capture",
    .method = HTTP_GET,
    .handler = hdcapture_handler,
    .user_ctx = NULL
  };

  // Additional optional endpoints
  httpd_uri_t bmp_uri = {
    .uri = "/bmp",
    .method = HTTP_GET,
    .handler = bmp_handler,
    .user_ctx = NULL
  };
  httpd_uri_t xclk_uri = {
    .uri = "/xclk",
    .method = HTTP_GET,
    .handler = xclk_handler,
    .user_ctx = NULL
  };
  httpd_uri_t reg_uri = {
    .uri = "/reg",
    .method = HTTP_GET,
    .handler = reg_handler,
    .user_ctx = NULL
  };
  httpd_uri_t greg_uri = {
    .uri = "/greg",
    .method = HTTP_GET,
    .handler = greg_handler,
    .user_ctx = NULL
  };
  httpd_uri_t pll_uri = {
    .uri = "/pll",
    .method = HTTP_GET,
    .handler = pll_handler,
    .user_ctx = NULL
  };
  httpd_uri_t win_uri = {
    .uri = "/win",
    .method = HTTP_GET,
    .handler = win_handler,
    .user_ctx = NULL
  };

  // New endpoint to toggle stream framesize to HD/VGA
  httpd_uri_t stream_hd_uri = {
    .uri = "/stream-hd",
    .method = HTTP_GET,
    .handler = stream_hd_handler,
    .user_ctx = NULL
  };

  // Start the main camera HTTP server (port 80)
  if (httpd_start(&camera_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(camera_httpd, &index_uri);
    httpd_register_uri_handler(camera_httpd, &status_uri);
    httpd_register_uri_handler(camera_httpd, &cmd_uri);
    httpd_register_uri_handler(camera_httpd, &capture_uri);
    httpd_register_uri_handler(camera_httpd, &textcapture_uri);
    httpd_register_uri_handler(camera_httpd, &ocr_capture_uri);
    httpd_register_uri_handler(camera_httpd, &hd_capture_uri);
    httpd_register_uri_handler(camera_httpd, &bmp_uri);
    httpd_register_uri_handler(camera_httpd, &xclk_uri);
    httpd_register_uri_handler(camera_httpd, &reg_uri);
    httpd_register_uri_handler(camera_httpd, &greg_uri);
    httpd_register_uri_handler(camera_httpd, &pll_uri);
    httpd_register_uri_handler(camera_httpd, &win_uri);
    httpd_register_uri_handler(camera_httpd, &api_stream_uri);
    httpd_register_uri_handler(camera_httpd, &stream_hd_uri);
  }

  // Start a dedicated MJPEG stream server on port 81
  httpd_config_t stream_cfg = HTTPD_DEFAULT_CONFIG();
  stream_cfg.server_port = 81;
  stream_cfg.ctrl_port = stream_cfg.ctrl_port + 1; // ensure unique
  stream_cfg.max_uri_handlers = 8;

  if (httpd_start(&stream_httpd, &stream_cfg) == ESP_OK) {
    httpd_uri_t stream_uri = {
      .uri = "/stream",
      .method = HTTP_GET,
      .handler = stream_handler,
      .user_ctx = NULL
    };
    httpd_register_uri_handler(stream_httpd, &stream_uri);
    stream_server_port = stream_cfg.server_port;
  } else {
    stream_server_port = 0;
  }

  // Initialize frame time filter for logging
  ra_filter_init(&ra_filter, 20);
}

void setupLedFlash() {
#if defined(LED_GPIO_NUM)
  ledcAttach(LED_GPIO_NUM, 5000, 8);
#else
  log_i("LED flash is disabled -> LED_GPIO_NUM undefined");
#endif
}
