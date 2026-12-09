#pragma once

#include <Arduino.h>
#include "esp_camera.h"
#include "esp_http_server.h"

// The host reads http://<camera-ip>/stream with OpenCV.
static esp_err_t camera_stream_handler(httpd_req_t *req) {
  esp_err_t result = httpd_resp_set_type(
      req, "multipart/x-mixed-replace;boundary=frame");
  if (result != ESP_OK) return result;

  while (true) {
    camera_fb_t *frame = esp_camera_fb_get();
    if (frame == nullptr) return ESP_FAIL;

    char header[80];
    int header_len = snprintf(header, sizeof(header),
        "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
        static_cast<unsigned>(frame->len));

    result = httpd_resp_send_chunk(req, "--frame\r\n", 9);
    if (result == ESP_OK)
      result = httpd_resp_send_chunk(req, header, header_len);
    if (result == ESP_OK)
      result = httpd_resp_send_chunk(
          req, reinterpret_cast<const char *>(frame->buf), frame->len);
    if (result == ESP_OK)
      result = httpd_resp_send_chunk(req, "\r\n", 2);

    esp_camera_fb_return(frame);
    if (result != ESP_OK) return result;
  }
}

inline void startCameraServer() {
  static httpd_handle_t camera_server = nullptr;
  if (camera_server != nullptr) return;

  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;
  if (httpd_start(&camera_server, &config) != ESP_OK) {
    Serial.println("Camera HTTP server failed to start");
    return;
  }

  httpd_uri_t stream_uri = {};
  stream_uri.uri = "/stream";
  stream_uri.method = HTTP_GET;
  stream_uri.handler = camera_stream_handler;
  if (httpd_register_uri_handler(camera_server, &stream_uri) != ESP_OK) {
    Serial.println("Camera /stream route failed to register");
    httpd_stop(camera_server);
    camera_server = nullptr;
  }
}
