#include "esp_camera.h"
#include <WiFi.h>

// Select camera model
#define CAMERA_MODEL_AI_THINKER // Has PSRAM
#include "camera_pins.h"
#include "camera_stream.h"
#define ARM_PORT 5006

const char *ssid_STA = "ENGR100-400";    // Enter the router name
const char *password_STA = "notapwd777"; // Enter the router password

// UART to the four-servo Nano. ESP32 TX (GPIO14) goes to Nano RX.
const int ARM_RX = 13;
const int ARM_TX = 14;

HardwareSerial ArmSerial(1);

WiFiClient armClient;
String armBuffer = "";
bool discardLine = false;

IPAddress local_IP(192, 168, 50, 213); // Set the IP address of ESP32 itself
IPAddress gateway(192, 168, 50, 1);    // gateway for this device is the AP/Object Detection ESP32's IP Address
IPAddress subnet(255, 255, 255, 0);

WiFiServer server(ARM_PORT);

void cameraServerSetup()
{
  camera_config_t config = {};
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
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  // if PSRAM IC present, init with UXGA resolution and higher JPEG quality
  //                      for larger pre-allocated frame buffer.
  if (psramFound())
  {
    config.frame_size = FRAMESIZE_QVGA;
    config.jpeg_quality = 15;
    config.fb_count = 1;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  }
  else
  {
    config.frame_size = FRAMESIZE_SVGA;
    config.jpeg_quality = 12;
    config.fb_count = 1;
  }

  // camera init
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK)
  {
    Serial.printf("Camera init failed with error 0x%x", err);
    return;
  }

  sensor_t *s = esp_camera_sensor_get();
  // drop down frame size for higher initial frame rate
  s->set_framesize(s, FRAMESIZE_QVGA);
  s->set_vflip(s, 0);   // 1-Upside down, 0-No operation  //213 is no operation - 214 is upside down
  s->set_hmirror(s, 0); // 1-Reverse left and right, 0-No operation
  s->set_saturation(s, 2);

  startCameraServer();
}

void WiFiSetup()
{
  Serial.println("Connecting as station with static IP...");

  WiFi.disconnect();
  WiFi.mode(WIFI_STA);
  Serial.println(WiFi.config(local_IP, gateway, subnet) ? "Ready" : "Failed!");

  boolean result = WiFi.begin(ssid_STA, password_STA);
  if (result)
  {
    Serial.println("Ready");
    Serial.println(String("Station IP address = ") + WiFi.localIP().toString());
    Serial.println(String("MAC address = ") + WiFi.macAddress().c_str());
  }

  else
  {
    Serial.println("Failed!");
  }

  Serial.println("");
  Serial.println("WiFi connected.");
  Serial.print(WiFi.localIP().toString());
  Serial.println("' to connect");

  server.begin();
  WiFi.setAutoReconnect(true);
}

void processArmCommand(String command)
{
  command.trim();

  int a1, a2, a3, g;
  char extra;

  int count = sscanf(
      command.c_str(),
      "%3d,%3d,%3d,%3d %c",
      &a1, &a2, &a3, &g, &extra);

  if (count != 4)
  {
    return;
  }

  if (a1 < 0 || a1 > 180 ||
      a2 < 0 || a2 > 180 ||
      a3 < 0 || a3 > 180 ||
      g < 0 || g > 180)
  {
    return;
  }

  ArmSerial.printf(
      "%d,%d,%d,%d\n",
      a1, a2, a3, g);

  Serial.println(command);
}

void handleArmCommunication()
{
  if (!armClient.connected() && !armClient.available())
  {

    armClient.stop();
    armClient = server.available();

    armBuffer = "";
    discardLine = false;
  }
  for (int i = 0; i < 64 && armClient.available(); i++)
  {
    char c = armClient.read();

    if (c == '\n')
    {
      if (!discardLine)
      {
        processArmCommand(armBuffer);
      }
      armBuffer = "";
      discardLine = false;
    }
    else if (!discardLine)
    {
      if (armBuffer.length() < 32)
      {
        armBuffer += c;
      }
      else
      {
        armBuffer = "";
        discardLine = true;
      }
    }
  }
}
void setup()
{
  // put your setup code here, to run once:
  Serial.begin(115200);
  Serial.setTimeout(10);
  ArmSerial.begin(
      115200,
      SERIAL_8N1,
      ARM_RX,
      ARM_TX);
  WiFiSetup();
  cameraServerSetup();
}

void loop()
{
  handleArmCommunication();
  delay(1);
}
