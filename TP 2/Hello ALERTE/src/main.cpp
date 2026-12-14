#include <M5Unified.h>
#include <esp_camera.h>
#include <img_converters.h>  // frame2jpg()
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <ArduinoMqttClient.h>
#include "secrets.h"


// Configuration
#define INITIALES "AP"

const char* BROKER = "mqtt.iut-blagnac.fr";
const int PORT = 8883;

const String BASE_TOPIC  = String("sandbox/student/iut/info/iot/") + INITIALES + "/CoreS3";
const String TOPIC_ACCEL = BASE_TOPIC + "/imu/accel";
const String TOPIC_ALERT = BASE_TOPIC + "/imu/alert";
const String TOPIC_IMAGE = BASE_TOPIC + "/camera/image";

const float ALERT_THRESHOLD_G = 2.0;
const uint8_t JPEG_QUALITY = 80;

const unsigned long IMU_PRINT_INTERVAL = 500;
const unsigned long ACCEL_PUBLISH_INTERVAL = 20000;  // 20 s
const unsigned long IMAGE_PUBLISH_INTERVAL = 60000;  // 1 min
const unsigned long BLINK_INTERVAL = 300;    // clignotement
const unsigned long ALERT_COOLDOWN = 3000;   // evite les alertes en rafale
const unsigned long MQTT_RETRY_INTERVAL = 5000;
const unsigned long WIFI_CHECK_INTERVAL = 5000;


// Objets et etat
WiFiClientSecure wifiClient;
MqttClient mqttClient(wifiClient);

float ax, ay, az;  // acceleration (g)
float gx, gy, gz;  // vitesse angulaire (deg/s)
float mx, my, mz;  // champ magnetique

bool cameraOk = false;

bool alertActive = false;
bool blinkOn = false;
unsigned long lastBlink = 0;
unsigned long lastAlert = 0;

unsigned long lastImuPrint = 0;
unsigned long lastAccelPublish = 0;
unsigned long lastImagePublish = 0;
unsigned long lastMqttAttempt = 0;
unsigned long lastWifiCheck = 0;


// Reseau
void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.printf("Connexion WiFi a %s", WIFI_SSID);
  M5.Display.printf("WiFi %s...\n", WIFI_SSID);
  while (WiFi.status() != WL_CONNECTED) {  // une seule fois, au demarrage
    delay(500);
    Serial.print(".");
  }
  Serial.printf("\nIP : %s\n", WiFi.localIP().toString().c_str());
  M5.Display.printf("IP %s\n", WiFi.localIP().toString().c_str());
}

// Tentative de connexion
bool connectMqtt() {
  Serial.printf("Connexion au broker %s:%d... ", BROKER, PORT);
  if (!mqttClient.connect(BROKER, PORT)) {
    Serial.printf("echec (code %d)\n", mqttClient.connectError());
    return false;
  }
  Serial.println("OK");
  return true;
}

void publishText(const String& topic, const String& message) {
  if (!mqttClient.connected()) return;
  mqttClient.beginMessage(topic);
  mqttClient.print(message);
  mqttClient.endMessage();
  Serial.printf("MQTT -> %s : %s\n", topic.c_str(), message.c_str());
}


// 1.1 - IMU
void readImu() {
  M5.Imu.update();
  auto data = M5.Imu.getImuData();
  ax = data.accel.x;  ay = data.accel.y;  az = data.accel.z;
  gx = data.gyro.x;   gy = data.gyro.y;   gz = data.gyro.z;
  mx = data.mag.x;    my = data.mag.y;    mz = data.mag.z;
}

void printImu() {
  Serial.printf("ax:%f  ay:%f  az:%f\n", ax, ay, az);
  Serial.printf("gx:%f  gy:%f  gz:%f\n", gx, gy, gz);
  Serial.printf("mx:%f  my:%f  mz:%f\n\n", mx, my, mz);
}

float accelNorm() {
  return sqrtf(ax * ax + ay * ay + az * az);
}


// 1.2 - Acceleration
void publishAccel() {
  char json[160];
  snprintf(json, sizeof(json), "{\"id\":\"acceleration\",\"name\":\"%s\",\"ax\":%.6f,\"ay\":%.6f,\"az\":%.6f}", INITIALES, ax, ay, az);
  publishText(TOPIC_ACCEL, json);
}


// Camera GC0308 du CoreS3
bool initCamera() {
  camera_config_t config = {};
  config.pin_pwdn     = -1;
  config.pin_reset    = -1;
  config.pin_xclk     = 2;
  config.pin_sccb_sda = 12;
  config.pin_sccb_scl = 11;
  config.pin_d7       = 47;
  config.pin_d6       = 48;
  config.pin_d5       = 16;
  config.pin_d4       = 15;
  config.pin_d3       = 42;
  config.pin_d2       = 41;
  config.pin_d1       = 40;
  config.pin_d0       = 39;
  config.pin_vsync    = 46;
  config.pin_href     = 38;
  config.pin_pclk     = 45;
  config.xclk_freq_hz = 20000000;
  config.ledc_timer   = LEDC_TIMER_0;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.pixel_format = PIXFORMAT_RGB565;  // affichable directement sur l'ecran
  config.frame_size   = FRAMESIZE_QVGA;    // 320x240 = taille de l'ecran
  config.jpeg_quality = 0;
  config.fb_count     = 2;
  config.fb_location  = CAMERA_FB_IN_PSRAM;
  config.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;
  config.sccb_i2c_port = M5.In_I2C.getPort();

  // La camera partage le bus I2C interne avec l'IMU : M5Unified le libere
  M5.In_I2C.release();
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("esp_camera_init a echoue : 0x%x\n", err);
    return false;
  }
  return true;
}


// 2.2 / 2.4 - Capture JPEG et envoi MQTT
void sendImage() {
  if (!cameraOk || !mqttClient.connected()) return;

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("Erreur : capture impossible");
    return;
  }

  uint8_t* jpg = NULL;
  size_t jpgLen = 0;
  bool ok = frame2jpg(fb, JPEG_QUALITY, &jpg, &jpgLen);
  esp_camera_fb_return(fb);  // on rend le buffer a la camera au plus vite

  if (!ok) {
    Serial.println("Erreur : conversion JPEG");
    return;
  }

  // Taille connue a l'avance -> la bibliotheque envoie le binaire directement
  mqttClient.beginMessage(TOPIC_IMAGE, (unsigned long)jpgLen, false, 0, false);
  mqttClient.write(jpg, jpgLen);
  mqttClient.endMessage();
  free(jpg);

  Serial.printf("MQTT -> %s : image JPEG de %u octets\n", TOPIC_IMAGE.c_str(), (unsigned)jpgLen);
}


// 2.1 - Apercu camera sur l'ecran
void showPreview() {
  if (!cameraOk) return;
  camera_fb_t* fb = esp_camera_fb_get();
  if (fb) {
    M5.Display.pushImage(0, 0, fb->width, fb->height, (uint16_t*)fb->buf);
    esp_camera_fb_return(fb);
  }
  // Bandeau d'informations par-dessus l'image
  M5.Display.setTextDatum(top_left);
  M5.Display.setTextSize(2);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setCursor(0, M5.Display.height() - 18);
  M5.Display.printf("|a|=%.2fg MQTT:%s ", accelNorm(), mqttClient.connected() ? "OK" : "--");
}


// 1.3 - Alerte mouvement brusque
void drawAlertFrame(bool on) {
  uint16_t bg = on ? TFT_RED : TFT_BLACK;
  M5.Display.fillScreen(bg);
  M5.Display.setTextDatum(middle_center);
  M5.Display.setTextColor(TFT_WHITE, bg);
  M5.Display.setTextSize(3);
  M5.Display.drawString("ALERTE !", M5.Display.width() / 2, M5.Display.height() / 2 - 20);
  M5.Display.setTextSize(2);
  M5.Display.drawString("Toucher pour arreter", M5.Display.width() / 2, M5.Display.height() / 2 + 25);
  M5.Display.setTextDatum(top_left);
}

void checkAlert() {
  if (alertActive) return;
  if (millis() - lastAlert < ALERT_COOLDOWN) return;

  float norm = accelNorm();
  if (norm > ALERT_THRESHOLD_G) {
    alertActive = true;
    lastAlert = millis();
    Serial.printf("Mouvement brusque : |a| = %.2f g\n", norm);

    publishText(TOPIC_ALERT, "ALERTE : mouvement brusque détecté !");
    sendImage();  // 2.4 : photo au moment de l'alerte

    blinkOn = true;
    lastBlink = millis();
    drawAlertFrame(blinkOn);
  }
}

void handleAlertDisplay() {
  // Clignotement non bloquant
  if (millis() - lastBlink >= BLINK_INTERVAL) {
    lastBlink = millis();
    blinkOn = !blinkOn;
    drawAlertFrame(blinkOn);
  }
  // Un appui sur l'ecran acquitte l'alerte
  auto t = M5.Touch.getDetail();
  if (t.wasPressed()) {
    alertActive = false;
    lastAlert = millis();
    M5.Display.fillScreen(TFT_BLACK);
    Serial.println("Alerte acquittee");
  }
}


// setup / loop
void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  Serial.begin(115200);

  M5.Display.setTextSize(2);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setCursor(0, 0);

  // IMU
  if (!M5.Imu.isEnabled()) {
    Serial.println("Erreur : IMU introuvable");
    M5.Display.println("IMU introuvable !");
  }

  // Camera
  cameraOk = initCamera();
  if (cameraOk) {
    Serial.println("Camera OK");
  } else {
    Serial.println("Erreur : initialisation camera");
    M5.Display.println("Camera KO !");
  }

  // Reseau
  connectWiFi();
  wifiClient.setInsecure();  // AVANT connect()
  mqttClient.setId(String("CoreS3-") + INITIALES);
  mqttClient.setUsernamePassword(MQTT_USER, MQTT_PASS);
  connectMqtt();
  lastMqttAttempt = millis();

  M5.Display.fillScreen(TFT_BLACK);
}

void loop() {
  M5.update();  // boutons, tactile...
  unsigned long now = millis();

  // Surveillance du reseau
  if (now - lastWifiCheck >= WIFI_CHECK_INTERVAL) {
    lastWifiCheck = now;
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("WiFi perdu, reconnexion...");
      WiFi.reconnect();
    }
  }
  if (!mqttClient.connected() && WiFi.status() == WL_CONNECTED &&
      now - lastMqttAttempt >= MQTT_RETRY_INTERVAL) {
    lastMqttAttempt = now;
    connectMqtt();
  }
  mqttClient.poll();

  // 1.1 IMU
  readImu();
  if (now - lastImuPrint >= IMU_PRINT_INTERVAL) {
    lastImuPrint = now;
    printImu();
  }

  // 1.3 / 2.4 Alerte
  checkAlert();

  // 1.2 Acceleration toutes les 20s
  if (now - lastAccelPublish >= ACCEL_PUBLISH_INTERVAL) {
    lastAccelPublish = now;
    publishAccel();
  }

  // 2.2 Image toutes les minutes
  if (now - lastImagePublish >= IMAGE_PUBLISH_INTERVAL) {
    lastImagePublish = now;
    sendImage();
  }

  // Affichage
  if (alertActive) {
    handleAlertDisplay();
  } else {
    showPreview();  // 2.1
  }
}
