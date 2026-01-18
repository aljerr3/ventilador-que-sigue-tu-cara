/*
  Face Tracking - Sin WiFi, máxima velocidad
  ESP32-CAM AI-THINKER + 2x SG90
*/

#include "esp_camera.h"
#include "img_converters.h"
#include "human_face_detect_msr01.hpp"

// Pines AI-THINKER
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// Servos SG90
#define SERVO_X_PIN  14
#define SERVO_Y_PIN  15
#define SERVO_X_CH   4
#define SERVO_Y_CH   5

// PWM SG90: 50Hz, 12-bit
#define SERVO_MIN 102   // 0.5ms = 0°
#define SERVO_MAX 512   // 2.5ms = 180°

// Posición actual y objetivo
float currentX = 90.0;
float currentY = 90.0;
float targetX = 90.0;
float targetY = 90.0;

// Velocidad de movimiento (grados por ciclo)
const float SERVO_SPEED = 1.0f;  // Pasos más pequeños

// Detector
static HumanFaceDetectMSR01 detector(0.1F, 0.5F, 10, 0.2F);

// Buffer RGB en PSRAM (QVGA = 320x240)
static uint8_t *rgb_buf = NULL;

// Mover servo a ángulo específico
void servoWrite(int channel, float angle) {
    int a = constrain((int)angle, 0, 180);
    int duty = map(a, 0, 180, SERVO_MIN, SERVO_MAX);
    ledcWrite(channel, duty);
}

// Mover servos gradualmente hacia el objetivo
void updateServos() {
    // Mover X hacia objetivo
    if (currentX < targetX) {
        currentX += SERVO_SPEED;
        if (currentX > targetX) currentX = targetX;
    } else if (currentX > targetX) {
        currentX -= SERVO_SPEED;
        if (currentX < targetX) currentX = targetX;
    }

    // Mover Y hacia objetivo
    if (currentY < targetY) {
        currentY += SERVO_SPEED;
        if (currentY > targetY) currentY = targetY;
    } else if (currentY > targetY) {
        currentY -= SERVO_SPEED;
        if (currentY < targetY) currentY = targetY;
    }

    servoWrite(SERVO_X_CH, currentX);
    servoWrite(SERVO_Y_CH, currentY);
}

// Tarea de servos - corre independiente
void servoTask(void *pvParameters) {
    while (true) {
        updateServos();
        vTaskDelay(10 / portTICK_PERIOD_MS);  // 100Hz actualización (más fluido)
    }
}

// Calcular nuevo objetivo basado en posición de cara
void trackFace(int faceX, int faceY, int imgW, int imgH) {
    int centerX = imgW / 2;
    int centerY = imgH / 2;

    int errorX = faceX - centerX;
    int errorY = faceY - centerY;

    // Zona muerta 15px, sensibilidad reducida
    if (abs(errorX) > 15) {
        targetX = constrain(targetX - (errorX / 6.0f), 20, 160);
    }

    if (abs(errorY) > 15) {
        targetY = constrain(targetY + (errorY / 6.0f), 20, 160);
    }
}

bool initCamera() {
    camera_config_t config;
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
    config.pixel_format = PIXFORMAT_JPEG;
    config.frame_size = FRAMESIZE_QVGA;  // 320x240
    config.jpeg_quality = 12;
    config.fb_count = 1;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.grab_mode = CAMERA_GRAB_LATEST;

    if (esp_camera_init(&config) != ESP_OK) {
        return false;
    }

    sensor_t *s = esp_camera_sensor_get();
    s->set_brightness(s, 1);
    s->set_contrast(s, 1);

    return true;
}

void setup() {
    Serial.begin(115200);
    Serial.println("\n=== FACE TRACKING ===\n");

    // Buffer RGB (QVGA = 320x240x3)
    rgb_buf = (uint8_t*)ps_malloc(320 * 240 * 3);
    if (!rgb_buf) {
        Serial.println("ERROR: Sin PSRAM");
        while(1);
    }
    Serial.println("PSRAM OK");

    // Servos
    ledcSetup(SERVO_X_CH, 50, 12);
    ledcSetup(SERVO_Y_CH, 50, 12);
    ledcAttachPin(SERVO_X_PIN, SERVO_X_CH);
    ledcAttachPin(SERVO_Y_PIN, SERVO_Y_CH);
    servoWrite(SERVO_X_CH, 90);
    servoWrite(SERVO_Y_CH, 90);
    Serial.println("Servos OK (GPIO 14, 15)");

    // Cámara
    if (!initCamera()) {
        Serial.println("ERROR: Camara");
        while(1);
    }
    Serial.println("Camara OK");

    // Tarea de servos en Core 0 (independiente)
    xTaskCreatePinnedToCore(servoTask, "Servos", 2048, NULL, 2, NULL, 0);

    Serial.println("\nDeteccion iniciada!");
}

void loop() {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        delay(10);
        return;
    }

    // Convertir a RGB
    if (fmt2rgb888(fb->buf, fb->len, fb->format, rgb_buf)) {

        // Detectar rostros
        std::list<dl::detect::result_t> &results = detector.infer(
            rgb_buf, {(int)fb->height, (int)fb->width, 3}
        );

        if (results.size() > 0) {
            auto &face = results.front();
            int faceX = (face.box[0] + face.box[2]) / 2;
            int faceY = (face.box[1] + face.box[3]) / 2;

            trackFace(faceX, faceY, fb->width, fb->height);

            Serial.printf("Cara(%d,%d) Target(%.0f,%.0f) Actual(%.0f,%.0f)\n",
                faceX, faceY, targetX, targetY, currentX, currentY);
        }
    }

    esp_camera_fb_return(fb);
}
