// =====================================================
//  Прошивка протяжного механизма филамент экструдера
//  ESP32 + AccelStepper + SSD1306 OLED 0.96"
// =====================================================

#include <AccelStepper.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ==================== ПИНЫ ====================

// Мотор 1 — шнек экструдера
#define EXTRUDER_STEP_PIN    25
#define EXTRUDER_DIR_PIN     26
#define EXTRUDER_ENABLE_PIN  14   // зарезервировано, пока не используется

// Мотор 2 — вытяжной механизм
#define PULLER_STEP_PIN      27
#define PULLER_DIR_PIN       32
#define PULLER_ENABLE_PIN    33   // зарезервировано, пока не используется

// Потенциометры
#define POT_EXTRUDER_PIN     34   // скорость экструдера
#define POT_PULLER_PIN       35   // максимальная скорость вытяжки

// Датчик натяжения
#define TENSION_SENSOR_PIN   36

// Дисплей I2C
#define OLED_SDA             21
#define OLED_SCL             22
#define SCREEN_WIDTH         128
#define SCREEN_HEIGHT        64
#define OLED_RESET           -1
#define OLED_ADDRESS         0x3C

// ==================== ПАРАМЕТРЫ ====================

// Максимальные скорости (шаги/сек) — меняй под свои нужды
const int MAX_EXTRUDER_SPEED = 6000;
const int MAX_PULLER_SPEED   = 6000;

// Сглаживание АЦП — количество отсчётов для скользящего среднего
const int AVG_SAMPLES = 8;

// Гистерезис потенциометров (шаги/сек) — скорость не меняется
// пока отклонение меньше этого значения, убирает дрожание
const float HYSTERESIS_SPS = 20.0;

// Пороги датчика натяжения (0–4095, АЦП ESP32)
// Ниже TENSION_MIN        — вытяжка на полной скорости
// Выше TENSION_MAX        — вытяжка на минимальной скорости (см. ниже)
// Между ними              — пропорциональное замедление
const int TENSION_MIN = 500;
const int TENSION_MAX = 3500;

// Насколько снижается скорость при максимальном натяжении (0.0 – 1.0)
// 1.0 = полная остановка, 0.3 = снижение на 30% (остаётся 70% скорости)
const float MAX_TENSION_REDUCTION = 1.0;

// Интервал обновления дисплея (мс) — не ставь меньше 300
const unsigned long DISPLAY_INTERVAL = 400;

// ==================== ОБЪЕКТЫ ====================

AccelStepper extruderMotor(AccelStepper::DRIVER, EXTRUDER_STEP_PIN, EXTRUDER_DIR_PIN);
AccelStepper pullerMotor  (AccelStepper::DRIVER, PULLER_STEP_PIN,   PULLER_DIR_PIN);

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ==================== ПЕРЕМЕННЫЕ ====================

// volatile — переменные читаются из двух ядер одновременно
volatile int   tensionRaw       = 0;
volatile float extruderSpeedSPS = 0;
volatile float pullerSpeedSPS   = 0;

// Буферы скользящего среднего для потенциометров
int pot1Buf[AVG_SAMPLES] = {0};
int pot2Buf[AVG_SAMPLES] = {0};
int avgIndex = 0;

// Последние установленные скорости — для гистерезиса
float lastExtruderSPS  = -1;
float lastPullerMaxSPS = -1;

// ==================== ВСПОМОГАТЕЛЬНЫЕ ФУНКЦИИ ====================

// Скользящее среднее: записывает новый отсчёт и возвращает среднее по буферу
int readAvg(int* buf, int newVal) {
  buf[avgIndex] = newVal;
  long sum = 0;
  for (int i = 0; i < AVG_SAMPLES; i++) sum += buf[i];
  return sum / AVG_SAMPLES;
}

// Расчёт скорости вытяжки с учётом натяжения
float calcPullerSpeed(float maxSpeed, int tension) {
  if (tension <= TENSION_MIN) {
    return maxSpeed;
  }
  float minSpeed = maxSpeed * (1.0 - MAX_TENSION_REDUCTION);
  if (tension >= TENSION_MAX) {
    return minSpeed;
  }
  float t = (float)(tension - TENSION_MIN) / (float)(TENSION_MAX - TENSION_MIN);
  return maxSpeed - t * (maxSpeed - minSpeed);
}

// Задача дисплея — работает на Core 0, не мешает моторам на Core 1
void updateDisplay();
void displayTask(void *pvParameters) {
  while (true) {
    updateDisplay();
    vTaskDelay(pdMS_TO_TICKS(DISPLAY_INTERVAL));
  }
}

// Отрисовка дисплея
void updateDisplay() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0, 0);
  display.print("== EXTRUDER CTRL ==");

  display.setCursor(0, 16);
  display.print("Extr: ");
  display.print((int)extruderSpeedSPS);
  display.print(" sps");

  display.setCursor(0, 28);
  display.print("Pull: ");
  display.print((int)pullerSpeedSPS);
  display.print(" sps");

  display.setCursor(0, 40);
  display.print("Tens: ");
  display.print(tensionRaw);

  display.setCursor(0, 52);
  display.print("[");
  int filled = map(constrain(tensionRaw, 0, 4095), 0, 4095, 0, 16);
  for (int i = 0; i < 16; i++) {
    display.print(i < filled ? "#" : "-");
  }
  display.print("]");

  display.display();
}

// ==================== SETUP ====================

void setup() {
  Serial.begin(115200);
  Serial.println("Extruder firmware starting...");

  Wire.begin(OLED_SDA, OLED_SCL);
  Wire.setClock(400000);

  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS)) {
    Serial.println("ERROR: SSD1306 not found! Check wiring.");
  } else {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(20, 24);
    display.println("Extruder v1.0");
    display.display();
    delay(1500);
  }

  extruderMotor.setMaxSpeed(MAX_EXTRUDER_SPEED);
  pullerMotor.setMaxSpeed  (MAX_PULLER_SPEED);

  // Enable пины — раскомментируй когда будешь использовать
  // pinMode(EXTRUDER_ENABLE_PIN, OUTPUT); digitalWrite(EXTRUDER_ENABLE_PIN, HIGH);
  // pinMode(PULLER_ENABLE_PIN,   OUTPUT); digitalWrite(PULLER_ENABLE_PIN,   HIGH);

  xTaskCreatePinnedToCore(displayTask, "DisplayTask", 4096, NULL, 1, NULL, 0);

  Serial.println("Ready.");
}

// ==================== LOOP ====================

void loop() {
  int pot1avg = readAvg(pot1Buf, analogRead(POT_EXTRUDER_PIN));
  int pot2avg = readAvg(pot2Buf, analogRead(POT_PULLER_PIN));
  tensionRaw  = analogRead(TENSION_SENSOR_PIN);
  avgIndex    = (avgIndex + 1) % AVG_SAMPLES;

  float newExtruderSPS = map(pot1avg, 0, 4095, 0, MAX_EXTRUDER_SPEED);
  if (abs(newExtruderSPS - lastExtruderSPS) > HYSTERESIS_SPS) {
    extruderSpeedSPS = newExtruderSPS;
    lastExtruderSPS  = newExtruderSPS;
  }

  float newPullerMaxSPS = map(pot2avg, 0, 4095, 0, MAX_PULLER_SPEED);
  if (abs(newPullerMaxSPS - lastPullerMaxSPS) > HYSTERESIS_SPS) {
    lastPullerMaxSPS = newPullerMaxSPS;
  }

  pullerSpeedSPS = calcPullerSpeed(lastPullerMaxSPS, tensionRaw);

  extruderMotor.setSpeed(extruderSpeedSPS);
  pullerMotor.setSpeed  (pullerSpeedSPS);

  extruderMotor.runSpeed();
  pullerMotor.runSpeed();
}
