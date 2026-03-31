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
const int MAX_EXTRUDER_SPEED = 2000;
const int MAX_PULLER_SPEED   = 2000;

// Пороги датчика натяжения (0–4095, АЦП ESP32)
// Ниже TENSION_MIN  — вытяжка на полной скорости
// Выше TENSION_MAX  — вытяжка останавливается
// Между ними        — пропорциональное замедление
const int TENSION_MIN = 500;
const int TENSION_MAX = 3500;

// Интервал обновления дисплея (мс) — не ставь меньше 300
const unsigned long DISPLAY_INTERVAL = 400;

// ==================== ОБЪЕКТЫ ====================

AccelStepper extruderMotor(AccelStepper::DRIVER, EXTRUDER_STEP_PIN, EXTRUDER_DIR_PIN);
AccelStepper pullerMotor  (AccelStepper::DRIVER, PULLER_STEP_PIN,   PULLER_DIR_PIN);

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ==================== ПЕРЕМЕННЫЕ ====================

// volatile — переменные читаются из двух ядер одновременно
volatile int   tensionRaw      = 0;
volatile float extruderSpeedSPS = 0;
volatile float pullerSpeedSPS   = 0;

// ==================== ВСПОМОГАТЕЛЬНЫЕ ФУНКЦИИ ====================

// Расчёт скорости вытяжки с учётом натяжения
float calcPullerSpeed(float maxSpeed, int tension) {
  if (tension <= TENSION_MIN) {
    return maxSpeed;
  }
  if (tension >= TENSION_MAX) {
    return 0.0;
  }
  // Линейная интерполяция от maxSpeed до 0
  float factor = 1.0 - (float)(tension - TENSION_MIN) / (float)(TENSION_MAX - TENSION_MIN);
  return maxSpeed * factor;
}

// Задача дисплея — работает на Core 0, не мешает моторам на Core 1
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

  // Строка 1 — заголовок
  display.setCursor(0, 0);
  display.print("== EXTRUDER CTRL ==");

  // Строка 2 — скорость экструдера
  display.setCursor(0, 16);
  display.print("Extr: ");
  display.print((int)extruderSpeedSPS);
  display.print(" sps");

  // Строка 3 — скорость вытяжки
  display.setCursor(0, 28);
  display.print("Pull: ");
  display.print((int)pullerSpeedSPS);
  display.print(" sps");

  // Строка 4 — значение датчика натяжения
  display.setCursor(0, 40);
  display.print("Tens: ");
  display.print(tensionRaw);

  // Строка 5 — визуальный бар натяжения (16 символов)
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

  // I2C на 400 кГц чтобы дисплей не тормозил моторы
  Wire.begin(OLED_SDA, OLED_SCL);
  Wire.setClock(400000);

  // Инициализация дисплея
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS)) {
    Serial.println("ERROR: SSD1306 not found! Check wiring.");
    // Не останавливаемся — моторы должны работать даже без дисплея
  } else {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(20, 24);
    display.println("Extruder v1.0");
    display.display();
    delay(1500);
  }

  // Максимальная скорость для AccelStepper (в шагах/сек)
  extruderMotor.setMaxSpeed(MAX_EXTRUDER_SPEED);
  pullerMotor.setMaxSpeed  (MAX_PULLER_SPEED);

  // Enable пины — направление OUTPUT, высокий уровень (неактивно)
  // Раскомментируй когда будешь использовать
  // pinMode(EXTRUDER_ENABLE_PIN, OUTPUT);
  // digitalWrite(EXTRUDER_ENABLE_PIN, HIGH);
  // pinMode(PULLER_ENABLE_PIN, OUTPUT);
  // digitalWrite(PULLER_ENABLE_PIN, HIGH);

  // Запускаем дисплей на Core 0 — моторы работают на Core 1 без помех
  xTaskCreatePinnedToCore(
    displayTask,    // функция задачи
    "DisplayTask",  // имя
    4096,           // размер стека
    NULL,           // параметры
    1,              // приоритет
    NULL,           // хендл задачи
    0               // Core 0
  );

  Serial.println("Ready.");
}

// ==================== LOOP ====================

void loop() {

  // --- Читаем потенциометры ---
  int pot1 = analogRead(POT_EXTRUDER_PIN);  // 0–4095
  int pot2 = analogRead(POT_PULLER_PIN);    // 0–4095
  tensionRaw = analogRead(TENSION_SENSOR_PIN);

  // --- Скорость экструдера ---
  extruderSpeedSPS = map(pot1, 0, 4095, 0, MAX_EXTRUDER_SPEED);

  // --- Максимальная скорость вытяжки по потенциометру ---
  float pullerMaxSPS = map(pot2, 0, 4095, 0, MAX_PULLER_SPEED);

  // --- Скорость вытяжки с учётом натяжения ---
  pullerSpeedSPS = calcPullerSpeed(pullerMaxSPS, tensionRaw);

  // --- Устанавливаем скорости ---
  extruderMotor.setSpeed(extruderSpeedSPS);
  pullerMotor.setSpeed  (pullerSpeedSPS);

  // --- Выполняем шаги (неблокирующий вызов) ---
  // Дисплей обновляется независимо на Core 0
  extruderMotor.runSpeed();
  pullerMotor.runSpeed();
}
