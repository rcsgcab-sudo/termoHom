// код с PID и погодным режимом+2 FRAM+RTC+SD.
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <RTClib.h>
#include <Adafruit_FRAM_I2C.h>
#include <SPI.h>
#include <SD.h>
#include <Adafruit_BMP085.h>

// Определение пинов
#define RELAY1_PIN 22
#define RELAY2_PIN 23
#define RELAY3_PIN 24
#define BUZZER_PIN 28
#define ONE_WIRE_BUS 26
#define SD_CS 53

// Пины для навигационного модуля 5D
#define UP_PIN 29
#define DOWN_PIN 27
#define LEFT_PIN 25
#define RIGHT_PIN 32
#define SELECT_PIN 31

// Настройка дисплея TFT 480x320
#define TFT_CS 10
#define TFT_DC 9
#define TFT_RST 8
Adafruit_ILI9341 tft = Adafruit_ILI9341(TFT_CS, TFT_DC, TFT_RST);

// Настройка датчиков температуры
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);

// Настройка RTC
RTC_DS3231 rtc;

// Настройка BMP180
Adafruit_BMP085 bmp;

// Настройка FRAM модулей (два модуля с разными адресами)
#define FRAM_WORKING_ADDR 0x50  // Адрес рабочего модуля FRAM
#define FRAM_FACTORY_ADDR 0x51  // Адрес фабричного модуля FRAM
Adafruit_FRAM_I2C framWorking = Adafruit_FRAM_I2C();
Adafruit_FRAM_I2C framFactory = Adafruit_FRAM_I2C();

// Адреса датчиков (заменить на реальные)
DeviceAddress streetSensor = {0x28, 0xFF, 0x64, 0x1E, 0x5F, 0x14, 0x01, 0xE1};
DeviceAddress returnSensor = {0x28, 0xFF, 0x64, 0x1E, 0x5F, 0x14, 0x01, 0xE2};
DeviceAddress houseSensor = {0x28, 0xFF, 0x64, 0x1E, 0x5F, 0x14, 0x01, 0xE3};
DeviceAddress boilerSensor = {0x28, 0xFF, 0x64, 0x1E, 0x5F, 0x14, 0x01, 0xE4};

// Переменные для хранения температур
float streetTemp = 0;
float returnTemp = 0;
float houseTemp = 0;
float boilerTemp = 0;

// Переменные для BMP180
float pressure = 0;
float altitude = 0;
float bmpTemp = 0;
bool bmpError = false;

// Флаги ошибок датчиков
bool streetError = false;
bool returnError = false;
bool houseError = false;
bool boilerError = false;

// Пороги тревоги для датчика обратки
float returnHighAlarm = 70.0;
float returnLowAlarm = 20.0;

// Флаги срабатывания тревог
bool returnAlarm = false;
bool anyAlarm = false;

// Параметры системы
float targetHouseTemp = 22.0;
float targetBoilerTemp = 45.0;
const float hysteresis = 1.0;

// Режимы работы системы
enum ControlMode { ON_OFF, PID };
ControlMode controlMode = ON_OFF;

// Параметры PID
double Kp = 2.0;
double Ki = 0.5;
double Kd = 1.0;
double integral = 0;
double previousError = 0;
unsigned long lastPIDCompute = 0;
const int PIDSampleTime = 1000; // 1 секунда период вычисления PID

// Состояния реле
bool relay1State = false;
bool relay2State = false;
bool relay3State = false;

// Временные метки
unsigned long lastTempUpdate = 0;
unsigned long lastGraphUpdate = 0;
unsigned long relay3Time = 0;
unsigned long lastClockUpdate = 0;
unsigned long lastLogUpdate = 0;
unsigned long lastButtonCheck = 0;
unsigned long lastAlarmCheck = 0;
unsigned long lastBMPRead = 0;

// Графики температур
#define HISTORY_SIZE 288
int16_t tempHistory[HISTORY_SIZE][3] = {0}; // Улица, обратка, бойлер
int historyIndex = 0;
bool firstDataPoint = true;

// Флаг доступности SD-карты
bool sdCardAvailable = false;

// Режимы работы
enum SystemMode {NORMAL, SETTINGS, TIME_SETUP, SD_MENU, ALARM_MENU, ALARM_SETUP, PID_MENU, PID_SETUP, FACTORY_RESET, WEATHER_MENU, WEATHER_MODE};
SystemMode currentMode = NORMAL;

// Структура для хранения данных в FRAM
struct SystemSettings {
  float houseTemp;
  float boilerTemp;
  float returnHighAlarm;
  float returnLowAlarm;
  uint8_t controlMode;
  double Kp;
  double Ki;
  double Kd;
  uint32_t magic;
};

SystemSettings settings;
SystemSettings factorySettings;

// Переменные для настройки
int menuItem = 0;
int timeEditField = 0;
int alarmEditField = 0;
int pidEditField = 0; 
DateTime editTime;

// Переменные для навигации
bool selectPressed = false;
bool upPressed = false;
bool downPressed = false;
bool leftPressed = false;
bool rightPressed = false;

// Флаг для перерисовки графиков
bool needGraphRedraw = true;

// Цвета
#define COLOR_STREET ILI9341_CYAN
#define COLOR_RETURN ILI9341_GREEN
#define COLOR_HOUSE ILI9341_YELLOW
#define COLOR_BOILER ILI9341_MAGENTA
#define COLOR_BOILER_GRAPH ILI9341_ORANGE
#define COLOR_ALARM ILI9341_RED
#define COLOR_PRESSURE ILI9341_BLUE
#define COLOR_ALTITUDE ILI9341_GREENYELLOW

// Прототипы функций
void checkButtons();
void handleSelect();
void handleUp();
void handleDown();
void handleLeft();
void handleRight();
void readTemperatures();
void readBMP180();
void controlSystem();
void controlSystemPID();
void checkAlarms();
void triggerAlarm();
void displaySplashScreen();
void drawInterface();
void drawGrid();
void drawLabels();
void drawLegend();
void updateDisplay();
void updateClockDisplay();
void updateTemperatureHistory();
void drawGraphs();
void enterMainMenu();
void enterSettings();
void enterTimeSetup();
void enterSDMenu();
void enterAlarmMenu();
void enterAlarmSetup();
void enterPIDMenu();
void enterPIDSetup();
void enterFactoryReset();
void enterWeatherMenu();
void enterWeatherMode();
void updateTimeSetupDisplay();
void updateAlarmSetupDisplay();
void updatePIDSetupDisplay();
void updateWeatherDisplay();
void adjustTime(int delta);
void adjustAlarm(int delta);
void adjustPID(int delta);
void saveTimeSettings();
void saveSettings();
void saveFactorySettings();
void loadSettings();
void loadFactorySettings();
void resetToFactorySettings();
void logDataToSD();
void setTemperatureAlarms();
void checkTemperatureAlarms();
bool isAddressEqual(DeviceAddress addr1, DeviceAddress addr2);

void setup() {
  Serial.begin(9600);
  
  // Инициализация реле и зуммера
  pinMode(RELAY1_PIN, OUTPUT);
  pinMode(RELAY2_PIN, OUTPUT);
  pinMode(RELAY3_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(RELAY1_PIN, HIGH);
  digitalWrite(RELAY2_PIN, HIGH);
  digitalWrite(RELAY3_PIN, HIGH);
  digitalWrite(BUZZER_PIN, LOW);
  
  // Инициализация навигационных кнопок
  pinMode(UP_PIN, INPUT_PULLUP);
  pinMode(DOWN_PIN, INPUT_PULLUP);
  pinMode(LEFT_PIN, INPUT_PULLUP);
  pinMode(RIGHT_PIN, INPUT_PULLUP);
  pinMode(SELECT_PIN, INPUT_PULLUP);
  
  // Инициализация дисплея TFT 480x320
  tft.begin();
  tft.setRotation(3);  // Подходящая ориентация для 480x320
  displaySplashScreen();
  
  // Инициализация SD-карты
  Serial.print("Инициализация SD-карты...");
  if (!SD.begin(SD_CS)) {
    Serial.println("Ошибка SD-карты!");
    sdCardAvailable = false;
  } else {
    Serial.println("Успешно!");
    sdCardAvailable = true;
    File dataFile = SD.open("datalog.csv", FILE_WRITE);
    if (dataFile) {
      dataFile.println("Дата;Время;Улица;Обратка;Дом;Бойлер;Котел;Внешнее;Бойлер_реле;Тревоги");
      dataFile.close();
    }
  }
  
  // Инициализация датчиков температуры
  sensors.begin();
  
  // Инициализация RTC
  if (!rtc.begin()) {
    Serial.println("Ошибка RTC!");
  } else {
    Serial.println("RTC инициализирован");
  }
  
  // Инициализация BMP180
  if (!bmp.begin()) {
    Serial.println("Ошибка BMP180!");
    bmpError = true;
  } else {
    Serial.println("BMP180 инициализирован");
    bmpError = false;
  }
  
  // Инициализация FRAM модулей
  if (framWorking.begin(FRAM_WORKING_ADDR)) {
    Serial.println("Рабочий FRAM инициализирован");
  } else {
    Serial.println("Ошибка рабочего FRAM!");
  }
  
  if (framFactory.begin(FRAM_FACTORY_ADDR)) {
    Serial.println("Фабричный FRAM инициализирован");
  } else {
    Serial.println("Ошибка фабричного FRAM!");
  }
  
  // Загрузка настроек
  loadSettings();
  loadFactorySettings();
  
  // Проверка и установка времени RTC при необходимости
  if (rtc.lostPower()) {
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  }
  
  // Первое измерение температур
  sensors.requestTemperatures();
  readTemperatures();
  
  // Первое чтение BMP180
  readBMP180();
  
  // Установка порогов тревоги на датчиках
  setTemperatureAlarms();
  
  delay(2000);
  drawInterface();
}

void loop() {
  // Опрос навигационных кнопок
  checkButtons();

  // Обновление температур каждые 5 секунд
  if (millis() - lastTempUpdate > 5000) {
    sensors.requestTemperatures();
    readTemperatures();
    
    if (controlMode == ON_OFF) {
      controlSystem();
    } else {
      controlSystemPID();
    }
    
    lastTempUpdate = millis();
  }

  // Чтение BMP180 каждые 5 секунд
  if (millis() - lastBMPRead > 5000) {
    readBMP180();
    lastBMPRead = millis();
  }

  // Проверка тревог каждые 10 секунд
  if (millis() - lastAlarmCheck > 10000) {
    checkTemperatureAlarms();
    checkAlarms();
    lastAlarmCheck = millis();
  }

  // Обновление истории температур каждые 5 минут
  if (millis() - lastGraphUpdate > 300000) {
    if (!firstDataPoint) {
      updateTemperatureHistory();
      needGraphRedraw = true;
    } else {
      firstDataPoint = false;
    }
    lastGraphUpdate = millis();
  }

  // Обновление времени каждую секунду
  if (millis() - lastClockUpdate > 1000) {
    updateClockDisplay();
    lastClockUpdate = millis();
  }

  // Управление реле 3
  if (relay3State && millis() - relay3Time > 1000) {
    digitalWrite(RELAY3_PIN, HIGH);
    relay3State = false;
  }
  
  // Постоянная отрисовка графиков в нормальном режиме
  if (currentMode == NORMAL && needGraphRedraw) {
    drawGraphs();
    needGraphRedraw = false;
  }

  // Обновление погодного режима
  if (currentMode == WEATHER_MODE) {
    updateWeatherDisplay();
  }
}

void readBMP180() {
  if (bmpError) return;
  
  bmpTemp = bmp.readTemperature();
  pressure = bmp.readPressure() / 100.0; // Convert to hPa
  altitude = bmp.readAltitude();
}

void updateWeatherDisplay() {
  tft.fillScreen(ILI9341_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(100, 20);
  tft.println("ПОГОДНЫЙ РЕЖИМ");

  tft.setTextSize(1);
  tft.setTextColor(COLOR_PRESSURE);
  tft.setCursor(50, 70);
  tft.print("Давление: ");
  tft.print(pressure, 1);
  tft.print(" hPa");

  tft.setTextColor(COLOR_ALTITUDE);
  tft.setCursor(50, 100);
  tft.print("Высота: ");
  tft.print(altitude, 1);
  tft.print(" m");

  tft.setTextColor(ILI9341_YELLOW);
  tft.setCursor(50, 130);
  tft.print("Температура BMP: ");
  tft.print(bmpTemp, 1);
  tft.print(" C");

  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(50, 180);
  tft.println("SELECT - назад");
  tft.setCursor(50, 200);
  tft.println("B - главное меню");
}

void enterWeatherMenu() {
  currentMode = WEATHER_MENU;
  
  tft.fillScreen(ILI9341_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(80, 50);
  tft.println("ПОГОДНЫЙ РЕЖИМ");
  
  tft.setTextSize(1);
  tft.setCursor(50, 100);
  tft.println("Просмотр данных о погоде");
  tft.setCursor(50, 120);
  tft.println("с датчика BMP180");
  
  tft.setCursor(50, 150);
  tft.println("SELECT - запустить");
  tft.setCursor(50, 170);
  tft.println("B - назад");
}

void enterWeatherMode() {
  currentMode = WEATHER_MODE;
  updateWeatherDisplay();
}

void drawGraphs() {
  // Очистка области графиков
  tft.fillRect(0, 0, 200, 320, ILI9341_BLACK);
  drawGrid();
  
  // Отрисовка графиков (улица, обратка и бойлер)
  for (int i = 0; i < HISTORY_SIZE - 1; i++) {
    int idx1 = i;
    int idx2 = (i + 1) % HISTORY_SIZE;
    
    // Вычисляем координаты X для обеих точек
    int x1 = map(i, 0, HISTORY_SIZE-1, 0, 200);
    int x2 = map(i+1, 0, HISTORY_SIZE-1, 0, 200);
    
    // График температуры улицы
    if (tempHistory[idx1][0] != -1000 && tempHistory[idx2][0] != -1000) {
      float temp1 = tempHistory[idx1][0] / 10.0;
      float temp2 = tempHistory[idx2][0] / 10.0;
      int y1 = constrain(map(temp1, -30, 60, 320, 0), 0, 320);
      int y2 = constrain(map(temp2, -30, 60, 320, 0), 0, 320);
      tft.drawLine(x1, y1, x2, y2, COLOR_STREET);
    }
    
    // График температуры обратки
    if (tempHistory[idx1][1] != -1000 && tempHistory[idx2][1] != -1000) {
      float temp1 = tempHistory[idx1][1] / 10.0;
      float temp2 = tempHistory[idx2][1] / 10.0;
      int y1 = constrain(map(temp1, -30, 60, 320, 0), 0, 320);
      int y2 = constrain(map(temp2, -30, 60, 320, 0), 0, 320);
      tft.drawLine(x1, y1, x2, y2, COLOR_RETURN);
    }
    
    // График температуры бойлера
    if (tempHistory[idx1][2] != -1000 && tempHistory[idx2][2] != -1000) {
      float temp1 = tempHistory[idx1][2] / 10.0;
      float temp2 = tempHistory[idx2][2] / 10.0;
      int y1 = constrain(map(temp1, -30, 60, 320, 0), 0, 320);
      int y2 = constrain(map(temp2, -30, 60, 320, 0), 0, 320);
      tft.drawLine(x1, y1, x2, y2, COLOR_BOILER_GRAPH);
    }
  }
  
  // Подписи осей
  tft.setTextSize(1);
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(80, 310);
  tft.print("Время (ч)");
  
  tft.setCursor(5, 160);
  tft.print("Температура");
  tft.setCursor(5, 170);
  tft.print("(C)");
}

void setTemperatureAlarms() {
  // Установка порогов для датчика обратки
  sensors.setHighAlarmTemp(returnSensor, (int16_t)(returnHighAlarm * 100));
  sensors.setLowAlarmTemp(returnSensor, (int16_t)(returnLowAlarm * 100));
}

void checkTemperatureAlarms() {
  // Сбрасываем флаги тревог
  returnAlarm = false;
  anyAlarm = false;

  // Проверяем только датчик обратки
  if (!returnError && (returnTemp >= returnHighAlarm || returnTemp <= returnLowAlarm)) {
    returnAlarm = true;
    anyAlarm = true;
  }
}

bool isAddressEqual(DeviceAddress addr1, DeviceAddress addr2) {
  for (int i = 0; i < 8; i++) {
    if (addr1[i] != addr2[i]) {
      return false;
    }
  }
  return true;
}

void checkButtons() {
  if (millis() - lastButtonCheck < 200) return;
  lastButtonCheck = millis();
  
  bool newSelectPressed = (digitalRead(SELECT_PIN) == LOW);
  bool newUpPressed = (digitalRead(UP_PIN) == LOW);
  bool newDownPressed = (digitalRead(DOWN_PIN) == LOW);
  bool newLeftPressed = (digitalRead(LEFT_PIN) == LOW);
  bool newRightPressed = (digitalRead(RIGHT_PIN) == LOW);
  
  // Обработка нажатий
  if (newSelectPressed && !selectPressed) {
    handleSelect();
  }
  if (newUpPressed && !upPressed) {
    handleUp();
  }
  if (newDownPressed && !downPressed) {
    handleDown();
  }
  if (newLeftPressed && !leftPressed) {
    handleLeft();
  }
  if (newRightPressed && !rightPressed) {
    handleRight();
  }
  
  // Сохраняем текущее состояние кнопок
  selectPressed = newSelectPressed;
  upPressed = newUpPressed;
  downPressed = newDownPressed;
  leftPressed = newLeftPressed;
  rightPressed = newRightPressed;
}

void handleSelect() {
  switch (currentMode) {
    case NORMAL:
      enterMainMenu();
      break;
    case SETTINGS:
      saveSettings();
      saveFactorySettings(); // Сохраняем как фабричные настройки
      currentMode = NORMAL;
      needGraphRedraw = true;
      drawInterface();
      break;
    case TIME_SETUP:
      saveTimeSettings();
      saveFactorySettings(); // Сохраняем как фабричные настройки
      currentMode = NORMAL;
      needGraphRedraw = true;
      drawInterface();
      break;
    case SD_MENU:
      currentMode = NORMAL;
      needGraphRedraw = true;
      drawInterface();
      break;
    case ALARM_MENU:
      enterAlarmSetup();
      break;
    case ALARM_SETUP:
      saveSettings();
      saveFactorySettings(); // Сохраняем как фабричные настройки
      setTemperatureAlarms();
      currentMode = ALARM_MENU;
      enterAlarmMenu();
      break;
    case PID_MENU:
      enterPIDSetup();
      break;
    case PID_SETUP:
      saveSettings();
      saveFactorySettings(); // Сохраняем как фабричные настройки
      currentMode = PID_MENU;
      enterPIDMenu();
      break;
    case FACTORY_RESET:
      resetToFactorySettings();
      currentMode = NORMAL;
      needGraphRedraw = true;
      drawInterface();
      break;
    case WEATHER_MENU:
      enterWeatherMode();
      break;
    case WEATHER_MODE:
      currentMode = NORMAL;
      needGraphRedraw = true;
      drawInterface();
      break;
  }
}

void handleUp() {
  switch (currentMode) {
    case NORMAL:
      break;
    case SETTINGS:
      targetHouseTemp += 0.5;
      if (targetHouseTemp > 30.0) targetHouseTemp = 30.0;
      updateDisplay();
      break;
    case TIME_SETUP:
      adjustTime(1);
      break;
    case ALARM_MENU:
      break; // Только один пункт меню
    case ALARM_SETUP:
      adjustAlarm(1);
      break;
    case SD_MENU:
      break;
    case PID_MENU:
      menuItem = (menuItem - 1 + 2) % 2;
      enterPIDMenu();
      break;
    case PID_SETUP:
      adjustPID(1);
      break;
    case FACTORY_RESET:
      break;
    case WEATHER_MENU:
      break;
    case WEATHER_MODE:
      break;
  }
}

void handleDown() {
  switch (currentMode) {
    case NORMAL:
      break;
    case SETTINGS:
      targetHouseTemp -= 0.5;
      if (targetHouseTemp < 15.0) targetHouseTemp = 15.0;
      updateDisplay();
      break;
    case TIME_SETUP:
      adjustTime(-1);
      break;
    case ALARM_MENU:
      break; // Только один пункт меню
    case ALARM_SETUP:
      adjustAlarm(-1);
      break;
    case SD_MENU:
      break;
    case PID_MENU:
      menuItem = (menuItem + 1) % 2;
      enterPIDMenu();
      break;
    case PID_SETUP:
      adjustPID(-1);
      break;
    case FACTORY_RESET:
      break;
    case WEATHER_MENU:
      break;
    case WEATHER_MODE:
      break;
  }
}

void handleLeft() {
  switch (currentMode) {
    case NORMAL:
      break;
    case SETTINGS:
      break;
    case TIME_SETUP:
      timeEditField = (timeEditField - 1 + 5) % 5;
      updateTimeSetupDisplay();
      break;
    case ALARM_SETUP:
      alarmEditField = (alarmEditField - 1 + 2) % 2;
      updateAlarmSetupDisplay();
      break;
    case SD_MENU:
      break;
    case PID_SETUP:
      pidEditField = (pidEditField - 1 + 4) % 4;
      updatePIDSetupDisplay();
      break;
    case FACTORY_RESET:
      break;
    case WEATHER_MENU:
      break;
    case WEATHER_MODE:
      break;
  }
}

void handleRight() {
  switch (currentMode) {
    case NORMAL:
      break;
    case SETTINGS:
      break;
    case TIME_SETUP:
      timeEditField = (timeEditField + 1) % 5;
      updateTimeSetupDisplay();
      break;
    case ALARM_SETUP:
      alarmEditField = (alarmEditField + 1) % 2;
      updateAlarmSetupDisplay();
      break;
    case SD_MENU:
      break;
    case PID_SETUP:
      pidEditField = (pidEditField + 1) % 4;
      updatePIDSetupDisplay();
      break;
    case FACTORY_RESET:
      break;
    case WEATHER_MENU:
      break;
    case WEATHER_MODE:
      break;
  }
}

void enterAlarmMenu() {
  currentMode = ALARM_MENU;
  
  tft.fillScreen(ILI9341_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(100, 20);
  tft.println("НАСТРОЙКА ТРЕВОГ");
  
  tft.setTextSize(1);
  tft.setCursor(50, 70);
  tft.println("Датчик обратки:");
  
  tft.setTextColor(ILI9341_YELLOW);
  tft.setCursor(70, 100);
  tft.print("Обратка: ");
  tft.print(returnHighAlarm, 1);
  tft.print("C / ");
  tft.print(returnLowAlarm, 1);
  tft.print("C");
  
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(50, 150);
  tft.println("SELECT - настройка");
  tft.setCursor(50, 170);
  tft.println("B - назад");
}

void enterAlarmSetup() {
  currentMode = ALARM_SETUP;
  alarmEditField = 0;
  
  tft.fillScreen(ILI9341_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(80, 20);
  tft.println("ОБРАТКА");
  
  updateAlarmSetupDisplay();
}

void updateAlarmSetupDisplay() {
  tft.setTextSize(1);
  tft.fillRect(0, 60, 320, 200, ILI9341_BLACK);
  
  // Верхний порог
  tft.setTextColor(alarmEditField == 0 ? ILI9341_YELLOW : ILI9341_WHITE);
  tft.setCursor(50, 80);
  tft.print("Верхний порог: ");
  tft.print(returnHighAlarm, 1);
  tft.print("C");
  
  // Нижний порог
  tft.setTextColor(alarmEditField == 1 ? ILI9341_YELLOW : ILI9341_WHITE);
  tft.setCursor(50, 110);
  tft.print("Нижний порог: ");
  tft.print(returnLowAlarm, 1);
  tft.print("C");
  
  // Инструкция
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(50, 150);
  tft.println("LEFT/RRIGHT - выбор порога");
  tft.setCursor(50, 170);
  tft.println("UP/DOWN - изменение значения");
  tft.setCursor(50, 190);
  tft.println("SELECT - сохранить");
  tft.setCursor(50, 210);
  tft.println("B - отмена");
}

void adjustAlarm(int delta) {
  float *value = (alarmEditField == 0) ? &returnHighAlarm : &returnLowAlarm;
  
  *value += (delta * 0.5);
  
  // Ограничения значений
  if (alarmEditField == 0) {
    if (*value > 150.0) *value = 150.0;
    if (*value < -50.0) *value = -50.0;
  } else {
    if (*value > 150.0) *value = 150.0;
    if (*value < -50.0) *value = -50.0;
    
    if (*value >= returnHighAlarm) {
      *value = returnHighAlarm - 1.0;
    }
  }
  
  updateAlarmSetupDisplay();
}

void enterPIDMenu() {
  currentMode = PID_MENU;
  menuItem = 0;
  
  tft.fillScreen(ILI9341_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(80, 20);
  tft.println("РЕЖИМ УПРАВЛЕНИЯ");
  
  tft.setTextSize(1);
  tft.setCursor(50, 70);
  tft.println("Выберите режим:");
  
  // Список режимов
  tft.setTextColor(menuItem == 0 ? ILI9341_YELLOW : ILI9341_WHITE);
  tft.setCursor(70, 100);
  tft.print("ON/OFF: ");
  tft.print(controlMode == ON_OFF ? "Активен" : "Неактивен");
  
  tft.setTextColor(menuItem == 1 ? ILI9341_YELLOW : ILI9341_WHITE);
  tft.setCursor(70, 120);
  tft.print("PID: ");
  tft.print(controlMode == PID ? "Активен" : "Неактивен");
  
  if (controlMode == PID) {
    tft.setCursor(70, 140);
    tft.print("Kp: ");
    tft.print(Kp, 2);
    tft.print(" Ki: ");
    tft.print(Ki, 2);
    tft.print(" Kd: ");
    tft.print(Kd, 2);
  }
  
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(50, 180);
  tft.println("UP/DOWN - выбор режима");
  tft.setCursor(50, 200);
  tft.println("SELECT - настройка PID");
  tft.setCursor(50, 220);
  tft.println("B - назад");
}

void enterPIDSetup() {
  if (menuItem == 0) {
    controlMode = ON_OFF;
    saveSettings();
    saveFactorySettings();
    currentMode = NORMAL;
    needGraphRedraw = true;
    drawInterface();
    return;
  } else if (menuItem == 1) {
    controlMode = PID;
    currentMode = PID_SETUP;
    pidEditField = 0;
    
    tft.fillScreen(ILI9341_BLACK);
    tft.setTextSize(2);
    tft.setTextColor(ILI9341_WHITE);
    tft.setCursor(100, 20);
    tft.println("НАСТРОЙКА PID");
    
    updatePIDSetupDisplay();
  }
}

void updatePIDSetupDisplay() {
  tft.setTextSize(1);
  tft.fillRect(0, 60, 320, 200, ILI9341_BLACK);
  
  // Отображение текущих значений
  tft.setTextColor(pidEditField == 0 ? ILI9341_YELLOW : ILI9341_WHITE);
  tft.setCursor(50, 80);
  tft.print("Kp: ");
  tft.print(Kp, 3);
  
  tft.setTextColor(pidEditField == 1 ? ILI9341_YELLOW : ILI9341_WHITE);
  tft.setCursor(50, 100);
  tft.print("Ki: ");
  tft.print(Ki, 3);
  
  tft.setTextColor(pidEditField == 2 ? ILI9341_YELLOW : ILI9341_WHITE);
  tft.setCursor(50, 120);
  tft.print("Kd: ");
  tft.print(Kd, 3);
  
  tft.setTextColor(pidEditField == 3 ? ILI9341_YELLOW : ILI9341_WHITE);
  tft.setCursor(50, 140);
  tft.print("Режим: ");
  tft.print(controlMode == ON_OFF ? "ON/OFF" : "PID");
  
  // Инструкция
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(50, 180);
  tft.println("LEFT/RRIGHT - выбор параметра");
  tft.setCursor(50, 200);
  tft.println("UP/DOWN - изменение значения");
  tft.setCursor(50, 220);
  tft.println("SELECT - сохранить");
  tft.setCursor(50, 240);
  tft.println("B - отмена");
}

void adjustPID(int delta) {
  double *value;
  
  switch (pidEditField) {
    case 0: value = &Kp; break;
    case 1: value = &Ki; break;
    case 2: value = &Kd; break;
    case 3: 
      controlMode = (controlMode == ON_OFF) ? PID : ON_OFF;
      updatePIDSetupDisplay();
      return;
    default: return;
  }
  
  *value += (delta * 0.1);
  
  // Ограничения значений
  if (*value < 0.0) *value = 0.0;
  if (*value > 10.0) *value = 10.0;
  
  updatePIDSetupDisplay();
}

void enterFactoryReset() {
  currentMode = FACTORY_RESET;
  
  tft.fillScreen(ILI9341_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(80, 50);
  tft.println("СБРОС НАСТРОЕК");
  
  tft.setTextSize(1);
  tft.setCursor(50, 100);
  tft.println("Сбросить настройки до");
  tft.setCursor(50, 120);
  tft.println("фабричных значений?");
  
  tft.setCursor(50, 150);
  tft.println("SELECT - подтвердить");
  tft.setCursor(50, 170);
  tft.println("B - отмена");
}

void readTemperatures() {
  streetTemp = sensors.getTempC(streetSensor);
  streetError = (streetTemp == -127.0);
  
  returnTemp = sensors.getTempC(returnSensor);
  returnError = (returnTemp == -127.0);
  
  houseTemp = sensors.getTempC(houseSensor);
  houseError = (houseTemp == -127.0);
  
  boilerTemp = sensors.getTempC(boilerSensor);
  boilerError = (boilerTemp == -127.0);
  
  updateDisplay();
}

void logDataToSD() {
  if (!sdCardAvailable) return;
  
  DateTime now = rtc.now();
  File dataFile = SD.open("datalog.csv", FILE_WRITE);
  
  if (dataFile) {
    // Запись даты и времени
    dataFile.print(now.year()); dataFile.print("-");
    if (now.month() < 10) dataFile.print("0"); dataFile.print(now.month()); dataFile.print("-");
    if (now.day() < 10) dataFile.print("0"); dataFile.print(now.day()); dataFile.print(";");
    
    if (now.hour() < 10) dataFile.print("0"); dataFile.print(now.hour()); dataFile.print(":");
    if (now.minute() < 10) dataFile.print("0"); dataFile.print(now.minute()); dataFile.print(":");
    if (now.second() < 10) dataFile.print("0"); dataFile.print(now.second()); dataFile.print(";");
    
    // Запись температур
    dataFile.print(streetError ? "ERROR" : String(streetTemp, 1)); dataFile.print(";");
    dataFile.print(returnError ? "ERROR" : String(returnTemp, 1)); dataFile.print(";");
    dataFile.print(houseError ? "ERROR" : String(houseTemp, 1)); dataFile.print(";");
    dataFile.print(boilerError ? "ERROR" : String(boilerTemp, 1)); dataFile.print(";");
    
    // Запись состояний реле
    dataFile.print(relay1State ? "ON" : "OFF"); dataFile.print(";");
    dataFile.print(relay2State ? "ON" : "OFF"); dataFile.print(";");
    dataFile.print(relay3State ? "ON" : "OFF"); dataFile.print(";");
    
    // Запись режима управления
    dataFile.print(controlMode == ON_OFF ? "ON/OFF" : "PID"); dataFile.print(";");
    
    // Запись состояний тревог
    String alarmStatus = returnAlarm ? "Обратка" : "Нет";
    dataFile.println(alarmStatus);
    
    dataFile.close();
  }
}

void controlSystem() {
  // Проверка ошибок датчиков
  if (streetError || houseError) {
    digitalWrite(RELAY1_PIN, HIGH);
    relay1State = false;
    digitalWrite(RELAY2_PIN, HIGH);
    relay2State = false;
    return;
  }
  
  if (boilerError) {
    digitalWrite(RELAY3_PIN, HIGH);
    relay3State = false;
  }

  // Управление реле 2 (внешнее устройство)
  if (streetTemp >= 20.0 && relay2State) {
    digitalWrite(RELAY2_PIN, HIGH);
    relay2State = false;
  } else if (streetTemp < 20.0 && !relay2State) {
    digitalWrite(RELAY2_PIN, LOW);
    relay2State = true;
  }

  // Управление реле 1 (котел)
  float adjustedTargetTemp = targetHouseTemp;
  if (streetTemp < 19.0) {
    adjustedTargetTemp += (19.0 - streetTemp) / 3.0;
  }
  
  if (streetTemp < 19.0) {
    if (houseTemp < adjustedTargetTemp - hysteresis && !relay1State) {
      digitalWrite(RELAY1_PIN, LOW);
      relay1State = true;
    } else if (houseTemp > adjustedTargetTemp + hysteresis && relay1State) {
      digitalWrite(RELAY1_PIN, HIGH);
      relay1State = false;
    }
  } else {
    if (relay1State) {
      digitalWrite(RELAY1_PIN, HIGH);
      relay1State = false;
    }
  }

  // Управление реле 3 (бойлер)
  if (!boilerError && streetTemp > 21.0 && boilerTemp < targetBoilerTemp && !relay3State) {
    digitalWrite(RELAY3_PIN, LOW);
    relay3State = true;
    relay3Time = millis();
  }
}

void controlSystemPID() {
  // Проверка ошибок датчиков
  if (streetError || houseError) {
    digitalWrite(RELAY1_PIN, HIGH);
    relay1State = false;
    digitalWrite(RELAY2_PIN, HIGH);
    relay2State = false;
    integral = 0; // Сброс интегральной составляющей при ошибке
    previousError = 0;
    return;
  }
  
  if (boilerError) {
    digitalWrite(RELAY3_PIN, HIGH);
    relay3State = false;
  }

  // Управление реле 2 (внешнее устройство) - без изменений
  if (streetTemp >= 20.0 && relay2State) {
    digitalWrite(RELAY2_PIN, HIGH);
    relay2State = false;
  } else if (streetTemp < 20.0 && !relay2State) {
    digitalWrite(RELAY2_PIN, LOW);
    relay2State = true;
  }

  // Управление реле 1 (котел) с помощью PID
  float adjustedTargetTemp = targetHouseTemp;
  if (streetTemp < 19.0) {
    adjustedTargetTemp += (19.0 - streetTemp) / 3.0;
  }
  
  if (streetTemp < 19.0) {
    unsigned long now = millis();
    if (now - lastPIDCompute >= PIDSampleTime) {
      double error = adjustedTargetTemp - houseTemp;
      integral += error;
      double derivative = error - previousError;
      previousError = error;
      
      // Антивиндアップ для интегральной составляющей
      integral = constrain(integral, -100, 100);
      
      double output = Kp * error + Ki * integral + Kd * derivative;
      
      // Преобразование выхода PID в состояние реле
      if (output > 0) {
        if (!relay1State) {
          digitalWrite(RELAY1_PIN, LOW);
          relay1State = true;
        }
      } else {
        if (relay1State) {
          digitalWrite(RELAY1_PIN, HIGH);
          relay1State = false;
        }
      }
      lastPIDCompute = now;
    }
  } else {
    if (relay1State) {
      digitalWrite(RELAY1_PIN, HIGH);
      relay1State = false;
    }
    integral = 0;
    previousError = 0;
  }

  // Управление реле 3 (бойлер) - без изменений
  if (!boilerError && streetTemp > 21.0 && boilerTemp < targetBoilerTemp && !relay3State) {
    digitalWrite(RELAY3_PIN, LOW);
    relay3State = true;
    relay3Time = millis();
  }
}

void checkAlarms() {
  if (anyAlarm) {
    triggerAlarm();
  }
}

void triggerAlarm() {
  for (int i = 0; i < 5; i++) {
    digitalWrite(BUZZER_PIN, HIGH);
    digitalWrite(LED_BUILTIN, HIGH);
    delay(500);
    digitalWrite(BUZZER_PIN, LOW);
    digitalWrite(LED_BUILTIN, LOW);
    delay(500);
  }
}

void displaySplashScreen() {
  tft.fillScreen(ILI9341_BLACK);
  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(2);
  tft.setCursor(50, 100);
  tft.println("Автоматика отопления");
  tft.setCursor(100, 150);
  tft.println("Омск, с.Ребровка");
  
  tft.setTextSize(1);
  tft.setCursor(150, 200);
  tft.println("Версия с 2xFRAM+TFT+BMP180");
}

void drawInterface() {
  tft.fillScreen(ILI9341_BLACK);
  drawGrid();
  drawLabels();
  drawLegend();
  updateDisplay();
  updateClockDisplay();
  
  // Отображение статуса SD-карты
  tft.setTextSize(1);
  tft.setTextColor(sdCardAvailable ? ILI9341_GREEN : ILI9341_RED);
  tft.setCursor(200, 230);
  tft.print("SD: ");
  tft.print(sdCardAvailable ? "OK" : "Ошибка");
  
  // Отображение режима управления
  tft.setCursor(200, 245);
  tft.print("Режим: ");
  tft.print(controlMode == ON_OFF ? "ON/OFF" : "PID");
  
  needGraphRedraw = true;
}

void drawGrid() {
  tft.drawFastVLine(0, 0, 320, ILI9341_NAVY);
  
  // Вертикальные линии (время)
  for (int x = 20; x < 200; x += 20) {
    tft.drawFastVLine(x, 0, 320, ILI9341_NAVY);
  }
  
  // Горизонтальные линии (температура) - от -30°C до +60°C
  for (int temp = -30; temp <= 60; temp += 10) {
    int y = map(temp, -30, 60, 320, 0);
    tft.drawFastHLine(0, y, 200, ILI9341_NAVY);
  }
}

void drawLabels() {
  tft.setTextSize(1);
  tft.setTextColor(ILI9341_WHITE);
  
  // Подписи температур от -30°C до +60°C
  for (int temp = -30; temp <= 60; temp += 10) {
    int y = map(temp, -30, 60, 320, 0);
    tft.setCursor(5, y - 5);
    if (temp >= 0) {
      tft.print("+");
    }
    tft.print(temp);
    tft.print("C");
  }
  
  // Подписи времени
  for (int i = 0; i < 10; i++) {
    tft.setCursor(i * 20 + 10, 310);
    tft.print(i);
  }
}

void drawLegend() {
  // Легенда графиков
  tft.setTextSize(1);
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(210, 250);
  tft.print("Легенда:");
  
  tft.setTextColor(COLOR_STREET);
  tft.setCursor(210, 265);
  tft.print("Улица");
  
  tft.setTextColor(COLOR_RETURN);
  tft.setCursor(210, 280);
  tft.print("Обратка");
  
  tft.setTextColor(COLOR_BOILER_GRAPH);
  tft.setCursor(210, 295);
  tft.print("Бойлер");
}

void updateDisplay() {
  tft.setTextSize(1);
  
  // Отображение текущих температур
  tft.fillRect(200, 0, 280, 80, ILI9341_BLACK);
  
  // Улица
  tft.setTextColor(COLOR_STREET);
  tft.setCursor(200, 5);
  tft.print("Улица: ");
  if (streetError) {
    tft.print("Ошибка");
  } else {
    if (streetTemp >= 0) tft.print("+");
    tft.print(streetTemp, 1);
    tft.print("C");
  }
  
  // Обратка
  tft.setTextColor(returnAlarm ? COLOR_ALARM : COLOR_RETURN);
  tft.setCursor(200, 25);
  tft.print("Обратка: ");
  if (returnError) {
    tft.print("Ошибка");
  } else {
    if (returnTemp >= 0) tft.print("+");
    tft.print(returnTemp, 1);
    tft.print("C");
  }
  
  // Дом
  tft.setTextColor(COLOR_HOUSE);
  tft.setCursor(200, 45);
  tft.print("Дом: ");
  if (houseError) {
    tft.print("Ошибка");
  } else {
    if (houseTemp >= 0) tft.print("+");
    tft.print(houseTemp, 1);
    tft.print("C");
  }
  
  // Бойлер
  tft.setTextColor(COLOR_BOILER);
  tft.setCursor(200, 65);
  tft.print("Бойлер: ");
  if (boilerError) {
    tft.print("Ошибка");
  } else {
    if (boilerTemp >= 0) tft.print("+");
    tft.print(boilerTemp, 1);
    tft.print("C");
  }
  
  // Отображение состояния тревоги
  tft.fillRect(200, 85, 280, 20, ILI9341_BLACK);
  tft.setTextColor(anyAlarm ? COLOR_ALARM : ILI9341_GREEN);
  tft.setCursor(200, 85);
  tft.print("Тревога: ");
  tft.print(anyAlarm ? "АКТИВНА" : "норма");
  
  // Отображение целевых температур
  tft.fillRect(200, 105, 280, 40, ILI9341_BLACK);
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(200, 110);
  tft.print("Цель дом: ");
  if (targetHouseTemp >= 0) tft.print("+");
  tft.print(targetHouseTemp, 1);
  tft.print("C");
  
  tft.setCursor(200, 130);
  tft.print("Цель бойлер: ");
  if (targetBoilerTemp >= 0) tft.print("+");
  tft.print(targetBoilerTemp, 1);
  tft.print("C");
  
  // Отображение состояния реле
  tft.fillRect(200, 150, 280, 60, ILI9341_BLACK);
  tft.setCursor(200, 155);
  tft.print("Котел: ");
  tft.print(relay1State ? "ВКЛ" : "ВЫКЛ");
  
  tft.setCursor(200, 175);
  tft.print("Внешнее: ");
  tft.print(relay2State ? "ВКЛ" : "ВЫКЛ");
  
  tft.setCursor(200, 195);
  tft.print("Бойлер: ");
  tft.print(relay3State ? "ВКЛ" : "ВЫКЛ");
}

void updateClockDisplay() {
  DateTime now = rtc.now();
  
  // Отображение времени и даты
  tft.fillRect(200, 215, 280, 40, ILI9341_BLACK);
  tft.setTextColor(ILI9341_WHITE);
  
  tft.setCursor(200, 220);
  tft.print("Время: ");
  if (now.hour() < 10) tft.print("0");
  tft.print(now.hour());
  tft.print(":");
  if (now.minute() < 10) tft.print("0");
  tft.print(now.minute());
  tft.print(":");
  if (now.second() < 10) tft.print("0");
  tft.print(now.second());
  
  tft.setCursor(200, 240);
  tft.print("Дата: ");
  if (now.day() < 10) tft.print("0");
  tft.print(now.day());
  tft.print(".");
  if (now.month() < 10) tft.print("0");
  tft.print(now.month());
  tft.print(".");
  tft.print(now.year());
}

void updateTemperatureHistory() {
  // Сохраняем температуры как целые числа (умноженные на 10 для точности)
  tempHistory[historyIndex][0] = streetError ? -1000 : (int16_t)(streetTemp * 10);
  tempHistory[historyIndex][1] = returnError ? -1000 : (int16_t)(returnTemp * 10);
  tempHistory[historyIndex][2] = boilerError ? -1000 : (int16_t)(boilerTemp * 10);
  
  historyIndex = (historyIndex + 1) % HISTORY_SIZE;
}

void enterMainMenu() {
  currentMode = SETTINGS;
  menuItem = 0;
  
  tft.fillScreen(ILI9341_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(100, 50);
  tft.println("ГЛАВНОЕ МЕНЮ");
  
  tft.setTextSize(1);
  tft.setCursor(50, 100);
  tft.println("Настройки температуры");
  tft.setCursor(50, 120);
  tft.println("Настройка времени");
  tft.setCursor(50, 140);
  tft.println("Информация SD-карты");
  tft.setCursor(50, 160);
  tft.println("Настройка тревог");
  tft.setCursor(50, 180);
  tft.println("Режим управления");
  tft.setCursor(50, 200);
  tft.println("Погодный режим");
  tft.setCursor(50, 220);
  tft.println("Сброс к заводским");
  
  // Подсветка выбранного пункта
  tft.setTextColor(ILI9341_YELLOW);
  switch (menuItem) {
    case 0:
      tft.setCursor(50, 100);
      tft.println("Настройки температуры");
      break;
    case 1:
      tft.setCursor(50, 120);
      tft.println("Настройка времени");
      break;
    case 2:
      tft.setCursor(50, 140);
      tft.println("Информация SD-карты");
      break;
    case 3:
      tft.setCursor(50, 160);
      tft.println("Настройка тревог");
      break;
    case 4:
      tft.setCursor(50, 180);
      tft.println("Режим управления");
      break;
    case 5:
      tft.setCursor(50, 200);
      tft.println("Погодный режим");
      break;
    case 6:
      tft.setCursor(50, 220);
      tft.println("Сброс к заводским");
      break;
  }
  
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(50, 250);
  tft.println("UP/DOWN - выбор");
  tft.setCursor(50, 270);
  tft.println("SELECT - подтвердить");
}

void enterSettings() {
  currentMode = SETTINGS;
  tft.fillScreen(ILI9341_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(100, 50);
  tft.println("НАСТРОЙКИ");
  tft.setTextSize(1);
  tft.setCursor(50, 100);
  tft.print("Температура дома: ");
  tft.print(targetHouseTemp, 1);
  tft.print("C");
  tft.setCursor(50, 120);
  tft.println("UP/DOWN - изменить");
  tft.setCursor(50, 140);
  tft.println("SELECT - сохранить");
  tft.setCursor(50, 160);
  tft.println("B - назад");
}

void enterTimeSetup() {
  currentMode = TIME_SETUP;
  editTime = rtc.now();
  timeEditField = 0;
  
  tft.fillScreen(ILI9341_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(100, 50);
  tft.println("НАСТРОЙКА ВРЕМЕНИ");
  
  updateTimeSetupDisplay();
}

void enterSDMenu() {
  currentMode = SD_MENU;
  tft.fillScreen(ILI9341_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(100, 50);
  tft.println("ИНФО SD-КАРТЫ");
  
  tft.setTextSize(1);
  tft.setCursor(50, 100);
  tft.print("Статус: ");
  tft.print(sdCardAvailable ? "Подключена" : "Ошибка");
  tft.setCursor(50, 120);
  tft.println("Данные записываются");
  tft.setCursor(50, 140);
  tft.println("каждые 5 минут");
  tft.setCursor(50, 160);
  tft.println("Файл: datalog.csv");
  tft.setCursor(50, 190);
  tft.println("SELECT - назад");
}

void updateTimeSetupDisplay() {
  tft.setTextSize(2);
  tft.fillRect(50, 100, 380, 150, ILI9341_BLACK);
  
  // Часы
  tft.setCursor(50, 100);
  tft.setTextColor(timeEditField == 0 ? ILI9341_YELLOW : ILI9341_WHITE);
  if (editTime.hour() < 10) tft.print("0");
  tft.print(editTime.hour());
  
  tft.setTextColor(ILI9341_WHITE);
  tft.print(":");
  
  // Минуты
  tft.setTextColor(timeEditField == 1 ? ILI9341_YELLOW : ILI9341_WHITE);
  if (editTime.minute() < 10) tft.print("0");
  tft.print(editTime.minute());
  
  tft.setTextColor(ILI9341_WHITE);
  tft.print(":");
  
  // Секунды
  tft.setTextColor(timeEditField == 2 ? ILI9341_YELLOW : ILI9341_WHITE);
  if (editTime.second() < 10) tft.print("0");
  tft.print(editTime.second());
  
  tft.setTextSize(1);
  tft.setCursor(50, 130);
  tft.setTextColor(ILI9341_WHITE);
  tft.print("День: ");
  
  tft.setTextColor(timeEditField == 3 ? ILI9341_YELLOW : ILI9341_WHITE);
  if (editTime.day() < 10) tft.print("0");
  tft.print(editTime.day());
  
  tft.setTextColor(ILI9341_WHITE);
  tft.print(" Месяц: ");
  
  tft.setTextColor(timeEditField == 4 ? ILI9341_YELLOW : ILI9341_WHITE);
  if (editTime.month() < 10) tft.print("0");
  tft.print(editTime.month());
  
  tft.setTextColor(ILI9341_WHITE);
  tft.print(" Год: ");
  tft.print(editTime.year());
  
  tft.setTextSize(1);
  tft.setCursor(50, 180);
  tft.setTextColor(ILI9341_WHITE);
  tft.println("LEFT/RIGHT - выбор поля");
  tft.setCursor(50, 200);
  tft.println("UP/DOWN - изменить");
  tft.setCursor(50, 220);
  tft.println("SELECT - сохранить");
  tft.setCursor(50, 240);
  tft.println("B - отмена");
}

void adjustTime(int delta) {
  switch (timeEditField) {
    case 0: // Часы
      editTime = editTime + TimeSpan(0, delta, 0, 0);
      break;
    case 1: // Минуты
      editTime = editTime + TimeSpan(0, 0, delta, 0);
      break;
    case 2: // Секунды
      editTime = editTime + TimeSpan(0, 0, 0, delta);
      break;
    case 3: // День
      {
        int newDay = editTime.day() + delta;
        uint8_t daysInMonth;
        if (editTime.month() == 2) {
          daysInMonth = (editTime.year() % 4 == 0 && (editTime.year() % 100 != 0 || editTime.year() % 400 == 0)) ? 29 : 28;
        } else if (editTime.month() == 4 || editTime.month() == 6 || editTime.month() == 9 || editTime.month() == 11) {
          daysInMonth = 30;
        } else {
          daysInMonth = 31;
        }
        if (newDay < 1) newDay = 1;
        if (newDay > daysInMonth) newDay = daysInMonth;
        editTime = DateTime(editTime.year(), editTime.month(), newDay, 
                           editTime.hour(), editTime.minute(), editTime.second());
      }
      break;
    case 4: // Месяц
      {
        int newMonth = editTime.month() + delta;
        if (newMonth < 1) newMonth = 1;
        if (newMonth > 12) newMonth = 12;
        
        // Проверка количества дней в месяце
        uint8_t daysInMonth;
        if (newMonth == 2) {
          daysInMonth = (editTime.year() % 4 == 0 && (editTime.year() % 100 != 0 || editTime.year() % 400 == 0)) ? 29 : 28;
        } else if (newMonth == 4 || newMonth == 6 || newMonth == 9 || newMonth == 11) {
          daysInMonth = 30;
        } else {
          daysInMonth = 31;
        }
        
        int newDay = editTime.day();
        if (newDay > daysInMonth) newDay = daysInMonth;
        
        editTime = DateTime(editTime.year(), newMonth, newDay, 
                           editTime.hour(), editTime.minute(), editTime.second());
      }
      break;
  }
  updateTimeSetupDisplay();
}

void saveTimeSettings() {
  rtc.adjust(editTime);
}

void loadSettings() {
  uint32_t magicValue;
  framWorking.read(0, (uint8_t*)&magicValue, sizeof(magicValue));
  
  if (magicValue == 0xABCD1234) {
    framWorking.read(sizeof(magicValue), (uint8_t*)&settings, sizeof(settings));
    targetHouseTemp = settings.houseTemp;
    targetBoilerTemp = settings.boilerTemp;
    returnHighAlarm = settings.returnHighAlarm;
    returnLowAlarm = settings.returnLowAlarm;
    controlMode = (ControlMode)settings.controlMode;
    Kp = settings.Kp;
    Ki = settings.Ki;
    Kd = settings.Kd;
  } else {
    // Первая инициализация
    settings.houseTemp = 22.0;
    settings.boilerTemp = 45.0;
    settings.returnHighAlarm = 70.0;
    settings.returnLowAlarm = 20.0;
    settings.controlMode = ON_OFF;
    settings.Kp = 2.0;
    settings.Ki = 0.5;
    settings.Kd = 1.0;
    settings.magic = 0xABCD1234;
    saveSettings();
  }
}

void saveSettings() {
  settings.houseTemp = targetHouseTemp;
  settings.boilerTemp = targetBoilerTemp;
  settings.returnHighAlarm = returnHighAlarm;
  settings.returnLowAlarm = returnLowAlarm;
  settings.controlMode = controlMode;
  settings.Kp = Kp;
  settings.Ki = Ki;
  settings.Kd = Kd;
  
  // Запись в рабочий FRAM
  framWorking.write(0, (uint8_t*)&settings.magic, sizeof(settings.magic));
  framWorking.write(sizeof(settings.magic), (uint8_t*)&settings, sizeof(settings));
}

void loadFactorySettings() {
  uint32_t magicValue;
  framFactory.read(0, (uint8_t*)&magicValue, sizeof(magicValue));
  
  if (magicValue == 0xABCD1234) {
    framFactory.read(sizeof(magicValue), (uint8_t*)&factorySettings, sizeof(factorySettings));
  } else {
    // Первая инициализация - копируем текущие настройки
    factorySettings = settings;
    factorySettings.magic = 0xABCD1234;
    saveFactorySettings();
  }
}

void saveFactorySettings() {
  // Сохраняем текущие настройки как фабричные
  factorySettings.houseTemp = targetHouseTemp;
  factorySettings.boilerTemp = targetBoilerTemp;
  factorySettings.returnHighAlarm = returnHighAlarm;
  factorySettings.returnLowAlarm = returnLowAlarm;
  factorySettings.controlMode = controlMode;
  factorySettings.Kp = Kp;
  factorySettings.Ki = Ki;
  factorySettings.Kd = Kd;
  
  // Запись в фабричный FRAM
  framFactory.write(0, (uint8_t*)&factorySettings.magic, sizeof(factorySettings.magic));
  framFactory.write(sizeof(factorySettings.magic), (uint8_t*)&factorySettings, sizeof(factorySettings));
}

void resetToFactorySettings() {
  // Восстанавливаем фабричные настройки
  targetHouseTemp = factorySettings.houseTemp;
  targetBoilerTemp = factorySettings.boilerTemp;
  returnHighAlarm = factorySettings.returnHighAlarm;
  returnLowAlarm = factorySettings.returnLowAlarm;
  controlMode = (ControlMode)factorySettings.controlMode;
  Kp = factorySettings.Kp;
  Ki = factorySettings.Ki;
  Kd = factorySettings.Kd;
  
  // Сохраняем восстановленные настройки в рабочий FRAM
  saveSettings();
  
  // Применяем настройки
  setTemperatureAlarms();
}
