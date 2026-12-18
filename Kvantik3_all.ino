// РОБОТ КВАНТИК 3 Автор: Погорелов Пётр 3Б класс
// Программа поддерживает 3 режима работы: 
//    - автоматический объезд препятствий
//    - управление с планшета по BlueTooth
//    - голосовое управление
// для GitHub
#include <VL53L0X.h>
#include <Wire.h>
#include "ASOLED.h"
#include <SoftwareSerial.h>
#include "VoiceRecognitionV3.h"

// Моторы
#define Motor_M1 10
#define Motor_M2 9
#define Motor_M3 6
#define Motor_M4 5

// Датчики/устройства
#define Radar_Echo  2
#define Radar_Trig  12
#define Laser       13
#define Left_Lamp   A0
#define Right_Lamp  A1
#define Beeper      A3
#define Servo_Head  11
#define ModeSelector A6

// Голова
#define HeadLeft 5
#define HeadForward 90
#define HeadRight 175

// Пороги
#define STOP_DIST 20
#define VL53_DIST 90
#define MOV_SPEED 100
#define TURN_SPEED 160

// --- частота ШИМ для уменьшения помех на микрофон ---
// 0x01 -> ~31 кГц (вне слышимого диапазона), 0x02 -> ~3.9 кГц (запасной вариант,
// если на 31 кГц драйвер греется или падает тяга)
#define PWM_DIVIDER 0x01

// --- НОВОЕ: параметры голосового режима ---
#define VOICE_DRIVE_SPEED 90     // скорость хода голосом (тише, чем 100)
#define VOICE_TURN_SPEED  140    // скорость поворота голосом
#define VOICE_RUN_MS      800    // длительность хода между окнами тишины
#define VOICE_GAP_MS      250    // длительность окна тишины
#define VOICE_TIMEOUT_MS  8000   // автостоп, если нет команд (0 = выключить)
#define VOICE_DEBOUNCE_MS 400    // игнорировать повторы

VR VoiceSerial(3, 4);
SoftwareSerial BTSerial(7, 8); // RX, TX (подключаются к TX, RX HC-05)

VL53L0X sensor;

uint8_t buf[64];
uint8_t rec[8];
int SR04_Length = 0;
int Pregrada = 0;
bool AutoMoveFlag = true;
byte Button_Auto_Manual_State = 0;

char cmdBuf[32];
uint8_t cmdLen = 0;

// ==== состояние движения ====
enum Motion : uint8_t { M_STOP = 0, M_FWD, M_BACK, M_LEFT, M_RIGHT };

Motion   curMotion    = M_STOP;
uint8_t  driveSpeed   = MOV_SPEED;
uint8_t  turnSpeed    = TURN_SPEED;

bool     gapEnabled   = false;     // окна тишины (только голосовой режим)
bool     gapActive    = false;
uint16_t gapRunMs     = VOICE_RUN_MS;
uint16_t gapPauseMs   = VOICE_GAP_MS;
uint32_t gapRef       = 0;

uint32_t lastMotionCmd = 0;
uint32_t lastVoiceMs   = 0;
uint16_t motionTimeout = VOICE_TIMEOUT_MS;

// ==== Устройства ====
void LeftLamp(bool s)  { digitalWrite(Left_Lamp, s); }
void RightLamp(bool s) { digitalWrite(Right_Lamp, s); }
void Beep(bool s)      { digitalWrite(Beeper, s); }
void LaserControl(bool s) { digitalWrite(Laser, s); }

// ==== Дальномер HC-SR04 ====
long ultrason_12()
{
  digitalWrite(Radar_Trig, LOW);
  delayMicroseconds(2);
  digitalWrite(Radar_Trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(Radar_Trig, LOW);
  return pulseIn(Radar_Echo, HIGH) / 58;
}

// ==== тихий ШИМ ====
void setupQuietPwm()
{
  // Таймер 1 — пины 9 и 10
  TCCR1B = (TCCR1B & 0b11111000) | PWM_DIVIDER;
  // Таймер 2 — пины 3 и 11 (здесь ШИМ не используется, но пусть будет единообразно)
  TCCR2B = (TCCR2B & 0b11111000) | PWM_DIVIDER;
  // Таймер 0 (пины 5, 6) НЕ трогаем: от него зависят millis() и delay()
}

// ==== Движение ====
void applyMotion(Motion m, uint8_t spd)
{
  switch (m)
  {
    case M_FWD:
      analogWrite(Motor_M4, spd); digitalWrite(Motor_M3, 0);
      analogWrite(Motor_M2, spd); digitalWrite(Motor_M1, 0);
      break;
    case M_BACK:
      analogWrite(Motor_M4, 0);   analogWrite(Motor_M3, spd);
      analogWrite(Motor_M2, 0);   analogWrite(Motor_M1, spd);
      break;
    case M_RIGHT:
      digitalWrite(Motor_M4, 0);  digitalWrite(Motor_M3, 0);
      analogWrite(Motor_M2, spd); digitalWrite(Motor_M1, 0);
      
      break;
    case M_LEFT:
      analogWrite(Motor_M4, spd); digitalWrite(Motor_M3, 0);
      digitalWrite(Motor_M2, 0);  digitalWrite(Motor_M1, 0);
      break;
    default:
      digitalWrite(Motor_M1, 0); digitalWrite(Motor_M2, 0);
      digitalWrite(Motor_M3, 0); digitalWrite(Motor_M4, 0);
      break;
  }
}

uint8_t speedFor(Motion m)
{
  return (m == M_FWD || m == M_BACK) ? driveSpeed : turnSpeed;
}

void setMotion(Motion m)
{
  curMotion = m;
  gapActive = false;
  gapRef = millis();
  lastMotionCmd = millis();
  applyMotion(m, speedFor(m));
}

// ==== Движение (прежние имена — функционал сохранён) ====
void StopMoving()  { curMotion = M_STOP; gapActive = false; applyMotion(M_STOP, 0); }
void StartMoving() { setMotion(M_FWD);   }
void MoveBack()    { setMotion(M_BACK);  }
void MoveRight()   { setMotion(M_RIGHT); }
void MoveLeft()    { setMotion(M_LEFT);  }

// ==== Избавляемся от шумов. Окна тишины для прослушивания ====
void pollListenGap()
{
  if (!gapEnabled || curMotion == M_STOP) return;

  uint32_t now = millis();
  if (!gapActive)
  {
    if (now - gapRef >= gapRunMs)
    {
      gapActive = true;
      gapRef = now;
      applyMotion(M_STOP, 0);          // моторы молчат, едем по инерции
    }
  }
  else
  {
    if (now - gapRef >= gapPauseMs)
    {
      gapActive = false;
      gapRef = now;
      applyMotion(curMotion, speedFor(curMotion));
    }
  }
}

// ==== автостоп ====
void pollSafety()
{
  if (!motionTimeout || curMotion == M_STOP) return;
  if (millis() - lastMotionCmd > motionTimeout)
  {
    StopMoving();
    Serial.println(F("Автостоп: нет команд"));
  }
}

// ==== Голова (софт-серво) ====
void Head(int angle)
{
  unsigned int pw = (angle == HeadLeft) ? 2200 : (angle == HeadRight) ? 500 : 1400;
  for (byte i = 0; i < 50; i++) {
    digitalWrite(Servo_Head, 1);
    delayMicroseconds(pw);
    digitalWrite(Servo_Head, 0);
    delay(15);
  }
  delay(500);
}

// ==== Свет/звук ====
void FlashAndBeep()
{
  for (byte i = 0; i < 3; i++)
  {
    digitalWrite(Laser, 1); digitalWrite(Left_Lamp, 1);
    digitalWrite(Right_Lamp, 1); digitalWrite(Beeper, 1);
    delay(200);
    digitalWrite(Laser, 0); digitalWrite(Left_Lamp, 0);
    digitalWrite(Right_Lamp, 0); digitalWrite(Beeper, 0);
    delay(200);
  }
}

// ==== Проверка препятствия по SR04 ====
bool GetDistance()
{
  SR04_Length = ultrason_12();
  if (SR04_Length < STOP_DIST) {
    StopMoving();
    Beep(1); delay(200); Beep(0); delay(200);
    Pregrada = 1;
    return true;
  }
  Pregrada = 0;
  return false;
}

// ==== Мордочки на OLED ====
void OLED_Smile()
{
  LD.printString_12x16("*         *", 0, 0);
  LD.printString_12x16(" *       * ", 0, 2);
  LD.printString_12x16("   *    *  ", 0, 4);
  LD.printString_12x16("     **    ", 0, 6);
  LD.printString_12x16("* *", 50, 1);
}

void OLED_Sadnes()
{
  LD.printString_12x16("    * *    ", 0, 0);
  LD.printString_12x16("  *     *  ", 0, 2);
  LD.printString_12x16(" *       * ", 0, 4);
}

// ==== Проверка голосовой платы ====
bool checkVoiceBoard()
{
  int br[] = {9600, 2400, 4800, 19200, 38400};   // 9600 первым — обычный режим

  int i = 0;
  Serial.println(F("Поиск скорости VR3..."));
  for (i = 0; i < 5; i++)
  {
    VoiceSerial.begin(br[i]);
    VoiceSerial.listen();                        // НОВОЕ: явно слушаем этот порт
    if (VoiceSerial.clear() == 0) {
      Serial.print(F("Скорость: "));
      Serial.println(br[i], DEC);
      break;
    }
  }
  if (i == 5)
  {
    Serial.println(F("Плата не отвечает. Проверьте подключение и перезапустите."));
    return false;
  }
  return true;
}


// ==== автозагрузка записей с проверкой ====
#define VOICE_REC_COUNT 7           // записи 0..6
#define LOAD_ATTEMPTS   3           // попыток на всю пачку

const char* recordName(uint8_t r)
{
  switch (r) {
    case 0: return "вперёд";
    case 1: return "назад";
    case 2: return "влево";
    case 3: return "вправо";
    case 4: return "стоп";
    case 5: return "фары";
    case 6: return "сигнал";
    default: return "?";
  }
}

// Проверяет, что записи реально обучены во flash модуля.
// Возвращает количество обученных, в mask — битовую карту.
uint8_t checkTrainedRecords(uint8_t* mask)
{
  uint8_t idx[VOICE_REC_COUNT];
  for (uint8_t i = 0; i < VOICE_REC_COUNT; i++) idx[i] = i;

  *mask = 0;
  if (VoiceSerial.checkRecord(buf, idx, VOICE_REC_COUNT) < 0) return 0;

  uint8_t trained = 0;
  for (uint8_t k = 0; k < VOICE_REC_COUNT; k++) {
    if (buf[2*k + 2] == 1) { *mask |= (1 << k); trained++; }
  }
  return trained;
}

// Загружает записи 0..6 в распознаватель и проверяет результат.
// Возвращает количество успешно загруженных.
uint8_t loadVoiceCommands(bool verbose)
{
  uint8_t idx[VOICE_REC_COUNT];
  for (uint8_t i = 0; i < VOICE_REC_COUNT; i++) idx[i] = i;

  // 1) что вообще обучено
  uint8_t trainedMask = 0;
  uint8_t trained = checkTrainedRecords(&trainedMask);

  if (verbose) 
  {
    Serial.print(F("Обучено записей: "));
    Serial.print(trained); Serial.print('/'); Serial.println(VOICE_REC_COUNT);
    if (trained < VOICE_REC_COUNT) {
      Serial.print(F("Не обучены:"));
      for (uint8_t i = 0; i < VOICE_REC_COUNT; i++)
        if (!(trainedMask & (1 << i))) {
          Serial.print(' '); Serial.print(i);
          Serial.print('('); Serial.print(recordName(i)); Serial.print(')');
        }
      Serial.println();
    }
  }

  if (trained == 0) 
  {
    if (verbose) Serial.println(F("ОШИБКА: нет ни одной обученной записи. Выполните trainrun 0 ... 6"));
    return 0;
  }

  // 2) загрузка с повторами
  uint8_t loaded = 0;
  for (uint8_t attempt = 1; attempt <= LOAD_ATTEMPTS; attempt++)
  {
    VoiceSerial.clear();                      // чистим распознаватель перед загрузкой
    delay(50);

    int r = VoiceSerial.load(idx, VOICE_REC_COUNT, buf);
    if (r < 0) {
      if (verbose) { Serial.print(F("Попытка ")); Serial.print(attempt); Serial.println(F(": нет ответа")); }
      delay(200);
      continue;
    }

    loaded = 0;
    for (uint8_t k = 0; k < VOICE_REC_COUNT; k++)
      if (buf[2*k + 2] == 0) loaded++;        // 0 = успех

    if (verbose) 
    {
      Serial.print(F("Попытка ")); Serial.print(attempt);
      Serial.print(F(": загружено ")); Serial.print(loaded);
      Serial.print('/'); Serial.println(trained);
    }

    if (loaded >= trained) break;             // загрузили всё обученное
    delay(200);
  }

  // 3) контрольный опрос распознавателя
  int r = VoiceSerial.checkRecognizer(buf);
  if (r > 0) 
  {
    if (verbose) 
    {
      Serial.print(F("В распознавателе: ")); Serial.println(buf[0]);
    }
    if (buf[0] == 0) return 0;                // модуль говорит, что пусто
  }

  // 4) итог с подробностями по каждой записи
  if (verbose) 
  {
    for (uint8_t k = 0; k < VOICE_REC_COUNT; k++) 
    {
      Serial.print(F("  ")); Serial.print(k);
      Serial.print(F(" ")); Serial.print(recordName(k));
      Serial.print(F(": "));
      if (!(trainedMask & (1 << k)))      Serial.println(F("не обучена"));
      else if (buf[2*k + 2] == 0)         Serial.println(F("загружена"));
      else                                Serial.println(F("ОШИБКА загрузки"));
    }
  }
  return loaded;
}

// ==== Справка ====
void printHelp()
{
  Serial.println(F("--- команды ---"));
  Serial.println(F("train N...     обучить записи в тишине"));
  Serial.println(F("trainrun N...  обучить записи ПОД ШУМ МОТОРОВ"));
  Serial.println(F("record N...    проверить, обучены ли записи"));
  Serial.println(F("load N...      загрузить записи в распознаватель"));
  Serial.println(F("clear          очистить распознаватель"));
  Serial.println(F("vr             сколько записей загружено"));
  Serial.println(F("noise on|off   включить моторы для теста шума"));
  Serial.println(F("gap on|off     окна тишины при езде"));
  Serial.println(F("gap R G        длительности хода/тишины, мс"));
  Serial.println(F("speed N        скорость хода (0..255)"));
  Serial.println(F("turn N         скорость поворота (0..255)"));
  Serial.println(F("timeout N      автостоп, мс (0 = выкл)"));
  Serial.println(F("stop           остановить"));
  Serial.println(F("записи: 0 вперёд 1 назад 2 влево 3 вправо 4 стоп 5 фары 6 сигнал"));
}

// ==== Парсер команд с ПК ====
void runCommand()
{
  char name[10];
  byte ni = 0;
  char* p = cmdBuf;
  while (*p && *p != ' ' && ni < 9) name[ni++] = *p++;
  name[ni] = 0;
  while (*p == ' ') p++;

  char* argStr = p;

  byte cnt = 0;
  while (*p && cnt < 8) {
    if (*p >= '0' && *p <= '9') {
      int v = 0;
      while (*p >= '0' && *p <= '9') { v = v*10 + (*p - '0'); p++; }
      rec[cnt++] = v;
    } else p++;
  }

  if (!strcmp(name, "train")) 
  {
    if (!cnt) return;
    Serial.println(F("Говорите..."));
    if (VoiceSerial.train(rec, cnt, buf) < 0) return;
    for (byte k = 0; k < cnt; k++) {
      Serial.print(F("  ")); Serial.print(rec[k]); Serial.print(F(": "));
      Serial.println(buf[2*k+2] == 0 ? F("OK") : F("FAIL"));
    }
  }
  // ==== НОВОЕ: обучение под шум моторов ====
  else if (!strcmp(name, "trainrun")) {
    if (!cnt) return;
    Serial.println(F("ВНИМАНИЕ: поставьте робота на подставку, колёса должны крутиться свободно."));
    Serial.println(F("Моторы запускаются. Говорите по приглашению модуля."));
    bool g = gapEnabled;
    gapEnabled = false;
    applyMotion(M_FWD, driveSpeed);
    delay(500);                                  // шум выходит на режим
    int r = VoiceSerial.train(rec, cnt, buf);
    applyMotion(M_STOP, 0);
    gapEnabled = g;
    if (r < 0) { Serial.println(F("Ошибка обучения")); return; }
    for (byte k = 0; k < cnt; k++) 
    {
      Serial.print(F("  ")); Serial.print(rec[k]); Serial.print(F(": "));
      Serial.println(buf[2*k+2] == 0 ? F("OK") : F("FAIL"));
    }
  }
  else if (!strcmp(name, "record")) 
  {
    if (!cnt) return;
    if (VoiceSerial.checkRecord(buf, rec, cnt) < 0) return;
    for (byte k = 0; k < cnt; k++) {
      Serial.print(F("  ")); Serial.print(rec[k]); Serial.print(F(": "));
      Serial.println(buf[2*k+2] == 1 ? F("OK") : F("--"));
    }
  } 
  else if (!strcmp(name, "load")) 
  {
    if (!cnt) return;
    if (VoiceSerial.load(rec, cnt, buf) < 0) return;
    for (byte k = 0; k < cnt; k++) 
    {
      Serial.print(F("  ")); Serial.print(rec[k]); Serial.print(F(": "));
      Serial.println(buf[2*k+2] == 0 ? F("OK") : F("FAIL"));
    }
  }
  else if (!strcmp(name, "reload")) 
  {
    uint8_t ok = loadVoiceCommands(true);
    Serial.print(F("Итого загружено: ")); Serial.println(ok);
  } 
  else if (!strcmp(name, "clear")) 
  {
    Serial.println(VoiceSerial.clear() == 0 ? F("Очищено") : F("Ошибка"));
  } else if (!strcmp(name, "vr")) 
  {
    int r = VoiceSerial.checkRecognizer(buf);
    if (r > 0) {
      Serial.print(F("Записей: ")); Serial.println(buf[0]);
    }
  }
  // ==== НОВОЕ: настройка шумоустойчивости ====
  else if (!strcmp(name, "noise")) 
  {
    if (!strncmp(argStr, "on", 2)) 
    {
      gapEnabled = false;
      applyMotion(M_FWD, driveSpeed);
      Serial.println(F("Моторы включены (тест шума)"));
    } else {
      applyMotion(M_STOP, 0);
      curMotion = M_STOP;
      Serial.println(F("Моторы выключены"));
    }
  }
  else if (!strcmp(name, "gap")) 
  {
    if (!strncmp(argStr, "on", 2))       { gapEnabled = true;  Serial.println(F("Окна тишины включены")); }
    else if (!strncmp(argStr, "off", 3)) { gapEnabled = false; Serial.println(F("Окна тишины выключены")); }
    else if (cnt >= 2) {
      gapRunMs   = rec[0] * 10;          // вводится в десятках мс, чтобы влезть в byte
      gapPauseMs = rec[1] * 10;
      Serial.print(F("ход/тишина, мс: "));
      Serial.print(gapRunMs); Serial.print('/'); Serial.println(gapPauseMs);
    }
  }
  else if (!strcmp(name, "speed")) 
  {
    if (cnt) { driveSpeed = rec[0]; Serial.print(F("Скорость хода: ")); Serial.println(driveSpeed); }
  }
  else if (!strcmp(name, "turn")) 
  {
    if (cnt) { turnSpeed = rec[0]; Serial.print(F("Скорость поворота: ")); Serial.println(turnSpeed); }
  }
  else if (!strcmp(name, "timeout")) 
  {
    if (cnt) { motionTimeout = rec[0] * 100; Serial.print(F("Автостоп, мс: ")); Serial.println(motionTimeout); }
  }
  else if (!strcmp(name, "stop")) 
  {
    StopMoving(); Serial.println(F("Стоп"));
  }
  else if (!strcmp(name, "help")) 
  {
    printHelp();
  }
  else 
  {
    Serial.println(F("? введите help"));
  }
}

// ==== Авто-движение (без изменений) ====
void KvantikAutoMove()
{
  LeftLamp(0); RightLamp(0);
  StartMoving();

  int d = sensor.readRangeSingleMillimeters();
  if (d > VL53_DIST)
  {
    StopMoving();
    LD.clearDisplay(); OLED_Sadnes();
    Beep(1); delay(200); Beep(0); delay(200);
    Beep(1); delay(200); Beep(0); delay(200);
    MoveBack(); delay(500); StopMoving();
    MoveLeft(); delay(200); StopMoving();
    delay(1000);
    return;
  }

  OLED_Smile();
  GetDistance();
  if (Pregrada != 1) return;  // путь свободен

  StopMoving();
  LD.clearDisplay(); OLED_Sadnes();
  delay(300);
  MoveBack(); delay(200); StopMoving(); delay(200);

  for (byte i = 0; i < 2; i++)
  {
    LaserControl(1); Beep(1); delay(200); Beep(0); delay(500); LaserControl(0);
  }

  Head(HeadLeft); delay(200);
  GetDistance();
  if (Pregrada == 1)
  {
    Head(HeadRight); delay(300);
    GetDistance();
    if (Pregrada == 1)
    {
      LeftLamp(1); RightLamp(1);
      Head(HeadForward); delay(300);
      MoveBack(); delay(1000); StopMoving();
      MoveRight(); delay(300); StopMoving();
    } else
    {
      RightLamp(1);
      Head(HeadForward); delay(300);
      MoveRight(); delay(500); StopMoving(); delay(300);
      RightLamp(0);
    }
  } else
  {
    LeftLamp(1);
    Head(HeadForward); delay(300);
    MoveLeft(); delay(500); StopMoving(); delay(300);
    LeftLamp(0);
  }
}

// ==== Голосовое управление ====
void KvantikVoiceControl()
{
  while (Serial.available())
  {
    char c = Serial.read();
    if (c == '\n' || c == '\r')
    {
      cmdBuf[cmdLen] = 0;
      if (cmdLen > 0) runCommand();
      cmdLen = 0;
    } else if (cmdLen < sizeof(cmdBuf) - 1)
    {
      cmdBuf[cmdLen++] = c;
    }
  }

  pollListenGap();      // окна тишины
  pollSafety();         // автостоп

  int heard = VoiceSerial.recognize(buf, 50);
  if (heard > 0)
  {
    // НОВОЕ: защита от повторных срабатываний
    if (millis() - lastVoiceMs < VOICE_DEBOUNCE_MS) return;
    lastVoiceMs = millis();

    Serial.print(F("Голос: ")); Serial.println(buf[1]);

    if (buf[1] == 0)       StartMoving();                 // вперёд
    else if (buf[1] == 1)  MoveBack();                    // назад
    else if (buf[1] == 2)  { MoveLeft();  buf[1] = 4; }   // влево 1 раз
    else if (buf[1] == 3)  { MoveRight(); buf[1] = 4; }   // вправо 1 раз
    else if (buf[1] == 4)  StopMoving();                  // стоп
    else if (buf[1] == 5)  FlashAndBeep();                // фары
    else if (buf[1] == 6)                                 // сигнал
    {
      Beep(1); delay(200); Beep(0); delay(200);
      Beep(1); delay(200); Beep(0); delay(200);
    }
  }
}

// 1-BT, 2-AUTO, 3-VOICE
int detectMode()
{
  const float VREF  = 5.0;
  const float V_LO  = 1.51;
  const float V_MID = 2.33;
  const float V_HI  = 2.98;

  uint32_t sum = 0;
  for (uint8_t i = 0; i < 8; i++) sum += analogRead(ModeSelector);
  float v = (sum / 8.0) * VREF / 1023.0;

  Serial.print(F("v=")); Serial.println(v);

  if ((v < (V_LO  + 0.3)) && (v > (V_LO  - 0.3))) return 1;   // BT
  if ((v < (V_MID + 0.3)) && (v > (V_MID - 0.3))) return 2;   // AUTO
  if ((v < (V_HI  + 0.3)) && (v > (V_HI  - 0.3))) return 3;   // VOICE
  return 0;
}

int Mode = 0;  // 1-BT, 2-AUTO, 3-VOICE

// ==== SETUP. Функция первичной настройки микроконтроллера ====
void setup()
{
  pinMode(Radar_Echo, INPUT);
  pinMode(Radar_Trig, OUTPUT);
  pinMode(Motor_M1, OUTPUT);
  pinMode(Motor_M2, OUTPUT);
  pinMode(Motor_M3, OUTPUT);
  pinMode(Motor_M4, OUTPUT);
  pinMode(Servo_Head, OUTPUT);
  pinMode(Right_Lamp, OUTPUT);
  pinMode(Left_Lamp, OUTPUT);
  pinMode(Beeper, OUTPUT);
  pinMode(ModeSelector, INPUT);

  pinMode(3, INPUT);
  pinMode(4, OUTPUT);
  pinMode(7, INPUT);
  pinMode(8, OUTPUT);

  setupQuietPwm();              // тихий ШИМ до первого analogWrite
  StopMoving();

  Serial.begin(115200);

  LD.init();
  LD.clearDisplay();
  OLED_Smile();
  delay(500);
  LD.clearDisplay();
  LD.printString_6x8("РОБОТ КВАНТИК 3", 0, 0);
  LD.printString_6x8("Собрал: Петя", 0, 2);
  LD.printString_6x8("Класс 3 Б", 0, 4);
  delay(1500);

  Mode = detectMode();

  if (Mode == 1)
  {
    BTSerial.begin(9600);       // открываем только нужный порт
    BTSerial.listen();
    gapEnabled = false;
    motionTimeout = 0;          // в ручном режиме автостоп не нужен
    Serial.println(F("Режим: BlueTooth"));
  }
  else if (Mode == 2)
  {
    AutoMoveFlag = true;
    gapEnabled = false;
    motionTimeout = 0;
    Wire.begin();
    LD.clearDisplay();
    LD.printString_12x16("Авто", 0, 0);
    sensor.setTimeout(500);
    if (!sensor.init())
    {
      while (1) { Beep(1); delay(500); Beep(0); delay(500); }
    }
    sensor.setMeasurementTimingBudget(20000);
    FlashAndBeep();
    delay(1000);
    StopMoving();
    Serial.println(F("Режим: АВТО"));
  }
  else if (Mode == 3)
  {
    AutoMoveFlag = false;
    LD.clearDisplay();
    LD.printString_12x16("Голос", 0, 0);
    Serial.println(F("Режим: ГОЛОС"));

    if (!checkVoiceBoard())
    {
      Serial.println(F("Плата не найдена, работа остановлена"));
      LD.clearDisplay();
      LD.printString_12x16("НЕТ VR3", 0, 0);
      while (1) { Beep(1); delay(500); Beep(0); delay(500); }
    }

    // НОВОЕ: автозагрузка команд с проверкой
    LD.printString_6x8("Загрузка команд...", 0, 3);
    uint8_t ok = loadVoiceCommands(true);

    LD.clearDisplay();
    LD.printString_12x16("Голос", 0, 0);

    if (ok == 0)
    {
      Serial.println(F("КОМАНДЫ НЕ ЗАГРУЖЕНЫ — голос работать не будет"));
      LD.printString_6x8("ОШИБКА загрузки!", 0, 3);
      LD.printString_6x8("Нужно обучение", 0, 5);
      for (byte i = 0; i < 5; i++) { Beep(1); delay(150); Beep(0); delay(150); }
      // не останавливаемся: консоль доступна для trainrun
    }
    else if (ok < VOICE_REC_COUNT)
    {
      Serial.print(F("Загружено частично: ")); Serial.println(ok);
      LD.printString_6x8("Загружено: ", 0, 3);
      LD.printNumber(ok, 1, 70, 3);
      Beep(1); delay(300); Beep(0);
    }
    else
    {
      Serial.println(F("Все команды загружены"));
      LD.printString_6x8("Команд: 7  OK", 0, 3);
      Beep(1); delay(100); Beep(0); delay(100);
      Beep(1); delay(100); Beep(0);
    }

    driveSpeed = VOICE_DRIVE_SPEED;
    turnSpeed  = VOICE_TURN_SPEED;
    gapEnabled = true;
    gapRef = millis();
    printHelp();
  }
  else
  {
    Serial.println(F("ОШИБКА в определении режима !!!"));
    while (1) delay(1000);
  }

  Head(HeadForward);
  delay(300);
  lastMotionCmd = millis();
}

int cmd;

// ==== неблокирующий BT-режим ====
void KvantikBTControl()
{
  if (!BTSerial.available()) return;

  cmd = BTSerial.read();
  LD.printNumber(cmd, 1, 3, 6);

  if (cmd == 83)      { LD.printString_12x16("стоп    ", 0, 6); StopMoving();  }
  else if (cmd == 70) { LD.printString_12x16("вперёд  ", 0, 6); StartMoving(); }
  else if (cmd == 66) { LD.printString_12x16("назад   ", 0, 6); MoveBack();    }
  else if (cmd == 76) { LD.printString_12x16("влево   ", 0, 6); MoveLeft();    }
  else if (cmd == 82) { LD.printString_12x16("вправо  ", 0, 6); MoveRight();   }
}

// ==== LOOP. Главный цикл. Это и есть основная программа !!! ====
void loop()
{
  if (Mode == 1)      KvantikBTControl();
  else if (Mode == 2) KvantikAutoMove();
  else if (Mode == 3) KvantikVoiceControl();
  else                while (1);
}