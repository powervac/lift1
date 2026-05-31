#include <Wire.h>
#include <LiquidCrystal_I2C.h>

LiquidCrystal_I2C lcd(0x27, 16, 2);

bool foundMCP = false;
byte mcpAddr = 0;

// ══════════════════════════════════════════════
// Пины дверных моторов (индекс = этаж, [0] не используется)
// Этаж 1 → 48/49, Этаж 2 → 50/51, Этаж 3 → 52/53
// ══════════════════════════════════════════════
const int DOOR_PULL[4] = { 0, 48, 50, 52 };
const int DOOR_DIR[4]  = { 0, 49, 51, 53 };

const bool DOOR_OPEN_DIR  = LOW;
const bool DOOR_CLOSE_DIR = HIGH;

const int LIFT_PULL_PIN = 29;
const int LIFT_DIR_PIN  = 28;
const int LIMIT_SWITCH  = 26;

// ══════════════════════════════════════════════
// Параметры дверного мотора (Timer1)
// ══════════════════════════════════════════════
const unsigned int MIN_PERIOD_TICKS = 750;
const unsigned int MAX_PERIOD_TICKS = 3000;
const unsigned int ACCEL_STEP       = 3;

volatile bool         motorEnabled      = false;
volatile bool         targetDir         = false;
volatile unsigned int currentPeriodTicks = MAX_PERIOD_TICKS;
volatile int          activeDoorFloor   = 0;

const unsigned long DOOR_STEPS_PER_FLOOR[4] = { 0, 2200, 2600, 2600 };
const unsigned long DOOR_WAIT_TIME  = 5000;

const unsigned int DOOR_START_TICKS = 3000;
const unsigned int DOOR_MIN_TICKS   = 750;
const unsigned int DOOR_ACCEL_STEP  = 5;
const unsigned int DOOR_BRAKE_K     = 2;

volatile unsigned long doorStepCounter = 0;
volatile bool          doorStepDone    = false;
volatile unsigned long doorStepsActual = 0;
volatile unsigned long doorStepsOverride = 0;

bool doorHoldMode    = false; // true = режим бесконечного удержания (toggle кнопкой 4)
bool doorHoldActive  = false; // true = кнопка 4 только что нажата (фронт)
bool doorCloseActive = false; // true = кнопка 5 нажата

// ══════════════════════════════════════════════
// Параметры лифта (Timer3)
// ══════════════════════════════════════════════
const unsigned int LIFT_HOMING_TICKS = 2000;
const unsigned int LIFT_START_TICKS  = 3000;
const unsigned int LIFT_MIN_TICKS    = 375;
const unsigned int LIFT_ACCEL_STEP   = 8;
const unsigned int LIFT_BRAKE_K      = 4;

const int  MIN_FLOOR = 1;
const int  MAX_FLOOR = 3;

const long FLOOR_POSITIONS[] = { 0, 1000, 30000, 60000 };

enum LiftState { STATE_HOMING, STATE_IDLE, STATE_MOVING, STATE_ARRIVED };
volatile LiftState liftState = STATE_HOMING;

volatile int  currentFloor    = 0;
volatile int  targetFloor     = 0;
volatile long currentPosition = 0;
volatile long targetPosition  = 0;

volatile unsigned long liftStepCounter  = 0;
volatile unsigned long liftTargetSteps  = 0;
volatile bool          liftDir          = false;
volatile bool          liftStopFlag     = false;
volatile bool          homingDoneFlag   = false;
volatile unsigned int  liftCurrentTicks = LIFT_START_TICKS;

// ══════════════════════════════════════════════
// Двери (state machine)
// ══════════════════════════════════════════════
enum DoorState { DOOR_IDLE, DOOR_OPENING, DOOR_WAITING, DOOR_CLOSING };
DoorState     doorState     = DOOR_IDLE;
unsigned long doorWaitTimer = 0;

// ══════════════════════════════════════════════
// ─── СИСТЕМА ПАМЯТИ ВЫЗОВОВ ─────────────────
//
// floorQueue[f] = true  → этаж f запрошен (кнопка снаружи ИЛИ изнутри)
// outsideCall[f]= true  → запрос снаружи (кнопки 7/8/9) — LED на панели этажа
// insideCall[f] = true  → запрос изнутри (кнопки 1/2/3) — LED внутри кабины
//
// Алгоритм выбора следующего: SSTF — ближайший этаж из очереди
// ══════════════════════════════════════════════
bool floorQueue[4]  = { false, false, false, false }; // [0] не используется
bool outsideCall[4] = { false, false, false, false };
bool insideCall[4]  = { false, false, false, false };

// LED-позиции для кнопок снаружи (этаж→шаг LED)
// кнопка 7 (этаж1)→LED позиция 6, кнопка 8 (этаж2)→7, кнопка 9 (этаж3)→8
const int OUTSIDE_LED[4] = { -1, 6, 7, 8 };
// LED-позиции для кнопок внутри кабины (этаж→шаг LED)
// кнопка 1 (этаж1)→LED 0, кнопка 2 (этаж2)→1, кнопка 3 (этаж3)→2
const int INSIDE_LED[4]  = { -1, 0, 1, 2 };

// Auto-mode
volatile bool          autoModeActive   = false;
volatile int           autoCyclesLeft   = 0;
volatile unsigned long autoStepCounter  = 0;
const    unsigned long TARGET_STEPS     = 2500;
volatile byte          autoState        = 0;

// ══════════════════════════════════════════════
// Кнопки
// ══════════════════════════════════════════════
unsigned long      prevKeyMillis = 0;
const unsigned long debounceDelay = 40;

const int START_PIN_1 = 42;
const int START_PIN_2 = 34;

const int rowPins1[]       = { 37, 38 };
const int colPins1[]       = { 39, 40, 41 };
const int buttonMap1[2][3] = { {1,2,3}, {4,5,6} };

const int rowPins2[]       = { 31, 32, 33 };
const int colPins2[]       = { 30 };
const int buttonMap2[3][1] = { {7}, {8}, {9} };

const int rowPins3[]       = { A0, A1, A2, A3 };
const int colPins3[]       = { A4, A5, A6, A7 };
const int buttonMap3[4][4] = {
  {10,11,12,13},
  {14,15,16,17},
  {18,19,20,21},
  {22,23,24,25}
};

int activeKey = 0;

// ══════════════════════════════════════════════
// Вспомогательные функции
// ══════════════════════════════════════════════

bool isLimitPressed() {
  return digitalRead(LIMIT_SWITCH) == LOW;
}

// Оригинальная setLed — маппинг пинов сохранён как в железе
void setLed(int step) {
  if (step == 6) step = 8;
  else if (step == 8) step = 6;

  for (int i = 0; i < 6; i++) digitalWrite(START_PIN_1 + i, LOW);
  for (int i = 0; i < 3; i++) digitalWrite(START_PIN_2 + i, LOW);

  if (step >= 0 && step <= 5)      digitalWrite(START_PIN_1 + step, HIGH);
  else if (step >= 6 && step <= 8) digitalWrite(START_PIN_2 + (step - 6), HIGH);

  if (foundMCP) {
    if (step >= 0 && step <= 7) {
      Wire.beginTransmission(mcpAddr); Wire.write(0x12); Wire.write((byte)(1 << step)); Wire.endTransmission();
      Wire.beginTransmission(mcpAddr); Wire.write(0x13); Wire.write(0x00); Wire.endTransmission();
    } else if (step == 8) {
      Wire.beginTransmission(mcpAddr); Wire.write(0x13); Wire.write(0x01); Wire.endTransmission();
      Wire.beginTransmission(mcpAddr); Wire.write(0x12); Wire.write(0x00); Wire.endTransmission();
    } else {
      Wire.beginTransmission(mcpAddr); Wire.write(0x12); Wire.write(0x00); Wire.endTransmission();
      Wire.beginTransmission(mcpAddr); Wire.write(0x13); Wire.write(0x00); Wire.endTransmission();
    }
  }
}

void refreshAllLeds() {
  for (int i = 0; i < 6; i++) digitalWrite(START_PIN_1 + i, LOW);
  for (int i = 0; i < 3; i++) digitalWrite(START_PIN_2 + i, LOW);

  byte mcpA = 0x00;
  byte mcpB = 0x00;

  // insideCall (кнопки 1/2/3): START_PIN_1+0/1/2
  for (int f = 1; f <= MAX_FLOOR; f++) {
    if (!insideCall[f]) continue;
    int step = f - 1;
    digitalWrite(START_PIN_1 + step, HIGH);
    mcpA |= (1 << step);
  }

  // Кнопка 4 — горит только когда режим удержания активен
  // Кнопка 5 — горит только пока нажата
  if (doorHoldMode)    { digitalWrite(START_PIN_1 + 3, HIGH); mcpA |= (1 << 3); }
  if (doorCloseActive) { digitalWrite(START_PIN_1 + 4, HIGH); mcpA |= (1 << 4); }

  // outsideCall (кнопки 7/8/9) с оригинальным свопом: этаж1→PIN_2+2, этаж2→PIN_2+1, этаж3→PIN_2+0
  const int outsidePin[4]  = { -1, 2, 1, 0 };
  const int outsideMcpB[4] = {  0, 1, 2, 4 };
  for (int f = 1; f <= MAX_FLOOR; f++) {
    if (!outsideCall[f]) continue;
    digitalWrite(START_PIN_2 + outsidePin[f], HIGH);
    mcpB |= outsideMcpB[f];
  }

  if (foundMCP) {
    Wire.beginTransmission(mcpAddr); Wire.write(0x12); Wire.write(mcpA); Wire.endTransmission();
    Wire.beginTransmission(mcpAddr); Wire.write(0x13); Wire.write(mcpB); Wire.endTransmission();
  }
}

void updateLCD() {
  lcd.setCursor(0, 0);
  switch (liftState) {
    case STATE_HOMING:  lcd.print("HOMING...      "); break;
    case STATE_IDLE:
      lcd.print("FLOOR: "); lcd.print(currentFloor); lcd.print("        "); break;
    case STATE_MOVING:
      lcd.print("GOING TO: "); lcd.print(targetFloor); lcd.print("    "); break;
    case STATE_ARRIVED: lcd.print("ARRIVED!       "); break;
  }
  lcd.setCursor(0, 1);
  // Показываем очередь этажей
  lcd.print("Q:");
  bool anyQ = false;
  for (int f = 1; f <= MAX_FLOOR; f++) {
    if (floorQueue[f]) { lcd.print(f); lcd.print(" "); anyQ = true; }
  }
  if (!anyQ) lcd.print("--     ");
  else       lcd.print("   ");
}

int getPressedKey() {
  for (int r = 0; r < 2; r++) {
    digitalWrite(rowPins1[r], LOW);
    for (int c = 0; c < 3; c++) {
      if (digitalRead(colPins1[c]) == LOW) { digitalWrite(rowPins1[r], HIGH); return buttonMap1[r][c]; }
    }
    digitalWrite(rowPins1[r], HIGH);
  }
  for (int r = 0; r < 3; r++) {
    digitalWrite(rowPins2[r], LOW);
    if (digitalRead(colPins2[0]) == LOW) { digitalWrite(rowPins2[r], HIGH); return buttonMap2[r][0]; }
    digitalWrite(rowPins2[r], HIGH);
  }
  for (int r = 0; r < 4; r++) {
    digitalWrite(rowPins3[r], LOW);
    for (int c = 0; c < 4; c++) {
      if (digitalRead(colPins3[c]) == LOW) { digitalWrite(rowPins3[r], HIGH); return buttonMap3[r][c]; }
    }
    digitalWrite(rowPins3[r], HIGH);
  }
  return 0;
}

// ══════════════════════════════════════════════
// ─── ЛОГИКА ОЧЕРЕДИ ──────────────────────────
// ══════════════════════════════════════════════

// Добавить этаж в очередь (снаружи или изнутри)
void requestFloor(int floor, bool isOutside) {
  if (floor < MIN_FLOOR || floor > MAX_FLOOR) return;

  // Если лифт уже на этом этаже и стоит — просто открыть дверь
  if (currentFloor == floor && liftState == STATE_IDLE && doorState == DOOR_IDLE) {
    if (isOutside) outsideCall[floor] = true;
    else           insideCall[floor]  = true;
    refreshAllLeds();
    startDoorCycle();
    // Гасим LED сразу — дверь открывается
    if (isOutside) outsideCall[floor] = false;
    else           insideCall[floor]  = false;
    refreshAllLeds();
    return;
  }

  // Если лифт едет на этот этаж — уже в очереди, просто подтвердить LED
  if (floorQueue[floor]) {
    if (isOutside) outsideCall[floor] = true;
    else           insideCall[floor]  = true;
    refreshAllLeds();
    return;
  }

  floorQueue[floor] = true;
  if (isOutside) outsideCall[floor] = true;
  else           insideCall[floor]  = true;
  refreshAllLeds();
  updateLCD();

  // Если лифт стоит — сразу начать движение
  if (liftState == STATE_IDLE && doorState == DOOR_IDLE) {
    processQueue();
  }
}

// Снять этаж из очереди после прибытия
void clearFloor(int floor) {
  if (floor < 1 || floor > MAX_FLOOR) return;
  floorQueue[floor]  = false;
  outsideCall[floor] = false;
  insideCall[floor]  = false;
  refreshAllLeds();
  updateLCD();
}

// SSTF: выбрать ближайший этаж из очереди
int pickNextFloor() {
  int best = -1;
  int bestDist = 9999;
  for (int f = MIN_FLOOR; f <= MAX_FLOOR; f++) {
    if (!floorQueue[f]) continue;
    int dist = abs(f - currentFloor);
    if (dist < bestDist) { bestDist = dist; best = f; }
  }
  return best;
}

// Запустить движение к следующему этажу из очереди
void processQueue() {
  if (liftState != STATE_IDLE) return;
  if (doorState != DOOR_IDLE)  return;
  int next = pickNextFloor();
  if (next < 0) return;
  moveToFloor(next);
}

// ══════════════════════════════════════════════
// Двери
// ══════════════════════════════════════════════

// Запустить мотор двери. steps=0 → использовать DOOR_STEPS_PER_FLOOR
void startDoorMoveSteps(bool dir, unsigned long steps) {
  if (activeDoorFloor < 1 || activeDoorFloor > 3) return;
  // Сначала гарантированно останавливаем
  noInterrupts();
  motorEnabled = false;
  for (int f = 1; f <= 3; f++) digitalWrite(DOOR_PULL[f], LOW);
  interrupts();
  delayMicroseconds(200); // дать ISR завершить текущий тик

  digitalWrite(DOOR_DIR[activeDoorFloor], dir);
  targetDir = dir;
  noInterrupts();
  doorStepsOverride  = steps;
  doorStepCounter    = 0;
  doorStepsActual    = 0;
  doorStepDone       = false;
  currentPeriodTicks = DOOR_START_TICKS;
  OCR1A              = DOOR_START_TICKS;
  motorEnabled       = true;
  interrupts();
}

void startDoorMove(bool dir) {
  startDoorMoveSteps(dir, 0);  // 0 = полный ход по DOOR_STEPS_PER_FLOOR
}

// Стоп мотора, возвращает сколько шагов реально прошло
unsigned long stopDoorMotor() {
  noInterrupts();
  motorEnabled       = false;
  currentPeriodTicks = DOOR_START_TICKS;
  OCR1A              = DOOR_START_TICKS;
  unsigned long actual = doorStepsActual;
  interrupts();
  for (int f = 1; f <= 3; f++) digitalWrite(DOOR_PULL[f], LOW);
  return actual;
}

void startDoorCycle() {
  if (doorState != DOOR_IDLE) return;
  if (currentFloor < 1 || currentFloor > MAX_FLOOR) return;
  activeDoorFloor   = currentFloor;
  doorStepsOverride = 0;
  startDoorMove(DOOR_OPEN_DIR);
  doorState = DOOR_OPENING;
}

void updateDoors() {
  if (doorState == DOOR_IDLE) return;

  if (doorState == DOOR_OPENING) {
    if (doorCloseActive && !doorStepDone) {
      doorHoldMode = false;
      unsigned long stepsBack = stopDoorMotor();
      if (stepsBack == 0) stepsBack = 1;
      startDoorMoveSteps(DOOR_CLOSE_DIR, stepsBack);
      doorState = DOOR_CLOSING;
      return;  // один переход за цикл
    }
    if (doorStepDone) {
      noInterrupts(); doorStepDone = false; interrupts();
      doorWaitTimer = millis();
      doorState     = DOOR_WAITING;
    }
  }
  else if (doorState == DOOR_WAITING) {
    if (doorHoldMode) {
      return; // бесконечное ожидание — ничего не делаем
    }
    if (doorCloseActive || millis() - doorWaitTimer >= DOOR_WAIT_TIME) {
      doorHoldMode = false;
      startDoorMove(DOOR_CLOSE_DIR);
      doorState = DOOR_CLOSING;
    }
  }
  else if (doorState == DOOR_CLOSING) {
    if (doorHoldActive && !doorStepDone) {
      doorHoldMode = true;
      unsigned long stepsBack = stopDoorMotor();
      if (stepsBack == 0) stepsBack = DOOR_STEPS_PER_FLOOR[activeDoorFloor];
      startDoorMoveSteps(DOOR_OPEN_DIR, stepsBack);
      doorWaitTimer = millis();
      doorState = DOOR_OPENING;
      return;  // один переход за цикл
    }
    if (doorStepDone) {
      noInterrupts(); doorStepDone = false; interrupts();
      activeDoorFloor   = 0;
      doorStepsOverride = 0;
      doorHoldMode      = false;
      doorState         = DOOR_IDLE;
      updateLCD();
      processQueue();
    }
  }
}

// ══════════════════════════════════════════════
// Лифт
// ══════════════════════════════════════════════

void setupLiftTimer3(unsigned int ticks) {
  noInterrupts();
  TCCR3A = 0; TCCR3B = 0; TCNT3 = 0;
  OCR3A = ticks;
  TCCR3B |= (1 << WGM32);
  TCCR3B |= (1 << CS31);
  TIMSK3 |= (1 << OCIE3A);
  interrupts();
}

void setLiftTimerTicks(unsigned int ticks) {
  noInterrupts();
  OCR3A = ticks;
  TCNT3 = 0;
  interrupts();
}

void moveToFloor(int floor) {
  if (floor < MIN_FLOOR || floor > MAX_FLOOR) return;
  if (liftState != STATE_IDLE) return;

  long newTargetPosition = FLOOR_POSITIONS[floor];

  if (newTargetPosition == currentPosition) {
    // Уже здесь — открыть дверь и снять с очереди
    clearFloor(floor);
    startDoorCycle();
    return;
  }

  targetFloor    = floor;
  targetPosition = newTargetPosition;
  long distance  = targetPosition - currentPosition;

  if (distance > 0) {
    liftDir = true;
    digitalWrite(LIFT_DIR_PIN, HIGH);
    liftTargetSteps = (unsigned long)distance;
  } else {
    liftDir = false;
    digitalWrite(LIFT_DIR_PIN, LOW);
    liftTargetSteps = (unsigned long)(-distance);
  }

  liftStepCounter  = 0;
  liftStopFlag     = false;
  liftCurrentTicks = LIFT_START_TICKS;
  setLiftTimerTicks(liftCurrentTicks);
  liftState = STATE_MOVING;
  updateLCD();
}

// ══════════════════════════════════════════════
// setup
// ══════════════════════════════════════════════

void setup() {
  Wire.begin();
  lcd.init();
  lcd.backlight();

  for (int f = 1; f <= 3; f++) {
    pinMode(DOOR_PULL[f], OUTPUT); digitalWrite(DOOR_PULL[f], LOW);
    pinMode(DOOR_DIR[f],  OUTPUT); digitalWrite(DOOR_DIR[f],  LOW);
  }

  pinMode(LIFT_DIR_PIN,  OUTPUT); digitalWrite(LIFT_DIR_PIN,  LOW);
  pinMode(LIFT_PULL_PIN, OUTPUT); digitalWrite(LIFT_PULL_PIN, LOW);
  pinMode(LIMIT_SWITCH,  INPUT_PULLUP);

  for (int i = 0; i < 6; i++) { pinMode(START_PIN_1 + i, OUTPUT); digitalWrite(START_PIN_1 + i, LOW); }
  for (int i = 0; i < 3; i++) { pinMode(START_PIN_2 + i, OUTPUT); digitalWrite(START_PIN_2 + i, LOW); }

  for (int i = 0; i < 2; i++) { pinMode(rowPins1[i], OUTPUT); digitalWrite(rowPins1[i], HIGH); }
  for (int i = 0; i < 3; i++) { pinMode(colPins1[i], INPUT_PULLUP); }
  for (int i = 0; i < 3; i++) { pinMode(rowPins2[i], OUTPUT); digitalWrite(rowPins2[i], HIGH); }
  pinMode(colPins2[0], INPUT_PULLUP);
  for (int i = 0; i < 4; i++) { pinMode(rowPins3[i], OUTPUT); digitalWrite(rowPins3[i], HIGH); }
  for (int i = 0; i < 4; i++) { pinMode(colPins3[i], INPUT_PULLUP); }

  for (byte addr = 1; addr < 127; addr++) {
    if (addr == 0x27) continue;
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) { foundMCP = true; mcpAddr = addr; break; }
  }
  if (foundMCP) {
    Wire.beginTransmission(mcpAddr); Wire.write(0x00); Wire.write(0x00); Wire.endTransmission();
    Wire.beginTransmission(mcpAddr); Wire.write(0x01); Wire.write(0x00); Wire.endTransmission();
  }

  // Timer1 — двери
  noInterrupts();
  TCCR1A = 0; TCCR1B = 0; TCNT1 = 0;
  OCR1A = MAX_PERIOD_TICKS;
  TCCR1B |= (1 << WGM12);
  TCCR1B |= (1 << CS11);
  TIMSK1 |= (1 << OCIE1A);
  interrupts();

  setupLiftTimer3(LIFT_HOMING_TICKS);

  lcd.setCursor(0, 0); lcd.print("LIFT SYSTEM");
  lcd.setCursor(0, 1); lcd.print("HOMING...");
  delay(1000);

  currentPosition = 0; targetPosition = 0;
  currentFloor = 0;    targetFloor = 0;
  liftStepCounter = 0; liftTargetSteps = 0;
  liftStopFlag = false; homingDoneFlag = false;
  liftDir = false;
  digitalWrite(LIFT_DIR_PIN, LOW);
  liftState = STATE_HOMING;
}

// ══════════════════════════════════════════════
// ISR Timer3 — лифт
// ══════════════════════════════════════════════

ISR(TIMER3_COMPA_vect) {
  static bool liftPulse = false;

  if (liftState == STATE_HOMING) {
    if (isLimitPressed()) {
      digitalWrite(LIFT_PULL_PIN, LOW); liftPulse = false;
      liftStopFlag = true; homingDoneFlag = true; return;
    }
    digitalWrite(LIFT_PULL_PIN, liftPulse);
    liftPulse = !liftPulse;
    return;
  }

  if (liftState == STATE_MOVING) {
    if (!liftDir && isLimitPressed()) {
      digitalWrite(LIFT_PULL_PIN, LOW); liftPulse = false;
      liftStopFlag = true; homingDoneFlag = false; return;
    }

    digitalWrite(LIFT_PULL_PIN, liftPulse);

    if (liftPulse) {
      liftStepCounter++;

      if (liftTargetSteps > liftStepCounter) {
        unsigned long stepsRemaining = liftTargetSteps - liftStepCounter;
        unsigned long stepsToStop    = ((LIFT_START_TICKS - liftCurrentTicks) / LIFT_ACCEL_STEP) * LIFT_BRAKE_K;

        if (stepsRemaining <= stepsToStop) {
          if (liftCurrentTicks < LIFT_START_TICKS) {
            liftCurrentTicks += LIFT_ACCEL_STEP;
            if (liftCurrentTicks > LIFT_START_TICKS) liftCurrentTicks = LIFT_START_TICKS;
            OCR3A = liftCurrentTicks;
          }
        } else {
          if (liftCurrentTicks > LIFT_MIN_TICKS) {
            liftCurrentTicks -= LIFT_ACCEL_STEP;
            if (liftCurrentTicks < LIFT_MIN_TICKS) liftCurrentTicks = LIFT_MIN_TICKS;
            OCR3A = liftCurrentTicks;
          }
        }
      }

      if (liftStepCounter >= liftTargetSteps) {
        digitalWrite(LIFT_PULL_PIN, LOW); liftPulse = false;
        currentPosition = targetPosition;
        currentFloor    = targetFloor;
        liftStepCounter = 0; liftTargetSteps = 0;
        liftState = STATE_ARRIVED;
        return;
      }
    }
    liftPulse = !liftPulse;
    return;
  }

  digitalWrite(LIFT_PULL_PIN, LOW); liftPulse = false;
}

// ══════════════════════════════════════════════
// ISR Timer1 — дверной мотор нужного этажа
// ══════════════════════════════════════════════

ISR(TIMER1_COMPA_vect) {
  static bool mainToggle = false;

  if (autoModeActive) {
    if (autoCyclesLeft > 0) {
      motorEnabled = false;

      if (autoState == 0 || autoState == 1) targetDir = false;
      else                                   targetDir = true;

      int af = activeDoorFloor > 0 ? activeDoorFloor : 1;
      digitalWrite(DOOR_DIR[af], targetDir);

      unsigned long stepsRemaining = TARGET_STEPS - autoStepCounter;
      unsigned long stepsToStop    = (MAX_PERIOD_TICKS - currentPeriodTicks) / ACCEL_STEP;

      if ((autoState == 0 && stepsRemaining <= stepsToStop) ||
          (autoState == 2 && stepsRemaining <= stepsToStop)) autoState++;

      if (autoState == 0 || autoState == 2) {
        if (currentPeriodTicks > MIN_PERIOD_TICKS)
          currentPeriodTicks = (currentPeriodTicks - ACCEL_STEP < MIN_PERIOD_TICKS)
                               ? MIN_PERIOD_TICKS : currentPeriodTicks - ACCEL_STEP;
      } else {
        if (currentPeriodTicks < MAX_PERIOD_TICKS) {
          currentPeriodTicks += ACCEL_STEP;
          if (currentPeriodTicks > MAX_PERIOD_TICKS) currentPeriodTicks = MAX_PERIOD_TICKS;
        }
      }

      OCR1A = currentPeriodTicks;
      mainToggle = !mainToggle;
      digitalWrite(DOOR_PULL[af], mainToggle);

      if (mainToggle) {
        autoStepCounter++;
        if (autoStepCounter >= TARGET_STEPS) {
          autoStepCounter    = 0;
          currentPeriodTicks = MAX_PERIOD_TICKS;
          if (autoState == 1)      { autoState = 2; }
          else if (autoState == 3) {
            autoState = 0; autoCyclesLeft--;
            if (autoCyclesLeft <= 0) autoModeActive = false;
          }
        }
      }
    } else { autoModeActive = false; }
    return;
  }

  if (motorEnabled && activeDoorFloor >= 1 && activeDoorFloor <= 3) {
    unsigned long doorSteps = (doorStepsOverride > 0)
                              ? doorStepsOverride
                              : DOOR_STEPS_PER_FLOOR[activeDoorFloor];
    unsigned long stepsRemaining = (doorSteps > doorStepCounter) ? doorSteps - doorStepCounter : 0;
    unsigned long stepsToStop    = ((DOOR_START_TICKS - currentPeriodTicks) / DOOR_ACCEL_STEP) * DOOR_BRAKE_K;

    if (stepsRemaining <= stepsToStop) {
      if (currentPeriodTicks < DOOR_START_TICKS) {
        currentPeriodTicks += DOOR_ACCEL_STEP;
        if (currentPeriodTicks > DOOR_START_TICKS) currentPeriodTicks = DOOR_START_TICKS;
      }
    } else {
      if (currentPeriodTicks > DOOR_MIN_TICKS) {
        currentPeriodTicks -= DOOR_ACCEL_STEP;
        if (currentPeriodTicks < DOOR_MIN_TICKS) currentPeriodTicks = DOOR_MIN_TICKS;
      }
    }

    OCR1A = currentPeriodTicks;
    mainToggle = !mainToggle;
    digitalWrite(DOOR_PULL[activeDoorFloor], mainToggle);

    if (mainToggle) {
      doorStepCounter++;
      doorStepsActual = doorStepCounter; // всегда знаем сколько реально прошли
      if (doorStepCounter >= doorSteps) {
        digitalWrite(DOOR_PULL[activeDoorFloor], LOW);
        mainToggle         = false;
        motorEnabled       = false;
        doorStepDone       = true;
        doorStepCounter    = 0;
        doorStepsActual    = 0;
        currentPeriodTicks = DOOR_START_TICKS;
        OCR1A              = DOOR_START_TICKS;
      }
    }
  } else {
    for (int f = 1; f <= 3; f++) digitalWrite(DOOR_PULL[f], LOW);
    mainToggle = false;
  }
}

// ══════════════════════════════════════════════
// loop
// ══════════════════════════════════════════════

void loop() {
  // ── Читаем кнопки ОДИН РАЗ в начале цикла ──
  unsigned long currentMillis = millis();
  int rawKey = 0;
  if (currentMillis - prevKeyMillis >= debounceDelay) {
    prevKeyMillis = currentMillis;
    rawKey = getPressedKey();
    if (rawKey != activeKey) {
      activeKey = rawKey;
    }
  } else {
    rawKey = activeKey; // между опросами считаем что кнопка та же
  }

  // ── Кнопки 4 и 5 — используем уже считанный rawKey ──
  static bool state4 = false;
  static bool state5 = false;
  static bool prev4  = false;
  static bool prev5  = false;
  static unsigned long db4 = 0;
  static unsigned long db5 = 0;

  int raw4 = (rawKey == 4) ? 1 : 0;
  int raw5 = (rawKey == 5) ? 1 : 0;

  // Дебаунс 30мс — обновляем только когда прошло время
  static int lastRaw4 = 0, lastRaw5 = 0;
  if (raw4 != lastRaw4) { db4 = currentMillis; lastRaw4 = raw4; }
  if (raw5 != lastRaw5) { db5 = currentMillis; lastRaw5 = raw5; }
  if (currentMillis - db4 >= 30) state4 = (raw4 == 1);
  if (currentMillis - db5 >= 30) state5 = (raw5 == 1);

  bool edge4 = (state4 && !prev4);
  bool edge5 = (state5 && !prev5);

  if (edge4 && doorState != DOOR_IDLE) doorHoldMode = !doorHoldMode;
  if (edge5 && doorHoldMode)           doorHoldMode = false;

  doorHoldActive  = edge4;
  doorCloseActive = state5;

  prev4 = state4;
  prev5 = state5;

  // Обновляем LED не чаще раза в 50мс (I2C блокирующий)
  static unsigned long lastLedRefresh = 0;
  if (currentMillis - lastLedRefresh >= 50) {
    lastLedRefresh = currentMillis;
    refreshAllLeds();
  }
  updateDoors();

  // ── Обработка homing / аварийной остановки ──
  if (liftStopFlag) {
    bool needGoToFirst = false;
    noInterrupts();
    digitalWrite(LIFT_PULL_PIN, LOW);
    currentPosition  = 0; targetPosition = 0;
    currentFloor     = 0; targetFloor    = 0;
    liftStepCounter  = 0; liftTargetSteps = 0;
    liftCurrentTicks = LIFT_START_TICKS;
    if (homingDoneFlag) { needGoToFirst = true; homingDoneFlag = false; }
    liftStopFlag = false;
    liftState    = STATE_IDLE;
    interrupts();

    // Сбрасываем очередь при homing
    for (int f = 1; f <= MAX_FLOOR; f++) {
      floorQueue[f] = false; outsideCall[f] = false; insideCall[f] = false;
    }
    refreshAllLeds();

    lcd.setCursor(0, 1); lcd.print("ZERO OK       "); delay(500); updateLCD();
    if (needGoToFirst) {
      delay(300);
      lcd.setCursor(0, 0); lcd.print("GOING TO: 1   ");
      lcd.setCursor(0, 1); lcd.print("PLEASE WAIT...");
      requestFloor(1, false);
    }
  }

  // ── Прибытие на этаж ──
  static unsigned long arrivedTime = 0;
  if (liftState == STATE_ARRIVED) {
    if (arrivedTime == 0) { arrivedTime = millis(); updateLCD(); }
    if (millis() - arrivedTime > 500) {   // короткая пауза перед открытием
      arrivedTime = 0;
      clearFloor(currentFloor);           // снять этаж с очереди, погасить LED
      startDoorCycle();                   // открыть дверь
      liftState = STATE_IDLE;
      updateLCD();
    }
  }

  // ── LCD: обновить при смене состояния ──
  static LiftState lastState = STATE_HOMING;
  if (lastState != liftState) { lastState = liftState; updateLCD(); }

  // ── Обработка нажатий ──
  static int lastProcessedKey = 0;
  if (activeKey != lastProcessedKey) {
    lastProcessedKey = activeKey;

      if (liftState != STATE_HOMING && !autoModeActive) {

        if      (activeKey == 7) requestFloor(1, true);
        else if (activeKey == 8) requestFloor(2, true);
        else if (activeKey == 9) requestFloor(3, true);

        else if (activeKey == 1) { doorHoldMode = false; requestFloor(1, false); }
        else if (activeKey == 2) { doorHoldMode = false; requestFloor(2, false); }
        else if (activeKey == 3) { doorHoldMode = false; requestFloor(3, false); }

        else if (activeKey == 17 && liftState == STATE_IDLE && doorState == DOOR_IDLE) {
          noInterrupts();
          autoStepCounter    = 0;
          autoState          = 0;
          currentPeriodTicks = MAX_PERIOD_TICKS;
          autoCyclesLeft     = 10;
          autoModeActive     = true;
          motorEnabled       = false;
          interrupts();
        }

        else if (activeKey == 10 && liftState == STATE_IDLE && doorState == DOOR_IDLE) {
          startDoorCycle();
        }
      }

    updateLCD();
  }

  // Auto-mode завершился — сбросить activeKey 17
  if (!autoModeActive && activeKey == 17 && liftState == STATE_IDLE) {
    activeKey = 0; updateLCD();
  }
}
