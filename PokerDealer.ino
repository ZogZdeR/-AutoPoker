#include <TM1637Display.h>
#include <Servo.h>
#include <math.h>

const byte BUTTON = 2;
// External Nano -> LXGRBL X header: A2 -> D2, D4 -> D5, D5 -> D8.
const byte STEP_PIN = A2, STEP_DIR = 4, STEP_EN = 5;
const byte DEAL_EN = 6, DEAL_IN1 = 7, DEAL_IN2 = 8;
const byte SH_A = 3, SH_B = 11;
const byte SH_IN1 = 12, SH_IN2 = 13, SH_IN3 = A0, SH_IN4 = A1;
const byte SERVO_PIN = 9;
const byte CLK = A5, DIO = A4;

const byte SHUFFLE_PWM = 100, SHUFFLE_PAIRS = 12;
const unsigned int SHUFFLE_ON_MS = 250, SHUFFLE_GAP_MS = 100;
const int SERVO_STOP = 1500, SERVO_SPEED = 300, SERVO_DIRECTION = 1;
const unsigned long SERVO_TIME_MS = 1500, SERVO_PAUSE_MS = 300;
const byte DEAL_PWM = 125;
const bool DEAL_REVERSE = true;
const byte CARDS_PER_PLAYER = 2;
const unsigned int RISE_MS = 20, HOLD_MS = 280, FALL_MS = 5;
const unsigned int BRAKE_MS = 150, CARD_PAUSE_MS = 700;
const float K_RISE = 1.0, K_FALL = 5.0;
const byte MAX_PLAYERS = 8;
const unsigned long LONG_PRESS_MS = 1000;

// Starting calibration: 200 steps/rev, full step, GT2 belt and 20-tooth pulley.
const float STEPS_PER_MM = 5.0;
const byte FORWARD_DIR_LEVEL = HIGH;
const unsigned int TRAVEL_MM = 800;
const unsigned int PLAYER_FIRST_MM = 100, PLAYER_PITCH_MM = 100;
const unsigned int BOARD_FIRST_MM = 20, BOARD_PITCH_MM = 15;
const unsigned int MOVE_SLOW_US = 4500, MOVE_FAST_US = 1400;
const long MOVE_RAMP_STEPS = 80;
const unsigned int POSITION_SETTLE_MS = 100;

TM1637Display display(CLK, DIO);
Servo pusher;
byte players = 0;
long positionSteps = 0;
bool busy = false, aborted = false;
enum GameStage { SELECT_PLAYERS, WAIT_FLOP, WAIT_TURN, WAIT_RIVER, GAME_FINISHED };
GameStage stage = SELECT_PLAYERS;

void stopMotors() {
  analogWrite(DEAL_EN, 0);
  analogWrite(SH_A, 0);
  analogWrite(SH_B, 0);
  digitalWrite(DEAL_IN1, LOW);
  digitalWrite(DEAL_IN2, LOW);
  digitalWrite(SH_IN1, LOW);
  digitalWrite(SH_IN2, LOW);
  digitalWrite(SH_IN3, LOW);
  digitalWrite(SH_IN4, LOW);
  digitalWrite(STEP_EN, HIGH);
  digitalWrite(STEP_PIN, LOW);
  if (pusher.attached()) pusher.writeMicroseconds(SERVO_STOP);
}
void screen(int number) { display.showNumberDec(number, true); }
void menu() { screen(players); }
void showStage() {
  switch (stage) {
    case SELECT_PLAYERS: menu(); break;
    case WAIT_FLOP: screen(3003); break;
    case WAIT_TURN: screen(4001); break;
    case WAIT_RIVER: screen(5001); break;
    case GAME_FINISHED: screen(8888); break;
  }
}
bool cancelled() {
  if (busy && digitalRead(BUTTON) == HIGH) {
    aborted = true;
    stopMotors();
  }
  return aborted;
}
bool waitSafe(unsigned long duration) {
  unsigned long start = millis();
  while (millis() - start < duration) {
    if (cancelled()) return false;
    delay(1);
  }
  return !cancelled();
}
bool finishOperation(bool success) {
  stopMotors();
  busy = false;
  if (!success || aborted) {
    screen(aborted ? 9005 : 9999);
    while (digitalRead(BUTTON) == HIGH) delay(10);
    delay(2500);
    stage = SELECT_PLAYERS;
    aborted = false;
    menu();
    return false;
  }
  return true;
}
bool shuffleCards() {
  screen(1111);
  digitalWrite(SH_IN1, HIGH);
  digitalWrite(SH_IN2, LOW);
  digitalWrite(SH_IN3, LOW);
  digitalWrite(SH_IN4, HIGH);
  for (byte i = 0; i < SHUFFLE_PAIRS; i++) {
    analogWrite(SH_B, 0);
    analogWrite(SH_A, SHUFFLE_PWM);
    if (!waitSafe(SHUFFLE_ON_MS)) return false;
    analogWrite(SH_A, 0);
    if (!waitSafe(SHUFFLE_GAP_MS)) return false;
    analogWrite(SH_B, SHUFFLE_PWM);
    if (!waitSafe(SHUFFLE_ON_MS)) return false;
    analogWrite(SH_B, 0);
    if (!waitSafe(SHUFFLE_GAP_MS)) return false;
  }
  stopMotors();
  return true;
}
bool transferCards() {
  screen(2222);
  int forwardSpeed = constrain(SERVO_STOP + SERVO_DIRECTION * SERVO_SPEED, 1000, 2000);
  int backwardSpeed = constrain(SERVO_STOP - SERVO_DIRECTION * SERVO_SPEED, 1000, 2000);
  pusher.writeMicroseconds(SERVO_STOP);
  if (!pusher.attached()) pusher.attach(SERVO_PIN);
  pusher.writeMicroseconds(SERVO_STOP);
  if (!waitSafe(200)) return false;
  pusher.writeMicroseconds(forwardSpeed);
  if (!waitSafe(SERVO_TIME_MS)) return false;
  pusher.writeMicroseconds(SERVO_STOP);
  if (!waitSafe(SERVO_PAUSE_MS)) return false;
  pusher.writeMicroseconds(backwardSpeed);
  if (!waitSafe(SERVO_TIME_MS)) return false;
  pusher.writeMicroseconds(SERVO_STOP);
  if (!waitSafe(200)) return false;
  return true;
}
bool rampMotor(unsigned int duration, bool rise) {
  if (duration == 0) {
    analogWrite(DEAL_EN, rise ? DEAL_PWM : 0);
    return !cancelled();
  }
  unsigned long start = millis();
  while (millis() - start < duration) {
    if (cancelled()) return false;
    float x = float(millis() - start) / duration;
    float power;
    if (rise) {
      power = (exp(K_RISE * x) - 1.0) / (exp(K_RISE) - 1.0);
    } else {
      power = (exp(-K_FALL * x) - exp(-K_FALL)) / (1.0 - exp(-K_FALL));
    }
    int pwm = constrain(int(DEAL_PWM * power + 0.5), 0, DEAL_PWM);
    analogWrite(DEAL_EN, pwm);
    delay(1);
  }
  analogWrite(DEAL_EN, rise ? DEAL_PWM : 0);
  return !cancelled();
}
bool dealCard() {
  if (cancelled()) return false;
  analogWrite(DEAL_EN, 0);
  digitalWrite(DEAL_IN1, DEAL_REVERSE ? LOW : HIGH);
  digitalWrite(DEAL_IN2, DEAL_REVERSE ? HIGH : LOW);
  if (!rampMotor(RISE_MS, true)) return false;
  analogWrite(DEAL_EN, DEAL_PWM);
  if (!waitSafe(HOLD_MS)) return false;
  if (!rampMotor(FALL_MS, false)) return false;
  analogWrite(DEAL_EN, 0);
  digitalWrite(DEAL_IN1, LOW);
  digitalWrite(DEAL_IN2, LOW);
  analogWrite(DEAL_EN, 255);
  if (!waitSafe(BRAKE_MS)) return false;
  analogWrite(DEAL_EN, 0);
  return true;
}
long mmToSteps(unsigned int mm) {
  return long(mm * STEPS_PER_MM + 0.5f);
}
void setTravelDirection(bool forward) {
  digitalWrite(STEP_DIR, forward ? FORWARD_DIR_LEVEL : !FORWARD_DIR_LEVEL);
  delayMicroseconds(10);
}
void stepOnce(unsigned int intervalUs) {
  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(4);
  digitalWrite(STEP_PIN, LOW);
  delayMicroseconds(intervalUs - 4);
}
bool moveToMm(unsigned int mm) {
  if (mm > TRAVEL_MM || cancelled()) return false;
  digitalWrite(STEP_EN, LOW);
  long delta = mmToSteps(mm) - positionSteps;
  long count = labs(delta);
  setTravelDirection(delta > 0);
  for (long step = 0; step < count; step++) {
    if (cancelled()) return false;
    long ramp = min(MOVE_RAMP_STEPS, min(step, count - step - 1));
    unsigned int interval = MOVE_SLOW_US -
        (MOVE_SLOW_US - MOVE_FAST_US) * ramp / MOVE_RAMP_STEPS;
    stepOnce(interval);
    positionSteps += delta > 0 ? 1 : -1;
  }
  return waitSafe(POSITION_SETTLE_MS);
}
bool dealAt(unsigned int positionMm) {
  return moveToMm(positionMm) && dealCard() && waitSafe(CARD_PAUSE_MS);
}
bool dealCommunityCards(byte first, byte count) {
  for (byte card = first; card < first + count; card++) {
    if (!dealAt(BOARD_FIRST_MM + card * BOARD_PITCH_MM)) return false;
  }
  return true;
}
bool dealPreflop() {
  screen(3333);
  for (byte cardRound = 0; cardRound < CARDS_PER_PLAYER; cardRound++) {
    for (byte player = 0; player < players; player++) {
      if (!dealAt(PLAYER_FIRST_MM + player * PLAYER_PITCH_MM)) return false;
    }
  }
  return true;
}
void startGame() {
  if (players == 0) return;
  busy = true;
  aborted = false;
  stopMotors();
  bool success = shuffleCards() && waitSafe(500) &&
      transferCards() && waitSafe(500) && dealPreflop();
  if (!finishOperation(success)) return;
  stage = WAIT_FLOP;
  showStage();
}
void dealFlop() {
  busy = true; aborted = false;
  screen(3000);
  bool success = dealCommunityCards(0, 3);
  if (!finishOperation(success)) return;
  stage = WAIT_TURN;
  showStage();
}
void dealTurn() {
  busy = true; aborted = false;
  screen(4000);
  bool success = dealCommunityCards(3, 1);
  if (!finishOperation(success)) return;
  stage = WAIT_RIVER;
  showStage();
}
void dealRiver() {
  busy = true; aborted = false;
  screen(5000);
  bool success = dealCommunityCards(4, 1);
  if (!finishOperation(success)) return;
  stage = GAME_FINISHED;
  showStage();
}
void handleButton(unsigned long held) {
  switch (stage) {
    case SELECT_PLAYERS:
      if (held >= LONG_PRESS_MS) {
        if (players > 0) startGame();
      } else {
        players++;
        if (players > MAX_PLAYERS) players = 0;
        menu();
      }
      break;
    case WAIT_FLOP: dealFlop(); break;
    case WAIT_TURN: dealTurn(); break;
    case WAIT_RIVER: dealRiver(); break;
    case GAME_FINISHED:
      players = 0;
      stage = SELECT_PLAYERS;
      menu();
      break;
  }
}
void setup() {
  digitalWrite(STEP_EN, HIGH);
  pinMode(STEP_EN, OUTPUT);
  const byte outputs[] = { DEAL_EN, DEAL_IN1, DEAL_IN2, SH_A, SH_B, SH_IN1, SH_IN2, SH_IN3, SH_IN4, STEP_PIN, STEP_DIR };
  for (byte i = 0; i < sizeof(outputs); i++) {
    digitalWrite(outputs[i], LOW);
    pinMode(outputs[i], OUTPUT);
  }
  pinMode(BUTTON, INPUT);
  stopMotors();
  display.setBrightness(4);
  // The carriage position at power-up is the origin.
  menu();
}
void loop() {
  if (digitalRead(BUTTON) == HIGH) {
    delay(30);
    if (digitalRead(BUTTON) != HIGH) return;
    unsigned long start = millis();
    while (digitalRead(BUTTON) == HIGH) delay(5);
    unsigned long held = millis() - start;
    delay(50);
    if (digitalRead(BUTTON) == LOW) handleButton(held);
  }
}
