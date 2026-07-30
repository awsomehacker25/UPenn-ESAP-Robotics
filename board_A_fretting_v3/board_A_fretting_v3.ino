// FRETTING BOARD v3 - custom software PWM via one hardware timer (esp_timer)
// No external servo library needed - bypasses the 8-channel LEDC limit.
//
// Accepts commands from the conductor board (Board B) over UART, AND from
// this board's own USB Serial Monitor for standalone testing:
//   "F<index>D\n" = press servo <index> down (fret)
//   "F<index>U\n" = release servo <index> back to rest
// UART commands get an "OK\n" reply; local USB commands just print feedback.

#include "esp_timer.h"

const int NUM_SERVOS = 12;

// Wiring order - index lines up with the fret map below
// 0 = G fret9 (E3)     1 = D fret9 (B2)
// 2 = G fret7 (D3)     3 = D fret7 (A2)
// 4 = G fret5 (C3)     5 = D fret5 (G2)
// 6 = G fret4 (B2)     7 = D fret3 (F2)
// 8 = G fret2 (A2)     9 = D fret2 (E2)
// 10 = G fret3 (A#2/Bb2)   11 = D fret4 (F#2/Gb2)   <-- new
int servoPins[NUM_SERVOS] = {4, 5, 6, 7, 15, 1, 2, 42, 16, 17, 39, 40};

const int TICK_US = 50;              // timer resolution - smaller = finer angle precision
const int FRAME_US = 20000;          // 20ms servo refresh frame (50Hz)
const int TICKS_PER_FRAME = FRAME_US / TICK_US;

int minPulseUs = 500;
int maxPulseUs = 2400;

// Per-servo tuned angles - fill each one in individually as you test.
// New servos 10/11 start at placeholder 0 - tune these before use.
int restAngle[NUM_SERVOS] = {
  /* 0: G fret9 (E3)        */ 160,
  /* 1: D fret9 (B2)        */ 20,
  /* 2: G fret7 (D3)        */ 160,
  /* 3: D fret7 (A2)        */ 30,
  /* 4: G fret5 (C3)        */ 160,
  /* 5: D fret5 (G2)        */ 20,
  /* 6: G fret4 (B2)        */ 170,
  /* 7: D fret3 (F2)        */ 20,
  /* 8: G fret2 (A2)        */ 120,
  /* 9: D fret2 (E2)        */ 20,
  /* 10: G fret3 (A#2/Bb2)  */ 120,
  /* 11: D fret4 (F#2/Gb2)  */ 20
};

int fretAngle[NUM_SERVOS] = {
  /* 0: G fret9 (E3)        */ 190,
  /* 1: D fret9 (B2)        */ -10,
  /* 2: G fret7 (D3)        */ 190,
  /* 3: D fret7 (A2)        */ -10,
  /* 4: G fret5 (C3)        */ 200,
  /* 5: D fret5 (G2)        */ -10,
  /* 6: G fret4 (B2)        */ 200,
  /* 7: D fret3 (F2)        */ -10,
  /* 8: G fret2 (A2)        */ 190,
  /* 9: D fret2 (E2)        */ -5,
  /* 10: G fret3 (A#2/Bb2)  */ 155,
  /* 11: D fret4 (F#2/Gb2)  */ -5
};

bool servoAtRest[NUM_SERVOS];

// Shared between the timer ISR and the main program - must be volatile
volatile uint16_t compareTicks[NUM_SERVOS];
volatile uint16_t frameCounter = 0;

esp_timer_handle_t servoTimer;

// UART link to the conductor/motor board
const int RXD1 = 38;
const int TXD1 = 37;

// Runs every TICK_US - sets all pins high at the start of the frame,
// then drops each pin low individually once its pulse width has elapsed.
void IRAM_ATTR onServoTick(void* arg) {
  if (frameCounter == 0) {
    for (int i = 0; i < NUM_SERVOS; i++) {
      digitalWrite(servoPins[i], HIGH);
    }
  }

  for (int i = 0; i < NUM_SERVOS; i++) {
    if (frameCounter == compareTicks[i]) {
      digitalWrite(servoPins[i], LOW);
    }
  }

  frameCounter++;
  if (frameCounter >= TICKS_PER_FRAME) {
    frameCounter = 0;
  }
}

void setServoAngle(int index, int angle) {
  int pulseUs = map(angle, 0, 180, minPulseUs, maxPulseUs);
  compareTicks[index] = pulseUs / TICK_US;
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(115200, SERIAL_8N1, RXD1, TXD1);

  for (int i = 0; i < NUM_SERVOS; i++) {
    pinMode(servoPins[i], OUTPUT);
    digitalWrite(servoPins[i], LOW);
    setServoAngle(i, restAngle[i]);
    servoAtRest[i] = true;
  }

  esp_timer_create_args_t timerArgs = {
    .callback = &onServoTick,
    .arg = NULL,
    .dispatch_method = ESP_TIMER_TASK,
    .name = "servo_tick"
  };

  esp_timer_create(&timerArgs, &servoTimer);
  esp_timer_start_periodic(servoTimer, TICK_US);

  Serial.println("Fretting board ready.");
  Serial.println("Type F<index>D or F<index>U directly here to test a servo, e.g. F0D then F0U.");
}

void handleCommand(String cmd, bool replyOverUart) {
  cmd.trim();
  if (cmd.length() < 3 || cmd.charAt(0) != 'F') {
    Serial.println("Bad command format. Use F<index>D or F<index>U, e.g. F0D");
    return;
  }

  char action = cmd.charAt(cmd.length() - 1);
  String indexStr = cmd.substring(1, cmd.length() - 1);
  int index = indexStr.toInt();

  if (index < 0 || index >= NUM_SERVOS) {
    Serial.print("Invalid servo index: ");
    Serial.println(index);
    return;
  }

  if (action == 'D') {
    setServoAngle(index, fretAngle[index]);
    servoAtRest[index] = false;
    Serial.print("Servo ");
    Serial.print(index);
    Serial.print(" -> fret (down), angle=");
    Serial.println(fretAngle[index]);
  } else if (action == 'U') {
    setServoAngle(index, restAngle[index]);
    servoAtRest[index] = true;
    Serial.print("Servo ");
    Serial.print(index);
    Serial.print(" -> rest (up), angle=");
    Serial.println(restAngle[index]);
  } else {
    Serial.println("Bad action - must end in D or U.");
    return;
  }

  if (replyOverUart) {
    Serial1.println("OK");
  }
}

void loop() {
  // Commands from the conductor board (Board B) over the wired UART link
  if (Serial1.available()) {
    String cmd = Serial1.readStringUntil('\n');
    handleCommand(cmd, true);
  }

  // Commands typed directly into this board's own USB Serial Monitor - for
  // testing individual servos while wiring, before Board B is connected.
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    handleCommand(cmd, false);
  }
}
