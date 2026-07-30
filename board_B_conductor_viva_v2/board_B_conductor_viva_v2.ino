// Bass conductor board - plays note sequence, controls pluck motors, sends fret commands to fretting board
//
// Note data is stored as four parallel arrays matching the MIDI export format:
// Pitch, Start (ms), Duration (ms), Velocity. Start/Duration are already in
// milliseconds in this export, so they are used directly with no conversion.
// Velocity is stored but not used in playback logic (ignored per spec).
//
// NOTE: pitches 42, 44, 46 in this song (part of the opening chromatic run)
// do not land on any wired fret even after octave shifting - they will be
// skipped automatically and printed to Serial as "Skipping unplayable note".

const int M1_IN1 = 8;
const int M1_IN2 = 9;
const int M1_ENABLE = 18;
const int M1_ENCODER_A = 16;
const int M1_ENCODER_B = 17;

const int M2_IN1 = 5;
const int M2_IN2 = 6;
const int M2_ENABLE = 4;
const int M2_ENCODER_A = 40;
const int M2_ENCODER_B = 41;

const int PWM_FREQ = 5000;
const int PWM_RES = 8;

volatile long m1EncoderCount = 0;
volatile int m1LastState = 0;
volatile long m2EncoderCount = 0;
volatile int m2LastState = 0;

int m1RestPosition = 0;
int m1TargetPosition = 500;

int m2RestPosition = 0;
int m2TargetPosition = -500;

int tolerance = 5;
int minDuty = 60;

float Kp = 1.5;
float Ki = 0.0;
float Kd = 0.3;

enum MotorState { M_IDLE, M_GOING_FORWARD, M_GOING_BACKWARD };
MotorState m1State = M_IDLE;
MotorState m2State = M_IDLE;

bool m1GoForwardNext = true;
bool m2GoForwardNext = true;

float m1Integral = 0, m2Integral = 0;
long m1LastError = 0, m2LastError = 0;
unsigned long m1LastTime = 0, m2LastTime = 0;

const int RXD1 = 38;
const int TXD1 = 37;

const int G_OPEN_MIDI = 43;
const int D_OPEN_MIDI = 38;

bool isFretAvailableForString(char stringName, int fret) {
  if (fret == 0) return true;

  // D fret 2 disabled
  if (stringName == 'D')
    return (fret == 3 || fret == 4 || fret == 5 || fret == 7 || fret == 9);

  return (fret == 2 || fret == 3 || fret == 4 || fret == 5 || fret == 7 || fret == 9);
}

int getServoIndex(char stringName, int fret) {
  if (fret == 0) return -1;

  if (stringName == 'D') {
    switch (fret) {
      case 2: return 9;
      case 3: return 7;
      case 4: return 11;   // New D fret 4
      case 5: return 5;
      case 7: return 3;
      case 9: return 1;
      default: return -1;
    }
  } else {
    switch (fret) {
      case 2: return 8;
      case 3: return 10;   // New G fret 3
      case 4: return 6;
      case 5: return 4;
      case 7: return 2;
      case 9: return 0;
      default: return -1;
    }
  }
}

bool mapMidiNoteToStringFret(int midiNote, char &outString, int &outFret) {
  int offsets[] = {0, -12, 12, -24, 24};
  for (int i = 0; i < 5; i++) {
    int note = midiNote + offsets[i];
    int fretG = note - G_OPEN_MIDI;
    if (fretG >= 0 && isFretAvailableForString('G', fretG)) {
      outString = 'G'; outFret = fretG; return true;
    }
    int fretD = note - D_OPEN_MIDI;
    if (fretD >= 0 && isFretAvailableForString('D', fretD)) {
      outString = 'D'; outFret = fretD; return true;
    }
  }
  return false;
}

// --- Song data ---
const int NUM_CSV_ROWS = 192;

int csvPitch[NUM_CSV_ROWS] = {
  48, 47, 46, 45, 44, 43, 42, 41, 43, 48,
  45, 41, 43, 48, 45, 41, 41, 41, 41, 43,
  43, 43, 43, 43, 48, 48, 48, 48, 45, 45,
  45, 45, 45, 41, 41, 41, 41, 43, 43, 43,
  43, 43, 48, 48, 48, 48, 45, 45, 45, 45,
  45, 41, 41, 41, 41, 43, 43, 43, 43, 43,
  48, 48, 48, 48, 45, 45, 45, 45, 45, 41,
  41, 41, 41, 43, 43, 43, 43, 43, 48, 48,
  48, 48, 45, 45, 45, 45, 45, 41, 41, 41,
  41, 43, 43, 43, 43, 43, 48, 48, 48, 48,
  45, 45, 45, 45, 45, 41, 41, 41, 41, 43,
  43, 43, 43, 43, 48, 48, 48, 48, 45, 45,
  45, 45, 45, 41, 43, 48, 45, 41, 43, 48,
  45, 41, 43, 41, 40, 45, 41, 43, 48, 45,
  41, 41, 41, 41, 45, 45, 45, 45, 45, 41,
  41, 41, 41, 45, 45, 45, 45, 45, 41, 41,
  41, 41, 45, 45, 45, 45, 45, 43, 43, 43,
  43, 43, 43, 43, 43, 41, 43, 48, 45, 41,
  43, 48, 45, 41, 43, 41, 40, 45, 41, 43,
  48, 45
};

unsigned long csvStartMs[NUM_CSV_ROWS] = {
  6462, 7077, 7128, 7180, 7231, 7282, 7334, 7385, 9231, 11077,
  12923, 14769, 16615, 18462, 20308, 49980, 50415, 50850, 51284, 51502,
  51936, 52371, 52589, 53023, 53458, 53893, 54328, 54763, 54980, 55415,
  55850, 56067, 56502, 56936, 57371, 57806, 58241, 58458, 58893, 59328,
  59545, 59980, 60415, 60850, 61284, 61719, 61936, 62371, 62806, 63023,
  63458, 63893, 64328, 64763, 65197, 65415, 65850, 66284, 66502, 66936,
  67371, 67806, 68241, 68676, 68893, 69328, 69763, 69980, 70415, 70850,
  71284, 71719, 72154, 72371, 72806, 73241, 73458, 73893, 74328, 74763,
  75197, 75632, 75850, 76284, 76719, 76936, 77371, 77806, 78241, 78676,
  79110, 79328, 79763, 80197, 80415, 80850, 81284, 81719, 82154, 82589,
  82806, 83241, 83676, 83893, 84328, 84763, 85197, 85632, 86067, 86284,
  86719, 87154, 87371, 87806, 88241, 88676, 89110, 89545, 89763, 90197,
  90632, 90850, 91284, 91719, 93241, 95197, 96719, 98676, 100197, 102154,
  103676, 105632, 107154, 108893, 109110, 110850, 112589, 114110, 116067, 117589,
  119545, 119980, 120415, 120850, 121067, 121502, 121937, 122154, 122589, 123023,
  123458, 123893, 124328, 124545, 124980, 125415, 125632, 126067, 126502, 126937,
  127371, 127806, 128023, 128458, 128893, 129110, 129545, 130197, 130632, 130850,
  131284, 131937, 132371, 132589, 133023, 147371, 148893, 150850, 152371, 154328,
  155850, 157806, 159328, 161284, 162806, 164545, 164763, 166502, 182154, 183893,
  185632, 187371
};

unsigned long csvDurationMs[NUM_CSV_ROWS] = {
  614, 50, 50, 50, 50, 50, 50, 1845, 1845, 1845,
  1845, 1845, 1845, 1845, 1845, 216, 216, 216, 108, 108,
  108, 108, 216, 216, 216, 216, 216, 108, 108, 108,
  108, 216, 216, 216, 216, 216, 108, 108, 108, 108,
  216, 216, 216, 216, 216, 108, 108, 108, 108, 216,
  216, 216, 216, 216, 108, 108, 108, 108, 216, 216,
  216, 216, 216, 108, 108, 108, 108, 216, 216, 216,
  216, 216, 108, 108, 108, 108, 216, 216, 216, 216,
  216, 108, 108, 108, 108, 216, 216, 216, 216, 216,
  108, 108, 108, 108, 216, 216, 216, 216, 216, 108,
  108, 108, 108, 216, 216, 216, 216, 216, 108, 108,
  108, 108, 216, 216, 216, 216, 216, 108, 108, 108,
  108, 216, 216, 1521, 1956, 1521, 1956, 1521, 1956, 1521,
  1956, 1521, 1738, 216, 1738, 1738, 1521, 1956, 1521, 1956,
  216, 216, 216, 108, 108, 108, 108, 216, 216, 216,
  216, 216, 108, 108, 108, 108, 216, 216, 216, 216,
  216, 108, 108, 108, 108, 216, 216, 108, 108, 216,
  216, 108, 108, 216, 216, 1521, 1956, 1521, 1956, 1521,
  1956, 1521, 1956, 1521, 1738, 216, 1738, 1738, 1738, 1738,
  1738, 3476
};

int csvVelocity[NUM_CSV_ROWS] = {
  80, 80, 80, 80, 80, 80, 80, 49, 65, 65,
  49, 49, 65, 65, 49, 96, 96, 96, 96, 96,
  96, 96, 96, 96, 96, 96, 96, 96, 96, 96,
  96, 96, 96, 96, 96, 96, 96, 96, 96, 96,
  96, 96, 96, 96, 96, 96, 96, 96, 96, 96,
  96, 80, 80, 80, 80, 80, 80, 80, 80, 80,
  80, 80, 80, 80, 80, 80, 80, 80, 80, 80,
  80, 80, 80, 80, 80, 80, 80, 80, 80, 80,
  80, 80, 80, 80, 80, 80, 80, 80, 80, 80,
  80, 80, 80, 80, 80, 80, 80, 80, 80, 80,
  80, 80, 80, 80, 80, 80, 80, 80, 80, 80,
  80, 80, 80, 80, 80, 80, 80, 80, 80, 80,
  80, 80, 80, 115, 115, 115, 115, 115, 115, 115,
  115, 115, 115, 96, 115, 96, 115, 115, 64, 64,
  80, 80, 80, 80, 80, 80, 80, 80, 80, 80,
  80, 80, 80, 80, 80, 80, 80, 80, 80, 80,
  80, 80, 80, 80, 80, 80, 80, 80, 80, 80,
  80, 80, 80, 80, 80, 115, 115, 115, 115, 115,
  115, 115, 115, 115, 115, 96, 115, 96, 49, 49,
  49, 49
};

enum EventType { EVT_FRET_DOWN, EVT_PLUCK, EVT_FRET_UP };

struct Event {
  unsigned long timeMs;
  EventType type;
  char stringName;
  int servoIndex;
};

const int MAX_EVENTS = 700;
Event eventQueue[MAX_EVENTS];
int numEvents = 0;
int nextEventIndex = 0;

bool isPlaying = false;
unsigned long playbackStartMs = 0;
const int FRET_LEAD_MS = 60;

void IRAM_ATTR m1EncoderISR() {
  int a = digitalRead(M1_ENCODER_A);
  int b = digitalRead(M1_ENCODER_B);
  int state = (a << 1) | b;
  int combined = (m1LastState << 2) | state;
  switch (combined) {
    case 0b0001: case 0b0111: case 0b1110: case 0b1000: m1EncoderCount++; break;
    case 0b0010: case 0b1011: case 0b1101: case 0b0100: m1EncoderCount--; break;
  }
  m1LastState = state;
}

void IRAM_ATTR m2EncoderISR() {
  int a = digitalRead(M2_ENCODER_A);
  int b = digitalRead(M2_ENCODER_B);
  int state = (a << 1) | b;
  int combined = (m2LastState << 2) | state;
  switch (combined) {
    case 0b0001: case 0b0111: case 0b1110: case 0b1000: m2EncoderCount++; break;
    case 0b0010: case 0b1011: case 0b1101: case 0b0100: m2EncoderCount--; break;
  }
  m2LastState = state;
}

void buildEventQueue() {
  numEvents = 0;
  nextEventIndex = 0;

  int lastGServo = -2;
  int lastDServo = -2;

  for (int row = 0; row < NUM_CSV_ROWS; row++) {
    int midiNote = csvPitch[row];
    unsigned long startMs = csvStartMs[row];
    unsigned long endMs = startMs + csvDurationMs[row];

    char stringName;
    int fret;
    if (!mapMidiNoteToStringFret(midiNote, stringName, fret)) {
      Serial.print("Skipping unplayable note: ");
      Serial.println(midiNote);
      continue;
    }

    int servoIndex = getServoIndex(stringName, fret);
    int &lastServo = (stringName == 'G') ? lastGServo : lastDServo;

    if (numEvents + 3 > MAX_EVENTS) break;

    unsigned long fretDownMs = (startMs > (unsigned long)FRET_LEAD_MS) ? startMs - FRET_LEAD_MS : 0;

    if (servoIndex != lastServo) {
      if (lastServo >= 0) {
        eventQueue[numEvents++] = { fretDownMs, EVT_FRET_UP, stringName, lastServo };
      }
      if (servoIndex >= 0) {
        eventQueue[numEvents++] = { fretDownMs, EVT_FRET_DOWN, stringName, servoIndex };
      }
      lastServo = servoIndex;
    }

    eventQueue[numEvents++] = { startMs, EVT_PLUCK, stringName, servoIndex };
  }

  if (lastGServo >= 0) {
    unsigned long lastMs = csvStartMs[NUM_CSV_ROWS - 1] + csvDurationMs[NUM_CSV_ROWS - 1];
    eventQueue[numEvents++] = { lastMs, EVT_FRET_UP, 'G', lastGServo };
  }
  if (lastDServo >= 0) {
    unsigned long lastMs = csvStartMs[NUM_CSV_ROWS - 1] + csvDurationMs[NUM_CSV_ROWS - 1];
    eventQueue[numEvents++] = { lastMs, EVT_FRET_UP, 'D', lastDServo };
  }

  for (int i = 1; i < numEvents; i++) {
    Event key = eventQueue[i];
    int j = i - 1;
    while (j >= 0 && eventQueue[j].timeMs > key.timeMs) {
      eventQueue[j + 1] = eventQueue[j];
      j--;
    }
    eventQueue[j + 1] = key;
  }

  Serial.print("Built "); Serial.print(numEvents); Serial.println(" scheduled events.");
}

void sendFretCommand(int servoIndex, char action) {
  Serial1.print("F");
  Serial1.print(servoIndex);
  Serial1.println(action);
}

void triggerPluck(char stringName) {
  if (stringName == 'G') {
    if (m1State != M_IDLE) return;
    m1Integral = 0;
    if (m1GoForwardNext) {
      m1LastError = m1TargetPosition - m1EncoderCount;
      m1State = M_GOING_FORWARD;
    } else {
      m1LastError = m1RestPosition - m1EncoderCount;
      m1State = M_GOING_BACKWARD;
    }
    m1LastTime = millis();
    m1GoForwardNext = !m1GoForwardNext;
  } else {
    if (m2State != M_IDLE) return;
    m2Integral = 0;
    if (m2GoForwardNext) {
      m2LastError = m2TargetPosition - m2EncoderCount;
      m2State = M_GOING_FORWARD;
    } else {
      m2LastError = m2RestPosition - m2EncoderCount;
      m2State = M_GOING_BACKWARD;
    }
    m2LastTime = millis();
    m2GoForwardNext = !m2GoForwardNext;
  }
}

bool pidStepToTarget(int in1, int in2, int enable, volatile long &count, long target,
                      float &integral, long &lastError, unsigned long &lastTime) {
  long error = target - count;
  if (abs(error) <= tolerance) {
    ledcWrite(enable, 0);
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    integral = 0;
    return true;
  }
  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  if (dt <= 0) dt = 0.001;
  integral += error * dt;
  float derivative = (error - lastError) / dt;
  float output = (Kp * error) + (Ki * integral) + (Kd * derivative);
  int duty = (int)constrain(abs(output), 0, 255);
  if (duty > 0 && duty < minDuty) duty = minDuty;
  if (output > 0) { digitalWrite(in1, HIGH); digitalWrite(in2, LOW); }
  else { digitalWrite(in1, LOW); digitalWrite(in2, HIGH); }
  ledcWrite(enable, duty);
  lastError = error;
  lastTime = now;
  return false;
}

void updateMotor(int in1, int in2, int enable, volatile long &count, MotorState &state,
                  float &integral, long &lastError, unsigned long &lastTime,
                  int restPosition, int targetPosition) {
  switch (state) {
    case M_IDLE:
      break;
    case M_GOING_FORWARD:
      if (pidStepToTarget(in1, in2, enable, count, targetPosition, integral, lastError, lastTime)) {
        state = M_IDLE;
      }
      break;
    case M_GOING_BACKWARD:
      if (pidStepToTarget(in1, in2, enable, count, restPosition, integral, lastError, lastTime)) {
        state = M_IDLE;
      }
      break;
  }
}

void setup() {
  pinMode(M1_IN1, OUTPUT); pinMode(M1_IN2, OUTPUT);
  ledcAttach(M1_ENABLE, PWM_FREQ, PWM_RES);
  pinMode(M1_ENCODER_A, INPUT_PULLUP); pinMode(M1_ENCODER_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(M1_ENCODER_A), m1EncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M1_ENCODER_B), m1EncoderISR, CHANGE);

  pinMode(M2_IN1, OUTPUT); pinMode(M2_IN2, OUTPUT);
  ledcAttach(M2_ENABLE, PWM_FREQ, PWM_RES);
  pinMode(M2_ENCODER_A, INPUT_PULLUP); pinMode(M2_ENCODER_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(M2_ENCODER_A), m2EncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M2_ENCODER_B), m2EncoderISR, CHANGE);

  Serial.begin(115200);
  Serial1.begin(115200, SERIAL_8N1, RXD1, TXD1);

  buildEventQueue();

  Serial.println("Conductor ready. Type 'p' to play.");
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'p' && !isPlaying) {
      isPlaying = true;
      playbackStartMs = millis();
      nextEventIndex = 0;
      Serial.println("Playback started.");
    }
  }

  if (isPlaying) {
    unsigned long elapsed = millis() - playbackStartMs;

    while (nextEventIndex < numEvents && eventQueue[nextEventIndex].timeMs <= elapsed) {
      Event &e = eventQueue[nextEventIndex];
      switch (e.type) {
        case EVT_FRET_DOWN: sendFretCommand(e.servoIndex, 'D'); break;
        case EVT_PLUCK: triggerPluck(e.stringName); break;
        case EVT_FRET_UP: sendFretCommand(e.servoIndex, 'U'); break;
      }
      nextEventIndex++;
    }

    if (nextEventIndex >= numEvents) {
      isPlaying = false;
      Serial.println("Playback finished.");
    }
  }

  updateMotor(M1_IN1, M1_IN2, M1_ENABLE, m1EncoderCount, m1State, m1Integral, m1LastError, m1LastTime, m1RestPosition, m1TargetPosition);
  updateMotor(M2_IN1, M2_IN2, M2_ENABLE, m2EncoderCount, m2State, m2Integral, m2LastError, m2LastTime, m2RestPosition, m2TargetPosition);
}
