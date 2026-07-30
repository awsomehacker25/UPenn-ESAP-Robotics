// Bass conductor board - plays note sequence, controls pluck motors, sends fret commands to fretting board
//
// Note data is stored as four parallel arrays matching the MIDI export format:
// Pitch, Start (ms), Duration (ms), Velocity - same column order as the
// "../music/Thunder3a.mid Bass" export. Start/Duration are already in
// milliseconds in this export, so they are used directly with no conversion.
// Velocity is stored but not used in playback logic (ignored per spec).
//
// UPDATED: added G fret3 (A#2/Bb2) and D fret4 (F#2/Gb2) - these route to the
// two new servos (indices 10 and 11) on the fretting board.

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

int m1RestPosition = 100;
int m1TargetPosition = 400;

int m2RestPosition = -100;
int m2TargetPosition = -400;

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
  // D fret 2 temporarily disabled - buzzy, notes reroute to G fret 9 via octave shift
  if (stringName == 'D') return (fret == 3 || fret == 4 || fret == 5 || fret == 7 || fret == 9);
  return (fret == 2 || fret == 3 || fret == 4 || fret == 5 || fret == 7 || fret == 9);
}

int getServoIndex(char stringName, int fret) {
  if (fret == 0) return -1;
  if (stringName == 'D') {
    switch (fret) {
      case 2: return 9;
      case 3: return 7;
      case 4: return 11;   // new: D fret4 (F#2/Gb2)
      case 5: return 5;
      case 7: return 3;
      case 9: return 1;
      default: return -1;
    }
  } else {
    switch (fret) {
      case 2: return 8;
      case 3: return 10;   // new: G fret3 (A#2/Bb2)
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

// --- Song data: Thunder3a.mid, Bass track ---
// Pitch, Start (ms), Duration (ms), Velocity - Start/Duration used directly (already ms)
const int NUM_CSV_ROWS = 330;

int csvPitch[NUM_CSV_ROWS] = {
  48, 48, 41, 41, 48, 48, 41, 41, 36, 36,
  36, 36, 36, 36, 36, 36, 36, 36, 36, 36,
  36, 36, 36, 36, 33, 33, 33, 33, 33, 33,
  33, 33, 29, 29, 29, 29, 29, 29, 29, 29,
  36, 36, 36, 36, 36, 36, 36, 36, 36, 36,
  36, 36, 36, 36, 36, 36, 33, 33, 33, 33,
  33, 33, 33, 33, 29, 29, 29, 29, 29, 29,
  48, 48, 48, 48, 41, 41, 48, 48, 41, 41,
  36, 36, 36, 36, 36, 36, 36, 36, 36, 36,
  36, 36, 36, 36, 36, 36, 33, 33, 33, 33,
  33, 33, 33, 33, 29, 29, 29, 29, 29, 29,
  29, 29, 36, 36, 36, 36, 36, 36, 36, 36,
  36, 36, 36, 36, 36, 36, 36, 36, 33, 33,
  33, 33, 33, 33, 33, 33, 29, 29, 29, 29,
  29, 29, 28, 28, 28, 28, 28, 28, 28, 28,
  35, 31, 31, 31, 31, 31, 31, 31, 38, 38,
  38, 38, 38, 38, 38, 38, 50, 38, 38, 38,
  38, 38, 38, 38, 28, 28, 28, 28, 28, 28,
  28, 28, 35, 31, 31, 31, 31, 31, 31, 31,
  38, 38, 38, 38, 38, 38, 38, 38, 50, 38,
  38, 38, 38, 38, 38, 38, 36, 36, 36, 36,
  36, 36, 36, 36, 36, 36, 36, 36, 36, 36,
  36, 36, 33, 33, 33, 33, 33, 33, 33, 33,
  29, 29, 29, 29, 29, 29, 29, 29, 36, 36,
  36, 36, 36, 36, 36, 36, 36, 36, 36, 36,
  36, 36, 36, 36, 33, 33, 33, 33, 33, 33,
  33, 33, 29, 29, 29, 29, 29, 29, 36, 36,
  36, 36, 36, 36, 36, 36, 36, 36, 36, 36,
  36, 36, 36, 36, 33, 33, 33, 33, 33, 33,
  33, 33, 29, 29, 29, 29, 29, 29, 29, 29,
  36, 36, 36, 36, 36, 36, 36, 36, 36, 36,
  36, 36, 36, 36, 36, 36, 33, 33, 33, 33,
  33, 33, 33, 33, 29, 29, 29, 29, 29, 29
};

unsigned long csvStartMs[NUM_CSV_ROWS] = {
  1429, 4286, 7143, 10000, 12857, 15714, 18571, 21429, 24286, 24821,
  25000, 25357, 25893, 26071, 26429, 26786, 27143, 27679, 27857, 28214,
  28750, 28929, 29286, 29643, 30000, 30536, 30714, 31071, 31607, 31786,
  32143, 32500, 32857, 33393, 33571, 33929, 34464, 34643, 35000, 35357,
  35714, 36250, 36429, 36786, 37321, 37500, 37857, 38214, 38571, 39107,
  39286, 39643, 40179, 40357, 40714, 41071, 41429, 41964, 42143, 42500,
  43036, 43214, 43571, 43929, 44286, 44821, 45000, 45357, 45893, 46071,
  47500, 50000, 53214, 55714, 58571, 61429, 64286, 67143, 70000, 72857,
  75714, 76250, 76429, 76786, 77321, 77500, 77857, 78214, 78571, 79107,
  79286, 79643, 80179, 80357, 80714, 81071, 81429, 81964, 82143, 82500,
  83036, 83214, 83571, 83929, 84286, 84821, 85000, 85357, 85893, 86071,
  86429, 86786, 87143, 87679, 87857, 88214, 88750, 88929, 89286, 89643,
  90000, 90536, 90714, 91071, 91607, 91786, 92143, 92500, 92857, 93393,
  93571, 93929, 94464, 94643, 95000, 95357, 95714, 96250, 96429, 96786,
  97321, 97500, 98571, 99107, 99286, 99643, 100179, 100357, 100714, 101071,
  101250, 101429, 101964, 102143, 102500, 103036, 103214, 103571, 104286, 104821,
  105000, 105357, 105893, 106071, 106429, 106786, 106964, 107143, 107679, 107857,
  108214, 108750, 108929, 109286, 110000, 110536, 110714, 111071, 111607, 111786,
  112143, 112500, 112679, 112857, 113393, 113571, 113929, 114464, 114643, 115000,
  115714, 116250, 116429, 116786, 117321, 117500, 117857, 118214, 118393, 118571,
  119107, 119286, 119643, 120179, 120357, 120714, 127143, 127679, 127857, 128214,
  128750, 128929, 129286, 129643, 130000, 130536, 130714, 131071, 131607, 131786,
  132143, 132500, 132857, 133393, 133571, 133929, 134464, 134643, 135000, 135357,
  135714, 136250, 136429, 136786, 137321, 137500, 137857, 138214, 138571, 139107,
  139286, 139643, 140179, 140357, 140714, 141071, 141429, 141964, 142143, 142500,
  143036, 143214, 143571, 143929, 144286, 144821, 145000, 145357, 145893, 146071,
  146429, 146786, 147143, 147679, 147857, 148214, 148750, 148929, 150000, 150536,
  150714, 151071, 151607, 151786, 152143, 152500, 152857, 153393, 153571, 153929,
  154464, 154643, 155000, 155357, 155714, 156250, 156429, 156786, 157321, 157500,
  157857, 158214, 158571, 159107, 159286, 159643, 160179, 160357, 160714, 161071,
  161429, 161964, 162143, 162500, 163036, 163214, 163571, 163929, 164286, 164821,
  165000, 165357, 165893, 166071, 166429, 166786, 167143, 167679, 167857, 168214,
  168750, 168929, 169286, 169643, 170000, 170536, 170714, 171071, 171607, 171786
};

unsigned long csvDurationMs[NUM_CSV_ROWS] = {
  2856, 2856, 2856, 2856, 2856, 2856, 2856, 2856, 535, 178,
  356, 535, 178, 356, 356, 356, 535, 178, 356, 535,
  178, 356, 356, 356, 535, 178, 356, 535, 178, 356,
  356, 356, 535, 178, 356, 535, 178, 356, 356, 356,
  535, 178, 356, 535, 178, 356, 356, 356, 535, 178,
  356, 535, 178, 356, 356, 356, 535, 178, 356, 535,
  178, 356, 356, 356, 535, 178, 356, 535, 178, 714,
  2499, 3214, 2499, 2856, 2856, 2856, 2856, 2856, 2856, 2142,
  535, 178, 356, 535, 178, 356, 356, 356, 535, 178,
  356, 535, 178, 356, 356, 356, 535, 178, 356, 535,
  178, 356, 356, 356, 535, 178, 356, 535, 178, 356,
  356, 356, 535, 178, 356, 535, 178, 356, 356, 356,
  535, 178, 356, 535, 178, 356, 356, 356, 535, 178,
  356, 535, 178, 356, 356, 356, 535, 178, 356, 535,
  178, 1071, 535, 178, 356, 535, 178, 356, 356, 178,
  178, 535, 178, 356, 535, 178, 356, 714, 535, 178,
  356, 535, 178, 356, 356, 178, 178, 535, 178, 356,
  535, 178, 356, 714, 535, 178, 356, 535, 178, 356,
  356, 178, 178, 535, 178, 356, 535, 178, 356, 714,
  535, 178, 356, 535, 178, 356, 356, 178, 178, 535,
  178, 356, 535, 178, 356, 714, 535, 178, 356, 535,
  178, 356, 356, 356, 535, 178, 356, 535, 178, 356,
  356, 356, 535, 178, 356, 535, 178, 356, 356, 356,
  535, 178, 356, 535, 178, 356, 356, 356, 535, 178,
  356, 535, 178, 356, 356, 356, 535, 178, 356, 535,
  178, 356, 356, 356, 535, 178, 356, 535, 178, 356,
  356, 356, 535, 178, 356, 535, 178, 1071, 535, 178,
  356, 535, 178, 356, 356, 356, 535, 178, 356, 535,
  178, 356, 356, 356, 535, 178, 356, 535, 178, 356,
  356, 356, 535, 178, 356, 535, 178, 356, 356, 356,
  535, 178, 356, 535, 178, 356, 356, 356, 535, 178,
  356, 535, 178, 356, 356, 356, 535, 178, 356, 535,
  178, 356, 356, 356, 535, 178, 356, 535, 178, 1071
};

int csvVelocity[NUM_CSV_ROWS] = {
  81, 80, 80, 81, 81, 81, 81, 80, 102, 106,
  93, 109, 106, 109, 109, 109, 103, 107, 92, 108,
  107, 109, 109, 109, 102, 107, 93, 108, 107, 109,
  109, 108, 102, 106, 92, 108, 106, 108, 108, 109,
  103, 107, 93, 109, 107, 109, 109, 109, 103, 107,
  93, 109, 107, 109, 109, 109, 103, 106, 92, 109,
  107, 109, 109, 108, 102, 106, 93, 109, 106, 109,
  85, 85, 85, 85, 84, 84, 85, 85, 85, 85,
  102, 107, 93, 108, 107, 109, 109, 108, 102, 106,
  92, 108, 106, 108, 108, 109, 103, 107, 93, 109,
  107, 109, 109, 109, 103, 107, 93, 109, 107, 109,
  109, 109, 103, 106, 92, 109, 107, 109, 109, 108,
  102, 106, 93, 109, 106, 109, 109, 109, 103, 107,
  92, 108, 107, 109, 109, 109, 102, 107, 93, 108,
  107, 109, 103, 106, 92, 108, 106, 108, 108, 108,
  106, 103, 107, 93, 109, 107, 109, 109, 103, 107,
  93, 109, 107, 109, 109, 109, 107, 103, 107, 92,
  108, 107, 109, 109, 103, 106, 92, 108, 107, 109,
  108, 109, 107, 103, 107, 93, 108, 106, 109, 109,
  103, 107, 92, 109, 107, 108, 109, 109, 107, 102,
  106, 92, 108, 106, 108, 108, 102, 107, 93, 109,
  107, 109, 109, 109, 103, 107, 93, 109, 107, 109,
  109, 109, 103, 107, 93, 108, 106, 109, 109, 109,
  103, 106, 92, 108, 107, 109, 108, 109, 103, 107,
  93, 109, 106, 108, 109, 109, 103, 107, 92, 109,
  107, 108, 109, 109, 103, 106, 92, 108, 106, 108,
  108, 108, 102, 107, 93, 109, 107, 109, 103, 107,
  93, 109, 107, 109, 109, 109, 103, 107, 93, 109,
  107, 108, 108, 109, 103, 107, 93, 108, 106, 108,
  109, 109, 102, 107, 93, 109, 107, 109, 108, 108,
  103, 107, 93, 109, 106, 109, 109, 108, 103, 107,
  93, 108, 106, 108, 108, 108, 102, 106, 92, 109,
  107, 109, 109, 109, 103, 107, 93, 109, 107, 109
};

enum EventType { EVT_FRET_DOWN, EVT_PLUCK, EVT_FRET_UP };

struct Event {
  unsigned long timeMs;
  EventType type;
  char stringName;
  int servoIndex;
};

const int MAX_EVENTS = 1000;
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

  // Tracks the currently-held servo for each string, so we only move the
  // fret when it actually changes - consecutive notes on the same fret
  // just stay pressed through the transition.
  int lastGServo = -2;   // -2 = nothing held yet, -1 = open string, 0-11 = servo index
  int lastDServo = -2;

  for (int row = 0; row < NUM_CSV_ROWS; row++) {
    int midiNote = csvPitch[row];
    unsigned long startMs = csvStartMs[row];
    unsigned long endMs = startMs + csvDurationMs[row];
    // csvVelocity[row] intentionally unused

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
    // else: same fret as the previous note on this string - stays down, no fret event

    eventQueue[numEvents++] = { startMs, EVT_PLUCK, stringName, servoIndex };
  }

  // Release whichever frets are still held after the last note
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

  Serial.println("Conductor ready. Type 'p' to play Thunder.");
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
