// Bass conductor board - plays note sequence, controls pluck motors, sends fret commands to fretting board
//
// UPDATED to match the official GetNote_UDP.ino connection pattern:
//   Stage 1: connect to the "fetch" network (GL-MT300N-V2-4e0) and download
//            this instrument's part via MidiData::fetchByTrackName().
//   Stage 2: reconnect to the "performance" network (TP-Link_8A8C) with a
//            static IP, then start listening for UDP sync commands.
//
// UDP sync commands:
//   'T' = sync test - fire ONE pluck exactly SYNC_TEST_DELAY_MS after T is
//         received. We measured our own mechanical delay at ~150ms, so we
//         fire the command at 850ms (not 1000ms) so the ACTUAL SOUND lands
//         at 1.000s after T was sent.
//   'G' = go - start playing the full loaded song immediately.
//
// *** FILL THESE IN / CONFIRM BEFORE UPLOADING ***
const char* FETCH_SSID = "GL-MT300N-V2-4e0";
const char* FETCH_PASSWORD = "goodlife";
const char* MIDI_SERVER_IP = "192.168.8.173";
const uint16_t MIDI_SERVER_PORT = 5000;
const char* SONG_NAME = "Song.mid";     // staff renames whichever song is loaded to this
const char* TRACK_NAME = "Bass";

const char* UDP_SSID = "TP-Link_8A8C";
const char* UDP_PASSWORD = "12488674";
IPAddress MY_IP(192, 168, 0, 59);        // <-- your team's assigned IP (3rd octet must be 0)
IPAddress GATEWAY_IP(192, 168, 1, 1);
IPAddress SUBNET_MASK(255, 255, 255, 0);
const unsigned int UDP_LISTEN_PORT = 2808;

// Our measured mechanical delay - change this whenever you retest, and the
// wait time below is computed automatically so the SOUND still lands at
// exactly 1.000s after 'T' is received.
unsigned long localDelayMs = 150;

#include <WiFi.h>
#include <WiFiUdp.h>
#include "midiData.h"

MidiData midi(MIDI_SERVER_IP, MIDI_SERVER_PORT);
WiFiUDP Udp;
char packetBuffer[255];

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
      case 4: return 11;
      case 5: return 5;
      case 7: return 3;
      case 9: return 1;
      default: return -1;
    }
  } else {
    switch (fret) {
      case 2: return 8;
      case 3: return 10;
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

enum EventType : uint8_t { EVT_FRET_DOWN, EVT_PLUCK, EVT_FRET_UP };

struct Event {
  uint32_t timeMs;
  EventType type;
  char stringName;
  int8_t servoIndex;   // range is -1 to 11, fits comfortably
};

const int MAX_EVENTS = 3500;   // covers your largest known song (Moondance, ~2200 events) with margin
Event eventQueue[MAX_EVENTS];
int numEvents = 0;
int nextEventIndex = 0;

bool isPlaying = false;
unsigned long playbackStartMs = 0;
const int FRET_LEAD_MS = 30;

// --- Sync test ('T') state ---
bool syncTestPending = false;
unsigned long syncTestFireAtMs = 0;

// --- Go ('G') delayed start state ---
bool pendingStart = false;
unsigned long startFireAtMs = 0;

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

// Builds the sorted event queue directly from midi.getNote()/getNoteCount()
void buildEventQueue() {
  numEvents = 0;
  nextEventIndex = 0;

  // Tracks the currently-held servo for each string, plus when that string's
  // last note actually ended - so we can tell "still repeating soon" apart
  // from "idle for a while, release it to save current."
  int lastGServo = -2;
  int lastDServo = -2;
  unsigned long lastGEndMs = 0;
  unsigned long lastDEndMs = 0;

  // If a string would otherwise sit idle-but-fretted longer than this, release
  // the fret now and re-press it later instead of holding current the whole time.
  const unsigned long HOLD_TIMEOUT_MS = 800;

  size_t total = midi.getNoteCount();

  for (size_t row = 0; row < total; row++) {
    const NoteEvent* note = midi.getNote(row);
    int midiNote = note->pitch;
    unsigned long startMs = note->startTimeMs;
    unsigned long endMs = startMs + note->durationMs;
    // velocity intentionally unused

    char stringName;
    int fret;
    if (!mapMidiNoteToStringFret(midiNote, stringName, fret)) {
      Serial.print("Skipping unplayable note: ");
      Serial.println(midiNote);
      continue;
    }

    int servoIndex = getServoIndex(stringName, fret);
    int &lastServo = (stringName == 'G') ? lastGServo : lastDServo;
    unsigned long &lastEndMs = (stringName == 'G') ? lastGEndMs : lastDEndMs;

    if (numEvents + 3 > MAX_EVENTS) break;

    unsigned long fretDownMs = (startMs > (unsigned long)FRET_LEAD_MS) ? startMs - FRET_LEAD_MS : 0;

    bool sameFretAsBefore = (servoIndex == lastServo);
    unsigned long idleGapMs = (startMs > lastEndMs) ? (startMs - lastEndMs) : 0;

    // Re-press if: different fret than last time, OR same fret but it's been
    // idle longer than HOLD_TIMEOUT_MS (release-and-reacquire instead of
    // holding current the whole idle stretch).
    bool needsNewPress = (!sameFretAsBefore) || (idleGapMs > HOLD_TIMEOUT_MS);

    if (needsNewPress) {
      if (lastServo >= 0) {
        eventQueue[numEvents++] = { fretDownMs, EVT_FRET_UP, stringName, lastServo };
      }
      if (servoIndex >= 0) {
        eventQueue[numEvents++] = { fretDownMs, EVT_FRET_DOWN, stringName, servoIndex };
      }
      lastServo = servoIndex;
    }
    // else: same fret, close enough together - stays down, no fret event

    eventQueue[numEvents++] = { startMs, EVT_PLUCK, stringName, servoIndex };
    lastEndMs = endMs;
  }

  if (total > 0) {
    const NoteEvent* lastNote = midi.getNote(total - 1);
    unsigned long lastMs = lastNote->startTimeMs + lastNote->durationMs;
    if (lastGServo >= 0) eventQueue[numEvents++] = { lastMs, EVT_FRET_UP, 'G', lastGServo };
    if (lastDServo >= 0) eventQueue[numEvents++] = { lastMs, EVT_FRET_UP, 'D', lastDServo };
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

// Returns 0 = nothing, 1 = 'T' sync test, 2 = 'G' go
int checkUDP() {
  int packetSize = Udp.parsePacket();
  if (packetSize) {
    int len = Udp.read(packetBuffer, 255);
    if (len > 0) packetBuffer[len] = 0;
    Serial.printf("UDP received: %s\n", packetBuffer);
    if (packetBuffer[0] == 'T') return 1;
    if (packetBuffer[0] == 'G') return 2;
  }
  return 0;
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

  // --- Stage 1: connect to fetch network and download this instrument's part ---
  WiFi.begin(FETCH_SSID, FETCH_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) {
    Serial.print(".");
    delay(500);
  }
  Serial.printf("Trying %s:%d\n", MIDI_SERVER_IP, MIDI_SERVER_PORT);
  midi.fetchByTrackName(SONG_NAME, TRACK_NAME);
  midi.printSummary();

  buildEventQueue();

  // --- Stage 2: reconnect to the performance network for UDP sync ---
  WiFi.begin(UDP_SSID, UDP_PASSWORD);
  WiFi.config(MY_IP, GATEWAY_IP, SUBNET_MASK);
  while (WiFi.status() != WL_CONNECTED) {
    Serial.print(".");
    delay(500);
  }
  Serial.println("\nWiFi connected.");
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());

  Udp.begin(UDP_LISTEN_PORT);
  Serial.print("Listening on UDP port ");
  Serial.println(UDP_LISTEN_PORT);

  Serial.println("Conductor ready. Waiting for UDP 'T' (sync test) or 'G' (go).");
}

void loop() {
  int msg = checkUDP();

  if (msg == 1 && !syncTestPending) {
    syncTestPending = true;
    unsigned long waitMs = (localDelayMs < 1000) ? (1000 - localDelayMs) : 0;
    syncTestFireAtMs = millis() + waitMs;
    Serial.println("TEST - sync note scheduled");
  } else if (msg == 2 && !isPlaying && !pendingStart) {
    pendingStart = true;
    unsigned long waitMs = (localDelayMs < 1000) ? (1000 - localDelayMs) : 0;
    startFireAtMs = millis() + waitMs;
    Serial.println("START - playback scheduled");
  }

  if (syncTestPending && millis() >= syncTestFireAtMs) {
    syncTestPending = false;
    triggerPluck('G');
    Serial.println("Sync test note fired.");
  }

  if (pendingStart && millis() >= startFireAtMs) {
    pendingStart = false;
    isPlaying = true;
    playbackStartMs = millis();
    nextEventIndex = 0;
    Serial.println("Playback started (synced).");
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
