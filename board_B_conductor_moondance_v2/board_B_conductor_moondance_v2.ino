// Bass conductor board - plays note sequence, controls pluck motors, sends fret commands to fretting board
//
// Note data is stored as four parallel arrays matching the MIDI export format:
// Pitch, Start (ms), Duration (ms), Velocity - same column order as the
// exported MIDI. Start/Duration are already in milliseconds in this export,
// so they are used directly with no conversion. Velocity is stored but not
// used in playback logic (ignored per spec).
//
// SONG: Moondance - 18 unique notes, 737 total events.
// UPDATED: added G fret3 (A#2/Bb2) and D fret4 (F#2/Gb2) - these were two of
// the four previously-unplayable pitches (37, 42, 44, 46), so this closes 65
// of the original 77 unplayable occurrences. Pitches 37 (C#2) and 44 (Ab2)
// still have no wired fret and will still be skipped.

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

// --- Song data: Moondance ---
const int NUM_CSV_ROWS = 737;

int csvPitch[NUM_CSV_ROWS] = {
  45, 45, 47, 40, 45, 40, 47, 40, 45, 45,
  46, 47, 47, 48, 47, 47, 40, 45, 45, 46,
  47, 40, 45, 46, 47, 40, 43, 45, 45, 46,
  47, 40, 48, 47, 45, 47, 40, 43, 45, 45,
  46, 47, 40, 45, 46, 47, 40, 43, 45, 45,
  46, 47, 40, 45, 42, 40, 36, 45, 45, 46,
  47, 46, 47, 48, 47, 45, 40, 43, 40, 45,
  45, 46, 47, 46, 47, 48, 45, 52, 50, 47,
  45, 45, 46, 47, 40, 43, 45, 42, 47, 40,
  43, 45, 45, 46, 47, 45, 47, 48, 47, 43,
  40, 38, 41, 43, 44, 45, 45, 33, 35, 36,
  38, 40, 41, 43, 45, 45, 33, 36, 37, 38,
  41, 43, 44, 45, 45, 33, 35, 36, 38, 38,
  38, 40, 40, 40, 28, 31, 33, 33, 36, 38,
  40, 41, 43, 45, 45, 48, 50, 28, 31, 33,
  33, 36, 38, 40, 43, 45, 45, 48, 50, 28,
  31, 33, 33, 36, 38, 40, 43, 45, 45, 48,
  50, 28, 31, 33, 33, 36, 38, 40, 43, 45,
  40, 45, 45, 46, 47, 40, 45, 46, 47, 40,
  43, 45, 45, 46, 47, 40, 48, 47, 45, 47,
  40, 43, 45, 45, 46, 47, 40, 45, 46, 47,
  40, 43, 45, 45, 46, 47, 40, 45, 42, 40,
  36, 45, 45, 46, 47, 46, 47, 48, 47, 45,
  40, 43, 40, 45, 45, 46, 47, 46, 47, 48,
  45, 52, 50, 47, 45, 45, 46, 47, 40, 43,
  45, 42, 47, 40, 43, 45, 45, 46, 47, 45,
  47, 48, 47, 43, 40, 38, 41, 43, 44, 45,
  45, 33, 35, 36, 38, 40, 41, 43, 45, 45,
  33, 36, 37, 38, 41, 43, 44, 45, 45, 33,
  35, 36, 38, 38, 38, 40, 40, 40, 28, 31,
  33, 33, 36, 38, 40, 41, 43, 45, 45, 48,
  50, 28, 31, 33, 33, 36, 38, 40, 43, 45,
  45, 48, 50, 28, 31, 33, 33, 36, 38, 40,
  43, 45, 45, 48, 50, 28, 31, 33, 33, 36,
  38, 40, 43, 45, 40, 45, 45, 46, 47, 40,
  45, 46, 47, 40, 43, 45, 45, 46, 47, 40,
  48, 47, 45, 47, 40, 43, 45, 45, 46, 47,
  40, 45, 46, 47, 40, 43, 45, 45, 46, 47,
  40, 45, 42, 40, 36, 45, 45, 46, 47, 46,
  47, 48, 47, 45, 40, 43, 40, 45, 45, 46,
  47, 46, 47, 48, 45, 52, 50, 47, 45, 45,
  46, 47, 40, 43, 45, 42, 47, 40, 43, 45,
  45, 46, 47, 45, 47, 48, 47, 43, 40, 38,
  41, 43, 44, 45, 45, 33, 35, 36, 38, 40,
  41, 43, 45, 45, 33, 36, 37, 38, 41, 43,
  44, 45, 45, 33, 35, 36, 38, 38, 38, 40,
  40, 40, 28, 31, 33, 33, 36, 38, 40, 41,
  43, 45, 45, 48, 50, 28, 31, 33, 33, 36,
  38, 40, 43, 45, 45, 48, 50, 28, 31, 33,
  33, 36, 38, 40, 43, 45, 45, 48, 50, 28,
  31, 33, 33, 36, 38, 40, 43, 45, 40, 45,
  45, 46, 47, 40, 45, 46, 47, 40, 43, 45,
  45, 46, 47, 40, 48, 47, 45, 47, 40, 43,
  45, 45, 46, 47, 40, 45, 46, 47, 40, 43,
  45, 45, 46, 47, 40, 45, 42, 40, 36, 45,
  45, 46, 47, 46, 47, 48, 47, 45, 40, 43,
  40, 45, 45, 46, 47, 46, 47, 48, 45, 52,
  50, 47, 45, 45, 46, 47, 40, 43, 45, 42,
  47, 40, 43, 45, 45, 46, 47, 45, 47, 48,
  47, 43, 40, 38, 41, 43, 44, 45, 45, 33,
  35, 36, 38, 40, 41, 43, 45, 45, 33, 36,
  37, 38, 41, 43, 44, 45, 45, 33, 35, 36,
  38, 38, 38, 40, 40, 40, 28, 31, 33, 33,
  36, 38, 40, 41, 43, 45, 45, 48, 50, 28,
  31, 33, 33, 36, 38, 40, 43, 45, 45, 48,
  50, 28, 31, 33, 33, 36, 38, 40, 43, 45,
  45, 48, 50, 28, 31, 33, 33, 36, 38, 40,
  43, 45, 40, 45, 45, 47, 40, 45, 40, 47,
  40, 45, 45, 46, 47, 47, 48, 47, 47, 40,
  45, 45, 46, 47, 40, 45, 46, 47, 40, 43,
  45, 45, 46, 47, 40, 48, 47, 45, 47, 40,
  43, 45, 45, 46, 47, 40, 45, 46, 47, 40,
  43, 45, 45, 46, 47, 40, 45, 42, 40, 36,
  45, 43, 41, 40, 38, 45, 33
};

unsigned long csvStartMs[NUM_CSV_ROWS] = {
  1846, 2308, 2769, 3231, 3692, 4154, 4615, 5077, 5538, 5846,
  6000, 6462, 6923, 7385, 7846, 8308, 8769, 9231, 9538, 9692,
  10154, 10615, 11077, 11538, 12000, 12462, 12769, 12923, 13231, 13385,
  13846, 14308, 14769, 15231, 15538, 15692, 16154, 16462, 16615, 16923,
  17077, 17538, 18000, 18462, 18923, 19385, 19846, 20154, 20308, 20615,
  20769, 21231, 21692, 22154, 22615, 23077, 23538, 24000, 24308, 24462,
  24923, 25385, 25692, 25846, 26308, 26615, 26769, 27231, 27538, 27692,
  28000, 28154, 28615, 29077, 29385, 29538, 30000, 30462, 30923, 31231,
  31385, 31692, 31846, 32308, 32769, 33077, 33231, 33692, 34154, 34615,
  34923, 35077, 35385, 35538, 36000, 36462, 36769, 36923, 37385, 37846,
  38308, 38769, 39231, 39692, 40154, 40615, 40923, 41077, 41538, 42000,
  42461, 42923, 43385, 43846, 44308, 44615, 44769, 45231, 45692, 46154,
  46615, 47077, 47538, 48000, 48308, 48461, 48923, 49385, 50154, 50461,
  50769, 52000, 52308, 52615, 52923, 53077, 53385, 53846, 54000, 54308,
  54769, 54923, 54923, 55231, 55692, 55846, 56154, 56615, 56769, 57077,
  57538, 57692, 58000, 58461, 58615, 58923, 59385, 59538, 59846, 60308,
  60461, 60769, 61231, 61385, 61692, 62154, 62308, 62615, 63077, 63231,
  63538, 64000, 64154, 64461, 64923, 65077, 65385, 65846, 66000, 66308,
  66923, 68308, 68615, 68769, 69231, 69692, 70154, 70615, 71077, 71538,
  71846, 72000, 72308, 72461, 72923, 73385, 73846, 74308, 74615, 74769,
  75231, 75538, 75692, 76000, 76154, 76615, 77077, 77538, 78000, 78461,
  78923, 79231, 79385, 79692, 79846, 80308, 80769, 81231, 81692, 82154,
  82615, 83077, 83385, 83538, 84000, 84461, 84769, 84923, 85385, 85692,
  85846, 86308, 86615, 86769, 87077, 87231, 87692, 88154, 88461, 88615,
  89077, 89538, 90000, 90308, 90461, 90769, 90923, 91385, 91846, 92154,
  92308, 92769, 93231, 93692, 94000, 94154, 94461, 94615, 95077, 95538,
  95846, 96000, 96461, 96923, 97385, 97846, 98308, 98769, 99231, 99692,
  100000, 100154, 100615, 101077, 101538, 102000, 102461, 102923, 103385, 103692,
  103846, 104308, 104769, 105231, 105692, 106154, 106615, 107077, 107385, 107538,
  108000, 108461, 109231, 109538, 109846, 111077, 111385, 111692, 112000, 112154,
  112461, 112923, 113077, 113385, 113846, 114000, 114000, 114308, 114769, 114923,
  115231, 115692, 115846, 116154, 116615, 116769, 117077, 117538, 117692, 118000,
  118461, 118615, 118923, 119384, 119538, 119846, 120308, 120461, 120769, 121231,
  121384, 121692, 122154, 122308, 122615, 123077, 123231, 123538, 124000, 124154,
  124461, 124923, 125077, 125384, 126000, 127384, 127692, 127846, 128308, 128769,
  129231, 129692, 130154, 130615, 130923, 131077, 131384, 131538, 132000, 132461,
  132923, 133384, 133692, 133846, 134308, 134615, 134769, 135077, 135231, 135692,
  136154, 136615, 137077, 137538, 138000, 138308, 138461, 138769, 138923, 139384,
  139846, 140308, 140769, 141231, 141692, 142154, 142461, 142615, 143077, 143538,
  143846, 144000, 144461, 144769, 144923, 145384, 145692, 145846, 146154, 146308,
  146769, 147231, 147538, 147692, 148154, 148615, 149077, 149384, 149538, 149846,
  150000, 150461, 150923, 151231, 151384, 151846, 152308, 152769, 153077, 153231,
  153538, 153692, 154154, 154615, 154923, 155077, 155538, 156000, 156461, 156923,
  157384, 157846, 158308, 158769, 159077, 159231, 159692, 160154, 160615, 161077,
  161538, 162000, 162461, 162769, 162923, 163384, 163846, 164308, 164769, 165231,
  165692, 166154, 166461, 166615, 167077, 167538, 168308, 168615, 168923, 170154,
  170461, 170769, 171077, 171231, 171538, 172000, 172154, 172461, 172923, 173077,
  173077, 173384, 173846, 174000, 174308, 174769, 174923, 175231, 175692, 175846,
  176154, 176615, 176769, 177077, 177538, 177692, 178000, 178461, 178615, 178923,
  179384, 179538, 179846, 180308, 180461, 180769, 181231, 181384, 181692, 182154,
  182308, 182615, 183077, 183231, 183538, 184000, 184154, 184461, 185077, 186461,
  186769, 186923, 187384, 187846, 188308, 188769, 189231, 189692, 190000, 190154,
  190461, 190615, 191077, 191538, 192000, 192461, 192769, 192923, 193384, 193692,
  193846, 194154, 194307, 194769, 195231, 195692, 196154, 196615, 197077, 197384,
  197538, 197846, 198000, 198461, 198923, 199384, 199846, 200307, 200769, 201231,
  201538, 201692, 202154, 202615, 202923, 203077, 203538, 203846, 204000, 204461,
  204769, 204923, 205231, 205384, 205846, 206307, 206615, 206769, 207231, 207692,
  208154, 208461, 208615, 208923, 209077, 209538, 210000, 210307, 210461, 210923,
  211384, 211846, 212154, 212307, 212615, 212769, 213231, 213692, 214000, 214154,
  214615, 215077, 215538, 216000, 216461, 216923, 217384, 217846, 218154, 218307,
  218769, 219231, 219692, 220154, 220615, 221077, 221538, 221846, 222000, 222461,
  222923, 223384, 223846, 224307, 224769, 225231, 225538, 225692, 226154, 226615,
  227384, 227692, 228000, 229231, 229538, 229846, 230154, 230307, 230615, 231077,
  231231, 231538, 232000, 232154, 232154, 232461, 232923, 233077, 233384, 233846,
  234000, 234307, 234769, 234923, 235231, 235692, 235846, 236154, 236615, 236769,
  237077, 237538, 237692, 238000, 238461, 238615, 238923, 239384, 239538, 239846,
  240307, 240461, 240769, 241231, 241384, 241692, 242154, 242307, 242615, 243077,
  243231, 243538, 244154, 245538, 246000, 246461, 246923, 247384, 247846, 248307,
  248769, 249231, 249538, 249692, 250154, 250615, 251077, 251538, 252000, 252461,
  252923, 253231, 253384, 253846, 254307, 254769, 255231, 255692, 256154, 256461,
  256615, 256923, 257077, 257538, 258000, 258461, 258923, 259231, 259384, 259846,
  260154, 260307, 260615, 260769, 261231, 261692, 262154, 262615, 263077, 263538,
  263846, 264000, 264307, 264461, 264923, 265384, 265846, 266307, 266769, 267231,
  267692, 268615, 269538, 270461, 271384, 274846, 274923
};

unsigned long csvDurationMs[NUM_CSV_ROWS] = {
  461, 461, 461, 461, 461, 461, 461, 461, 153, 153,
  461, 461, 461, 461, 461, 461, 461, 153, 153, 461,
  461, 461, 461, 461, 461, 307, 153, 153, 76, 461,
  461, 461, 461, 307, 153, 461, 307, 153, 153, 153,
  461, 461, 461, 461, 461, 461, 307, 153, 153, 76,
  461, 461, 461, 461, 461, 461, 461, 153, 153, 461,
  461, 307, 153, 461, 307, 153, 461, 307, 153, 114,
  76, 461, 461, 307, 153, 461, 461, 461, 307, 153,
  153, 153, 461, 461, 307, 153, 461, 461, 461, 307,
  153, 114, 76, 461, 461, 307, 153, 461, 461, 461,
  461, 461, 461, 461, 461, 153, 153, 461, 461, 461,
  461, 461, 461, 461, 153, 153, 461, 461, 461, 461,
  461, 461, 461, 307, 153, 461, 461, 461, 153, 153,
  461, 153, 153, 307, 153, 307, 153, 153, 307, 153,
  153, 153, 307, 153, 153, 307, 153, 153, 307, 153,
  153, 307, 153, 153, 307, 153, 153, 307, 153, 153,
  307, 153, 153, 307, 153, 153, 307, 153, 153, 307,
  153, 153, 307, 153, 153, 307, 153, 153, 307, 153,
  1384, 153, 153, 461, 461, 461, 461, 461, 461, 307,
  153, 153, 76, 461, 461, 461, 461, 307, 153, 461,
  307, 153, 153, 153, 461, 461, 461, 461, 461, 461,
  307, 153, 153, 76, 461, 461, 461, 461, 461, 461,
  461, 153, 153, 461, 461, 307, 153, 461, 307, 153,
  461, 307, 153, 114, 76, 461, 461, 307, 153, 461,
  461, 461, 307, 153, 153, 153, 461, 461, 307, 153,
  461, 461, 461, 307, 153, 114, 76, 461, 461, 307,
  153, 461, 461, 461, 461, 461, 461, 461, 461, 153,
  153, 461, 461, 461, 461, 461, 461, 461, 153, 153,
  461, 461, 461, 461, 461, 461, 461, 307, 153, 461,
  461, 461, 153, 153, 461, 153, 153, 307, 153, 307,
  153, 153, 307, 153, 153, 153, 307, 153, 153, 307,
  153, 153, 307, 153, 153, 307, 153, 153, 307, 153,
  153, 307, 153, 153, 307, 153, 153, 307, 153, 153,
  307, 153, 153, 307, 153, 153, 307, 153, 153, 307,
  153, 153, 307, 153, 1384, 153, 153, 461, 461, 461,
  461, 461, 461, 307, 153, 153, 76, 461, 461, 461,
  461, 307, 153, 461, 307, 153, 153, 153, 461, 461,
  461, 461, 461, 461, 307, 153, 153, 76, 461, 461,
  461, 461, 461, 461, 461, 153, 153, 461, 461, 307,
  153, 461, 307, 153, 461, 307, 153, 114, 76, 461,
  461, 307, 153, 461, 461, 461, 307, 153, 153, 153,
  461, 461, 307, 153, 461, 461, 461, 307, 153, 114,
  76, 461, 461, 307, 153, 461, 461, 461, 461, 461,
  461, 461, 461, 153, 153, 461, 461, 461, 461, 461,
  461, 461, 153, 153, 461, 461, 461, 461, 461, 461,
  461, 307, 153, 461, 461, 461, 153, 153, 461, 153,
  153, 307, 153, 307, 153, 153, 307, 153, 153, 153,
  307, 153, 153, 307, 153, 153, 307, 153, 153, 307,
  153, 153, 307, 153, 153, 307, 153, 153, 307, 153,
  153, 307, 153, 153, 307, 153, 153, 307, 153, 153,
  307, 153, 153, 307, 153, 153, 307, 153, 1384, 153,
  153, 461, 461, 461, 461, 461, 461, 307, 153, 153,
  76, 461, 461, 461, 461, 307, 153, 461, 307, 153,
  153, 153, 461, 461, 461, 461, 461, 461, 307, 153,
  153, 76, 461, 461, 461, 461, 461, 461, 461, 153,
  153, 461, 461, 307, 153, 461, 307, 153, 461, 307,
  153, 114, 76, 461, 461, 307, 153, 461, 461, 461,
  307, 153, 153, 153, 461, 461, 307, 153, 461, 461,
  461, 307, 153, 114, 76, 461, 461, 307, 153, 461,
  461, 461, 461, 461, 461, 461, 461, 153, 153, 461,
  461, 461, 461, 461, 461, 461, 153, 153, 461, 461,
  461, 461, 461, 461, 461, 307, 153, 461, 461, 461,
  153, 153, 461, 153, 153, 307, 153, 307, 153, 153,
  307, 153, 153, 153, 307, 153, 153, 307, 153, 153,
  307, 153, 153, 307, 153, 153, 307, 153, 153, 307,
  153, 153, 307, 153, 153, 307, 153, 153, 307, 153,
  153, 307, 153, 153, 307, 153, 153, 307, 153, 153,
  307, 153, 1384, 461, 461, 461, 461, 461, 461, 461,
  461, 153, 153, 461, 461, 461, 461, 461, 461, 461,
  153, 153, 461, 461, 461, 461, 461, 461, 307, 153,
  153, 76, 461, 461, 461, 461, 307, 153, 461, 307,
  153, 153, 153, 461, 461, 461, 461, 461, 461, 307,
  153, 153, 76, 461, 461, 461, 461, 461, 461, 461,
  922, 922, 922, 922, 461, 461, 614
};

int csvVelocity[NUM_CSV_ROWS] = {
  88, 88, 84, 84, 84, 84, 84, 88, 84, 88,
  84, 88, 84, 84, 84, 88, 92, 84, 92, 88,
  88, 88, 88, 84, 84, 88, 88, 84, 84, 92,
  84, 84, 84, 84, 84, 84, 84, 84, 92, 88,
  92, 84, 84, 88, 84, 92, 84, 88, 88, 84,
  88, 84, 88, 84, 84, 88, 92, 84, 84, 84,
  84, 84, 84, 88, 84, 84, 84, 84, 84, 84,
  84, 84, 84, 84, 84, 84, 84, 88, 84, 84,
  84, 84, 92, 84, 84, 84, 84, 84, 84, 84,
  84, 84, 92, 92, 88, 84, 84, 84, 84, 84,
  88, 92, 92, 92, 84, 92, 84, 92, 92, 88,
  92, 92, 84, 92, 88, 84, 92, 92, 92, 84,
  92, 92, 88, 92, 92, 92, 92, 92, 92, 84,
  92, 92, 92, 92, 92, 92, 92, 92, 92, 92,
  92, 84, 84, 88, 92, 92, 92, 92, 92, 92,
  92, 92, 92, 92, 92, 92, 92, 88, 92, 92,
  92, 92, 84, 92, 92, 92, 92, 92, 92, 92,
  92, 92, 92, 92, 92, 92, 92, 92, 92, 88,
  92, 84, 92, 88, 88, 88, 88, 84, 84, 88,
  88, 84, 84, 92, 84, 84, 84, 84, 84, 84,
  84, 84, 92, 88, 92, 84, 84, 88, 84, 92,
  84, 88, 88, 84, 88, 84, 88, 84, 84, 88,
  92, 84, 84, 84, 84, 84, 84, 88, 84, 84,
  84, 84, 84, 84, 84, 84, 84, 84, 84, 84,
  84, 88, 84, 84, 84, 84, 92, 84, 84, 84,
  84, 84, 84, 84, 84, 84, 92, 92, 88, 84,
  84, 84, 84, 84, 88, 92, 92, 92, 84, 92,
  84, 92, 92, 88, 92, 92, 84, 92, 88, 84,
  92, 92, 92, 84, 92, 92, 88, 92, 92, 92,
  92, 92, 92, 84, 92, 92, 92, 92, 92, 92,
  92, 92, 92, 92, 92, 84, 84, 88, 92, 92,
  92, 92, 92, 92, 92, 92, 92, 92, 92, 92,
  92, 88, 92, 92, 92, 92, 84, 92, 92, 92,
  92, 92, 92, 92, 92, 92, 92, 92, 92, 92,
  92, 92, 92, 88, 92, 84, 92, 88, 88, 88,
  88, 84, 84, 88, 88, 84, 84, 92, 84, 84,
  84, 84, 84, 84, 84, 84, 92, 88, 92, 84,
  84, 88, 84, 92, 84, 88, 88, 84, 88, 84,
  88, 84, 84, 88, 92, 84, 84, 84, 84, 84,
  84, 88, 84, 84, 84, 84, 84, 84, 84, 84,
  84, 84, 84, 84, 84, 88, 84, 84, 84, 84,
  92, 84, 84, 84, 84, 84, 84, 84, 84, 84,
  92, 92, 88, 84, 84, 84, 84, 84, 88, 92,
  92, 92, 84, 92, 84, 92, 92, 88, 92, 92,
  84, 92, 88, 84, 92, 92, 92, 84, 92, 92,
  88, 92, 92, 92, 92, 92, 92, 84, 92, 92,
  92, 92, 92, 92, 92, 92, 92, 92, 92, 84,
  84, 88, 92, 92, 92, 92, 92, 92, 92, 92,
  92, 92, 92, 92, 92, 88, 92, 92, 92, 92,
  84, 92, 92, 92, 92, 92, 92, 92, 92, 92,
  92, 92, 92, 92, 92, 92, 92, 88, 92, 84,
  92, 88, 88, 88, 88, 84, 84, 88, 88, 84,
  84, 92, 84, 84, 84, 84, 84, 84, 84, 84,
  92, 88, 92, 84, 84, 88, 84, 92, 84, 88,
  88, 84, 88, 84, 88, 84, 84, 88, 92, 84,
  84, 84, 84, 84, 84, 88, 84, 84, 84, 84,
  84, 84, 84, 84, 84, 84, 84, 84, 84, 88,
  84, 84, 84, 84, 92, 84, 84, 84, 84, 84,
  84, 84, 84, 84, 92, 92, 88, 84, 84, 84,
  84, 84, 88, 92, 92, 92, 84, 92, 84, 92,
  92, 88, 92, 92, 84, 92, 88, 84, 92, 92,
  92, 84, 92, 92, 88, 92, 92, 92, 92, 92,
  92, 84, 92, 92, 92, 92, 92, 92, 92, 92,
  92, 92, 92, 84, 84, 88, 92, 92, 92, 92,
  92, 92, 92, 92, 92, 92, 92, 92, 92, 88,
  92, 92, 92, 92, 84, 92, 92, 92, 92, 92,
  92, 92, 92, 92, 92, 92, 92, 92, 92, 92,
  92, 88, 92, 88, 88, 84, 84, 84, 84, 84,
  88, 84, 88, 84, 88, 84, 84, 84, 88, 92,
  84, 92, 88, 88, 88, 88, 84, 84, 88, 88,
  84, 84, 92, 84, 84, 84, 84, 84, 84, 84,
  84, 92, 88, 92, 84, 84, 88, 84, 92, 84,
  88, 88, 84, 88, 84, 88, 84, 84, 88, 92,
  92, 88, 92, 92, 92, 92, 92
};

enum EventType { EVT_FRET_DOWN, EVT_PLUCK, EVT_FRET_UP };

struct Event {
  unsigned long timeMs;
  EventType type;
  char stringName;
  int servoIndex;
};

const int MAX_EVENTS = 2500;
Event eventQueue[MAX_EVENTS];
int numEvents = 0;
int nextEventIndex = 0;

bool isPlaying = false;
unsigned long playbackStartMs = 0;
const int FRET_LEAD_MS = 30;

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

  Serial.println("Conductor ready. Type 'p' to play Moondance.");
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
