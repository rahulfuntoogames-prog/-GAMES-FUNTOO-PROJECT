/*
  =====================================================
  STM32H7A3ZIT6 - 7 SERVO HUMANOID ROBOT   (VERSION 5)
  Natural motion + Talk + Expressions + Gestures + Speed knob
  (Arduino IDE + STM32duino core)
  =====================================================

  Servo signal pins : PD0 .. PD6   (PD7 spare)
  Potentiometer     : PA0          (speed knob)
  UART (TTL)        : PA10 = RX, PA9 = TX   (115200 baud)

  ANGLE RANGE kahan badlein?
    Neeche "ANGLE RANGE" table me lowEnd / highEnd.
    lowEnd  = pehla angle  (LEFT / DOWN / CLOSED taraf)
    highEnd = doosra angle (RIGHT / UP / OPEN taraf)
    Saari poses range ke % me likhi hain (0% = lowEnd, 100% = highEnd),
    isliye range badalne par baaki code ko chhedna nahi padta.
    Agar koi servo ulta chale (jaise neck niche ki jagah upar),
    to us servo ke lowEnd aur highEnd aapas me badal do.

  SERIAL COMMANDS:

  -- Basic --
    1  = HAND UP   + EYES UP
    2  = HAND DOWN + EYES DOWN
    3  = GREETING  (hand up, mouth open, wave 3 baar)
    0  = HOME position   (koi bhi action chal raha ho to STOP + HOME)

  -- Talk --
    4  = TALK                 (sentences, mouth + head + eyes)
    5  = TALK + HAND GESTURE  (bolte waqt hand bhi hilega)

  -- Expressions --
    6  = HAPPY
    7  = SURPRISE
    8  = THINKING
    D  = SAD
    E  = EXCITED

  -- Head gestures --
    9  = YES   (nod)
    N  = NO    (shake)
    L  = LOOK AROUND

  -- Shows --
    B  = GOODBYE (hand wave + bye)
    I  = INTRO SHOW (greeting, talk, happy, look around, nod, goodbye)
    W  = IDLE / ALIVE mode (eyes aur sir apne aap halke hilte rahenge,
                            0 bhejo to band)

  -- Speed knob (POT on PA0) --
    Normal actions ke dauran POT = SPEED KNOB (hamesha active):
      pot beech me      = normal speed (100%)
      pot ek taraf      = dheere (40% tak)
      pot doosri taraf  = tez (150% tak)
    V = abhi ki speed % print karo

  -- Testing / Calibration (is mode me pot servo ko seedha chalata hai) --
    P      = POT MODE, saare servo ek saath
    S0..S6 = POT MODE, sirf ek servo
             S0=HAND LR, S1=HAND UD, S2=EYE LR, S3=EYE UD,
             S4=NECK LR, S5=NECK UD, S6=MOUTH
    ? ya H = help list

  POWER (bahut zaroori):
    - Servo ka VCC (6V - 8.4V) alag high-current supply se do.
    - Us supply ka GND aur STM32 ka GND COMMON hona chahiye.
    - STM32 ke 3.3V / 5V pin se servo power mat karo.

  MOTION KA TARIKA:
    Har servo ka ek TARGET hota hai. updateServos() har 20 ms me
    saare servo ko apne target ki taraf thoda chalata hai (alag alag
    speed se, aur target ke paas aakar dheema hokar). Isliye mouth,
    hand, neck aur eyes EK SAATH chalte hain, jaise insaan me hota hai.
*/

#include <Servo.h>

// ---------------- UART (USB-TTL converter) ----------------
// RX = PA10, TX = PA9  (USART1)
HardwareSerial TTL(PA10, PA9);

// ---------------- PINS ----------------
#define POT_PIN      PA0
#define TOTAL_SERVO  7

const int servoPins[TOTAL_SERVO] = {
  PD0, PD1, PD2, PD3, PD4, PD5, PD6
};

// ---------------- SERVO INDEX ----------------
enum {
  HAND_LR = 0,
  HAND_UD = 1,
  EYE_LR  = 2,
  EYE_UD  = 3,
  NECK_LR = 4,
  NECK_UD = 5,
  MOUTH   = 6
};

const char* servoName[TOTAL_SERVO] = {
  "HAND LR", "HAND UD", "EYE LR", "EYE UD",
  "NECK LR", "NECK UD", "MOUTH"
};

Servo servo[TOTAL_SERVO];

// ---------------- ANGLE RANGE (yahin badlo) ----------------
// lowEnd  = pehla angle  (LEFT / DOWN / CLOSED taraf)   -> 0%
// highEnd = doosra angle (RIGHT / UP / OPEN taraf)      -> 100%
// Pehla bada ya chhota, koi bhi ho sakta hai (jaise neck UD: 82 -> 45).
//                                  HLR  HUD  ELR  EUD  NLR  NUD  MOUTH
const int lowEnd [TOTAL_SERVO] = { 142, 120,  55,  17,  54,  82,  75};
const int highEnd[TOTAL_SERVO] = { 137, 156, 175,  21, 146,  45,  80};

// Neeche wale do array setup me apne aap bharte hain (min / max)
int minAngle[TOTAL_SERVO];
int maxAngle[TOTAL_SERVO];

// ---------------- HOME POSITION (range ke andar hona chahiye) ----------------
const int homePose[TOTAL_SERVO] = {140, 133, 105, 17, 95, 62, 76};

// ---------------- MOTION STATE ----------------
int currentAngle[TOTAL_SERVO] = {140, 133, 105, 17, 95, 62, 76};  // abhi
int targetAngle[TOTAL_SERVO]  = {140, 133, 105, 17, 95, 62, 76};  // jahan jana hai
int moveSpeed[TOTAL_SERVO]    = {2, 2, 2, 2, 2, 2, 2};            // degree per tick
float posF[TOTAL_SERVO]       = {140, 133, 105, 17, 95, 62, 76};  // asli (decimal) position

const int TICK_MS   = 20;     // update interval (servo ka 50 Hz)
const int EASE_DIV  = 3;      // target ke paas dheema hone ka factor

// Speed (degree per 20 ms tick):  1 = 50 deg/s,  2 = 100 deg/s,  4 = 200 deg/s
const int SPEED_SLOW  = 1;
const int SPEED_MED   = 2;
const int SPEED_FAST  = 4;
const int SPEED_VFAST = 6;
const int SPEED_MOUTH = 12;

// ---------------- SPEED KNOB (POT) ----------------
const int   KNOB_MIN_PCT = 40;      // pot ek end par: 40% speed
const int   KNOB_MAX_PCT = 150;     // pot doosre end par: 150% speed
const float MIN_STEP     = 0.4f;    // sabse chhota step (degree per tick)
int speedPct = 100;                 // abhi ki speed %
unsigned long lastKnobRead = 0;

// ---------------- TALK SETTING (mouth range ke % me) ----------------
const int MOUTH_CLOSED_PCT   = 5;    // band mouth
const int MOUTH_OPEN_MIN_PCT = 60;   // chhota khula mouth
const int TALK_SENTENCES     = 3;    // command 4 / 5 me kitne sentence

// ---------------- FLAGS ----------------
bool abortFlag = false;           // '0' aane par true

// ---------------- POT MODE ----------------
bool potMode = false;
int  selectedServo = -1;          // -1 = saare servo, 0..6 = ek servo
bool waitingServoNumber = false;  // 'S' ke baad number ka wait
unsigned long lastPotRead  = 0;
unsigned long lastPotPrint = 0;


// =====================================================
// RANGE HELPERS
// =====================================================

// minAngle / maxAngle ko lowEnd / highEnd se nikalo
void initLimits() {
  for (int i = 0; i < TOTAL_SERVO; i++) {
    minAngle[i] = (lowEnd[i] < highEnd[i]) ? lowEnd[i]  : highEnd[i];
    maxAngle[i] = (lowEnd[i] < highEnd[i]) ? highEnd[i] : lowEnd[i];
  }
}

// Range ka pct% angle:  0 = lowEnd,  100 = highEnd
int P(int idx, int pct) {
  return lowEnd[idx] + ((highEnd[idx] - lowEnd[idx]) * pct) / 100;
}

// Home se range ke pct% aage (+ = highEnd taraf) ya peeche (- = lowEnd taraf)
int H(int idx, int pctOffset) {
  return homePose[idx] + ((highEnd[idx] - lowEnd[idx]) * pctOffset) / 100;
}


// =====================================================
// MOTION ENGINE
// =====================================================

// Servo ka target set karo (limit ke andar)
void setTarget(int idx, int angle, int speed) {
  targetAngle[idx] = constrain(angle, minAngle[idx], maxAngle[idx]);
  moveSpeed[idx]   = (speed < 1) ? 1 : speed;
}

// Saare servo ka target home par
void baseline(int speed) {
  for (int i = 0; i < TOTAL_SERVO; i++) {
    setTarget(i, homePose[i], speed);
  }
}

// Pot padho (8 sample average, jitter kam)
int readPotAveraged() {

  long sum = 0;

  for (int i = 0; i < 8; i++) {
    sum += analogRead(POT_PIN);
  }

  return (int)(sum / 8);
}

// Pot ki value (0..4095) se speed % nikalo. Beech = 100%
int knobPercent(int potValue) {

  if (potValue < 2048) {
    return KNOB_MIN_PCT + (potValue * (100 - KNOB_MIN_PCT)) / 2048;
  }

  return 100 + ((potValue - 2048) * (KNOB_MAX_PCT - 100)) / 2047;
}

// Har 100 ms me pot padho aur speed % ko smooth karke update karo
void updateSpeedKnob() {

  if (millis() - lastKnobRead < 100) return;

  lastKnobRead = millis();

  int p = knobPercent(readPotAveraged());

  speedPct = (speedPct * 3 + p) / 4;
}

// Har servo ko target ki taraf ek chhota step chalao
// (door ho to bada step, target ke paas dheema; speed = servo speed x pot knob)
void updateServos() {

  updateSpeedKnob();

  float scale = speedPct / 100.0f;

  for (int i = 0; i < TOTAL_SERVO; i++) {

    float diff = (float)targetAngle[i] - posF[i];

    if (diff > -0.01f && diff < 0.01f) continue;

    float maxStep = moveSpeed[i] * scale;
    if (maxStep < MIN_STEP) maxStep = MIN_STEP;

    float step = diff / EASE_DIV;
    if (step >  maxStep) step =  maxStep;
    if (step < -maxStep) step = -maxStep;
    if (step > 0 && step <  MIN_STEP) step =  MIN_STEP;
    if (step < 0 && step > -MIN_STEP) step = -MIN_STEP;

    // Target par pahunch gaye (ya paar karne wale the) to wahin ruko
    if ((diff > 0 && step >= diff) || (diff < 0 && step <= diff)) {
      posF[i] = (float)targetAngle[i];
    } else {
      posF[i] += step;
    }

    int newAngle = (int)(posF[i] + 0.5f);

    if (newAngle != currentAngle[i]) {
      currentAngle[i] = newAngle;
      servo[i].write(newAngle);
    }
  }
}

bool atTarget() {
  for (int i = 0; i < TOTAL_SERVO; i++) {
    if (currentAngle[i] != targetAngle[i]) return false;
  }
  return true;
}

// Lambe action ke beech '0' aaye to STOP
bool stopRequested() {

  // Enter / space hatao
  while (TTL.available()) {
    char c = TTL.peek();
    if (c == '\n' || c == '\r' || c == ' ') {
      TTL.read();
      continue;
    }
    break;
  }

  if (TTL.available() && TTL.peek() == '0') {
    TTL.read();
    return true;
  }

  return false;
}

// ms tak intezaar, is beech servo apne target ki taraf chalte rehte hain
// true = poora wait hua, false = STOP aaya
// Pot se speed kam ho to wait lamba, zyada ho to chhota (poori choreography ek saath tez/dheere)
bool waitMs(unsigned long ms) {

  unsigned long total = (ms * 100UL) / (unsigned long)speedPct;

  unsigned long t0 = millis();

  while (millis() - t0 < total) {

    if (abortFlag) return false;

    if (stopRequested()) {
      abortFlag = true;
      return false;
    }

    updateServos();
    delay(TICK_MS);
  }

  return !abortFlag;
}

// Jab tak sab servo apne target par na pahunch jayein
void settle(bool allowAbort) {

  while (!atTarget()) {

    if (allowAbort) {
      if (abortFlag) return;
      if (stopRequested()) {
        abortFlag = true;
        return;
      }
    }

    updateServos();
    delay(TICK_MS);
  }
}

void startAction() {
  potMode   = false;
  abortFlag = false;
}

// Action ke end me: home par wapas aao
bool endAction(const char* msg) {

  bool ok = !abortFlag;
  abortFlag = false;

  baseline(SPEED_MED);
  settle(false);

  TTL.println(ok ? msg : "STOPPED");

  return ok;
}

// Show ke beech chhota pause (STOP aaye to false)
bool showPause(unsigned long ms) {

  if (!waitMs(ms)) {
    abortFlag = false;
    TTL.println("STOPPED");
    return false;
  }

  return true;
}


// =====================================================
// 0 - HOME
// =====================================================
void robotHome() {

  startAction();

  baseline(SPEED_MED);
  settle(false);

  TTL.println("ROBOT HOME");
}


// =====================================================
// 1 - HAND UP -> EYES UP
// =====================================================
void handUp() {

  startAction();

  setTarget(HAND_UD, P(HAND_UD, 100), SPEED_MED);
  setTarget(EYE_UD,  P(EYE_UD,  100), SPEED_MED);
  settle(true);

  TTL.println("HAND UP - EYES UP");
}


// =====================================================
// 2 - HAND DOWN -> EYES DOWN
// =====================================================
void handDown() {

  startAction();

  setTarget(HAND_UD, P(HAND_UD, 0), SPEED_MED);
  setTarget(EYE_UD,  P(EYE_UD,  0), SPEED_MED);
  settle(true);

  TTL.println("HAND DOWN - EYES DOWN");
}


// =====================================================
// 3 - GREETING
// =====================================================
bool greeting() {

  startAction();

  baseline(SPEED_MED);

  // Hand up, eyes up, mouth open
  setTarget(HAND_UD, P(HAND_UD, 100), SPEED_MED);
  setTarget(EYE_UD,  P(EYE_UD,  100), SPEED_MED);
  setTarget(MOUTH,   P(MOUTH,   90),  SPEED_FAST);
  waitMs(900);

  // 3 baar wave
  for (int n = 0; n < 3 && !abortFlag; n++) {

    setTarget(HAND_LR, P(HAND_LR, 17), SPEED_FAST);
    setTarget(EYE_LR,  P(EYE_LR,  32), SPEED_FAST);
    setTarget(NECK_LR, P(NECK_LR, 34), SPEED_MED);
    setTarget(MOUTH,   P(MOUTH,   12), SPEED_MOUTH);
    waitMs(380);

    setTarget(HAND_LR, P(HAND_LR, 83), SPEED_FAST);
    setTarget(EYE_LR,  P(EYE_LR,  67), SPEED_FAST);
    setTarget(NECK_LR, P(NECK_LR, 66), SPEED_MED);
    setTarget(MOUTH,   P(MOUTH,   90), SPEED_MOUTH);
    waitMs(380);
  }

  return endAction("GREETING COMPLETED");
}


// =====================================================
// 4 / 5 - TALK
//
// Awaaz nahi hai, mouth ko "syllable" ki tarah khola-band karte hain.
//   - Ek sentence me 3-6 words, har word me 2-5 syllables
//   - Kabhi kabhi "zor dekar" bolna (mouth zyada khula, hand ka beat)
//   - Word ke beech sir aur eyes halke se idhar-udhar
//   - Sentence ke end me sir halka niche (nod) aur pause
// useGesture = true ho to bolte waqt hand bhi hilega.
// Mouth, hand, neck, eyes ek saath chalte hain.
// =====================================================
bool speak(int sentences, bool useGesture) {

  startAction();

  baseline(SPEED_MED);
  settle(true);

  TTL.println(useGesture ? "TALKING WITH GESTURES..." : "TALKING...");

  for (int s = 0; s < sentences && !abortFlag; s++) {

    int words = random(3, 7);

    for (int w = 0; w < words && !abortFlag; w++) {

      bool emphasis = (random(0, 4) == 0);

      // Hand gesture
      if (useGesture) {
        if (emphasis) {
          setTarget(HAND_UD, P(HAND_UD, 89), SPEED_FAST);              // zor ka beat
        } else {
          setTarget(HAND_UD, P(HAND_UD, random(32, 80)), SPEED_MED);
        }
        setTarget(HAND_LR, P(HAND_LR, random(25, 78)), SPEED_MED);
      }

      // Head aur eyes ka natural movement
      if (random(0, 3) == 0) {
        setTarget(NECK_LR, H(NECK_LR, random(-8, 9)), SPEED_SLOW);
      }
      if (random(0, 3) == 0) {
        setTarget(EYE_LR, H(EYE_LR, random(-10, 11)), SPEED_MED);
      }
      if (random(0, 4) == 0) {
        setTarget(NECK_UD, H(NECK_UD, random(-9, 10)), SPEED_SLOW);
      }
      if (random(0, 4) == 0) {
        setTarget(EYE_UD, P(EYE_UD, random(25, 76)), SPEED_SLOW);
      }

      // Mouth syllables
      int openMin   = emphasis ? 85 : MOUTH_OPEN_MIN_PCT;
      int syllables = random(2, 6);

      for (int k = 0; k < syllables && !abortFlag; k++) {

        setTarget(MOUTH, P(MOUTH, random(openMin, 101)), SPEED_MOUTH);
        waitMs(random(90, 151));

        setTarget(MOUTH, P(MOUTH, random(0, 15)), SPEED_MOUTH);
        waitMs(random(70, 121));
      }

      // Word ke beech chhota gap
      setTarget(MOUTH, P(MOUTH, MOUTH_CLOSED_PCT), SPEED_MOUTH);
      waitMs(random(120, 261));
    }

    // Sentence khatam: sir halka niche, phir wapas, pause
    setTarget(NECK_UD, H(NECK_UD, -11), SPEED_MED);
    waitMs(300);
    setTarget(NECK_UD, homePose[NECK_UD], SPEED_MED);
    waitMs(random(500, 901));
  }

  return endAction("TALK DONE");
}


// =====================================================
// 6 - HAPPY
// Eyes thodi upar, sir upar, mouth khula, sir + eyes halke left-right
// Beech beech me mouth se "haste" hue jaisa hilta hai
// =====================================================
bool expressionHappy() {

  startAction();

  TTL.println("HAPPY");

  baseline(SPEED_MED);

  setTarget(EYE_UD,  P(EYE_UD, 75), SPEED_MED);
  setTarget(NECK_UD, H(NECK_UD, 15), SPEED_MED);
  setTarget(MOUTH,   P(MOUTH, 80), SPEED_FAST);
  waitMs(700);

  for (int n = 0; n < 3 && !abortFlag; n++) {

    setTarget(NECK_LR, H(NECK_LR, 8), SPEED_FAST);
    setTarget(EYE_LR,  H(EYE_LR,  6), SPEED_FAST);
    setTarget(MOUTH,   P(MOUTH, 100), SPEED_MOUTH);
    waitMs(320);

    setTarget(NECK_LR, H(NECK_LR, -8), SPEED_FAST);
    setTarget(EYE_LR,  H(EYE_LR,  -6), SPEED_FAST);
    setTarget(MOUTH,   P(MOUTH, 70), SPEED_MOUTH);
    waitMs(320);
  }

  setTarget(NECK_LR, homePose[NECK_LR], SPEED_MED);
  setTarget(EYE_LR,  homePose[EYE_LR],  SPEED_MED);
  setTarget(MOUTH,   P(MOUTH, 80), SPEED_MED);
  waitMs(900);

  return endAction("HAPPY DONE");
}


// =====================================================
// 7 - SURPRISE
// Eyes poori upar, mouth poora khula, sir peeche, jaldi move
// =====================================================
bool expressionSurprise() {

  startAction();

  TTL.println("SURPRISE");

  baseline(SPEED_FAST);

  setTarget(EYE_UD,  P(EYE_UD, 100), SPEED_VFAST);
  setTarget(NECK_UD, H(NECK_UD, 22), SPEED_VFAST);
  setTarget(MOUTH,   P(MOUTH, 100),  SPEED_MOUTH);
  setTarget(HAND_UD, P(HAND_UD, 74), SPEED_FAST);
  waitMs(1700);

  return endAction("SURPRISE DONE");
}


// =====================================================
// 8 - THINKING
// Eyes upar-left, sir tilt, "hmm", phir eyes dheere right
// =====================================================
bool expressionThinking() {

  startAction();

  TTL.println("THINKING");

  baseline(SPEED_MED);

  setTarget(EYE_LR,  P(EYE_LR, 19), SPEED_MED);
  setTarget(EYE_UD,  P(EYE_UD, 88), SPEED_SLOW);
  setTarget(NECK_LR, H(NECK_LR, -12), SPEED_SLOW);
  setTarget(NECK_UD, H(NECK_UD, 11),  SPEED_SLOW);
  setTarget(MOUTH,   P(MOUTH, 17), SPEED_MED);
  waitMs(1300);

  // "hmm"
  for (int n = 0; n < 2 && !abortFlag; n++) {
    setTarget(MOUTH, P(MOUTH, 41), SPEED_MOUTH);
    waitMs(200);
    setTarget(MOUTH, P(MOUTH, 17), SPEED_MOUTH);
    waitMs(250);
  }

  waitMs(700);

  // Eyes dheere se right (jaise idea aa gaya)
  setTarget(EYE_LR, P(EYE_LR, 74), SPEED_SLOW);
  waitMs(1000);

  return endAction("THINKING DONE");
}


// =====================================================
// D - SAD
// Sir niche, eyes niche, hand niche, dheere "sigh", sir halka na me
// =====================================================
bool expressionSad() {

  startAction();

  TTL.println("SAD");

  baseline(SPEED_SLOW);

  setTarget(NECK_UD, H(NECK_UD, -25), SPEED_SLOW);
  setTarget(EYE_UD,  P(EYE_UD, 0),    SPEED_SLOW);
  setTarget(HAND_UD, P(HAND_UD, 17),  SPEED_SLOW);
  setTarget(MOUTH,   P(MOUTH, 17),    SPEED_SLOW);
  waitMs(2200);

  // Sigh
  setTarget(MOUTH,   P(MOUTH, 61), SPEED_SLOW);
  setTarget(NECK_UD, H(NECK_UD, -18), SPEED_SLOW);
  waitMs(800);

  setTarget(MOUTH,   P(MOUTH, 12), SPEED_SLOW);
  setTarget(NECK_UD, H(NECK_UD, -29), SPEED_SLOW);
  waitMs(1000);

  // Dheere sir left-right
  setTarget(NECK_LR, H(NECK_LR, -6), SPEED_SLOW);
  waitMs(800);
  setTarget(NECK_LR, H(NECK_LR, 6), SPEED_SLOW);
  waitMs(1100);
  setTarget(NECK_LR, homePose[NECK_LR], SPEED_SLOW);
  waitMs(700);

  return endAction("SAD DONE");
}


// =====================================================
// E - EXCITED
// Hand upar-niche, sir bounce, mouth tez khulta-band
// =====================================================
bool expressionExcited() {

  startAction();

  TTL.println("EXCITED");

  baseline(SPEED_FAST);

  setTarget(EYE_UD, P(EYE_UD, 88), SPEED_FAST);
  setTarget(MOUTH,  P(MOUTH, 90),  SPEED_MOUTH);
  waitMs(400);

  for (int n = 0; n < 4 && !abortFlag; n++) {

    setTarget(HAND_UD, P(HAND_UD, 85), SPEED_FAST);
    setTarget(NECK_UD, H(NECK_UD, 15), SPEED_FAST);
    setTarget(MOUTH,   P(MOUTH, 95),   SPEED_MOUTH);
    waitMs(260);

    setTarget(HAND_UD, P(HAND_UD, 32), SPEED_FAST);
    setTarget(NECK_UD, H(NECK_UD, -7), SPEED_FAST);
    setTarget(MOUTH,   P(MOUTH, 41),   SPEED_MOUTH);
    waitMs(260);
  }

  return endAction("EXCITED DONE");
}


// =====================================================
// 9 - YES (nod): sir niche-upar 3 baar
// =====================================================
bool nodYes() {

  startAction();

  TTL.println("YES (NOD)");

  baseline(SPEED_MED);
  setTarget(MOUTH, P(MOUTH, MOUTH_CLOSED_PCT), SPEED_MED);
  settle(true);

  for (int n = 0; n < 3 && !abortFlag; n++) {

    setTarget(NECK_UD, H(NECK_UD, -25), SPEED_FAST);   // niche
    waitMs(300);

    setTarget(NECK_UD, H(NECK_UD, 7), SPEED_FAST);     // upar
    waitMs(300);
  }

  setTarget(NECK_UD, homePose[NECK_UD], SPEED_MED);
  waitMs(300);

  return endAction("YES DONE");
}


// =====================================================
// N - NO (shake): sir left-right 3 baar, eyes saath me
// =====================================================
bool shakeNo() {

  startAction();

  TTL.println("NO (SHAKE)");

  baseline(SPEED_MED);
  setTarget(MOUTH, P(MOUTH, MOUTH_CLOSED_PCT), SPEED_MED);
  settle(true);

  for (int n = 0; n < 3 && !abortFlag; n++) {

    setTarget(NECK_LR, H(NECK_LR, -18), SPEED_FAST);   // left
    setTarget(EYE_LR,  H(EYE_LR,  -14), SPEED_FAST);
    waitMs(340);

    setTarget(NECK_LR, H(NECK_LR, 18), SPEED_FAST);    // right
    setTarget(EYE_LR,  H(EYE_LR,  14), SPEED_FAST);
    waitMs(340);
  }

  setTarget(NECK_LR, homePose[NECK_LR], SPEED_MED);
  setTarget(EYE_LR,  homePose[EYE_LR],  SPEED_MED);
  waitMs(300);

  return endAction("NO DONE");
}


// =====================================================
// L - LOOK AROUND
// Pehle eyes, phir neck: left, right, aur thoda upar
// =====================================================
bool lookAround() {

  startAction();

  TTL.println("LOOK AROUND");

  baseline(SPEED_MED);
  settle(true);

  // Left: pehle eyes, phir neck
  setTarget(EYE_LR, P(EYE_LR, 12), SPEED_MED);
  waitMs(700);
  setTarget(NECK_LR, P(NECK_LR, 34), SPEED_SLOW);
  waitMs(1100);

  // Right
  setTarget(EYE_LR,  P(EYE_LR, 88),  SPEED_MED);
  setTarget(NECK_LR, P(NECK_LR, 66), SPEED_SLOW);
  waitMs(1800);

  // Thoda upar dekho
  setTarget(EYE_LR,  homePose[EYE_LR],  SPEED_MED);
  setTarget(NECK_LR, homePose[NECK_LR], SPEED_SLOW);
  setTarget(EYE_UD,  P(EYE_UD, 94), SPEED_SLOW);
  setTarget(NECK_UD, H(NECK_UD, 15), SPEED_SLOW);
  waitMs(1300);

  return endAction("LOOK AROUND DONE");
}


// =====================================================
// B - GOODBYE
// Hand upar, 4 baar wave, "bye" bolte hue mouth, phir sir niche
// =====================================================
bool goodbye() {

  startAction();

  TTL.println("GOODBYE");

  baseline(SPEED_MED);

  setTarget(HAND_UD, P(HAND_UD, 100), SPEED_MED);
  setTarget(EYE_UD,  P(EYE_UD, 81),   SPEED_MED);
  setTarget(MOUTH,   P(MOUTH, 85),    SPEED_FAST);
  waitMs(900);

  for (int n = 0; n < 4 && !abortFlag; n++) {

    setTarget(HAND_LR, P(HAND_LR, 25), SPEED_FAST);
    setTarget(MOUTH,   P(MOUTH, 12),   SPEED_MOUTH);
    waitMs(300);

    setTarget(HAND_LR, P(HAND_LR, 83), SPEED_FAST);
    setTarget(MOUTH,   P(MOUTH, 90),   SPEED_MOUTH);
    waitMs(300);
  }

  // Bye ke baad sir halka niche
  setTarget(MOUTH,   P(MOUTH, MOUTH_CLOSED_PCT), SPEED_FAST);
  setTarget(NECK_UD, H(NECK_UD, -18), SPEED_MED);
  waitMs(700);

  return endAction("GOODBYE DONE");
}


// =====================================================
// I - INTRO SHOW  (poora demo ek command se)
// =====================================================
void introShow() {

  TTL.println("INTRO SHOW START (0 = stop)");

  if (!greeting())                 return;
  if (!showPause(400))             return;

  if (!speak(2, true))             return;
  if (!showPause(400))             return;

  if (!expressionHappy())          return;
  if (!showPause(400))             return;

  if (!lookAround())               return;
  if (!showPause(400))             return;

  if (!nodYes())                   return;
  if (!showPause(400))             return;

  if (!goodbye())                  return;

  TTL.println("INTRO SHOW DONE");
}


// =====================================================
// W - IDLE / ALIVE MODE
// Robot khada rahe to bhi eyes aur sir halke se hilte rahein.
// '0' bhejne par band.
// =====================================================
bool idleMode() {

  startAction();

  TTL.println("IDLE MODE ON (0 = stop)");

  baseline(SPEED_MED);
  settle(true);

  while (!abortFlag) {

    int r = random(0, 10);

    if (r < 4) {
      // Eyes idhar-udhar
      setTarget(EYE_LR, H(EYE_LR, random(-17, 18)), SPEED_MED);
      setTarget(EYE_UD, P(EYE_UD, random(19, 82)), SPEED_SLOW);
    }
    else if (r < 6) {
      // Sir thoda ghumao, eyes saath me
      int turn = random(-12, 13);
      setTarget(NECK_LR, H(NECK_LR, turn), SPEED_SLOW);
      setTarget(EYE_LR,  H(EYE_LR,  turn), SPEED_MED);
    }
    else if (r < 8) {
      setTarget(NECK_UD, H(NECK_UD, random(-11, 12)), SPEED_SLOW);
    }
    else if (r == 8) {
      setTarget(MOUTH, H(MOUTH, random(-20, 21)), SPEED_SLOW);
    }
    else {
      // Dheere se wapas center
      for (int i = 0; i < TOTAL_SERVO; i++) {
        setTarget(i, homePose[i], SPEED_SLOW);
      }
    }

    waitMs(random(1200, 3500));
  }

  return endAction("IDLE MODE OFF");
}


// =====================================================
// POT MODE (max 3 degree per update, achanak jhatka nahi)
// =====================================================
void controlWithPot() {

  int potValue = readPotAveraged();      // 0..4095

  for (int i = 0; i < TOTAL_SERVO; i++) {

    if (selectedServo != -1 && i != selectedServo) continue;

    int target = map(potValue, 0, 4095, minAngle[i], maxAngle[i]);
    target = constrain(target, minAngle[i], maxAngle[i]);

    int diff = target - currentAngle[i];

    if (abs(diff) >= 2) {
      currentAngle[i] += constrain(diff, -3, 3);
      servo[i].write(currentAngle[i]);
    }

    targetAngle[i] = currentAngle[i];     // baad ke actions isi position se shuru honge
    posF[i]        = (float)currentAngle[i];
  }

  if (millis() - lastPotPrint >= 200) {

    lastPotPrint = millis();

    TTL.print("POT: ");
    TTL.print(potValue);

    for (int i = 0; i < TOTAL_SERVO; i++) {
      TTL.print(" | ");
      TTL.print(servoName[i]);
      TTL.print(": ");
      TTL.print(currentAngle[i]);
    }

    TTL.println();
  }
}


// =====================================================
// HELP
// =====================================================
void printHelp() {

  TTL.println("COMMANDS:");
  TTL.println("1 = HAND UP + EYES UP");
  TTL.println("2 = HAND DOWN + EYES DOWN");
  TTL.println("3 = GREETING");
  TTL.println("0 = HOME / STOP");
  TTL.println("4 = TALK");
  TTL.println("5 = TALK + HAND GESTURE");
  TTL.println("6 = HAPPY");
  TTL.println("7 = SURPRISE");
  TTL.println("8 = THINKING");
  TTL.println("D = SAD");
  TTL.println("E = EXCITED");
  TTL.println("9 = YES (NOD)");
  TTL.println("N = NO (SHAKE)");
  TTL.println("L = LOOK AROUND");
  TTL.println("B = GOODBYE");
  TTL.println("I = INTRO SHOW");
  TTL.println("W = IDLE / ALIVE MODE");
  TTL.println("V = SPEED KNOB % (pot)");
  TTL.println("P = POT MODE (all servos)");
  TTL.println("S0..S6 = POT MODE (single servo)");
  TTL.println("? = HELP");
}


// =====================================================
// SERIAL COMMAND HANDLER
// =====================================================
void handleSerial() {

  while (TTL.available()) {

    char c = TTL.read();

    if (c == '\n' || c == '\r' || c == ' ') continue;

    // 'S' ke baad servo number (0..6)
    if (waitingServoNumber) {

      waitingServoNumber = false;

      if (c >= '0' && c <= '6') {
        selectedServo = c - '0';
        potMode = true;

        TTL.print("POT MODE - ONLY ");
        TTL.println(servoName[selectedServo]);
      }
      else {
        TTL.println("Galat number. S0 se S6 likho.");
      }

      continue;
    }

    switch (c) {

      case '1':
        handUp();
        break;

      case '2':
        handDown();
        break;

      case '3':
        greeting();
        break;

      case '0':
        robotHome();
        break;

      case '4':
        speak(TALK_SENTENCES, false);
        break;

      case '5':
        speak(TALK_SENTENCES, true);
        break;

      case '6':
        expressionHappy();
        break;

      case '7':
        expressionSurprise();
        break;

      case '8':
        expressionThinking();
        break;

      case 'D':
      case 'd':
        expressionSad();
        break;

      case 'E':
      case 'e':
        expressionExcited();
        break;

      case '9':
        nodYes();
        break;

      case 'N':
      case 'n':
        shakeNo();
        break;

      case 'L':
      case 'l':
        lookAround();
        break;

      case 'B':
      case 'b':
        goodbye();
        break;

      case 'I':
      case 'i':
        introShow();
        break;

      case 'W':
      case 'w':
        idleMode();
        break;

      case 'P':
      case 'p':
        selectedServo = -1;
        potMode = true;
        TTL.println("POT MODE - ALL SERVOS");
        break;

      case 'S':
      case 's':
        waitingServoNumber = true;
        TTL.println("Servo number likho (0-6)");
        break;

      case 'V':
      case 'v':
        TTL.print("SPEED KNOB: ");
        TTL.print(speedPct);
        TTL.println(" %");
        break;

      case '?':
      case 'H':
      case 'h':
        printHelp();
        break;

      default:
        TTL.println("Unknown command. ? likho help ke liye.");
        break;
    }
  }
}


// =====================================================
// SETUP
// =====================================================
void setup() {

  initLimits();

  TTL.begin(115200);

  analogReadResolution(12);

  speedPct = knobPercent(readPotAveraged());

  randomSeed(analogRead(POT_PIN) + micros());

  delay(1000);

  TTL.println();
  TTL.println("7 SERVO HUMANOID ROBOT - V5");
  TTL.println("---------------------------");

  // Servo ek ek karke attach (saath me start par current surge aata hai)
  for (int i = 0; i < TOTAL_SERVO; i++) {

    servo[i].write(homePose[i]);
    servo[i].attach(servoPins[i]);      // 0..180 = 544..2400 us (default)
    servo[i].write(homePose[i]);

    delay(300);
  }

  // Angle asli angle se match na kare to:
  //   servo[i].attach(servoPins[i], 500, 2500);

  delay(1000);

  TTL.print("SPEED KNOB: ");
  TTL.print(speedPct);
  TTL.println(" %");

  TTL.println("ROBOT READY");
  printHelp();
}


// =====================================================
// MAIN LOOP
// =====================================================
void loop() {

  handleSerial();

  if (potMode) {

    if (millis() - lastPotRead >= 30) {

      lastPotRead = millis();

      controlWithPot();
    }
  }
}
