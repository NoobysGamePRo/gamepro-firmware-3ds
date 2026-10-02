// GamePRo Standard Sketch v4.6
// Special thanks to Westini who helped tidy the original sketch.
//
// Changes from v4.5:
//   - Servo pin assignments stored in EEPROM (fields 25-29 in the CSV).
//     The Python app can now change which Arduino pin each servo is wired
//     to without reflashing firmware.  Pins take effect immediately and
//     survive power cycles.
//   - 'q' now returns 30 comma-separated values (25 calibration + 5 pins).
//   - 'w' accepts 25 (legacy) or 30 values; 30-value writes update pins
//     and reattach servos live.
//   - Old EEPROM data (v4.5) still loads correctly — pin fields default to
//     the hardcoded values below when the EEPROM bytes are out of range.

#include <Servo.h>
#include <EEPROM.h>

#define READ_LIGHT           'B'   // alias for READ_LIGHT_ADVANCED (backwards compat)
#define READ_LIGHT_ADVANCED  'C'   // returns raw LDR value 0-255
#define HOLD_UP              '8'
#define HOLD_DOWN            '2'
#define HOLD_LEFT            '4'
#define HOLD_RIGHT           '6'
#define PRESS_UP             'e'
#define PRESS_DOWN           'd'
#define PRESS_LEFT           's'
#define PRESS_RIGHT          'f'
#define BUTTON_A             'a'
#define BUTTON_B             'b'
#define BUTTON_X             'x'
#define BUTTON_Y             'y'
#define RELEASE_ALL          '0'
#define SOFT_RESET_1         'S'
#define SOFT_RESET_2         'Z'
#define WONDER_TRADE         'W'
#define ACK                  'K'   // sent back to Python when a command is complete
#define READ_CALIBRATION     'q'   // sends calibration CSV + \n (no ACK)
#define WRITE_CALIBRATION    'w'   // receives calibration CSV, saves to EEPROM, sends ACK

#define LDR_SAMPLES 4   // ADC readings to average for stable light sensor value

// ── EEPROM calibration ────────────────────────────────────────────────────────
#define EEPROM_MAGIC 0xA7
#define EEPROM_ADDR  0

struct CalibData {
  byte magic;
  int  leftMax,       rightMax,      leftrightOff;
  int  upMax,         downMax,       updownOff;
  int  YMax,          AMax,          AYOff;
  int  BMax,          XMax,          BXOff;
  int  SRMax,         SROff,         WMax;
  int  arrowBackoffU, arrowBackoffD, arrowBackoffL, arrowBackoffR;
  int  arrow_releaseU, arrow_releaseD, arrow_releaseL, arrow_releaseR;
  int  button_release, prePress;
  // v4.6: servo pin assignments (fields 25-29 in CSV)
  // Order: BX(pin2), AY(pin3), SR(pin6), LR(pin7), UD(pin8)
  byte pinBX, pinAY, pinSR, pinLR, pinUD;
};

// ── Servos ────────────────────────────────────────────────────────────────────
Servo myservo_1;   // Left / Right
Servo myservo_2;   // Up / Down
Servo myservo_3;   // A / Y
Servo myservo_4;   // B / X
Servo myservo_5;   // Soft Reset / Wonder Trade

// ── Calibration values (defaults — overwritten from EEPROM on boot if saved) ──

// Left / Right servo positions
int leftMax      = 80;
int rightMax     = 100;
int leftrightOff = 90;

// Up / Down servo positions
int upMax     = 80;
int downMax   = 100;
int updownOff = 90;

// A / Y servo positions
int YMax  = 80;
int AMax  = 100;
int AYOff = 90;

// B / X servo positions
int BMax  = 80;
int XMax  = 100;
int BXOff = 90;

// Soft Reset / Wonder Trade servo positions
int SRMax = 80;
int SROff = 90;
int WMax  = 100;

// D-pad backoff (degrees pulled back after reaching pressed position for hold)
int arrowBackoffU = 5;
int arrowBackoffD = 5;
int arrowBackoffL = 5;
int arrowBackoffR = 5;

// Timing (milliseconds)
int arrow_releaseU = 100;
int arrow_releaseD = 100;
int arrow_releaseL = 100;
int arrow_releaseR = 100;
int button_release = 120;
int prePress       = 200;

// v4.6: Servo pin assignments (defaults match hardcoded v4.5 pins)
byte pinLR = 7;   // myservo_1 — Left / Right
byte pinUD = 8;   // myservo_2 — Up / Down
byte pinAY = 3;   // myservo_3 — A / Y
byte pinBX = 2;   // myservo_4 — B / X
byte pinSR = 6;   // myservo_5 — Soft Reset / Wonder Trade

// Light sensor
int  LDR = 0;
int  v1  = 0;
byte b1  = 0;


// ── EEPROM helpers ────────────────────────────────────────────────────────────

void loadCalibration() {
  CalibData cal;
  EEPROM.get(EEPROM_ADDR, cal);
  if (cal.magic != EEPROM_MAGIC) return;   // no saved data — use defaults

  leftMax       = cal.leftMax;       rightMax      = cal.rightMax;
  leftrightOff  = cal.leftrightOff;
  upMax         = cal.upMax;         downMax       = cal.downMax;
  updownOff     = cal.updownOff;
  YMax          = cal.YMax;          AMax          = cal.AMax;
  AYOff         = cal.AYOff;
  BMax          = cal.BMax;          XMax          = cal.XMax;
  BXOff         = cal.BXOff;
  SRMax         = cal.SRMax;         SROff         = cal.SROff;
  WMax          = cal.WMax;
  arrowBackoffU = cal.arrowBackoffU; arrowBackoffD = cal.arrowBackoffD;
  arrowBackoffL = cal.arrowBackoffL; arrowBackoffR = cal.arrowBackoffR;
  arrow_releaseU = cal.arrow_releaseU; arrow_releaseD = cal.arrow_releaseD;
  arrow_releaseL = cal.arrow_releaseL; arrow_releaseR = cal.arrow_releaseR;
  button_release = cal.button_release; prePress     = cal.prePress;

  // Load pin assignments; reject out-of-range bytes (old v4.5 EEPROM will
  // have 0xFF / garbage here — constrain keeps defaults in that case).
  if (cal.pinBX >= 2 && cal.pinBX <= 13) pinBX = cal.pinBX;
  if (cal.pinAY >= 2 && cal.pinAY <= 13) pinAY = cal.pinAY;
  if (cal.pinSR >= 2 && cal.pinSR <= 13) pinSR = cal.pinSR;
  if (cal.pinLR >= 2 && cal.pinLR <= 13) pinLR = cal.pinLR;
  if (cal.pinUD >= 2 && cal.pinUD <= 13) pinUD = cal.pinUD;
}

void saveCalibration() {
  CalibData cal;
  cal.magic        = EEPROM_MAGIC;
  cal.leftMax      = leftMax;       cal.rightMax     = rightMax;
  cal.leftrightOff = leftrightOff;
  cal.upMax        = upMax;         cal.downMax      = downMax;
  cal.updownOff    = updownOff;
  cal.YMax         = YMax;          cal.AMax         = AMax;
  cal.AYOff        = AYOff;
  cal.BMax         = BMax;          cal.XMax         = XMax;
  cal.BXOff        = BXOff;
  cal.SRMax        = SRMax;         cal.SROff        = SROff;
  cal.WMax         = WMax;
  cal.arrowBackoffU = arrowBackoffU; cal.arrowBackoffD = arrowBackoffD;
  cal.arrowBackoffL = arrowBackoffL; cal.arrowBackoffR = arrowBackoffR;
  cal.arrow_releaseU = arrow_releaseU; cal.arrow_releaseD = arrow_releaseD;
  cal.arrow_releaseL = arrow_releaseL; cal.arrow_releaseR = arrow_releaseR;
  cal.button_release = button_release; cal.prePress   = prePress;
  cal.pinBX = pinBX; cal.pinAY = pinAY; cal.pinSR = pinSR;
  cal.pinLR = pinLR; cal.pinUD = pinUD;
  EEPROM.put(EEPROM_ADDR, cal);
}


void setup()
{
  Serial.begin(9600);
  loadCalibration();   // Load from EEPROM if available; else use hardcoded defaults
  myservo_1.attach(pinLR);
  myservo_2.attach(pinUD);
  myservo_3.attach(pinAY);
  myservo_4.attach(pinBX);
  myservo_5.attach(pinSR);
  pinMode(LDR, INPUT);

  myservo_1.write(leftrightOff);
  myservo_2.write(updownOff);
  myservo_3.write(AYOff);
  myservo_4.write(BXOff);
  myservo_5.write(SROff);
}


void loop()
{
  if (Serial.available() > 0)
  {
    int letter = Serial.read();

    switch (letter) {

      // ── Light sensor (raw value) ─────────────────────────────────────────
      case READ_LIGHT:
      case READ_LIGHT_ADVANCED:
        v1 = 0;
        for (int i = 0; i < LDR_SAMPLES; i++) {
          v1 += analogRead(LDR);
          delay(3);
        }
        v1 /= LDR_SAMPLES;
        b1 = v1 / 4;
        Serial.write(b1);
        break;

      // ── Read calibration ─────────────────────────────────────────────────
      // Sends 30 comma-separated values (25 calibration + 5 pin assignments)
      // terminated by \n.  No ACK byte — the newline is the response terminator.
      case READ_CALIBRATION:
        Serial.print(leftMax);        Serial.print(',');
        Serial.print(rightMax);       Serial.print(',');
        Serial.print(leftrightOff);   Serial.print(',');
        Serial.print(upMax);          Serial.print(',');
        Serial.print(downMax);        Serial.print(',');
        Serial.print(updownOff);      Serial.print(',');
        Serial.print(YMax);           Serial.print(',');
        Serial.print(AMax);           Serial.print(',');
        Serial.print(AYOff);          Serial.print(',');
        Serial.print(BMax);           Serial.print(',');
        Serial.print(XMax);           Serial.print(',');
        Serial.print(BXOff);          Serial.print(',');
        Serial.print(SRMax);          Serial.print(',');
        Serial.print(SROff);          Serial.print(',');
        Serial.print(WMax);           Serial.print(',');
        Serial.print(arrowBackoffU);  Serial.print(',');
        Serial.print(arrowBackoffD);  Serial.print(',');
        Serial.print(arrowBackoffL);  Serial.print(',');
        Serial.print(arrowBackoffR);  Serial.print(',');
        Serial.print(arrow_releaseU); Serial.print(',');
        Serial.print(arrow_releaseD); Serial.print(',');
        Serial.print(arrow_releaseL); Serial.print(',');
        Serial.print(arrow_releaseR); Serial.print(',');
        Serial.print(button_release); Serial.print(',');
        Serial.print(prePress);       Serial.print(',');   // field 24
        Serial.print(pinBX);          Serial.print(',');   // field 25 — X/B  pin
        Serial.print(pinAY);          Serial.print(',');   // field 26 — A/Y  pin
        Serial.print(pinSR);          Serial.print(',');   // field 27 — SR   pin
        Serial.print(pinLR);          Serial.print(',');   // field 28 — LR   pin
        Serial.println(pinUD);                             // field 29 — UD   pin
        break;

      // ── Write calibration ────────────────────────────────────────────────
      // Accepts 25 values (legacy) or 30 values (v4.6 with pins).
      // A 30-value write also reattaches servos to the new pins immediately.
      case WRITE_CALIBRATION: {
        String line = Serial.readStringUntil('\n');
        line.trim();
        char buf[160];
        line.toCharArray(buf, sizeof(buf));
        int vals[30];
        int idx = 0;
        char* token = strtok(buf, ",");
        while (token && idx < 30) {
          vals[idx++] = atoi(token);
          token = strtok(NULL, ",");
        }
        if (idx >= 25) {
          leftMax = vals[0];  rightMax = vals[1];  leftrightOff = vals[2];
          upMax   = vals[3];  downMax  = vals[4];  updownOff    = vals[5];
          YMax    = vals[6];  AMax     = vals[7];  AYOff        = vals[8];
          BMax    = vals[9];  XMax     = vals[10]; BXOff        = vals[11];
          SRMax   = vals[12]; SROff    = vals[13]; WMax         = vals[14];
          arrowBackoffU = vals[15]; arrowBackoffD = vals[16];
          arrowBackoffL = vals[17]; arrowBackoffR = vals[18];
          arrow_releaseU = vals[19]; arrow_releaseD = vals[20];
          arrow_releaseL = vals[21]; arrow_releaseR = vals[22];
          button_release = vals[23]; prePress       = vals[24];

          if (idx == 30) {
            pinBX = constrain(vals[25], 2, 13);
            pinAY = constrain(vals[26], 2, 13);
            pinSR = constrain(vals[27], 2, 13);
            pinLR = constrain(vals[28], 2, 13);
            pinUD = constrain(vals[29], 2, 13);
            // Reattach servos to updated pins and move to resting positions
            myservo_1.detach(); myservo_1.attach(pinLR); myservo_1.write(leftrightOff);
            myservo_2.detach(); myservo_2.attach(pinUD); myservo_2.write(updownOff);
            myservo_3.detach(); myservo_3.attach(pinAY); myservo_3.write(AYOff);
            myservo_4.detach(); myservo_4.attach(pinBX); myservo_4.write(BXOff);
            myservo_5.detach(); myservo_5.attach(pinSR); myservo_5.write(SROff);
          }
          saveCalibration();
        }
        Serial.write(ACK);
        break;
      }

      // ── D-pad hold ───────────────────────────────────────────────────────
      case HOLD_UP:
        releaseAll();
        myservo_2.write(upMax);
        delay(prePress);
        myservo_2.write(upMax + arrowBackoffU);
        Serial.write(ACK);
        break;
      case HOLD_DOWN:
        releaseAll();
        myservo_2.write(downMax);
        delay(prePress);
        myservo_2.write(downMax - arrowBackoffD);
        Serial.write(ACK);
        break;
      case HOLD_LEFT:
        releaseAll();
        myservo_1.write(leftMax);
        delay(prePress);
        myservo_1.write(leftMax + arrowBackoffL);
        Serial.write(ACK);
        break;
      case HOLD_RIGHT:
        releaseAll();
        myservo_1.write(rightMax);
        delay(prePress);
        myservo_1.write(rightMax - arrowBackoffR);
        Serial.write(ACK);
        break;

      // ── D-pad press and release ───────────────────────────────────────────
      case PRESS_UP:
        releaseAll();
        myservo_2.write(upMax);
        delay(arrow_releaseU);
        myservo_2.write(updownOff);
        Serial.write(ACK);
        break;
      case PRESS_DOWN:
        releaseAll();
        myservo_2.write(downMax);
        delay(arrow_releaseD);
        myservo_2.write(updownOff);
        Serial.write(ACK);
        break;
      case PRESS_LEFT:
        releaseAll();
        myservo_1.write(leftMax);
        delay(arrow_releaseL);
        myservo_1.write(leftrightOff);
        Serial.write(ACK);
        break;
      case PRESS_RIGHT:
        releaseAll();
        myservo_1.write(rightMax);
        delay(arrow_releaseR);
        myservo_1.write(leftrightOff);
        Serial.write(ACK);
        break;

      // ── Face buttons ─────────────────────────────────────────────────────
      case BUTTON_A:
        releaseAll();
        myservo_3.write(AMax);
        delay(button_release);
        myservo_3.write(AYOff);
        Serial.write(ACK);
        break;
      case BUTTON_B:
        releaseAll();
        myservo_4.write(BMax);
        delay(button_release);
        myservo_4.write(BXOff);
        Serial.write(ACK);
        break;
      case BUTTON_X:
        releaseAll();
        myservo_4.write(XMax);
        delay(button_release);
        myservo_4.write(BXOff);
        Serial.write(ACK);
        break;
      case BUTTON_Y:
        releaseAll();
        myservo_3.write(YMax);
        delay(button_release);
        myservo_3.write(AYOff);
        Serial.write(ACK);
        break;

      // ── Soft Reset 1 ─────────────────────────────────────────────────────
      case SOFT_RESET_1:
        releaseAll();
        myservo_5.write(SRMax);
        delay(500);
        myservo_5.write(SROff);
        Serial.write(ACK);
        break;

      // ── Soft Reset 2 ─────────────────────────────────────────────────────
      case SOFT_RESET_2:
        releaseAll();
        myservo_5.write(SRMax);
        myservo_3.write(AMax);
        myservo_4.write(BMax);
        delay(500);
        myservo_5.write(SROff);
        myservo_3.write(AYOff);
        myservo_4.write(BXOff);
        Serial.write(ACK);
        break;

      // ── Wonder Trade / + (Switch) ─────────────────────────────────────────
      case WONDER_TRADE:
        releaseAll();
        myservo_5.write(WMax);
        delay(500);
        myservo_5.write(SROff);
        Serial.write(ACK);
        break;

      // ── Release all ──────────────────────────────────────────────────────
      case RELEASE_ALL:
        releaseAll();
        Serial.write(ACK);
        break;

      // ── Unknown bytes — silently ignored ──────────────────────────────────
      default:
        break;
    }
  }
}


void releaseAll() {
  myservo_1.write(leftrightOff);
  myservo_2.write(updownOff);
  myservo_3.write(AYOff);
  myservo_4.write(BXOff);
  myservo_5.write(SROff);
}
