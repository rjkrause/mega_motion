#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include <avr/wdt.h>
#include <math.h>
#include <AccelStepper.h>
#include <Servo.h>
#include <VL53L0X.h>

// ============================================================================
// 1. BEZKONFLIKTNI MAPOVANI PINU RAMPS 1.6 (ARDUINO MEGA 2560) V2.3
// ============================================================================
// Krokove motory (X = A1 rameno, Y = A2 predlokti, Z = zdvih)
#define A1_STEP_PIN       54  // A0
#define A1_DIR_PIN        55  // A1
#define A1_ENABLE_PIN     38

#define A2_STEP_PIN       60  // A6
#define A2_DIR_PIN        61  // A7
#define A2_ENABLE_PIN     56  // A2

#define Z_STEP_PIN        46
#define Z_DIR_PIN         48
#define Z_ENABLE_PIN      62  // A8

// Koncove spinace pohromade v bloku Endstops (X-, X+, Y-)
// Piny Z- (D18 / TX1) a Z+ (D19 / RX1) jsou uvolnene pro Serial1 (PLC)!
#define A1_ENDSTOP_PIN    3   // X- (Rameno A1)
#define Z_ENDSTOP_PIN     2   // X+ (Horni doraz Z - presunuto z D19)
#define A2_ENDSTOP_PIN    14  // Y- (Predlokti A2)

// Vsechny 4 servo kanaly RAMPS 1.6 (napajet z externiho 5V DC/DC menice!)
#define SERVO1_PIN        11  // W  - Zapesti (Wrist)
#define SERVO2_PIN        6   // G  - Chapadlo / naklon trysky (Gripper)
#define SERVO3_PIN        5   // S3 - Pomocny kanal 3
#define SERVO4_PIN        4   // S4 - Pomocny kanal 4

// Davkovaci tryska - 12V ventil primo na silovem FET vystupu D8 (Timer 4 PWM)
#define VALVE_FET_PIN     8

// PLC Vstupy START / STOP na spodnim radku AUX-1 (D0/D1 zustava ciste pro USB)
#define PLC_START_PIN     57  // A3 (AUX-1) - Impuls START cyklu proti GND
#define PLC_STOP_PIN      58  // A4 (AUX-1) - Bezpecnostni STOP / E-STOP (NC proti GND)

// Volba programu na spodnim radku AUX-2 (vsechny 4 piny vedle sebe u 5V)
#define PLC_PROG0_PIN     59  // A5  (AUX-2) - Bit 0 volby programu
#define PLC_PROG1_PIN     64  // A10 (AUX-2) - Bit 1 volby programu
#define PLC_PROG2_PIN     44  // D44 (AUX-2) - Bit 2 volby programu
#define PLC_PROG_RES_PIN  66  // A12 (AUX-2) - Rezerva / Bit 3

// PLC Digitalni vystupy na konektoru AUX-3
#define PLC_OUT_ACTIVE_LOW 1
#define PLC_OUT_READY_PIN  50 // MISO (AUX-3) - Robot pripraven
#define PLC_OUT_DONE_PIN   51 // MOSI (AUX-3) - Cyklus dokoncen
#define PLC_OUT_ALARM_PIN  52 // SCK  (AUX-3) - Porucha / STOP
#define PLC_OUT_BUSY_PIN   53 // SS   (AUX-3) - Robot v pohybu / davkuje
#define PLC_OUT_SPARE_PIN  49 // D49  (AUX-3) - Rezervni vystup 5

// Komunikacni kanaly (vsechny 3 bezi soucasne na 115200 Bd):
// - Serial  (D0/D1)   : USB konzole / PC
// - Serial1 (D18/D19) : PLC ASCII komunikace (konektor Z- TX1 / Z+ RX1)
// - Serial2 (D16/D17) : ESP32-C3 Supermini (AUX-4 TX2/RX2, TX2 pres delic 1k/2k!)
#define UART_BAUDRATE     115200

// ============================================================================
// 2. GEOMETRIE, PREVODY A MAXIMALNI LIMITY DYNAMIKY PYBOT SCARA
// ============================================================================
const float L1_MM         = 91.61f;   // Presna delka hlavniho ramene [mm]
const float L2_MM         = 105.92f;  // Presna delka predlokti [mm] (+ sysCfg.toolOffsetMm)
const float NODATA_VAL    = -20000.0f;// Zastupna hodnota pro nezmenenou osu/parametr

const float A1_MIN_DEG    = -120.0f;
const float A1_MAX_DEG    =  120.0f;
const float A2_MIN_DEG    = -140.0f;
const float A2_MAX_DEG    =  140.0f;
const float Z_MIN_MM      = -145.0f;
const float Z_MAX_MM      =  0.0f;
const float MIN_RADIUS_MM =  15.0f;   // |91.61 - 105.92| = 14.31 mm + bezpecna rezerva

// Prevody (1/8 mikrokrok = 2 jumpery MS1+MS2 = 1600 kroku/ot)
const float MICROSTEPS       = 8.0f;
const float MOTOR_STEPS_REV  = 200.0f * MICROSTEPS;
const float STEPS_PER_DEG_A1 = (MOTOR_STEPS_REV * (72.0f / 16.0f)) / 360.0f;                  // 20.000 kroku/deg
const float STEPS_PER_DEG_A2 = (MOTOR_STEPS_REV * (62.0f / 16.0f) * (62.0f / 33.0f)) / 360.0f; // 32.357 kroku/deg
const float STEPS_PER_MM_Z   = MOTOR_STEPS_REV / 2.0f;                                         // 800.000 kroku/mm

// Smer otaceni motoru (1 nebo -1)
const int DIR_A1 = 1;
const int DIR_A2 = 1;
const int DIR_Z  = 1;

// 100% stropni hodnoty rychlosti a zrychleni (skalovane posuvniky 5..100 %)
const float MAX_SPEED_A1        = 2400.0f; // 120 deg/s
const float MAX_ACCEL_A1        = 4500.0f;
const float MAX_SPEED_A2        = 3200.0f; // 100 deg/s
const float MAX_ACCEL_A2        = 5500.0f;
const float MAX_SPEED_Z         = 8000.0f; // 10 mm/s
const float MAX_ACCEL_Z         = 14000.0f;

const float MAX_LIN_SPEED_MM_S  = 60.0f;   // 100% linearni rychlost po primce [mm/s]
const float MAX_LIN_ACCEL_MM_S2 = 140.0f;  // 100% linearni zrychleni [mm/s^2]

// ============================================================================
// 3. STRUKTURY PRO EEPROM (KONFIGURACE, KALIBRACE + 8 PROGRAMU x 20 BODU)
// ============================================================================
const uint32_t EEPROM_MAGIC = 0x50594236UL; // "PYB6"
const uint8_t  MAX_PROGRAMS = 8;
const uint8_t  MAX_POINTS   = 20;

struct LubPoint {
    float x;                 // [mm]
    float y;                 // [mm]
    float z;                 // [mm] pracovni vyska mazani
    uint8_t speedPct;        // 5..100 % lokalni rychlost kroku
    uint8_t accelPct;        // 5..100 % lokalni zrychleni kroku
    uint8_t wristDeg;        // 0..180 deg (Servo 1 - D11)
    uint8_t gripDeg;         // 0..180 deg (Servo 2 - D6)
    uint16_t doseMs;         // Doba otevreni ventilu [ms]
    uint8_t dosePwm;         // PWM vykon ventilu D8 (1..255, 0 = plny vykon 255)
    uint16_t expectedLaser;  // 0 = nekontrolovat, >0 = ocekavana vzdalenost [mm] (+/-15 mm)
    uint8_t linearMove;      // 0 = rychly kloubovy pohyb, 1 = plynula primka LIN_XY
};

struct ProgramData {
    uint8_t pointCount;
    float safeZ;             // Bezpecna prejezdova vyska [mm]
    LubPoint points[MAX_POINTS];
};

struct SystemConfig {
    uint32_t magic;
    uint8_t estopMonitorEnabled; // 0 = vypnuto na stole, 1 = hlida NC smycku na D58
    uint8_t activeProgram;       // 0..7
    int8_t defaultElbow;         // 1 nebo -1

    // Globalni dynamika (ovladatelna posuvniky 5..100 %)
    uint8_t speedXYPct;          // Rychlost XY [%]
    uint8_t speedZPct;           // Rychlost Z [%]
    uint8_t accelXYPct;          // Zrychleni XY [%]
    uint8_t accelZPct;           // Zrychleni Z [%]

    // Kalibracni offsety
    float offsetA1Deg;           // Poloha koncaku A1 vuci geometricke nule [deg]
    float offsetA2Deg;           // Poloha koncaku A2 vuci geometricke nule [deg]
    float offsetZMm;             // Poloha koncaku Z vuci horni nule [mm]
    float toolOffsetMm;          // Korekce delky trysky na rameni L2 [mm]
    int8_t servoOffset[4];       // Jemny trim stredu serv S1..S4 [-45..+45 deg]
};

// ============================================================================
// 4. GLOBALNI OBJEKTY A STAVOVY AUTOMAT
// ============================================================================
AccelStepper stepperA1(AccelStepper::DRIVER, A1_STEP_PIN, A1_DIR_PIN);
AccelStepper stepperA2(AccelStepper::DRIVER, A2_STEP_PIN, A2_DIR_PIN);
AccelStepper stepperZ(AccelStepper::DRIVER, Z_STEP_PIN, Z_DIR_PIN);

Servo servos[4];
const uint8_t SERVO_PINS[4] = {SERVO1_PIN, SERVO2_PIN, SERVO3_PIN, SERVO4_PIN};
uint8_t servoLogicalAngles[4] = {90, 90, 90, 90};

VL53L0X laserSensor;
bool laserAvailable = false;

enum RobotState {
    STATE_IDLE,
    STATE_MOVING,
    STATE_HOMING,
    STATE_DOSING,
    STATE_ESTOP
};

RobotState currentState = STATE_IDLE;
bool isHomed = false;
bool motorsEnabled = false;

SystemConfig sysCfg;
ProgramData currentProg;

// Neblokujici casovac davkovaciho ventilu na D8
bool valveOpen = false;
unsigned long valveCloseAtMs = 0;

// Plynuly 100Hz linearni interpolator (bez zastavovani mezi segmenty)
struct LinearMove {
    bool active = false;
    bool finishing = false;
    float startX = 0, startY = 0, startZ = 0;
    float endX = 0, endY = 0, endZ = 0;
    float totalDist = 0;
    float traveledDist = 0;
    float cmdSpeedScale = 1.0f;
    float cmdAccelScale = 1.0f;
    unsigned long lastTickUs = 0;
    int elbowDir = 1;
    long finalGoal1 = 0, finalGoal2 = 0, finalGoal3 = 0;
} linMove;

// Automaticky mazaci cyklus
bool autoRunning = false;
uint8_t autoPointIdx = 0;
uint8_t autoSubStep = 0;

uint8_t homingStep = 0;
bool lastPlcStartState = HIGH;
unsigned long lastPlcStartDebounceMs = 0;

// Prijmove buffery pro vsechny 3 seriove kanaly
String usbCmdBuf = "";
String plcCmdBuf = "";
String espCmdBuf = "";

// ============================================================================
// 5. DOPREDNA A INVERZNI SCARA KINEMATIKA (S KOREKCI DELKY TRYSKY)
// ============================================================================
float getEffectiveL2() {
    return L2_MM + sysCfg.toolOffsetMm;
}

float getCurrentA1Deg() { return (stepperA1.currentPosition() / STEPS_PER_DEG_A1) * DIR_A1; }
float getCurrentA2Deg() { return (stepperA2.currentPosition() / STEPS_PER_DEG_A2) * DIR_A2; }
float getCurrentZMm()   { return (stepperZ.currentPosition()  / STEPS_PER_MM_Z)   * DIR_Z;  }

void forwardKinematics(float a1Deg, float a2Deg, float &x, float &y) {
    float l2 = getEffectiveL2();
    float t1 = a1Deg * DEG_TO_RAD;
    float t2 = a2Deg * DEG_TO_RAD;
    x = L1_MM * cosf(t1) + l2 * cosf(t1 + t2);
    y = L1_MM * sinf(t1) + l2 * sinf(t1 + t2);
}

bool solveIKBranch(float x, float y, int elbowDir, float &a1Deg, float &a2Deg) {
    float l2 = getEffectiveL2();
    float r2 = x * x + y * y;
    float r = sqrtf(r2);
    float rMax = L1_MM + l2;
    float rMin = fabsf(L1_MM - l2);

    if (r > rMax + 0.05f || r < rMin - 0.05f || r < MIN_RADIUS_MM) return false;

    float cosT2 = (r2 - L1_MM * L1_MM - l2 * l2) / (2.0f * L1_MM * l2);
    cosT2 = constrain(cosT2, -1.0f, 1.0f);

    float t2 = (elbowDir >= 0 ? 1.0f : -1.0f) * acosf(cosT2);
    float k1 = L1_MM + l2 * cosf(t2);
    float k2 = l2 * sinf(t2);
    float t1 = atan2f(y, x) - atan2f(k2, k1);

    while (t1 > PI)  t1 -= TWO_PI;
    while (t1 <= -PI) t1 += TWO_PI;

    float deg1 = t1 * RAD_TO_DEG;
    float deg2 = t2 * RAD_TO_DEG;

    if (deg1 < A1_MIN_DEG || deg1 > A1_MAX_DEG) return false;
    if (deg2 < A2_MIN_DEG || deg2 > A2_MAX_DEG) return false;

    a1Deg = deg1;
    a2Deg = deg2;
    return true;
}

bool inverseKinematics(float x, float y, int preferredElbow, float &a1Deg, float &a2Deg, bool strictElbow = false) {
    if (solveIKBranch(x, y, preferredElbow, a1Deg, a2Deg)) return true;
    if (!strictElbow && solveIKBranch(x, y, -preferredElbow, a1Deg, a2Deg)) return true;
    return false;
}

// ============================================================================
// 6. EEPROM, VENTIL D8, PLC VYSTUPY, SERVA (S TRIMEM) A LASER
// ============================================================================
int getProgramEepromAddr(uint8_t progIdx) {
    return sizeof(SystemConfig) + (progIdx % MAX_PROGRAMS) * sizeof(ProgramData);
}

void saveSystemConfig() {
    sysCfg.magic = EEPROM_MAGIC;
    EEPROM.put(0, sysCfg);
}

void saveProgramToEeprom(uint8_t progIdx) {
    if (progIdx >= MAX_PROGRAMS) return;
    EEPROM.put(getProgramEepromAddr(progIdx), currentProg);
}

void loadProgramFromEeprom(uint8_t progIdx) {
    if (progIdx >= MAX_PROGRAMS) return;
    EEPROM.get(getProgramEepromAddr(progIdx), currentProg);
    if (currentProg.pointCount > MAX_POINTS) {
        currentProg.pointCount = 0;
        currentProg.safeZ = -5.0f;
    }
    sysCfg.activeProgram = progIdx;
}

void setServoChannel(uint8_t chIdx, int logicalAngle) {
    if (chIdx >= 4) return;
    logicalAngle = constrain(logicalAngle, 0, 180);
    servoLogicalAngles[chIdx] = (uint8_t)logicalAngle;
    int physicalAngle = constrain(logicalAngle + (int)sysCfg.servoOffset[chIdx], 0, 180);
    servos[chIdx].write(physicalAngle);
}

void initEepromStorage() {
    EEPROM.get(0, sysCfg);
    if (sysCfg.magic != EEPROM_MAGIC || sysCfg.activeProgram >= MAX_PROGRAMS) {
        memset(&sysCfg, 0, sizeof(SystemConfig));
        sysCfg.magic = EEPROM_MAGIC;
        sysCfg.estopMonitorEnabled = 0;
        sysCfg.activeProgram = 0;
        sysCfg.defaultElbow = 1;
        sysCfg.speedXYPct = 70;
        sysCfg.speedZPct  = 80;
        sysCfg.accelXYPct = 60;
        sysCfg.accelZPct  = 75;
        sysCfg.offsetA1Deg = 0.0f;
        sysCfg.offsetA2Deg = 0.0f;
        sysCfg.offsetZMm   = 0.0f;
        sysCfg.toolOffsetMm = 0.0f;
        saveSystemConfig();

        memset(&currentProg, 0, sizeof(ProgramData));
        currentProg.pointCount = 0;
        currentProg.safeZ = -5.0f;
        for (uint8_t i = 0; i < MAX_PROGRAMS; i++) {
            saveProgramToEeprom(i);
        }
    } else {
        sysCfg.speedXYPct = constrain(sysCfg.speedXYPct, 5, 100);
        sysCfg.speedZPct  = constrain(sysCfg.speedZPct,  5, 100);
        sysCfg.accelXYPct = constrain(sysCfg.accelXYPct, 5, 100);
        sysCfg.accelZPct  = constrain(sysCfg.accelZPct,  5, 100);
        loadProgramFromEeprom(sysCfg.activeProgram);
    }
}

void setValveFet(uint8_t pwmVal) {
    if (pwmVal == 0) {
        analogWrite(VALVE_FET_PIN, 0);
        digitalWrite(VALVE_FET_PIN, LOW);
        valveOpen = false;
    } else if (pwmVal >= 255) {
        analogWrite(VALVE_FET_PIN, 255);
        digitalWrite(VALVE_FET_PIN, HIGH);
        valveOpen = true;
    } else {
        analogWrite(VALVE_FET_PIN, pwmVal);
        valveOpen = true;
    }
}

void setPlcOutput(uint8_t pin, bool active) {
    digitalWrite(pin, (PLC_OUT_ACTIVE_LOW ? (active ? LOW : HIGH) : (active ? HIGH : LOW)));
}

void setMotorsEnabled(bool en) {
    motorsEnabled = en;
    if (en) {
        stepperA1.enableOutputs();
        stepperA2.enableOutputs();
        stepperZ.enableOutputs();
    } else {
        stepperA1.disableOutputs();
        stepperA2.disableOutputs();
        stepperZ.disableOutputs();
    }
}

// Odesle odpoved/telemetrii na vsechny 3 kanaly (USB, PLC Serial1, ESP32-C3 Serial2)
void sendReply(const String &msg) {
    Serial.println(msg);
    Serial1.println(msg);
    Serial2.println(msg);
}

void reinitLaser() {
    Wire.begin();
    laserSensor.setTimeout(60); // Bezpecna rezerva nad dobu mereni (~33 ms)
    laserAvailable = laserSensor.init();
}

uint16_t readLaserMm() {
    static uint8_t failCount = 0;
    if (!laserAvailable) {
        reinitLaser();
        if (!laserAvailable) return 0;
    }

    uint16_t d = laserSensor.readRangeSingleMillimeters();
    if (laserSensor.timeoutOccurred() || d == 65535) {
        failCount++;
        if (failCount >= 2) {
            failCount = 0;
            reinitLaser();
        }
        return 9999;
    }
    failCount = 0;
    return d;
}

uint8_t readPlcProgramNumber() {
    uint8_t p = 0;
    if (digitalRead(PLC_PROG0_PIN) == LOW) p |= (1 << 0);
    if (digitalRead(PLC_PROG1_PIN) == LOW) p |= (1 << 1);
    if (digitalRead(PLC_PROG2_PIN) == LOW) p |= (1 << 2);
    return p;
}

uint8_t readPlcReserveBit() {
    return (digitalRead(PLC_PROG_RES_PIN) == LOW) ? 1 : 0;
}

// ============================================================================
// 7. POHYBY (SYNCHRONIZOVANY KLOUBOVY + PLYNULY 100HZ LINEARNI INTERPOLATOR)
// ============================================================================
bool startJointMove(float targetA1, float targetA2, float targetZ, float cmdSpeedPct = 100.0f, float cmdAccelPct = 100.0f) {
    if (targetA1 < A1_MIN_DEG || targetA1 > A1_MAX_DEG ||
        targetA2 < A2_MIN_DEG || targetA2 > A2_MAX_DEG ||
        targetZ  < Z_MIN_MM   || targetZ  > Z_MAX_MM) {
        return false;
    }

    float spdXY = constrain((sysCfg.speedXYPct / 100.0f) * (cmdSpeedPct / 100.0f), 0.03f, 1.0f);
    float spdZ  = constrain((sysCfg.speedZPct  / 100.0f) * (cmdSpeedPct / 100.0f), 0.03f, 1.0f);
    float accXY = constrain((sysCfg.accelXYPct / 100.0f) * (cmdAccelPct / 100.0f), 0.03f, 1.0f);
    float accZ  = constrain((sysCfg.accelZPct  / 100.0f) * (cmdAccelPct / 100.0f), 0.03f, 1.0f);

    long goal1 = lround(targetA1 * STEPS_PER_DEG_A1 * DIR_A1);
    long goal2 = lround(targetA2 * STEPS_PER_DEG_A2 * DIR_A2);
    long goal3 = lround(targetZ  * STEPS_PER_MM_Z   * DIR_Z);

    long d1 = labs(goal1 - stepperA1.currentPosition());
    long d2 = labs(goal2 - stepperA2.currentPosition());
    long d3 = labs(goal3 - stepperZ.currentPosition());

    float t1 = d1 / (MAX_SPEED_A1 * spdXY);
    float t2 = d2 / (MAX_SPEED_A2 * spdXY);
    float t3 = d3 / (MAX_SPEED_Z  * spdZ);
    float tMax = max(t1, max(t2, t3));

    setMotorsEnabled(true);

    if (tMax > 0.0001f) {
        float v1 = max(20.0f, d1 / tMax);
        float v2 = max(20.0f, d2 / tMax);
        float v3 = max(20.0f, d3 / tMax);

        stepperA1.setMaxSpeed(v1);
        stepperA2.setMaxSpeed(v2);
        stepperZ.setMaxSpeed(v3);

        stepperA1.setAcceleration(max(150.0f, MAX_ACCEL_A1 * accXY * (v1 / (MAX_SPEED_A1 * spdXY))));
        stepperA2.setAcceleration(max(150.0f, MAX_ACCEL_A2 * accXY * (v2 / (MAX_SPEED_A2 * spdXY))));
        stepperZ.setAcceleration(max(300.0f,  MAX_ACCEL_Z  * accZ  * (v3 / (MAX_SPEED_Z  * spdZ))));
    }

    linMove.active = false;
    linMove.finishing = false;
    stepperA1.moveTo(goal1);
    stepperA2.moveTo(goal2);
    stepperZ.moveTo(goal3);
    currentState = STATE_MOVING;
    setPlcOutput(PLC_OUT_BUSY_PIN, true);
    return true;
}

bool startLinearXYMove(float targetX, float targetY, float targetZ, float cmdSpeedPct, float cmdAccelPct, int elbowDir) {
    float curX, curY;
    forwardKinematics(getCurrentA1Deg(), getCurrentA2Deg(), curX, curY);
    float curZ = getCurrentZMm();

    float endA1, endA2;
    if (!inverseKinematics(targetX, targetY, elbowDir, endA1, endA2)) return false;
    if (targetZ < Z_MIN_MM || targetZ > Z_MAX_MM) return false;

    float distTotal = hypotf(hypotf(targetX - curX, targetY - curY), targetZ - curZ);
    if (distTotal < 0.05f) {
        return startJointMove(endA1, endA2, targetZ, cmdSpeedPct, cmdAccelPct);
    }

    linMove.active = true;
    linMove.finishing = false;
    linMove.startX = curX;
    linMove.startY = curY;
    linMove.startZ = curZ;
    linMove.endX = targetX;
    linMove.endY = targetY;
    linMove.endZ = targetZ;
    linMove.totalDist = distTotal;
    linMove.traveledDist = 0.0f;
    linMove.cmdSpeedScale = constrain(cmdSpeedPct / 100.0f, 0.05f, 1.0f);
    linMove.cmdAccelScale = constrain(cmdAccelPct / 100.0f, 0.05f, 1.0f);
    linMove.lastTickUs = micros();
    linMove.elbowDir = elbowDir;
    linMove.finalGoal1 = lround(endA1 * STEPS_PER_DEG_A1 * DIR_A1);
    linMove.finalGoal2 = lround(endA2 * STEPS_PER_DEG_A2 * DIR_A2);
    linMove.finalGoal3 = lround(targetZ * STEPS_PER_MM_Z * DIR_Z);

    setMotorsEnabled(true);
    stepperA1.setMaxSpeed(MAX_SPEED_A1);
    stepperA2.setMaxSpeed(MAX_SPEED_A2);
    stepperZ.setMaxSpeed(MAX_SPEED_Z);
    stepperA1.setSpeed(0);
    stepperA2.setSpeed(0);
    stepperZ.setSpeed(0);

    currentState = STATE_MOVING;
    setPlcOutput(PLC_OUT_BUSY_PIN, true);
    return true;
}

void updateLinearInterpolation() {
    if (!linMove.finishing) {
        stepperA1.runSpeed();
        stepperA2.runSpeed();
        stepperZ.runSpeed();

        unsigned long nowUs = micros();
        unsigned long dtUs = nowUs - linMove.lastTickUs;
        if (dtUs >= 10000UL) { // 100 Hz (kazdych 10 ms) plynula aktualizace rychlosti
            float dt = dtUs * 1e-6f;
            linMove.lastTickUs = nowUs;

            float vMax = max(2.0f, MAX_LIN_SPEED_MM_S * (sysCfg.speedXYPct / 100.0f) * linMove.cmdSpeedScale);
            float aLin = max(10.0f, MAX_LIN_ACCEL_MM_S2 * (sysCfg.accelXYPct / 100.0f) * linMove.cmdAccelScale);
            float vPeak = min(vMax, sqrtf(linMove.totalDist * aLin));
            float accelDist = (vPeak * vPeak) / (2.0f * aLin);

            float v = vPeak;
            if (linMove.traveledDist < accelDist) {
                v = sqrtf(2.0f * aLin * linMove.traveledDist + 4.0f);
            } else if ((linMove.totalDist - linMove.traveledDist) < accelDist) {
                float rem = max(0.0f, linMove.totalDist - linMove.traveledDist);
                v = sqrtf(2.0f * aLin * rem + 4.0f);
            }
            v = min(v, vPeak);

            linMove.traveledDist += v * dt;
            if (linMove.traveledDist >= linMove.totalDist) {
                linMove.traveledDist = linMove.totalDist;
                linMove.finishing = true;
                stepperA1.setAcceleration(MAX_ACCEL_A1 * (sysCfg.accelXYPct / 100.0f));
                stepperA2.setAcceleration(MAX_ACCEL_A2 * (sysCfg.accelXYPct / 100.0f));
                stepperZ.setAcceleration(MAX_ACCEL_Z   * (sysCfg.accelZPct  / 100.0f));
                stepperA1.moveTo(linMove.finalGoal1);
                stepperA2.moveTo(linMove.finalGoal2);
                stepperZ.moveTo(linMove.finalGoal3);
            } else {
                float u = linMove.traveledDist / linMove.totalDist;
                float segX = linMove.startX + (linMove.endX - linMove.startX) * u;
                float segY = linMove.startY + (linMove.endY - linMove.startY) * u;
                float segZ = linMove.startZ + (linMove.endZ - linMove.startZ) * u;

                float a1, a2;
                if (inverseKinematics(segX, segY, linMove.elbowDir, a1, a2)) {
                    long g1 = lround(a1 * STEPS_PER_DEG_A1 * DIR_A1);
                    long g2 = lround(a2 * STEPS_PER_DEG_A2 * DIR_A2);
                    long g3 = lround(segZ * STEPS_PER_MM_Z * DIR_Z);
                    stepperA1.setSpeed((g1 - stepperA1.currentPosition()) / dt);
                    stepperA2.setSpeed((g2 - stepperA2.currentPosition()) / dt);
                    stepperZ.setSpeed((g3 - stepperZ.currentPosition()) / dt);
                } else {
                    linMove.active = false;
                    currentState = STATE_IDLE;
                    setPlcOutput(PLC_OUT_BUSY_PIN, false);
                    sendReply("ERR LIN_ABORTED");
                }
            }
        }
    } else {
        bool r1 = stepperA1.run();
        bool r2 = stepperA2.run();
        bool r3 = stepperZ.run();
        if (!r1 && !r2 && !r3) {
            linMove.active = false;
            linMove.finishing = false;
            currentState = STATE_IDLE;
            if (!autoRunning) {
                setPlcOutput(PLC_OUT_BUSY_PIN, false);
                sendReply("DONE MOVE");
            }
        }
    }
}

void startDose(unsigned long durationMs, uint8_t pwmVal = 255) {
    durationMs = constrain(durationMs, 5UL, 15000UL);
    if (pwmVal == 0) pwmVal = 255;
    setValveFet(pwmVal);
    valveCloseAtMs = millis() + durationMs;
    currentState = STATE_DOSING;
    setPlcOutput(PLC_OUT_BUSY_PIN, true);
    if (!autoRunning) {
        sendReply("OK DOSE " + String(durationMs) + "ms PWM=" + String(pwmVal));
    }
}

void emergencyStop(const char *reason) {
    setValveFet(0);
    setPlcOutput(PLC_OUT_READY_PIN, false);
    setPlcOutput(PLC_OUT_DONE_PIN,  false);
    setPlcOutput(PLC_OUT_BUSY_PIN,  false);
    setPlcOutput(PLC_OUT_ALARM_PIN, true);

    autoRunning = false;
    linMove.active = false;
    linMove.finishing = false;
    stepperA1.stop();
    stepperA2.stop();
    stepperZ.stop();
    setMotorsEnabled(false);

    isHomed = false;
    homingStep = 0;
    currentState = STATE_ESTOP;
    sendReply(String("ALARM ") + reason);
}

void softInitSystem() {
    setValveFet(0);
    setPlcOutput(PLC_OUT_DONE_PIN,  false);
    setPlcOutput(PLC_OUT_ALARM_PIN, false);
    setPlcOutput(PLC_OUT_BUSY_PIN,  false);
    setPlcOutput(PLC_OUT_SPARE_PIN, false);
    setPlcOutput(PLC_OUT_READY_PIN, true);

    autoRunning = false;
    linMove.active = false;
    linMove.finishing = false;
    homingStep = 0;
    stepperA1.stop();
    stepperA2.stop();
    stepperZ.stop();
    setMotorsEnabled(false);

    for (uint8_t i = 0; i < 4; i++) {
        setServoChannel(i, 90);
    }

    reinitLaser();
    loadProgramFromEeprom(sysCfg.activeProgram);
    currentState = STATE_IDLE;
    sendReply("OK INIT");
}

void hardwareReboot() {
    setValveFet(0);
    setPlcOutput(PLC_OUT_READY_PIN, false);
    setPlcOutput(PLC_OUT_DONE_PIN,  false);
    setPlcOutput(PLC_OUT_BUSY_PIN,  false);
    setMotorsEnabled(false);
    sendReply("OK REBOOTING");
    delay(50);
    wdt_enable(WDTO_60MS);
    while (true) {}
}

// ============================================================================
// 8. HOMING (Z-MAX NA X+ D2 -> A1 -> A2) & AUTOMATICKY CYKLUS
// ============================================================================
void startHoming() {
    autoRunning = false;
    linMove.active = false;
    linMove.finishing = false;
    setMotorsEnabled(true);
    setPlcOutput(PLC_OUT_ALARM_PIN, false);
    setPlcOutput(PLC_OUT_DONE_PIN,  false);
    setPlcOutput(PLC_OUT_READY_PIN, false);
    setPlcOutput(PLC_OUT_BUSY_PIN,  true);
    currentState = STATE_HOMING;
    homingStep = 1;

    stepperZ.setMaxSpeed(MAX_SPEED_Z * 0.5f);
    stepperZ.setAcceleration(MAX_ACCEL_Z * 0.7f);
    stepperZ.move(100000L * DIR_Z);
    sendReply("INFO HOMING_Z");
}

void updateHoming() {
    switch (homingStep) {
        case 1:
            if (digitalRead(Z_ENDSTOP_PIN) == LOW) {
                stepperZ.stop();
                stepperZ.setCurrentPosition(0);
                stepperZ.move(-400L * DIR_Z);
                homingStep = 2;
            } else stepperZ.run();
            break;
        case 2:
            if (stepperZ.distanceToGo() == 0) {
                stepperZ.setCurrentPosition(lround(sysCfg.offsetZMm * STEPS_PER_MM_Z * DIR_Z));
                stepperA1.setMaxSpeed(MAX_SPEED_A1 * 0.4f);
                stepperA1.setAcceleration(MAX_ACCEL_A1 * 0.6f);
                stepperA1.move(-100000L * DIR_A1);
                sendReply("INFO HOMING_A1");
                homingStep = 3;
            } else stepperZ.run();
            break;
        case 3:
            if (digitalRead(A1_ENDSTOP_PIN) == LOW) {
                stepperA1.stop();
                stepperA1.setCurrentPosition(0);
                stepperA1.move(200L * DIR_A1);
                homingStep = 4;
            } else stepperA1.run();
            break;
        case 4:
            if (stepperA1.distanceToGo() == 0) {
                stepperA1.setCurrentPosition(lround(sysCfg.offsetA1Deg * STEPS_PER_DEG_A1 * DIR_A1));
                stepperA2.setMaxSpeed(MAX_SPEED_A2 * 0.4f);
                stepperA2.setAcceleration(MAX_ACCEL_A2 * 0.6f);
                stepperA2.move(-100000L * DIR_A2);
                sendReply("INFO HOMING_A2");
                homingStep = 5;
            } else stepperA1.run();
            break;
        case 5:
            if (digitalRead(A2_ENDSTOP_PIN) == LOW) {
                stepperA2.stop();
                stepperA2.setCurrentPosition(0);
                stepperA2.move(320L * DIR_A2);
                homingStep = 6;
            } else stepperA2.run();
            break;
        case 6:
            if (stepperA2.distanceToGo() == 0) {
                stepperA2.setCurrentPosition(lround(sysCfg.offsetA2Deg * STEPS_PER_DEG_A2 * DIR_A2));
                isHomed = true;
                homingStep = 0;
                currentState = STATE_IDLE;
                setPlcOutput(PLC_OUT_BUSY_PIN,  false);
                setPlcOutput(PLC_OUT_READY_PIN, true);
                sendReply("OK HOMED");
            } else stepperA2.run();
            break;
    }
}

void startAutoCycle(int progIdx = -1) {
    if (progIdx >= 0 && progIdx < MAX_PROGRAMS) {
        loadProgramFromEeprom((uint8_t)progIdx);
    }
    if (currentProg.pointCount == 0) {
        sendReply("ERR PROG_EMPTY");
        return;
    }
    setPlcOutput(PLC_OUT_DONE_PIN,  false);
    setPlcOutput(PLC_OUT_READY_PIN, false);
    setPlcOutput(PLC_OUT_BUSY_PIN,  true);
    autoRunning = true;
    autoPointIdx = 0;
    autoSubStep = 0;
    sendReply("INFO CYCLE_START P" + String(sysCfg.activeProgram) + " PTS=" + String(currentProg.pointCount));
}

void updateAutoCycle() {
    if (!autoRunning || currentState != STATE_IDLE) return;

    if (autoPointIdx >= currentProg.pointCount) {
        autoRunning = false;
        setPlcOutput(PLC_OUT_BUSY_PIN,  false);
        setPlcOutput(PLC_OUT_DONE_PIN,  true);
        setPlcOutput(PLC_OUT_READY_PIN, true);
        sendReply("DONE CYCLE");
        return;
    }

    LubPoint &pt = currentProg.points[autoPointIdx];
    float spdPct = constrain((float)pt.speedPct, 5.0f, 100.0f);
    float accPct = (pt.accelPct == 0) ? 100.0f : constrain((float)pt.accelPct, 5.0f, 100.0f);

    switch (autoSubStep) {
        case 0: {
            setServoChannel(0, pt.wristDeg);
            setServoChannel(1, pt.gripDeg);
            float safeZ = constrain(currentProg.safeZ, Z_MIN_MM, Z_MAX_MM);
            if (!startJointMove(getCurrentA1Deg(), getCurrentA2Deg(), safeZ, 100.0f, 100.0f)) {
                emergencyStop("CYCLE_SAFEZ_ERR");
                return;
            }
            autoSubStep = 1;
            break;
        }
        case 1: {
            float safeZ = constrain(currentProg.safeZ, Z_MIN_MM, Z_MAX_MM);
            bool ok = false;
            if (pt.linearMove) {
                ok = startLinearXYMove(pt.x, pt.y, safeZ, spdPct, accPct, sysCfg.defaultElbow);
            } else {
                float a1, a2;
                if (inverseKinematics(pt.x, pt.y, sysCfg.defaultElbow, a1, a2)) {
                    ok = startJointMove(a1, a2, safeZ, spdPct, accPct);
                }
            }
            if (!ok) {
                emergencyStop("CYCLE_IK_ERR");
                return;
            }
            autoSubStep = 2;
            break;
        }
        case 2: {
            if (!startJointMove(getCurrentA1Deg(), getCurrentA2Deg(), pt.z, spdPct, accPct)) {
                emergencyStop("CYCLE_Z_ERR");
                return;
            }
            autoSubStep = 3;
            break;
        }
        case 3: {
            if (pt.expectedLaser > 0) {
                uint16_t measured = readLaserMm();
                if (measured == 9999 || abs((int)measured - (int)pt.expectedLaser) > 15) {
                    emergencyStop("LASER_CHECK_FAIL");
                    return;
                }
            }
            if (pt.doseMs > 0) {
                uint8_t pwm = (pt.dosePwm == 0) ? 255 : pt.dosePwm;
                startDose(pt.doseMs, pwm);
            }
            autoSubStep = 4;
            break;
        }
        case 4: {
            float safeZ = constrain(currentProg.safeZ, Z_MIN_MM, Z_MAX_MM);
            if (!startJointMove(getCurrentA1Deg(), getCurrentA2Deg(), safeZ, 100.0f, 100.0f)) {
                emergencyStop("CYCLE_RETRACT_ERR");
                return;
            }
            autoPointIdx++;
            autoSubStep = 0;
            break;
        }
    }
}

// ============================================================================
// 9. PARSER PRIKAZU (S PODPOROU NODATA = -20000 PRO VSECHNY 3 PORTY)
// ============================================================================
bool isNoDataValue(float v) {
    return (v <= NODATA_VAL + 1.0f);
}

float parseParam(const String &cmd, const String &key, float defaultVal) {
    int idx = cmd.indexOf(key);
    if (idx < 0) return defaultVal;
    int start = idx + key.length();
    int end = cmd.indexOf(' ', start);
    String numStr = (end < 0) ? cmd.substring(start) : cmd.substring(start, end);
    numStr.trim();
    if (numStr.length() == 0 || numStr == "NODATA" || numStr == "NAN") {
        return defaultVal;
    }
    float val = numStr.toFloat();
    if (isNoDataValue(val)) {
        return defaultVal;
    }
    return val;
}

void applyOffsetWithLiveShift(float newA1, float newA2, float newZ) {
    if (isHomed) {
        stepperA1.setCurrentPosition(stepperA1.currentPosition() + lround((newA1 - sysCfg.offsetA1Deg) * STEPS_PER_DEG_A1 * DIR_A1));
        stepperA2.setCurrentPosition(stepperA2.currentPosition() + lround((newA2 - sysCfg.offsetA2Deg) * STEPS_PER_DEG_A2 * DIR_A2));
        stepperZ.setCurrentPosition(stepperZ.currentPosition()   + lround((newZ  - sysCfg.offsetZMm)   * STEPS_PER_MM_Z   * DIR_Z));
    }
    sysCfg.offsetA1Deg = newA1;
    sysCfg.offsetA2Deg = newA2;
    sysCfg.offsetZMm   = newZ;
}

void printConfig() {
    String c = "CFG";
    c += " L1=" + String(L1_MM, 2);
    c += " L2=" + String(getEffectiveL2(), 2);
    c += " VXY=" + String(sysCfg.speedXYPct);
    c += " VZ="  + String(sysCfg.speedZPct);
    c += " AXY=" + String(sysCfg.accelXYPct);
    c += " AZ="  + String(sysCfg.accelZPct);
    c += " OFF_A1=" + String(sysCfg.offsetA1Deg, 2);
    c += " OFF_A2=" + String(sysCfg.offsetA2Deg, 2);
    c += " OFF_Z="  + String(sysCfg.offsetZMm, 2);
    c += " TOOL="   + String(sysCfg.toolOffsetMm, 2);
    c += " OFF_S="  + String(sysCfg.servoOffset[0]) + "," + String(sysCfg.servoOffset[1]) + ","
                    + String(sysCfg.servoOffset[2]) + "," + String(sysCfg.servoOffset[3]);
    c += " ELBOW="  + String(sysCfg.defaultElbow);
    c += " ESTOP_EN=" + String(sysCfg.estopMonitorEnabled);
    sendReply(c);
}

void printStatus() {
    float curA1 = getCurrentA1Deg();
    float curA2 = getCurrentA2Deg();
    float curZ  = getCurrentZMm();
    float curX, curY;
    forwardKinematics(curA1, curA2, curX, curY);

    const char *stNames[] = {"IDLE", "MOVING", "HOMING", "DOSING", "ESTOP"};
    String s = "STAT state=";
    s += stNames[currentState];
    s += " homed=" + String(isHomed ? 1 : 0);
    s += " X=" + String(curX, 2);
    s += " Y=" + String(curY, 2);
    s += " Z=" + String(curZ, 2);
    s += " A1=" + String(curA1, 2);
    s += " A2=" + String(curA2, 2);
    s += " srv=" + String(servoLogicalAngles[0]) + "," + String(servoLogicalAngles[1]) + ","
                 + String(servoLogicalAngles[2]) + "," + String(servoLogicalAngles[3]);
    s += " end=" + String(digitalRead(A1_ENDSTOP_PIN) == LOW ? 1 : 0)
                 + String(digitalRead(A2_ENDSTOP_PIN) == LOW ? 1 : 0)
                 + String(digitalRead(Z_ENDSTOP_PIN) == LOW ? 1 : 0);
    s += " prog=" + String(sysCfg.activeProgram) + "/" + String(currentProg.pointCount);
    s += " plc=" + String(readPlcProgramNumber()) + "r" + String(readPlcReserveBit());
    s += " laser=" + String(readLaserMm()) + "mm";
    sendReply(s);
}

void processCommand(String cmd) {
    cmd.trim();
    cmd.toUpperCase();
    if (cmd.length() == 0) return;

    if (cmd == "HELP") {
        Serial.println(F("--- PYBOT MEGA MOTION v2.3 (L1=91.61 L2=105.92 | NODATA=-20000 | 3xUART) ---"));
        Serial.println(F("STATUS / CFG_GET / CFG_SAVE / INIT / REBOOT / STOP / RESET"));
        Serial.println(F("SET_DYN VXY:70 VZ:80 AXY:60 AZ:75       - Rychlost a zrychleni XY a Z [5..100%]"));
        Serial.println(F("SET_OFFSET A1:-88.5 A2:-125 Z:0 TOOL:0  - Kalibracni offsety os a trysky"));
        Serial.println(F("SLIDER <PARAM> <HODNOTA>                - Rychly prikaz pro posuvniky"));
        Serial.println(F("ZERO_HERE [A1|A2|Z]                     - Nastavi aktualni pozici jako 0.00"));
        Serial.println(F("HOME / MOVE_XY / LIN_XY / JOG_XY / MOVE / JOG (podporuje -20000 / NODATA)"));
        Serial.println(F("DOSE 250 [PWM:180] / VALVE 0..255 / SERVO W:90 G:45 S3:90 S4:90"));
        Serial.println(F("PROG_LOAD / PROG_SAVE / PROG_LIST / POINT_TEACH / POINT_SET / RUN"));
        return;
    }

    if (cmd == "STOP")     { emergencyStop("USER_STOP"); return; }
    if (cmd == "INIT")     { softInitSystem(); return; }
    if (cmd == "REBOOT")   { hardwareReboot(); return; }
    if (cmd == "STATUS")   { printStatus(); return; }
    if (cmd == "CFG_GET")  { printConfig(); return; }
    if (cmd == "CFG_SAVE") { saveSystemConfig(); sendReply("OK CFG_SAVED"); return; }
    if (cmd == "LASER")    { sendReply("LASER " + String(readLaserMm()) + "mm"); return; }

    if (cmd == "RESET") {
        setPlcOutput(PLC_OUT_ALARM_PIN, false);
        setPlcOutput(PLC_OUT_BUSY_PIN,  false);
        setPlcOutput(PLC_OUT_READY_PIN, true);
        reinitLaser();
        currentState = STATE_IDLE;
        sendReply("OK RESET");
        return;
    }

    if (cmd.startsWith("SET_DYN")) {
        sysCfg.speedXYPct = (uint8_t)constrain((int)parseParam(cmd, "VXY:", sysCfg.speedXYPct), 5, 100);
        sysCfg.speedZPct  = (uint8_t)constrain((int)parseParam(cmd, "VZ:",  sysCfg.speedZPct),  5, 100);
        sysCfg.accelXYPct = (uint8_t)constrain((int)parseParam(cmd, "AXY:", sysCfg.accelXYPct), 5, 100);
        sysCfg.accelZPct  = (uint8_t)constrain((int)parseParam(cmd, "AZ:",  sysCfg.accelZPct),  5, 100);
        sendReply("OK DYN VXY=" + String(sysCfg.speedXYPct) + " VZ=" + String(sysCfg.speedZPct)
                + " AXY=" + String(sysCfg.accelXYPct) + " AZ=" + String(sysCfg.accelZPct));
        return;
    }

    if (cmd.startsWith("SET_OFFSET")) {
        float newA1 = parseParam(cmd, "A1:", sysCfg.offsetA1Deg);
        float newA2 = parseParam(cmd, "A2:", sysCfg.offsetA2Deg);
        float newZ  = parseParam(cmd, "Z:",  sysCfg.offsetZMm);
        applyOffsetWithLiveShift(newA1, newA2, newZ);

        sysCfg.toolOffsetMm = constrain(parseParam(cmd, "TOOL:", sysCfg.toolOffsetMm), -50.0f, 80.0f);
        float s1 = parseParam(cmd, "S1:", NODATA_VAL);
        float s2 = parseParam(cmd, "S2:", NODATA_VAL);
        float s3 = parseParam(cmd, "S3:", NODATA_VAL);
        float s4 = parseParam(cmd, "S4:", NODATA_VAL);
        if (!isNoDataValue(s1)) { sysCfg.servoOffset[0] = (int8_t)constrain((int)s1, -45, 45); setServoChannel(0, servoLogicalAngles[0]); }
        if (!isNoDataValue(s2)) { sysCfg.servoOffset[1] = (int8_t)constrain((int)s2, -45, 45); setServoChannel(1, servoLogicalAngles[1]); }
        if (!isNoDataValue(s3)) { sysCfg.servoOffset[2] = (int8_t)constrain((int)s3, -45, 45); setServoChannel(2, servoLogicalAngles[2]); }
        if (!isNoDataValue(s4)) { sysCfg.servoOffset[3] = (int8_t)constrain((int)s4, -45, 45); setServoChannel(3, servoLogicalAngles[3]); }
        sendReply("OK OFFSET");
        return;
    }

    if (cmd.startsWith("SLIDER ")) {
        int sp1 = cmd.indexOf(' ');
        int sp2 = cmd.indexOf(' ', sp1 + 1);
        if (sp1 > 0 && sp2 > sp1) {
            String key = cmd.substring(sp1 + 1, sp2);
            String valStr = cmd.substring(sp2 + 1);
            valStr.trim();
            if (valStr == "NODATA" || valStr == "NAN") { sendReply("OK SLIDER_IGNORED"); return; }
            float val = valStr.toFloat();
            if (isNoDataValue(val)) { sendReply("OK SLIDER_IGNORED"); return; }

            if      (key == "VXY")    sysCfg.speedXYPct = (uint8_t)constrain((int)val, 5, 100);
            else if (key == "VZ")     sysCfg.speedZPct  = (uint8_t)constrain((int)val, 5, 100);
            else if (key == "AXY")    sysCfg.accelXYPct = (uint8_t)constrain((int)val, 5, 100);
            else if (key == "AZ")     sysCfg.accelZPct  = (uint8_t)constrain((int)val, 5, 100);
            else if (key == "OFF_A1") applyOffsetWithLiveShift(val, sysCfg.offsetA2Deg, sysCfg.offsetZMm);
            else if (key == "OFF_A2") applyOffsetWithLiveShift(sysCfg.offsetA1Deg, val, sysCfg.offsetZMm);
            else if (key == "OFF_Z")  applyOffsetWithLiveShift(sysCfg.offsetA1Deg, sysCfg.offsetA2Deg, val);
            else if (key == "TOOL")   sysCfg.toolOffsetMm = constrain(val, -50.0f, 80.0f);
            else if (key == "OFF_S1") { sysCfg.servoOffset[0] = (int8_t)constrain((int)val, -45, 45); setServoChannel(0, servoLogicalAngles[0]); }
            else if (key == "OFF_S2") { sysCfg.servoOffset[1] = (int8_t)constrain((int)val, -45, 45); setServoChannel(1, servoLogicalAngles[1]); }
            else if (key == "OFF_S3") { sysCfg.servoOffset[2] = (int8_t)constrain((int)val, -45, 45); setServoChannel(2, servoLogicalAngles[2]); }
            else if (key == "OFF_S4") { sysCfg.servoOffset[3] = (int8_t)constrain((int)val, -45, 45); setServoChannel(3, servoLogicalAngles[3]); }
            else if (key == "W" || key == "S1") setServoChannel(0, (int)val);
            else if (key == "G" || key == "S2") setServoChannel(1, (int)val);
            else if (key == "S3")     setServoChannel(2, (int)val);
            else if (key == "S4")     setServoChannel(3, (int)val);
            else if (key == "VALVE")  setValveFet((uint8_t)constrain((int)val, 0, 255));
            else { sendReply("ERR BAD_SLIDER_KEY"); return; }
            sendReply("OK SLIDER " + key + "=" + String(val, 2));
        } else {
            sendReply("ERR BAD_SLIDER_SYNTAX");
        }
        return;
    }

    if (cmd.startsWith("ZERO_HERE")) {
        bool all = (cmd == "ZERO_HERE");
        if (all || cmd.indexOf("A1") >= 0) {
            sysCfg.offsetA1Deg -= getCurrentA1Deg();
            stepperA1.setCurrentPosition(0);
        }
        if (all || cmd.indexOf("A2") >= 0) {
            sysCfg.offsetA2Deg -= getCurrentA2Deg();
            stepperA2.setCurrentPosition(0);
        }
        if (all || cmd.indexOf("Z") >= 0) {
            sysCfg.offsetZMm -= getCurrentZMm();
            stepperZ.setCurrentPosition(0);
        }
        isHomed = true;
        saveSystemConfig();
        sendReply("OK ZERO_HERE OFF_A1=" + String(sysCfg.offsetA1Deg, 2)
                + " OFF_A2=" + String(sysCfg.offsetA2Deg, 2)
                + " OFF_Z="  + String(sysCfg.offsetZMm, 2));
        return;
    }

    if (cmd.startsWith("ESTOP_EN ")) {
        sysCfg.estopMonitorEnabled = (cmd.substring(9).toInt() == 1) ? 1 : 0;
        saveSystemConfig();
        sendReply("OK ESTOP_EN=" + String(sysCfg.estopMonitorEnabled));
        return;
    }

    if (cmd.startsWith("EN ")) {
        int val = cmd.substring(3).toInt();
        setMotorsEnabled(val == 1);
        sendReply(val == 1 ? "OK MOTORS_ON" : "OK MOTORS_OFF");
        return;
    }

    if (cmd.startsWith("VALVE ")) {
        int v = constrain(cmd.substring(6).toInt(), 0, 255);
        uint8_t pwm = (v == 1) ? 255 : (uint8_t)v;
        setValveFet(pwm);
        sendReply("OK VALVE_D8=" + String(pwm));
        return;
    }

    if (cmd.startsWith("PLCOUT ")) {
        int oNum = cmd.substring(7, 8).toInt();
        int oVal = cmd.substring(9).toInt();
        uint8_t pins[] = {0, PLC_OUT_READY_PIN, PLC_OUT_DONE_PIN, PLC_OUT_ALARM_PIN, PLC_OUT_BUSY_PIN, PLC_OUT_SPARE_PIN};
        if (oNum >= 1 && oNum <= 5) {
            setPlcOutput(pins[oNum], oVal == 1);
            sendReply("OK PLCOUT " + String(oNum) + "=" + String(oVal));
        } else sendReply("ERR BAD_PLCOUT");
        return;
    }

    if (cmd.startsWith("SERVO")) {
        if (cmd.indexOf(':') < 0) {
            int sp1 = cmd.indexOf(' ');
            int sp2 = cmd.indexOf(' ', sp1 + 1);
            if (sp1 > 0 && sp2 > sp1) {
                int ch = cmd.substring(sp1 + 1, sp2).toInt();
                int ang = cmd.substring(sp2 + 1).toInt();
                if (ch >= 1 && ch <= 4) {
                    setServoChannel((uint8_t)(ch - 1), ang);
                    sendReply("OK SERVO " + String(ch) + "=" + String(servoLogicalAngles[ch - 1]));
                    return;
                }
            }
            sendReply("ERR BAD_SERVO");
            return;
        }
        float w  = parseParam(cmd, "W:",  NODATA_VAL);
        float g  = parseParam(cmd, "G:",  NODATA_VAL);
        float s3 = parseParam(cmd, "S3:", NODATA_VAL);
        float s4 = parseParam(cmd, "S4:", NODATA_VAL);
        if (!isNoDataValue(w))  setServoChannel(0, (int)w);
        if (!isNoDataValue(g))  setServoChannel(1, (int)g);
        if (!isNoDataValue(s3)) setServoChannel(2, (int)s3);
        if (!isNoDataValue(s4)) setServoChannel(3, (int)s4);
        sendReply("OK SERVO");
        return;
    }

    if (cmd.startsWith("SAFE_Z ")) {
        float sz = parseParam(cmd, "SAFE_Z ", NODATA_VAL);
        if (!isNoDataValue(sz)) {
            currentProg.safeZ = constrain(sz, Z_MIN_MM, Z_MAX_MM);
        }
        sendReply("OK SAFE_Z=" + String(currentProg.safeZ, 1));
        return;
    }

    if (cmd.startsWith("PROG_LOAD ")) {
        int p = cmd.substring(10).toInt();
        if (p >= 0 && p < MAX_PROGRAMS) {
            loadProgramFromEeprom((uint8_t)p);
            saveSystemConfig();
            sendReply("OK PROG_LOAD " + String(p) + " PTS=" + String(currentProg.pointCount));
        } else sendReply("ERR BAD_PROG");
        return;
    }

    if (cmd.startsWith("PROG_SAVE ")) {
        int p = cmd.substring(10).toInt();
        if (p >= 0 && p < MAX_PROGRAMS) {
            sysCfg.activeProgram = (uint8_t)p;
            saveProgramToEeprom((uint8_t)p);
            saveSystemConfig();
            sendReply("OK PROG_SAVE " + String(p));
        } else sendReply("ERR BAD_PROG");
        return;
    }

    if (cmd == "PROG_CLEAR") {
        currentProg.pointCount = 0;
        sendReply("OK PROG_CLEAR");
        return;
    }

    if (cmd == "PROG_LIST") {
        sendReply("PROG " + String(sysCfg.activeProgram) + " SAFEZ=" + String(currentProg.safeZ, 1) + " PTS=" + String(currentProg.pointCount));
        for (uint8_t i = 0; i < currentProg.pointCount; i++) {
            LubPoint &pt = currentProg.points[i];
            sendReply("PT [" + String(i) + "] X:" + String(pt.x, 1) + " Y:" + String(pt.y, 1) + " Z:" + String(pt.z, 1)
                    + " DOSE:" + String(pt.doseMs) + "ms PWM:" + String(pt.dosePwm == 0 ? 255 : pt.dosePwm)
                    + " F:" + String(pt.speedPct) + "% A:" + String(pt.accelPct == 0 ? 100 : pt.accelPct) + "%"
                    + " W:" + String(pt.wristDeg) + " G:" + String(pt.gripDeg) + " LIN:" + String(pt.linearMove));
        }
        return;
    }

    if (cmd.startsWith("POINT_TEACH ")) {
        int idx = cmd.substring(12).toInt();
        if (idx < 0 || idx >= MAX_POINTS) { sendReply("ERR BAD_IDX"); return; }
        float curX, curY;
        forwardKinematics(getCurrentA1Deg(), getCurrentA2Deg(), curX, curY);
        LubPoint &pt = currentProg.points[idx];
        pt.x = curX;
        pt.y = curY;
        pt.z = getCurrentZMm();
        pt.speedPct = (uint8_t)constrain((int)parseParam(cmd, "F:", 100.0f), 5, 100);
        pt.accelPct = (uint8_t)constrain((int)parseParam(cmd, "A:", 100.0f), 5, 100);
        pt.wristDeg = servoLogicalAngles[0];
        pt.gripDeg  = servoLogicalAngles[1];
        pt.doseMs   = (uint16_t)constrain((long)parseParam(cmd, "DOSE:", 200.0f), 0L, 15000L);
        pt.dosePwm  = (uint8_t)constrain((int)parseParam(cmd, "PWM:", 255.0f), 1, 255);
        pt.expectedLaser = (uint16_t)max(0, (int)parseParam(cmd, "LASER:", 0.0f));
        pt.linearMove = (uint8_t)(parseParam(cmd, "LIN:", 0.0f) >= 0.5f ? 1 : 0);
        if (idx >= currentProg.pointCount) currentProg.pointCount = (uint8_t)(idx + 1);
        sendReply("OK TEACH [" + String(idx) + "] X=" + String(pt.x, 1) + " Y=" + String(pt.y, 1) + " Z=" + String(pt.z, 1));
        return;
    }

    if (cmd.startsWith("POINT_SET ")) {
        int idx = cmd.substring(10).toInt();
        if (idx < 0 || idx >= MAX_POINTS) { sendReply("ERR BAD_IDX"); return; }
        LubPoint &pt = currentProg.points[idx];
        pt.x = parseParam(cmd, "X:", pt.x);
        pt.y = parseParam(cmd, "Y:", pt.y);
        pt.z = parseParam(cmd, "Z:", pt.z);
        pt.speedPct = (uint8_t)constrain((int)parseParam(cmd, "F:", pt.speedPct > 0 ? pt.speedPct : 100.0f), 5, 100);
        pt.accelPct = (uint8_t)constrain((int)parseParam(cmd, "A:", pt.accelPct > 0 ? pt.accelPct : 100.0f), 5, 100);
        pt.wristDeg = (uint8_t)constrain((int)parseParam(cmd, "W:", pt.wristDeg), 0, 180);
        pt.gripDeg  = (uint8_t)constrain((int)parseParam(cmd, "G:", pt.gripDeg), 0, 180);
        pt.doseMs   = (uint16_t)constrain((long)parseParam(cmd, "DOSE:", pt.doseMs), 0L, 15000L);
        pt.dosePwm  = (uint8_t)constrain((int)parseParam(cmd, "PWM:", pt.dosePwm > 0 ? pt.dosePwm : 255.0f), 1, 255);
        pt.expectedLaser = (uint16_t)max(0, (int)parseParam(cmd, "LASER:", pt.expectedLaser));
        pt.linearMove = (uint8_t)(parseParam(cmd, "LIN:", pt.linearMove) >= 0.5f ? 1 : 0);
        if (idx >= currentProg.pointCount) currentProg.pointCount = (uint8_t)(idx + 1);
        sendReply("OK POINT_SET [" + String(idx) + "]");
        return;
    }

    if (currentState == STATE_ESTOP) {
        sendReply("ERR IN_ESTOP_SEND_RESET");
        return;
    }

    if (cmd == "HOME") { startHoming(); return; }
    if (cmd == "RUN")  { startAutoCycle(-1); return; }
    if (cmd.startsWith("RUN ")) { startAutoCycle(cmd.substring(4).toInt()); return; }

    if (cmd.startsWith("DOSE ")) {
        unsigned long ms = (unsigned long)cmd.substring(5).toInt();
        uint8_t pwm = (uint8_t)constrain((int)parseParam(cmd, "PWM:", 255.0f), 1, 255);
        startDose(ms, pwm);
        return;
    }

    if (cmd.startsWith("MOVE_XY")) {
        float curX, curY;
        forwardKinematics(getCurrentA1Deg(), getCurrentA2Deg(), curX, curY);
        float targetX = parseParam(cmd, "X:", curX);
        float targetY = parseParam(cmd, "Y:", curY);
        float targetZ = parseParam(cmd, "Z:", getCurrentZMm());
        float cmdSpd  = parseParam(cmd, "F:", 100.0f);
        float cmdAcc  = parseParam(cmd, "A:", 100.0f);
        int elbow = (int)parseParam(cmd, "ELBOW:", (float)sysCfg.defaultElbow);
        bool strict = (cmd.indexOf("ELBOW:") >= 0 && !isNoDataValue(parseParam(cmd, "ELBOW:", NODATA_VAL)));

        float targetA1, targetA2;
        if (!inverseKinematics(targetX, targetY, elbow, targetA1, targetA2, strict)) {
            sendReply("ERR OUT_OF_REACH");
            return;
        }
        if (!startJointMove(targetA1, targetA2, targetZ, cmdSpd, cmdAcc)) {
            sendReply("ERR Z_OUT_OF_LIMIT");
            return;
        }
        sendReply("OK MOVE_XY A1=" + String(targetA1, 1) + " A2=" + String(targetA2, 1));
        return;
    }

    if (cmd.startsWith("LIN_XY")) {
        float curX, curY;
        forwardKinematics(getCurrentA1Deg(), getCurrentA2Deg(), curX, curY);
        float targetX = parseParam(cmd, "X:", curX);
        float targetY = parseParam(cmd, "Y:", curY);
        float targetZ = parseParam(cmd, "Z:", getCurrentZMm());
        float cmdSpd  = parseParam(cmd, "F:", 100.0f);
        float cmdAcc  = parseParam(cmd, "A:", 100.0f);
        int elbow = (int)parseParam(cmd, "ELBOW:", (float)sysCfg.defaultElbow);

        if (!startLinearXYMove(targetX, targetY, targetZ, cmdSpd, cmdAcc, elbow)) {
            sendReply("ERR LIN_OUT_OF_REACH");
            return;
        }
        sendReply("OK LIN_XY");
        return;
    }

    if (cmd.startsWith("JOG_XY")) {
        float curX, curY;
        forwardKinematics(getCurrentA1Deg(), getCurrentA2Deg(), curX, curY);
        float targetX = curX + parseParam(cmd, "X:", 0.0f);
        float targetY = curY + parseParam(cmd, "Y:", 0.0f);
        float targetZ = getCurrentZMm() + parseParam(cmd, "Z:", 0.0f);
        float cmdSpd  = parseParam(cmd, "F:", 50.0f);
        int currentElbow = (getCurrentA2Deg() >= 0.0f) ? 1 : -1;

        float targetA1, targetA2;
        if (!inverseKinematics(targetX, targetY, currentElbow, targetA1, targetA2, false)) {
            sendReply("ERR JOG_OUT_OF_REACH");
            return;
        }
        if (!startJointMove(targetA1, targetA2, targetZ, cmdSpd, 100.0f)) {
            sendReply("ERR Z_OUT_OF_LIMIT");
            return;
        }
        sendReply("OK JOG_XY X=" + String(targetX, 1) + " Y=" + String(targetY, 1));
        return;
    }

    if (cmd.startsWith("MOVE")) {
        float targetA1 = parseParam(cmd, "A1:", getCurrentA1Deg());
        float targetA2 = parseParam(cmd, "A2:", getCurrentA2Deg());
        float targetZ  = parseParam(cmd, "Z:",  getCurrentZMm());
        float cmdSpd   = parseParam(cmd, "F:", 100.0f);
        float cmdAcc   = parseParam(cmd, "A:", 100.0f);

        if (!startJointMove(targetA1, targetA2, targetZ, cmdSpd, cmdAcc)) {
            sendReply("ERR JOINT_OUT_OF_LIMIT");
            return;
        }
        sendReply("OK MOVE");
        return;
    }

    if (cmd.startsWith("JOG")) {
        float targetA1 = getCurrentA1Deg() + parseParam(cmd, "A1:", 0.0f);
        float targetA2 = getCurrentA2Deg() + parseParam(cmd, "A2:", 0.0f);
        float targetZ  = getCurrentZMm()   + parseParam(cmd, "Z:",  0.0f);
        float cmdSpd   = parseParam(cmd, "F:", 50.0f);

        if (!startJointMove(targetA1, targetA2, targetZ, cmdSpd, 100.0f)) {
            sendReply("ERR JOINT_OUT_OF_LIMIT");
            return;
        }
        sendReply("OK JOG");
        return;
    }

    sendReply("ERR UNKNOWN_CMD");
}

// ============================================================================
// 10. SETUP & REAL-TIME SMYCKA
// ============================================================================
void setup() {
    MCUSR = 0;
    wdt_disable();

    pinMode(VALVE_FET_PIN, OUTPUT);
    setValveFet(0);

    // Vsechny 3 hardwarove seriove porty soucasne
    Serial.begin(UART_BAUDRATE);   // USB (PC / servis)
    Serial1.begin(UART_BAUDRATE);  // PLC ASCII linka (D18 TX1 / D19 RX1)
    Serial2.begin(UART_BAUDRATE);  // ESP32-C3 Supermini (D16 TX2 / D17 RX2)

    // Koncove spinace (X- = D3, X+ = D2, Y- = D14)
    pinMode(A1_ENDSTOP_PIN,   INPUT_PULLUP);
    pinMode(Z_ENDSTOP_PIN,    INPUT_PULLUP);
    pinMode(A2_ENDSTOP_PIN,   INPUT_PULLUP);

    // PLC vstupy na AUX-1 a AUX-2
    pinMode(PLC_START_PIN,    INPUT_PULLUP);
    pinMode(PLC_STOP_PIN,     INPUT_PULLUP);
    pinMode(PLC_PROG0_PIN,    INPUT_PULLUP);
    pinMode(PLC_PROG1_PIN,    INPUT_PULLUP);
    pinMode(PLC_PROG2_PIN,    INPUT_PULLUP);
    pinMode(PLC_PROG_RES_PIN, INPUT_PULLUP);

    // PLC vystupy na AUX-3
    pinMode(PLC_OUT_READY_PIN, OUTPUT);
    pinMode(PLC_OUT_DONE_PIN,  OUTPUT);
    pinMode(PLC_OUT_ALARM_PIN, OUTPUT);
    pinMode(PLC_OUT_BUSY_PIN,  OUTPUT);
    pinMode(PLC_OUT_SPARE_PIN, OUTPUT);
    setPlcOutput(PLC_OUT_READY_PIN, true);
    setPlcOutput(PLC_OUT_DONE_PIN,  false);
    setPlcOutput(PLC_OUT_ALARM_PIN, false);
    setPlcOutput(PLC_OUT_BUSY_PIN,  false);
    setPlcOutput(PLC_OUT_SPARE_PIN, false);

    // Krokove motory
    stepperA1.setEnablePin(A1_ENABLE_PIN);
    stepperA1.setPinsInverted(false, false, true);
    stepperA2.setEnablePin(A2_ENABLE_PIN);
    stepperA2.setPinsInverted(false, false, true);
    stepperZ.setEnablePin(Z_ENABLE_PIN);
    stepperZ.setPinsInverted(false, false, true);
    setMotorsEnabled(false);

    initEepromStorage();

    for (uint8_t i = 0; i < 4; i++) {
        servos[i].attach(SERVO_PINS[i]);
        setServoChannel(i, 90);
    }

    reinitLaser();

    sendReply("READY PYBOT_MEGA_MOTION v2.3 (91.61/105.92 + NODATA + 3xUART)");
}

void loop() {
    // 1. Hlidani HW STOP / E-STOP smycky na AUX-1 D58
    if (sysCfg.estopMonitorEnabled && currentState != STATE_ESTOP) {
        if (digitalRead(PLC_STOP_PIN) == HIGH) {
            emergencyStop("HW_STOP_OPEN_D58");
        }
    }

    // 2. Obsluha PLC signalu START na AUX-1 D57
    bool plcStartNow = digitalRead(PLC_START_PIN);
    if (plcStartNow == LOW && lastPlcStartState == HIGH && (millis() - lastPlcStartDebounceMs) > 80) {
        lastPlcStartDebounceMs = millis();
        if (currentState == STATE_IDLE && !autoRunning) {
            startAutoCycle(readPlcProgramNumber());
        }
    }
    lastPlcStartState = plcStartNow;

    // 3. Neblokujici vypnuti 12V ventilu na D8
    if (valveOpen && (long)(millis() - valveCloseAtMs) >= 0) {
        setValveFet(0);
        if (currentState == STATE_DOSING) {
            currentState = STATE_IDLE;
            if (!autoRunning) {
                setPlcOutput(PLC_OUT_BUSY_PIN, false);
                sendReply("DONE DOSE");
            }
        }
    }

    // 4. Obsluha pohybu (plynuly 100Hz interpolator nebo kloubovy presun)
    if (currentState == STATE_MOVING) {
        if (linMove.active) {
            updateLinearInterpolation();
        } else {
            bool r1 = stepperA1.run();
            bool r2 = stepperA2.run();
            bool r3 = stepperZ.run();
            if (!r1 && !r2 && !r3) {
                currentState = STATE_IDLE;
                if (!autoRunning) {
                    setPlcOutput(PLC_OUT_BUSY_PIN, false);
                    sendReply("DONE MOVE");
                }
            }
        }
    } else if (currentState == STATE_HOMING) {
        updateHoming();
    } else if (autoRunning && currentState == STATE_IDLE) {
        updateAutoCycle();
    }

    // 5. Prikazy z USB konzole (Serial)
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n') {
            processCommand(usbCmdBuf);
            usbCmdBuf = "";
        } else if (c != '\r') {
            usbCmdBuf += c;
        }
    }

    // 6. Prikazy z PLC seriove linky (Serial1 - D18/D19)
    while (Serial1.available()) {
        char c = (char)Serial1.read();
        if (c == '\n') {
            processCommand(plcCmdBuf);
            plcCmdBuf = "";
        } else if (c != '\r') {
            plcCmdBuf += c;
        }
    }

    // 7. Prikazy z ESP32-C3 Supermini (Serial2 - D16/D17)
    while (Serial2.available()) {
        char c = (char)Serial2.read();
        if (c == '\n') {
            processCommand(espCmdBuf);
            espCmdBuf = "";
        } else if (c != '\r') {
            espCmdBuf += c;
        }
    }
}