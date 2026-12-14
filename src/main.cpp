//스마트 전시 시스템

#include <Arduino.h>
#include <Servo.h>
#include <Adafruit_NeoPixel.h>
#include <DHT.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#include <math.h>
#include <string.h>
#include <stdio.h>

// ==================================================
// 1. 핀 배치
// ==================================================

const uint8_t ECHO_PIN   = 2;   // HC-SR04 ECHO
const uint8_t TRIG_PIN   = 3;   // HC-SR04 TRIG

const uint8_t AIN1_PIN   = 4;   // TB6612 AIN1
const uint8_t PWMA_PIN   = 5;   // TB6612 PWMA
const uint8_t AIN2_PIN   = 6;   // TB6612 AIN2

const uint8_t RELAY_PIN  = 7;   // 릴레이 IN

const uint8_t SERVO1_PIN = 8;   // 왼쪽 SG90
const uint8_t SERVO2_PIN = 9;   // 오른쪽 SG90

const uint8_t SW_PIN     = 10;  // 일시정지 스위치
const uint8_t BUZZER_PIN = 11;  // 수동 부저
const uint8_t DHT_PIN    = 12;  // DHT22 DATA
const uint8_t LED_PIN    = 13;  // 상태 LED

const uint8_t STBY_PIN   = A0;  // TB6612 STBY
const uint8_t POT_PIN    = A1;  // 가변저항 ADC
const uint8_t CDS_PIN    = A2;  // 조도센서 ADC
const uint8_t NEO_PIN    = A3;  // NeoPixel DIN

// D0, D1 : UART
// A4, A5 : 미사용

const uint8_t LED_COUNT = 16;

const uint8_t RELAY_ON  = HIGH;
const uint8_t RELAY_OFF = LOW;


// ==================================================
// 2. 동작 기준
// ==================================================

const float DETECT_DISTANCE  = 50.0;
const float WARNING_DISTANCE = 10.0;

const unsigned long DETECT_TIME  = 1500;
const unsigned long ABSENT_TIME  = 2000;
const unsigned long WARNING_TIME = 3000;

const unsigned long ULTRASONIC_INTERVAL = 100;
const unsigned long DHT_INTERVAL        = 2000;
const unsigned long SERIAL_INTERVAL     = 2000;
const unsigned long NEO_INTERVAL        = 100;
const unsigned long ADC_INTERVAL        = 50;

const int LIGHT_CHANGE_THRESHOLD = 150;

// 온습도 정상 범위
const float TEMP_MIN = 10.0;
const float TEMP_MAX = 30.0;
const float HUMI_MIN = 30.0;
const float HUMI_MAX = 70.0;

// 고온 기반 화재 의심 경보 (교육용)
const float FIRE_TEMP = 50.0;
const float FIRE_RESET_TEMP = 40.0;
const unsigned long ENV_BEEP_INTERVAL = 3000;


// ==================================================
// 3. 서보모터 설정
// ==================================================

// 실제 장착 상태에 맞게 각도 보정
const int SERVO1_CLOSE = 26;
const int SERVO1_OPEN  = 82;

const int SERVO2_CLOSE = 156;
const int SERVO2_OPEN  = 100;

const unsigned long SERVO_OPEN_INTERVAL  = 20;
const unsigned long SERVO_CLOSE_INTERVAL = 25;
const unsigned long DOOR_SETTLE_TIME = 300;

// 문 위치 명령값 : 0~100%
int doorPosition = 0;
int doorTarget = 0;

bool doorSettling = true;

unsigned long lastServoTime = 0;
unsigned long doorSettleStart = 0;

Servo servo1;
Servo servo2;


// ==================================================
// 4. 센서 및 NeoPixel 객체
// ==================================================

DHT dht(DHT_PIN, DHT22);

Adafruit_NeoPixel ring(
    LED_COUNT,
    NEO_PIN,
    NEO_GRBW + NEO_KHZ800
);


// ==================================================
// 5. 시스템 상태
// ==================================================

enum SystemMode {
    AUTO_MODE,
    MANUAL_MODE
};

enum SecurityState {
    SECURITY_NORMAL,
    SECURITY_WARNING1,
    SECURITY_WARNING2,
    SECURITY_ALARM
};

SystemMode systemMode = AUTO_MODE;
SecurityState securityState = SECURITY_NORMAL;

// 전시 및 모터 상태
bool exhibitionActive = false;
bool manualMotor = false;
bool motorInhibit = false;

bool motorRunning = false;       // 릴레이 활성화 상태
bool motorOutputActive = false;  // PWM 출력 상태
int appliedPWM = 0;              // 실제 출력 명령값

// 관람객 및 접근 상태
bool detected = false;
bool tooClose = false;

// 스위치 상태
bool switchPressed = false;
bool lastRawSwitch = false;
bool rotationPaused = false;

// 환경감시 상태
bool environmentWarning = false;
bool dhtValid = false;
bool fireAlarm = false;
bool fireRestartLock = false;
unsigned long lastDHTSuccessful = 0;
void stopMotor();

// 센서 측정값
float distanceCm = -1;
float temperature = NAN;
float humidity = NAN;

int potValue = 0;
int lightValue = 0;
int previousLight = 0;
int filteredLight = 0;
int motorPWM = 0;

bool lightChanged = false;
unsigned long lightChangeTime = 0;


// ==================================================
// 6. NeoPixel 설정
// ==================================================

bool manualColor = false;
bool manualBrightness = false;

uint8_t redValue   = 255;
uint8_t greenValue = 120;
uint8_t blueValue  = 40;

uint8_t brightnessValue = 100;

unsigned long lastNeoTime = 0;


// ==================================================
// 7. 시간 및 UART 관리
// ==================================================

unsigned long detectStart = 0;
unsigned long absentStart = 0;
unsigned long closeStart = 0;

unsigned long lastUltrasonicTime = 0;
unsigned long lastDHTTime = 0;
unsigned long lastSerialTime = 0;
unsigned long lastADC = 0;

unsigned long lastSwitchChange = 0;
unsigned long lastWarningBeep = 0;

// 자동 상태 출력 기본 OFF
bool autoReport = false;

// UART 수신 버퍼
char serialBuffer[64];
uint8_t serialIndex = 0;
bool serialOverflow = false;
bool serialInvalid = false;

// 초음파 인터럽트 변수
volatile unsigned long echoRiseTime = 0;
volatile unsigned long echoPulseWidth = 0;
volatile bool echoReady = false;
volatile bool echoRiseValid = false;
volatile bool echoCaptureEnabled = false;

bool waitingEcho = false;

unsigned long echoRequestTime = 0;


// ==================================================
// 8. 서보 통신 안전 구간
// ==================================================

bool servoSafeWindow() {

    uint16_t timerCount;
    bool pinsLow;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {

        timerCount = TCNT1;

        pinsLow =
            digitalRead(SERVO1_PIN) == LOW &&
            digitalRead(SERVO2_PIN) == LOW;
    }

    // Timer1 : 16MHz / 8 = 2MHz
    // 0.5us / count
    //
    // 서보 프레임 시작 후 6~9ms 구간에서만
    // NeoPixel 및 DHT22 통신 시작 허용

    return pinsLow &&
           timerCount >= 12000 &&
           timerCount <= 18000;
}


// ==================================================
// 9. 초음파 센서 인터럽트
// ==================================================

void echoISR() {

    if (!echoCaptureEnabled) {
        return;
    }

    if (digitalRead(ECHO_PIN) == HIGH) {

        echoRiseTime = micros();
        echoRiseValid = true;
    }
    else if (echoRiseValid) {

        echoPulseWidth = micros() - echoRiseTime;

        echoReady = true;
        echoRiseValid = false;
        echoCaptureEnabled = false;
    }
}


// ==================================================
// 10. 초음파 센서 측정
// ==================================================

void updateUltrasonic() {

    unsigned long now = millis();

    if (waitingEcho) {

        bool ready;
        unsigned long width;

        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {

            ready = echoReady;
            width = echoPulseWidth;

            echoReady = false;
        }

        if (ready) {

            float measured = width * 0.0343f / 2.0f;

            if (measured >= 2.0 &&
                measured <= 400.0) {

                distanceCm = measured;
            }
            else {
                distanceCm = -1;
            }

            waitingEcho = false;
        }
        else if (now - echoRequestTime >= 30) {

            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {

                echoCaptureEnabled = false;
                echoRiseValid = false;
                echoReady = false;
            }

            distanceCm = -1;
            waitingEcho = false;
        }
    }

    // 100ms마다 새로운 거리 측정
    if (!waitingEcho &&
        now - lastUltrasonicTime >= ULTRASONIC_INTERVAL) {

        lastUltrasonicTime = now;

        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {

            echoReady = false;
            echoRiseValid = false;
            echoCaptureEnabled = true;
        }

        waitingEcho = true;
        echoRequestTime = now;

        digitalWrite(TRIG_PIN, LOW);
        delayMicroseconds(2);

        digitalWrite(TRIG_PIN, HIGH);
        delayMicroseconds(10);

        digitalWrite(TRIG_PIN, LOW);
    }
}


// ==================================================
// 11. ADC 입력 처리
// ==================================================

void updateADC() {

    unsigned long now = millis();

    if (now - lastADC < ADC_INTERVAL) {
        return;
    }

    lastADC = now;

    potValue = analogRead(POT_PIN);
    lightValue = analogRead(CDS_PIN);

    // 가변저항 ADC -> PWM
    motorPWM = map(potValue, 0, 1023, 255, 0);

    // 작은 ADC 오차로 인한 불필요한 구동 방지
    if (motorPWM < 5) {
        motorPWM = 0;
    }

    // 조도 ADC 필터링
    // NeoPixel 자동 밝기에만 사용
    filteredLight =
        (filteredLight * 3 + lightValue) / 4;

    // 도난 의심 판정에는 원본 ADC 값 사용
    if (abs(lightValue - previousLight)
        >= LIGHT_CHANGE_THRESHOLD) {

        lightChanged = true;
        lightChangeTime = now;
    }

    previousLight = lightValue;

    if (lightChanged &&
        now - lightChangeTime >= 1000) {

        lightChanged = false;
    }
}


// ==================================================
// 12. DHT22 온습도 측정
// ==================================================

void updateDHT() {

    unsigned long now = millis();

    if (now - lastDHTTime < DHT_INTERVAL) {
        return;
    }

    // 초음파 수신 중에는 측정하지 않음
    if (waitingEcho) {
        return;
    }

    // 서보 펄스와 통신 간섭 감소
    if (!servoSafeWindow()) {
        return;
    }

    lastDHTTime = now;

    float h = dht.readHumidity();
    float t = dht.readTemperature();

    if (isnan(h) || isnan(t)) {

        // 오류 발생 순간에만 메시지 출력
        if (dhtValid) {
            Serial.println(
                F("[ERROR] DHT22 read failed")
            );
        }

        dhtValid = false;
        return;
    }

    bool previousWarning = environmentWarning;
    bool previousValid = dhtValid;

    dhtValid = true;
    temperature = t;
    humidity = h;
    lastDHTSuccessful = millis();

    // 고온 경보는 모드와 무관하게 발생하고 관리자 해제 전까지 유지
    if (temperature >= FIRE_TEMP && !fireAlarm) {
        fireAlarm = true;
        fireRestartLock = true;
        manualMotor = false;
        motorInhibit = true;
        rotationPaused = false;
        stopMotor();
        noTone(BUZZER_PIN);
        Serial.println(F("[ALARM] FIRE SUSPECTED"));
    }

    environmentWarning =
        temperature < TEMP_MIN ||
        temperature > TEMP_MAX ||
        humidity < HUMI_MIN ||
        humidity > HUMI_MAX;

    // 상태가 바뀌는 순간에만 출력
    if (environmentWarning &&
        (!previousWarning || !previousValid)) {

        Serial.println(
            F("[WARNING] Environment out of range")
        );
    }
    else if (!environmentWarning &&
             previousWarning) {

        Serial.println(
            F("[EVENT] Environment NORMAL")
        );
    }
}


// ==================================================
// 13. 관람객 감지 상태 초기화
// ==================================================

void resetVisitor() {

    exhibitionActive = false;
    detected = false;

    detectStart = 0;
    absentStart = 0;
}


// ==================================================
// 14. 자동 전시 상태 관리
// ==================================================

void updateVisitor() {

    // MANUAL 모드에서는 자동 전시 이벤트 금지
    if (systemMode != AUTO_MODE) {
        return;
    }

    unsigned long now = millis();

    bool currentDetected =
        distanceCm > 0 &&
        distanceCm <= DETECT_DISTANCE;

    if (currentDetected) {

        if (!detected) {
            detectStart = now;
        }

        detected = true;

        // 3초 연속 감지
        if (!exhibitionActive &&
            now - detectStart >= DETECT_TIME) {

            exhibitionActive = true;

            Serial.println(
                F("[EVENT] Exhibition START")
            );
        }
    }
    else {

        if (detected) {
            absentStart = now;
        }

        detected = false;

        // 5초 연속 미감지
        if (exhibitionActive &&
            now - absentStart >= ABSENT_TIME) {

            exhibitionActive = false;

            Serial.println(
                F("[EVENT] Exhibition STOP")
            );
        }
    }
}


// ==================================================
// 15. DC 모터 정지
// ==================================================

void stopMotor() {

    analogWrite(PWMA_PIN, 0);

    digitalWrite(STBY_PIN, LOW);
    digitalWrite(AIN1_PIN, LOW);
    digitalWrite(AIN2_PIN, LOW);

    digitalWrite(RELAY_PIN, RELAY_OFF);

    motorRunning = false;
    motorOutputActive = false;

    appliedPWM = 0;
}


// ==================================================
// 16. DC 모터 구동
// ==================================================

void runMotor(int pwm) {

    static unsigned long relayStartTime = 0;

    if (!motorRunning) {

        // 릴레이 전원 공급 전 PWM 차단
        analogWrite(PWMA_PIN, 0);
        digitalWrite(STBY_PIN, LOW);

        digitalWrite(RELAY_PIN, RELAY_ON);

        motorRunning = true;
        motorOutputActive = false;
        appliedPWM = 0;

        relayStartTime = millis();
    }

    // 릴레이 접점 안정화 대기
    if (millis() - relayStartTime < 50) {
        return;
    }

    pwm = constrain(pwm, 0, 255);

    digitalWrite(AIN1_PIN, HIGH);
    digitalWrite(AIN2_PIN, LOW);

    digitalWrite(STBY_PIN, HIGH);

    analogWrite(PWMA_PIN, pwm);

    appliedPWM = pwm;

    motorOutputActive = (pwm > 0);
}


// ==================================================
// 17. DC 모터 구동 조건
// ==================================================

bool isDoorClosed() {

    return doorPosition == 0 &&
           doorTarget == 0 &&
           !doorSettling;
}

bool canRunMotor() {

    if (fireAlarm || fireRestartLock) {
        return false;
    }

    // 관리자 강제 정지
    if (motorInhibit) {
        return false;
    }

    // 보안 경고 우선 적용
    if (securityState >= SECURITY_WARNING2) {
        return false;
    }

    // 문이 열려 있거나 이동 중
    if (!isDoorClosed()) {
        return false;
    }

    if (motorPWM <= 0) {
        return false;
    }

    if (systemMode == AUTO_MODE) {
        return exhibitionActive;
    }

    return manualMotor;
}


// ==================================================
// 18. DC 모터 상태 갱신
// ==================================================

void updateMotor() {

    if (!canRunMotor()) {

        stopMotor();
        return;
    }

    // 스위치를 누르는 동안 일시정지
    if (switchPressed) {

        analogWrite(PWMA_PIN, 0);

        digitalWrite(STBY_PIN, LOW);

        appliedPWM = 0;
        motorOutputActive = false;

        // 릴레이 상태는 유지
        return;
    }

    runMotor(motorPWM);
}


// ==================================================
// 19. 스위치 입력 및 디바운싱
// ==================================================

void updateSwitch() {

    unsigned long now = millis();

    bool rawSwitch =
        (digitalRead(SW_PIN) == LOW);

    if (rawSwitch != lastRawSwitch) {

        lastSwitchChange = now;
        lastRawSwitch = rawSwitch;
    }

    if (now - lastSwitchChange >= 30) {

        switchPressed = rawSwitch;
    }

    bool shouldPause =
        switchPressed && canRunMotor();

    if (shouldPause && !rotationPaused) {

        rotationPaused = true;

        // 보안 경고음 우선
        if (!fireAlarm && securityState == SECURITY_NORMAL && !environmentWarning) {

            tone(BUZZER_PIN, 1000, 100);
        }

        Serial.println(
            F("[EVENT] Rotation PAUSE")
        );
    }
    else if (!shouldPause && rotationPaused) {

        rotationPaused = false;

        // 모터 재작동 조건을 만족할 때만 출력
        if (canRunMotor()) {

            Serial.println(
                F("[EVENT] Rotation RESUME")
            );
        }
    }
}


// ==================================================
// 20. 서보모터 각도 제어
// ==================================================

void setDoorPosition(int position) {

    position = constrain(position, 0, 100);

    int pulse1 = map(
        position, 0, 100,
        map(SERVO1_CLOSE, 0, 180, 544, 2400),
        map(SERVO1_OPEN,  0, 180, 544, 2400)
    );

    int pulse2 = map(
        position, 0, 100,
        map(SERVO2_CLOSE, 0, 180, 544, 2400),
        map(SERVO2_OPEN,  0, 180, 544, 2400)
    );

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {

        servo1.writeMicroseconds(pulse1);
        servo2.writeMicroseconds(pulse2);
    }
}


// ==================================================
// 21. 문 개폐 명령
// ==================================================

void openDoor() {

    manualMotor = false;
    rotationPaused = false;

    stopMotor();

    if (doorTarget == 100) {

        Serial.println(
            F("[DOOR] Already open or opening")
        );

        return;
    }

    doorTarget = 100;
    doorSettling = false;

    Serial.println(F("[DOOR] Opening"));
}

void closeDoor() {

    // 이미 닫히는 중이거나 닫힌 상태
    if (doorTarget == 0) {

        Serial.println(
            F("[DOOR] Already closed or closing")
        );

        return;
    }

    stopMotor();

    doorTarget = 0;
    doorSettling = false;

    Serial.println(F("[DOOR] Closing"));
}


// ==================================================
// 22. 서보모터 위치 갱신
// ==================================================

void updateDoor() {

    unsigned long now = millis();

    // 마지막 각도 명령 후 안정화 시간
    if (doorSettling) {

        if (now - doorSettleStart >= DOOR_SETTLE_TIME) {

            doorSettling = false;

            if (doorPosition == doorTarget) {

                if (doorTarget == 100) {

                    Serial.println(
                        F("[DOOR] Open target reached")
                    );
                }
                else {

                    Serial.println(
                        F("[DOOR] Close target reached")
                    );
                }
            }
        }

        return;
    }

    if (doorPosition == doorTarget) {
        return;
    }
    unsigned long interval =
        (doorPosition < doorTarget)
        ? SERVO_OPEN_INTERVAL
        : SERVO_CLOSE_INTERVAL;

    if (now - lastServoTime < interval) {
        return;
    }

    lastServoTime = now;

    if (doorPosition < doorTarget) {
        doorPosition++;
    }
    else {
        doorPosition--;
    }

    setDoorPosition(doorPosition);

    if (doorPosition == doorTarget) {

        doorSettling = true;
        doorSettleStart = now;
    }
}


// ==================================================
// 23. 접근 경고 초기화
// ==================================================

void resetApproachWarning() {

    tooClose = false;
    closeStart = 0;

    lightChanged = false;

    // 도난 의심 경보는 관리자 해제 전까지 유지
    if (securityState != SECURITY_ALARM) {

        securityState = SECURITY_NORMAL;

        if (!fireAlarm) noTone(BUZZER_PIN);
    }
}


// ==================================================
// 24. 강제개방 및 도난 의심 경보
// ==================================================

void activateAlarm() {

    securityState = SECURITY_ALARM;

    manualMotor = false;

    motorInhibit = true;
    rotationPaused = false;

    stopMotor();

    tone(BUZZER_PIN, 2500, 200);
    lastWarningBeep = millis();

    Serial.println(
        F("[ALARM] Suspected unauthorized access")
    );
}


// ==================================================
// 25. 보안 시스템
// ==================================================

void updateSecurity() {

    // 고온 경보가 우선하며 기존 도난 경보는 보존
    if (fireAlarm) return;

    unsigned long now = millis();

    // 도난 의심 경보는 계속 유지
    if (securityState == SECURITY_ALARM) {
        return;
    }

    // 수동관리 모드에서는 접근 경고 비활성화
    if (systemMode == MANUAL_MODE) {
        return;
    }

    // 측정 오류인 경우 기존 경고 무조건 해제 금지
    if (distanceCm < 0) {

        // 연속 접근 시간 조건은 다시 확인
        if (securityState == SECURITY_WARNING1) {
            tooClose = false;
        }

        return;
    }

    bool currentClose =
        distanceCm < WARNING_DISTANCE;

    if (currentClose) {

        // 1차 접근 경고
        if (!tooClose) {

            tooClose = true;
            closeStart = now;

            if (securityState == SECURITY_NORMAL) {

                securityState = SECURITY_WARNING1;

                tone(BUZZER_PIN, 1500, 150);

                Serial.println(
                    F("[WARNING 1] Too close")
                );
            }
        }

        // 강제개방 및 도난 의심
        // 10cm 미만 접근 + 조도 급변
        if (lightChanged) {

            activateAlarm();
            return;
        }

        // 2차 접근 경고
        if (now - closeStart >= WARNING_TIME &&
            securityState != SECURITY_WARNING2) {

            securityState = SECURITY_WARNING2;

            stopMotor();

            tone(BUZZER_PIN, 1800, 250);
            lastWarningBeep = now;

            Serial.println(
                F("[WARNING 2] Keep distance")
            );
        }
    }
    else {

        if (securityState == SECURITY_WARNING1 ||
            securityState == SECURITY_WARNING2) {

            noTone(BUZZER_PIN);

            Serial.println(
                F("[EVENT] Warning cleared")
            );
        }

        tooClose = false;
        securityState = SECURITY_NORMAL;
    }
}


// ==================================================
// 26. NeoPixel 색상 출력
// ==================================================

void setRing(uint8_t r, uint8_t g,
             uint8_t b, uint8_t brightness) {

    static int previousR = -1;
    static int previousG = -1;
    static int previousB = -1;
    static int previousBrightness = -1;

    // 변경된 값이 없으면 전송하지 않음
    if (r == previousR &&
        g == previousG &&
        b == previousB &&
        brightness == previousBrightness) {

        return;
    }

    uint8_t scaledR =
        (uint16_t)r * brightness / 255;

    uint8_t scaledG =
        (uint16_t)g * brightness / 255;

    uint8_t scaledB =
        (uint16_t)b * brightness / 255;

    ring.fill(
        ring.Color(scaledR, scaledG, scaledB, 0)
    );

    // 실제 데이터 전송 직전 안전 구간 재확인
    if (waitingEcho || !servoSafeWindow()) {
        return;
    }

    ring.show();

    previousR = r;
    previousG = g;
    previousB = b;
    previousBrightness = brightness;
}


// ==================================================
// 27. NeoPixel 상태 갱신
// ==================================================

void updateNeoPixel() {

    // 초음파 수신 중 전송하지 않음
    if (waitingEcho) {
        return;
    }

    // 서보 인터럽트 간섭 감소
    if (!servoSafeWindow()) {
        return;
    }

    unsigned long now = millis();

    // 최대 100ms마다 갱신
    if (now - lastNeoTime < NEO_INTERVAL) {
        return;
    }

    lastNeoTime = now;

    if (fireAlarm) {
        if ((now / 160) % 2 == 0) {
            setRing(255, 0, 0, 200);
        } else {
            setRing(0, 0, 0, 0);
        }
        return;
    }

    // ----------------------------------------------
    // 강제개방 및 도난 의심 : 적색 점멸
    // ----------------------------------------------

    if (securityState == SECURITY_ALARM) {

        if ((now / 250) % 2 == 0) {

            setRing(255, 0, 0, 180);
        }
        else {

            setRing(0, 0, 0, 0);
        }

        return;
    }

    // ----------------------------------------------
    // 2차 접근 경고 : 진한 주황색
    // ----------------------------------------------

    if (securityState == SECURITY_WARNING2) {

        setRing(255, 40, 0, 150);

        return;
    }

    // ----------------------------------------------
    // 자동 전시 대기 상태
    // ----------------------------------------------

    if (systemMode == AUTO_MODE &&
        !exhibitionActive) {

        setRing(0, 0, 0, 0);

        return;
    }

    // ----------------------------------------------
    // 정상 전시 조명
    // ----------------------------------------------

    uint8_t r, g, b, brightness;

    if (manualColor) {

        r = redValue;
        g = greenValue;
        b = blueValue;
    }
    else {

        if (systemMode == MANUAL_MODE) {

            // 관리 모드: 백색
            r = 255;
            g = 255;
            b = 255;
        }
        else {

            // 자동 모드: 따뜻한 전구색
            r = 255;
            g = 120;
            b = 40;
        }  
    }

    if (manualBrightness) {

        brightness = brightnessValue;
    }
    else {

        // 주변이 어두울수록 밝게 조명
        // 필터링된 조도 ADC 사용
        brightness = map(
            filteredLight, 0, 1023, 220, 60
        );
    }

    setRing(r, g, b, brightness);
}


// ==================================================
// 28. 부저 상태 갱신
// ==================================================

void updateBuzzer() {

    unsigned long now = millis();
    static uint8_t previous = 0;
    static unsigned long lastBeep = 0;
    uint8_t priority = 0;
    unsigned int frequency = 0, duration = 0, interval = 0;

    if (fireAlarm) {
        priority = 4;
        frequency = 2800; duration = 200; interval = 300;
    } else if (securityState == SECURITY_ALARM) {
        priority = 3;
        frequency = 2500; duration = 300; interval = 500;
    } else if (securityState == SECURITY_WARNING2) {
        priority = 2;
        frequency = 1800; duration = 250; interval = 1000;
    } else if (securityState == SECURITY_NORMAL &&
               dhtValid && environmentWarning) {
        priority = 1;
        frequency = 800; duration = 150; interval = ENV_BEEP_INTERVAL;
    }

    if (priority != previous) {
        // 1차 접근 경고음은 updateSecurity에서 이미 발생하므로 보존
        if (priority == 0 && securityState != SECURITY_WARNING1) {
            noTone(BUZZER_PIN);
        }
        previous = priority;
        if (priority != 0) {
            tone(BUZZER_PIN, frequency, duration);
            lastBeep = now;
        }
    } else if (priority != 0 && now - lastBeep >= interval) {
        tone(BUZZER_PIN, frequency, duration);
        lastBeep = now;
    }
}


// ==================================================
// 29. 상태 LED
// ==================================================

void updateStatusLED() {

    unsigned long now = millis();

    if (fireAlarm || securityState == SECURITY_ALARM ||
        securityState == SECURITY_WARNING2) {

        // 보안 위험 : 빠른 점멸
        digitalWrite(
            LED_PIN, (now / 150) % 2
        );
    }
    else if (environmentWarning || !dhtValid) {

        // 환경 이상 : 느린 점멸
        digitalWrite(
            LED_PIN, (now / 500) % 2
        );
    }
    else if (systemMode == MANUAL_MODE) {

        // 수동관리 모드
        digitalWrite(
            LED_PIN, (now / 1000) % 2
        );
    }
    else {

        // 자동 전시 중 점등
        digitalWrite(
            LED_PIN, exhibitionActive
        );
    }
}


// ==================================================
// 30. UART 상태 출력
// ==================================================

void printStatus() {

    Serial.println(
        F("===== SYSTEM STATUS =====")
    );

    Serial.print(F("MODE: "));
    Serial.println(
        systemMode == AUTO_MODE ?
        F("AUTO") : F("MANUAL")
    );

    Serial.print(F("EXHIBITION: "));

    if (systemMode == MANUAL_MODE) {

        Serial.println(F("N/A (MANUAL)"));
    }
    else {

        Serial.println(
            exhibitionActive ? F("ON") : F("OFF")
        );
    }

    Serial.print(F("DISTANCE: "));

    if (distanceCm < 0) {

        Serial.println(F("NO ECHO"));
    }
    else {

        Serial.print(distanceCm, 1);
        Serial.println(F(" cm"));
    }

    Serial.print(F("TEMPERATURE: "));

    if (dhtValid) {

        Serial.print(temperature, 1);
        Serial.println(F(" C"));
    }
    else {

        Serial.println(F("N/A"));
    }

    Serial.print(F("HUMIDITY: "));

    if (dhtValid) {

        Serial.print(humidity, 1);
        Serial.println(F(" %"));
    }
    else {

        Serial.println(F("N/A"));
    }

    Serial.print(F("DHT_OK: "));
    Serial.println(dhtValid);

    Serial.print(F("CDS: "));
    Serial.println(lightValue);

    Serial.print(F("POT: "));
    Serial.println(potValue);

    Serial.print(F("PWM_SET: "));
    Serial.println(motorPWM);

    Serial.print(F("PWM_OUTPUT: "));
    Serial.println(appliedPWM);

    Serial.print(F("MOTOR: "));
    Serial.println(
        motorOutputActive ? F("ON") : F("OFF")
    );

    Serial.print(F("MOTOR_INHIBIT: "));
    Serial.println(motorInhibit);

    Serial.print(F("RELAY: "));
    Serial.println(
        motorRunning ? F("ON") : F("OFF")
    );

    Serial.print(F("PAUSED: "));
    Serial.println(rotationPaused);

    Serial.print(F("DOOR_CMD: "));
    Serial.print(doorPosition);
    Serial.println(F(" %"));

    Serial.print(F("DOOR_TARGET: "));
    Serial.print(doorTarget);
    Serial.println(F(" %"));

    Serial.print(F("DOOR_MOVING: "));
    Serial.println(
        doorPosition != doorTarget ||
        doorSettling
    );

    Serial.print(F("SECURITY: "));
    Serial.println((int)securityState);

    Serial.print(F("FIRE_ALARM: "));
    Serial.println(fireAlarm);

    Serial.print(F("ENV_WARN: "));

    if (dhtValid) {

        Serial.println(environmentWarning);
    }
    else {

        Serial.println(F("N/A"));
    }

    Serial.print(F("COLOR_MODE: "));
    Serial.println(
        manualColor ?
        F("MANUAL") : F("DEFAULT")
    );

    Serial.print(F("BRIGHT_MODE: "));
    Serial.println(
        manualBrightness ?
        F("MANUAL") : F("AUTO")
    );

    Serial.print(F("REPORT: "));
    Serial.println(
        autoReport ? F("ON") : F("OFF")
    );

    Serial.println(
        F("=========================")
    );
}


// ==================================================
// 31. UART 명령어 목록
// ==================================================

void printHelp() {

    Serial.println(
        F("===== COMMAND LIST =====")
    );

    Serial.println(F("AUTO"));
    Serial.println(F("MANUAL"));

    Serial.println(F("OPEN / CLOSE"));
    Serial.println(F("MOTOR ON / MOTOR OFF"));

    Serial.println(F("COLOR DEFAULT"));
    Serial.println(F("COLOR MANUAL"));
    Serial.println(F("RGB r g b"));

    Serial.println(F("BRIGHT AUTO"));
    Serial.println(F("BRIGHT MANUAL"));
    Serial.println(F("BRIGHT 0~255"));

    Serial.println(F("ALARM OFF"));

    Serial.println(F("REPORT ON / REPORT OFF"));

    Serial.println(F("STATUS / HELP"));

    Serial.println(
        F("========================")
    );
}


// ==================================================
// 32. UART 명령어 처리
// ==================================================

enum ArgResult { ARG_OK, ARG_FORMAT, ARG_RANGE };

// 0~255인 십진수만 허용. AVR의 16비트 int 오버플로 방지.
ArgResult parseByteArgs(const char* p, uint8_t* values, uint8_t count) {
    for (uint8_t i = 0; i < count; i++) {
        if (*p != ' ') return ARG_FORMAT;
        while (*p == ' ') p++;
        if (*p == '-') return ARG_RANGE;
        if (*p < '0' || *p > '9') return ARG_FORMAT;

        uint16_t value = 0;
        while (*p >= '0' && *p <= '9') {
            value = value * 10 + (*p++ - '0');
            if (value > 255) return ARG_RANGE;
        }
        values[i] = (uint8_t)value;
    }
    return *p == '\0' ? ARG_OK : ARG_FORMAT;
}

void processCommand(char* cmd) {

    // ----------------------------------------------
    // 자동 전시 모드
    // ----------------------------------------------

    if (strcmp(cmd, "AUTO") == 0) {

        if (systemMode == AUTO_MODE) {

            Serial.println(
                F("[OK] Already AUTO")
            );

            return;
        }

        stopMotor();

        systemMode = AUTO_MODE;

        manualMotor = false;
        rotationPaused = false;

        // 도난 경보가 유지 중이면 강제 정지 유지
        motorInhibit =
            (fireAlarm || fireRestartLock || securityState == SECURITY_ALARM);

        resetVisitor();
        resetApproachWarning();

        closeDoor();

        Serial.println(F("[OK] AUTO MODE"));
    }

    // ----------------------------------------------
    // 수동관리 모드
    // ----------------------------------------------

    else if (strcmp(cmd, "MANUAL") == 0) {

        if (systemMode == MANUAL_MODE) {

            Serial.println(
                F("[OK] Already MANUAL")
            );

            return;
        }

        systemMode = MANUAL_MODE;

        manualMotor = false;
        rotationPaused = false;

        motorInhibit =
            (fireAlarm || fireRestartLock || securityState == SECURITY_ALARM);

        resetVisitor();
        resetApproachWarning();

        stopMotor();

        Serial.println(F("[OK] MANUAL MODE"));
    }

    // ----------------------------------------------
    // 문 열기
    // ----------------------------------------------

    else if (strcmp(cmd, "OPEN") == 0) {

        if (systemMode == MANUAL_MODE &&
            !fireAlarm && securityState != SECURITY_ALARM) {

            openDoor();
        }
        else {

            Serial.println(
                F("[DENIED] Check mode or alarm")
            );
        }
    }

    // ----------------------------------------------
    // 문 닫기
    // ----------------------------------------------

    else if (strcmp(cmd, "CLOSE") == 0) {

        if (systemMode == MANUAL_MODE) {

            closeDoor();
        }
        else {

            Serial.println(
                F("[DENIED] MANUAL mode required")
            );
        }
    }

    // ----------------------------------------------
    // DC 모터 ON
    // ----------------------------------------------

    else if (strcmp(cmd, "MOTOR ON") == 0) {

        if (fireAlarm || securityState >= SECURITY_WARNING2 ||
            !isDoorClosed()) {

            Serial.println(
                F("[DENIED] Check door or alarm")
            );

            return;
        }

        motorInhibit = false;
        fireRestartLock = false;

        if (systemMode == MANUAL_MODE) {

            manualMotor = true;

            Serial.println(F("[OK] MOTOR ON"));

            if (motorPWM == 0) {

                Serial.println(
                    F("[INFO] Increase potentiometer")
                );
            }
        }
        else {

            Serial.println(
                F("[OK] Auto motor control enabled")
            );
        }
    }

    // ----------------------------------------------
    // DC 모터 OFF
    // ----------------------------------------------

    else if (strcmp(cmd, "MOTOR OFF") == 0) {

        manualMotor = false;
        motorInhibit = true;
        rotationPaused = false;

        stopMotor();

        Serial.println(F("[OK] MOTOR OFF"));
    }

    // ----------------------------------------------
    // 기본 조명 색상
    // ----------------------------------------------

    else if (strcmp(cmd, "COLOR DEFAULT") == 0) {

        manualColor = false;

        Serial.println(
            F("[OK] DEFAULT COLOR")
        );
    }

    // ----------------------------------------------
    // 수동 조명 색상
    // ----------------------------------------------

    else if (strcmp(cmd, "COLOR MANUAL") == 0) {

        manualColor = true;

        Serial.println(
            F("[OK] MANUAL COLOR")
        );
    }

    // ----------------------------------------------
    // RGB 직접 설정
    // ----------------------------------------------

    else if (strcmp(cmd, "RGB") == 0 ||
             strncmp(cmd, "RGB ", 4) == 0) {

        uint8_t rgb[3];
        ArgResult result = parseByteArgs(cmd + 3, rgb, 3);

        if (result != ARG_OK) {
            if (result == ARG_RANGE)
                Serial.println(F("[ERROR] RGB range: 0~255"));
            else
                Serial.println(F("[ERROR] Usage: RGB r g b"));
            return;
        }

        redValue = rgb[0];
        greenValue = rgb[1];
        blueValue = rgb[2];

        manualColor = true;

        Serial.println(F("[OK] RGB UPDATED"));
    }

    // ----------------------------------------------
    // 자동 밝기
    // ----------------------------------------------

    else if (strcmp(cmd, "BRIGHT AUTO") == 0) {

        manualBrightness = false;

        Serial.println(
            F("[OK] AUTO BRIGHTNESS")
        );
    }

    // ----------------------------------------------
    // 수동 밝기
    // ----------------------------------------------

    else if (strcmp(cmd, "BRIGHT MANUAL") == 0) {

        manualBrightness = true;

        Serial.println(
            F("[OK] MANUAL BRIGHTNESS")
        );
    }

    // ----------------------------------------------
    // 밝기 직접 설정
    // ----------------------------------------------

    else if (strcmp(cmd, "BRIGHT") == 0 ||
             strncmp(cmd, "BRIGHT ", 7) == 0) {

        uint8_t value;
        ArgResult result = parseByteArgs(cmd + 6, &value, 1);

        if (result != ARG_OK) {
            if (result == ARG_RANGE)
                Serial.println(F("[ERROR] Brightness range: 0~255"));
            else
                Serial.println(F("[ERROR] Usage: BRIGHT 0~255"));
            return;
        }

        brightnessValue = value;
        manualBrightness = true;

        Serial.println(
            F("[OK] BRIGHTNESS UPDATED")
        );
    }

    // ----------------------------------------------
    // 도난 의심 경보 해제
    // ----------------------------------------------

    else if (strcmp(cmd, "ALARM OFF") == 0) {

        if (!fireAlarm && securityState != SECURITY_ALARM) {
            Serial.println(F("[INFO] No active alarm"));
            return;
        }

        // 두 경보의 해제 조건을 각각 확인
        bool cleared = false;

        if (fireAlarm) {
            if (dhtValid && temperature <= FIRE_RESET_TEMP &&
                millis() - lastDHTSuccessful <= 3000) {
                fireAlarm = false;
                fireRestartLock = true;
                cleared = true;
                Serial.println(F("[OK] FIRE ALARM OFF"));
            } else {
                Serial.println(F("[DENIED] Check temperature or DHT22"));
            }
        }

        if (securityState == SECURITY_ALARM) {
            if (distanceCm >= WARNING_DISTANCE) {
                securityState = SECURITY_NORMAL;
                resetApproachWarning();
                cleared = true;
                Serial.println(F("[OK] SECURITY ALARM OFF"));
            } else {
                Serial.println(F("[DENIED] Check distance"));
            }
        }

        if (cleared) {
            resetVisitor();
            manualMotor = false;
            rotationPaused = false;
            // 고온 경보 이후에는 MOTOR ON 명령으로 재구동 허용
            // 기존 도난 경보만 해제한 경우 AUTO 자동 재개 유지
            motorInhibit = fireAlarm || fireRestartLock ||
                           securityState == SECURITY_ALARM ||
                           systemMode == MANUAL_MODE;
            stopMotor();
            if (!fireAlarm && securityState != SECURITY_ALARM) {
                noTone(BUZZER_PIN);
                Serial.println(F("[OK] ALARM OFF"));
            }
        }
    }

    // ----------------------------------------------
    // 자동 상태 출력 ON
    // ----------------------------------------------

    else if (strcmp(cmd, "REPORT ON") == 0) {

        autoReport = true;
        lastSerialTime = millis();

        Serial.println(
            F("[OK] Auto report ON")
        );
    }

    // ----------------------------------------------
    // 자동 상태 출력 OFF
    // ----------------------------------------------

    else if (strcmp(cmd, "REPORT OFF") == 0) {

        autoReport = false;

        Serial.println(
            F("[OK] Auto report OFF")
        );
    }

    // ----------------------------------------------
    // 전체 상태 확인
    // ----------------------------------------------

    else if (strcmp(cmd, "STATUS") == 0) {

        printStatus();
    }

    // ----------------------------------------------
    // 명령어 목록
    // ----------------------------------------------

    else if (strcmp(cmd, "HELP") == 0) {

        printHelp();
    }

    // ----------------------------------------------
    // 잘못된 명령어
    // ----------------------------------------------

    else {

        Serial.println(
            F("[ERROR] Unknown command")
        );
    }
}


// ==================================================
// 33. UART 명령어 수신
// ==================================================

void updateUART() {

    // 한 번의 loop에서 처리할 문자 수 제한
    uint8_t processed = 0;
    while (Serial.available() > 0 && processed < 32) {
        processed++;
        int c = Serial.read();

        // CR, LF, CRLF: 오류가 난 줄은 실행하지 않고 다음 줄부터 복구
        if (c == '\r' || c == '\n') {
            if (serialOverflow) {
                Serial.println(F("[ERROR] Command too long"));
            }
            else if (serialInvalid) {
                Serial.println(F("[ERROR] Invalid character"));
            }
            else {
                while (serialIndex > 0 &&
                       serialBuffer[serialIndex - 1] == ' ') {
                    serialIndex--;
                }
                serialBuffer[serialIndex] = '\0';

                if (serialIndex > 0) {
                    Serial.print(F("[RX] "));
                    Serial.println(serialBuffer);
                    processCommand(serialBuffer);
                }
            }

            serialIndex = 0;
            serialOverflow = false;
            serialInvalid = false;
            continue;
        }

        // 오류 이후에는 줄바꿈까지 모두 폐기
        if (serialOverflow || serialInvalid) continue;

        // 백스페이스 및 Delete 편집 지원
        if (c == '\b' || c == 127) {
            if (serialIndex > 0) serialIndex--;
            continue;
        }

        // 허용되지 않는 문자를 조용히 삭제하지 않고 전체 명령 거부
        if (c < 32 || c > 126) {
            serialInvalid = true;
            continue;
        }

        // 시작 공백 및 연속 공백 제거
        if (c == ' ' &&
            (serialIndex == 0 || serialBuffer[serialIndex - 1] == ' ')) {
            continue;
        }

        if (c >= 'a' && c <= 'z') c -= 32;

        if (serialIndex < sizeof(serialBuffer) - 1) {
            serialBuffer[serialIndex++] = (char)c;
        }
        else {
            serialOverflow = true;
        }
    }
}


// ==================================================
// 34. 초기화
// ==================================================

void setup() {

    // ----------------------------------------------
    // 서보 신호선 초기화
    // ----------------------------------------------

    digitalWrite(SERVO1_PIN, LOW);
    digitalWrite(SERVO2_PIN, LOW);

    pinMode(SERVO1_PIN, OUTPUT);
    pinMode(SERVO2_PIN, OUTPUT);

    // ----------------------------------------------
    // DC 모터 및 릴레이 초기화
    // ----------------------------------------------

    digitalWrite(RELAY_PIN, RELAY_OFF);
    digitalWrite(STBY_PIN, LOW);
    digitalWrite(AIN1_PIN, LOW);
    digitalWrite(AIN2_PIN, LOW);
    digitalWrite(PWMA_PIN, LOW);

    pinMode(RELAY_PIN, OUTPUT);
    pinMode(STBY_PIN, OUTPUT);
    pinMode(AIN1_PIN, OUTPUT);
    pinMode(AIN2_PIN, OUTPUT);
    pinMode(PWMA_PIN, OUTPUT);

    stopMotor();

    // ----------------------------------------------
    // UART
    // ----------------------------------------------

    Serial.begin(115200);

    // ----------------------------------------------
    // 초음파 센서
    // ----------------------------------------------

    pinMode(TRIG_PIN, OUTPUT);
    pinMode(ECHO_PIN, INPUT);

    digitalWrite(TRIG_PIN, LOW);

    // ----------------------------------------------
    // 스위치, 부저 및 상태 LED
    // ----------------------------------------------

    pinMode(SW_PIN, INPUT_PULLUP);

    pinMode(BUZZER_PIN, OUTPUT);
    pinMode(LED_PIN, OUTPUT);

    digitalWrite(LED_PIN, LOW);
    noTone(BUZZER_PIN);

    lastRawSwitch =
        (digitalRead(SW_PIN) == LOW);

    switchPressed = lastRawSwitch;

    // ----------------------------------------------
    // NeoPixel 초기화
    // 서보 펄스가 시작되기 전에 실행
    // ----------------------------------------------

    ring.begin();
    ring.clear();
    ring.show();

    // ----------------------------------------------
    // DHT22 초기화
    // ----------------------------------------------

    dht.begin();

    // ----------------------------------------------
    // ADC 초기화
    // ----------------------------------------------

    lightValue = analogRead(CDS_PIN);

    previousLight = lightValue;
    filteredLight = lightValue;

    potValue = analogRead(POT_PIN);

    // ----------------------------------------------
    // 서보모터 초기화
    // ----------------------------------------------

    doorPosition = 0;
    doorTarget = 0;

    // 첫 펄스 출력 전에 초기 각도 설정
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {

        servo1.attach(SERVO1_PIN);
        servo2.attach(SERVO2_PIN);

        setDoorPosition(0);
    }

    doorSettling = true;
    doorSettleStart = millis();

    // ----------------------------------------------
    // 초음파 외부 인터럽트
    // D2 = INT0
    // ----------------------------------------------

    attachInterrupt(
        digitalPinToInterrupt(ECHO_PIN),
        echoISR,
        CHANGE
    );

    // ----------------------------------------------
    // 초기 상태 설정
    // ----------------------------------------------

    systemMode = AUTO_MODE;
    autoReport = false;

    resetVisitor();
    resetApproachWarning();

    // ----------------------------------------------
    // 시작 메시지
    // ----------------------------------------------

    Serial.println(
        F("============================")
    );

    Serial.println(
        F(" SMART EXHIBITION SYSTEM")
    );

    Serial.println(
        F(" Firmware Version 1.2")
    );

    Serial.println(
        F("============================")
    );

    Serial.println(F("Default mode: AUTO"));
    Serial.println(F("Auto report: OFF"));
    Serial.println(F("Type HELP for commands"));
}


// ==================================================
// 35. 메인 루프
// ==================================================

void loop() {

    // UART 명령 수신
    updateUART();

    // 센서 데이터 수집
    updateUltrasonic();
    updateADC();
    updateDHT();

    // 전시 및 보안 상태 관리
    updateVisitor();
    updateSecurity();

    // 입력 및 구동 장치
    updateSwitch();
    updateDoor();
    updateMotor();

    // 출력 장치
    updateBuzzer();
    updateStatusLED();

    // 서보 펄스 및 초음파 수신과 간섭을 줄여
    // NeoPixel 및 DHT22 통신 실행
    updateNeoPixel();

    // UART 자동 상태 출력
    if (autoReport &&
        millis() - lastSerialTime >= SERIAL_INTERVAL) {

        lastSerialTime = millis();

        printStatus();
    }
}