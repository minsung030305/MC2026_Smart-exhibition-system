#if 1
//스마트 전시 시스템

#include <Arduino.h>
#include <Servo.h>
#include <Adafruit_NeoPixel.h>
#include <DHT.h>
#include <math.h>

// ==================================================
// 1. 핀 배치
// ==================================================

const uint8_t ECHO_PIN   = 2;   // 초음파 ECHO
const uint8_t TRIG_PIN   = 3;   // 초음파 TRIG

const uint8_t AIN1_PIN   = 4;   // TB6612 AIN1
const uint8_t PWMA_PIN   = 5;   // TB6612 PWMA
const uint8_t AIN2_PIN   = 6;   // TB6612 AIN2

const uint8_t RELAY_PIN  = 7;   // 릴레이 IN

const uint8_t SERVO1_PIN = 8;   // 왼쪽 서보모터
const uint8_t SERVO2_PIN = 9;   // 오른쪽 서보모터

const uint8_t SW_PIN     = 10;  // 일시정지 스위치
const uint8_t BUZZER_PIN = 11;  // 수동 부저
const uint8_t DHT_PIN    = 12;  // DHT22 DATA
const uint8_t LED_PIN    = 13;  // 상태 LED

const uint8_t STBY_PIN   = A0;  // TB6612 STBY
const uint8_t POT_PIN    = A1;  // 가변저항 ADC
const uint8_t CDS_PIN    = A2;  // 조도센서 ADC
const uint8_t NEO_PIN    = A3;  // NeoPixel DIN

const uint8_t LED_COUNT = 16;
const uint8_t RELAY_ON  = HIGH;
const uint8_t RELAY_OFF = LOW;

// ==================================================
// 2. 동작 기준 설정
// ==================================================

const float DETECT_DISTANCE = 50.0;
const float WARNING_DISTANCE = 10.0;

const unsigned long DETECT_TIME = 3000;
const unsigned long ABSENT_TIME = 5000;
const unsigned long WARNING_TIME = 3000;

const unsigned long ULTRASONIC_INTERVAL = 100;
const unsigned long DHT_INTERVAL = 2000;
const unsigned long SERIAL_INTERVAL = 2000;

// 조도 급변 기준 (실측 후 수정)
const int LIGHT_CHANGE_THRESHOLD = 150;

// 온습도 경고 기준 (임시 설정)
const float TEMP_MIN = 10.0;
const float TEMP_MAX = 30.0;
const float HUMI_MIN = 30.0;
const float HUMI_MAX = 70.0;

// ==================================================
// 3. 서보모터 각도 설정
// ==================================================

// 두 서보모터는 반대 방향으로 장착
// 실제 조립 구조에 따라 각각 보정할 것

const int SERVO1_CLOSE = 20;
const int SERVO1_OPEN  = 100;

const int SERVO2_CLOSE = 160;
const int SERVO2_OPEN  = 80;

const unsigned long SERVO_INTERVAL = 20;

int doorPosition = 0;   // 현재 문 위치 (0~100%)
int doorTarget = 0;     // 목표 문 위치 (0~100%)

unsigned long lastServoTime = 0;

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
// 5. 시스템 상태 변수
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

bool exhibitionActive = false;
bool manualMotor = false;
bool motorRunning = false;

bool detected = false;
bool tooClose = false;

bool switchPressed = false;
bool lastRawSwitch = false;

bool environmentWarning = false;
bool dhtValid = false;

float distanceCm = -1;
float temperature = NAN;
float humidity = NAN;

int potValue = 0;
int lightValue = 0;
int previousLight = 0;
int motorPWM = 0;

bool lightChanged = false;
unsigned long lightChangeTime = 0;

// ==================================================
// 6. NeoPixel 설정
// ==================================================

bool manualColor = false;
bool manualBrightness = false;

uint8_t redValue = 255;
uint8_t greenValue = 222;
uint8_t blueValue = 172;

uint8_t brightnessValue = 100;

// ==================================================
// 7. 시간 관리 변수
// ==================================================

unsigned long detectStart = 0;
unsigned long absentStart = 0;
unsigned long closeStart = 0;

unsigned long lastUltrasonicTime = 0;
unsigned long lastDHTTime = 0;
unsigned long lastSerialTime = 0;
unsigned long lastSwitchChange = 0;
unsigned long lastWarningBeep = 0;

// UART 명령 수신 버퍼
char serialBuffer[64];
uint8_t serialIndex = 0;
bool serialOverflow = false;

// 초음파 외부 인터럽트 변수
volatile unsigned long echoRiseTime = 0;
volatile unsigned long echoPulseWidth = 0;
volatile bool echoReady = false;

bool waitingEcho = false;
unsigned long echoRequestTime = 0;

// ==================================================
// 8. 초음파 센서 인터럽트
// ==================================================

void echoISR() {
    if (digitalRead(ECHO_PIN) == HIGH) {
        echoRiseTime = micros();
    }
    else {
        echoPulseWidth = micros() - echoRiseTime;
        echoReady = true;
    }
}

void updateUltrasonic() {
    unsigned long now = millis();

    if (waitingEcho) {
        noInterrupts();
        bool ready = echoReady;
        unsigned long width = echoPulseWidth;
        echoReady = false;
        interrupts();

        if (ready) {
            float measured = width * 0.0343f / 2.0f;

            if (measured >= 2.0 && measured <= 400.0) {
                distanceCm = measured;
            }
            else {
                distanceCm = -1;
            }

            waitingEcho = false;
        }
        else if (now - echoRequestTime >= 30) {
            // Echo 수신 실패
            distanceCm = -1;
            waitingEcho = false;
        }
    }

    if (!waitingEcho &&
        now - lastUltrasonicTime >= ULTRASONIC_INTERVAL) {

        lastUltrasonicTime = now;

        noInterrupts();
        echoReady = false;
        interrupts();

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
// 9. ADC 입력 처리
// ==================================================

void updateADC() {
    static unsigned long lastADC = 0;
    unsigned long now = millis();

    if (now - lastADC < 50) return;
    lastADC = now;

    potValue = analogRead(POT_PIN);
    lightValue = analogRead(CDS_PIN);

    // 가변저항 ADC -> DC 모터 PWM
    motorPWM = map(potValue, 0, 1023, 0, 255);

    // 조도 급변 감지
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
// 10. DHT22 온습도 측정
// ==================================================

void updateDHT() {
    unsigned long now = millis();

    if (now - lastDHTTime < DHT_INTERVAL) return;
    lastDHTTime = now;

    float h = dht.readHumidity();
    float t = dht.readTemperature();

    if (isnan(h) || isnan(t)) {
        dhtValid = false;
        Serial.println(F("[ERROR] DHT22 read failed"));
        return;
    }

    dhtValid = true;
    humidity = h;
    temperature = t;

    environmentWarning =
        temperature < TEMP_MIN ||
        temperature > TEMP_MAX ||
        humidity < HUMI_MIN ||
        humidity > HUMI_MAX;
}

// ==================================================
// 11. 관람객 감지
// ==================================================

void updateVisitor() {
    unsigned long now = millis();

    bool currentDetected =
        distanceCm > 0 &&
        distanceCm <= DETECT_DISTANCE;

    if (currentDetected) {

        if (!detected) {
            detectStart = now;
        }

        detected = true;

        if (!exhibitionActive &&
            now - detectStart >= DETECT_TIME) {

            exhibitionActive = true;

            Serial.println(F("[EVENT] Exhibition START"));
        }
    }
    else {

        if (detected) {
            absentStart = now;
        }

        detected = false;

        if (exhibitionActive &&
            now - absentStart >= ABSENT_TIME) {

            exhibitionActive = false;

            Serial.println(F("[EVENT] Exhibition STOP"));
        }
    }
}

// ==================================================
// 12. 스위치 입력 및 디바운싱
// ==================================================

void updateSwitch() {
    unsigned long now = millis();

    bool rawSwitch = (digitalRead(SW_PIN) == LOW);

    if (rawSwitch != lastRawSwitch) {
        lastSwitchChange = now;
        lastRawSwitch = rawSwitch;
    }

    if (now - lastSwitchChange >= 30) {

        if (rawSwitch != switchPressed) {
            switchPressed = rawSwitch;

            if (switchPressed) {
                if (securityState < SECURITY_WARNING2) {
                    tone(BUZZER_PIN, 1000, 100);
                }

                Serial.println(F("[EVENT] Rotation PAUSE"));
            }
            else {
                Serial.println(F("[EVENT] Pause RELEASED"));
            }
        }
    }
}

// ==================================================
// 13. 보안 시스템
// ==================================================

void activateAlarm() {
    securityState = SECURITY_ALARM;

    Serial.println(
        F("[ALARM] Suspected unauthorized access")
    );
}

void updateSecurity() {
    unsigned long now = millis();

    // 도난 의심 경보는 관리자 해제 전까지 유지
    if (securityState == SECURITY_ALARM) {
        return;
    }

    // 수동관리 중에는 접근 경고 비활성화
    if (systemMode == MANUAL_MODE) {
        securityState = SECURITY_NORMAL;
        tooClose = false;
        return;
    }

    bool currentClose =
        distanceCm > 0 &&
        distanceCm < WARNING_DISTANCE;

    if (currentClose) {

        if (!tooClose) {
            tooClose = true;
            closeStart = now;

            securityState = SECURITY_WARNING1;

            tone(BUZZER_PIN, 1500, 150);

            Serial.println(F("[WARNING 1] Too close"));
        }

        // 가까운 물체 + 조도 급변
        // 실제 강제개방 여부가 아닌 의심 상황
        if (lightChanged) {
            activateAlarm();
            return;
        }

        // 10cm 미만 접근이 3초 이상 지속
        if (now - closeStart >= WARNING_TIME &&
            securityState != SECURITY_WARNING2) {

            securityState = SECURITY_WARNING2;

            Serial.println(F("[WARNING 2] Keep distance"));
        }
    }
    else {

        if (tooClose) {
            noTone(BUZZER_PIN);

            Serial.println(F("[EVENT] Warning cleared"));
        }

        tooClose = false;
        securityState = SECURITY_NORMAL;
    }
}

// ==================================================
// 14. DC 모터 제어
// ==================================================

void stopMotor() {
    analogWrite(PWMA_PIN, 0);

    digitalWrite(STBY_PIN, LOW);
    digitalWrite(AIN1_PIN, LOW);
    digitalWrite(AIN2_PIN, LOW);

    // 모터 드라이버 VM 전원 차단
    digitalWrite(RELAY_PIN, RELAY_OFF);

    motorRunning = false;
}

void runMotor(int pwm) {
    static unsigned long relayStartTime = 0;

    if (!motorRunning) {

        // 릴레이 접점 안정화 전 PWM 차단
        analogWrite(PWMA_PIN, 0);
        digitalWrite(STBY_PIN, LOW);

        digitalWrite(RELAY_PIN, RELAY_ON);

        motorRunning = true;
        relayStartTime = millis();
    }

    if (millis() - relayStartTime < 50) {
        return;
    }

    // 회전 방향 설정
    digitalWrite(AIN1_PIN, HIGH);
    digitalWrite(AIN2_PIN, LOW);

    digitalWrite(STBY_PIN, HIGH);

    // 속도 제어
    analogWrite(PWMA_PIN, constrain(pwm, 0, 255));
}

void updateMotor() {

    // 보안 경고가 가장 높은 우선순위
    if (securityState == SECURITY_WARNING2 ||
        securityState == SECURITY_ALARM) {

        stopMotor();
        return;
    }

    // 문이 열려 있거나 움직이는 중이면 정지
    if (doorPosition != 0 || doorTarget != 0) {
        stopMotor();
        return;
    }

    // 스위치를 누르는 동안 일시정지
    if (switchPressed) {
        analogWrite(PWMA_PIN, 0);
        digitalWrite(STBY_PIN, LOW);
        return;
    }

    bool shouldRun;

    if (systemMode == AUTO_MODE) {
        shouldRun = exhibitionActive;
    }
    else {
        shouldRun = manualMotor;
    }

    if (shouldRun && motorPWM > 0) {
        runMotor(motorPWM);
    }
    else {
        stopMotor();
    }
}

// ==================================================
// 15. 서보모터 문 제어
// ==================================================

void setDoorPosition(int position) {

    int angle1 = map(
        position, 0, 100,
        SERVO1_CLOSE, SERVO1_OPEN
    );

    int angle2 = map(
        position, 0, 100,
        SERVO2_CLOSE, SERVO2_OPEN
    );

    servo1.write(angle1);
    servo2.write(angle2);
}

void openDoor() {
    stopMotor();

    doorTarget = 100;

    Serial.println(F("[DOOR] Opening"));
}

void closeDoor() {
    doorTarget = 0;

    Serial.println(F("[DOOR] Closing"));
}

void updateDoor() {
    unsigned long now = millis();

    if (doorPosition == doorTarget) return;

    if (now - lastServoTime < SERVO_INTERVAL) return;

    lastServoTime = now;

    if (doorPosition < doorTarget) {
        doorPosition++;
    }
    else {
        doorPosition--;
    }

    // 두 서보모터를 반대 방향으로 점진적 제어
    setDoorPosition(doorPosition);

    if (doorPosition == doorTarget) {

        if (doorTarget == 100) {
            Serial.println(F("[DOOR] Open target reached"));
        }
        else {
            Serial.println(F("[DOOR] Close target reached"));
        }
    }
}

// ==================================================
// 16. NeoPixel 제어
// ==================================================

void setRing(uint8_t r, uint8_t g,
             uint8_t b, uint8_t brightness) {

    // 색상 및 밝기가 변경될 때만 전송
    static int previousR = -1;
    static int previousG = -1;
    static int previousB = -1;
    static int previousBrightness = -1;

    if (r == previousR &&
        g == previousG &&
        b == previousB &&
        brightness == previousBrightness) {

        return;
    }

    previousR = r;
    previousG = g;
    previousB = b;
    previousBrightness = brightness;

    // setBrightness 대신 RGB 값을 직접 스케일링
    uint8_t scaledR = (uint16_t)r * brightness / 255;
    uint8_t scaledG = (uint16_t)g * brightness / 255;
    uint8_t scaledB = (uint16_t)b * brightness / 255;

    ring.fill(ring.Color(scaledR, scaledG, scaledB, 0));
    ring.show();
}

void updateNeoPixel() {

    // NeoPixel 전송 중 인터럽트가 제한되므로
    // 초음파 Echo 수신 중에는 전송하지 않음
    if (waitingEcho) return;

    unsigned long now = millis();

    // 강제개방 / 도난 의심 : 적색 점멸
    if (securityState == SECURITY_ALARM) {

        if ((now / 250) % 2 == 0) {
            setRing(255, 0, 0, 180);
        }
        else {
            setRing(0, 0, 0, 0);
        }

        return;
    }

    // 2차 접근 경고 : 진한 주황색 고정
    if (securityState == SECURITY_WARNING2) {
        setRing(255, 40, 0, 150);
        return;
    }

    // 자동모드 대기상태에서는 소등
    if (systemMode == AUTO_MODE &&
        !exhibitionActive) {

        setRing(0, 0, 0, 0);
        return;
    }

    uint8_t r, g, b, brightness;

    // 색상 자동 / 수동
    if (manualColor) {
        r = redValue;
        g = greenValue;
        b = blueValue;
    }
    else {
        // Warm White
        r = 255;
        g = 222;
        b = 172;
    }

    // 밝기 자동 / 수동
    if (manualBrightness) {
        brightness = brightnessValue;
    }
    else {
        // 주변이 어두우면 밝게, 밝으면 어둡게
        brightness = map(lightValue, 0, 1023, 160, 30);
    }

    setRing(r, g, b, brightness);
}

// ==================================================
// 17. 부저 경고음
// ==================================================

void updateBuzzer() {
    unsigned long now = millis();

    if (securityState == SECURITY_ALARM) {

        if (now - lastWarningBeep >= 300) {

            lastWarningBeep = now;

            tone(BUZZER_PIN, 2500, 200);
        }
    }
    else if (securityState == SECURITY_WARNING2) {

        if (now - lastWarningBeep >= 1000) {

            lastWarningBeep = now;

            tone(BUZZER_PIN, 1800, 250);
        }
    }
}

// ==================================================
// 18. 상태 LED
// ==================================================

void updateStatusLED() {
    unsigned long now = millis();

    if (securityState == SECURITY_ALARM ||
        securityState == SECURITY_WARNING2) {

        // 빠른 점멸
        digitalWrite(LED_PIN, (now / 150) % 2);
    }
    else if (environmentWarning || !dhtValid) {

        // 온습도 이상 : 느린 점멸
        digitalWrite(LED_PIN, (now / 500) % 2);
    }
    else if (systemMode == MANUAL_MODE) {

        // 수동관리 모드
        digitalWrite(LED_PIN, (now / 1000) % 2);
    }
    else {
        digitalWrite(LED_PIN, exhibitionActive);
    }
}

// ==================================================
// 19. UART 상태 출력
// ==================================================

void printStatus() {

    Serial.print(F("MODE="));
    Serial.print(
        systemMode == AUTO_MODE ? F("AUTO") : F("MANUAL")
    );

    Serial.print(F(" | DIST="));
    Serial.print(distanceCm, 1);
    Serial.print(F("cm"));

    Serial.print(F(" | TEMP="));
    Serial.print(temperature, 1);

    Serial.print(F(" | HUMI="));
    Serial.print(humidity, 1);

    Serial.print(F(" | DHT_OK="));
    Serial.print(dhtValid);

    Serial.print(F(" | CDS="));
    Serial.print(lightValue);

    Serial.print(F(" | POT="));
    Serial.print(potValue);

    Serial.print(F(" | PWM_SET="));
    Serial.print(motorPWM);

    Serial.print(F(" | MOTOR_ENABLED="));
    Serial.print(motorRunning);

    Serial.print(F(" | DOOR_CMD="));
    Serial.print(doorPosition);
    Serial.print(F("%"));

    Serial.print(F(" | SECURITY="));
    Serial.print((int)securityState);

    Serial.print(F(" | ENV_WARN="));
    Serial.println(environmentWarning);
}

// ==================================================
// 20. UART 명령 처리
// ==================================================

void processCommand(char* cmd) {

    int r, g, b, value;

    if (strcmp(cmd, "AUTO") == 0) {

        systemMode = AUTO_MODE;
        manualMotor = false;

        closeDoor();

        Serial.println(F("[OK] AUTO MODE"));
    }

    else if (strcmp(cmd, "MANUAL") == 0) {

        systemMode = MANUAL_MODE;
        manualMotor = false;

        stopMotor();
        noTone(BUZZER_PIN);

        Serial.println(F("[OK] MANUAL MODE"));
    }

    else if (strcmp(cmd, "OPEN") == 0) {

        if (systemMode == MANUAL_MODE &&
            securityState != SECURITY_ALARM) {

            openDoor();
        }
        else {
            Serial.println(F("[DENIED] Check mode or alarm"));
        }
    }

    else if (strcmp(cmd, "CLOSE") == 0) {

        closeDoor();
    }

    else if (strcmp(cmd, "MOTOR ON") == 0) {

        if (systemMode == MANUAL_MODE &&
            securityState != SECURITY_ALARM &&
            doorPosition == 0 && doorTarget == 0) {

            manualMotor = true;

            Serial.println(F("[OK] MOTOR ON"));
        }
        else {
            Serial.println(F("[DENIED] Check mode, door, alarm"));
        }
    }

    else if (strcmp(cmd, "MOTOR OFF") == 0) {

        manualMotor = false;
        exhibitionActive = false;
        detected = false;

        stopMotor();

        Serial.println(F("[OK] MOTOR OFF"));
    }

    else if (strcmp(cmd, "COLOR DEFAULT") == 0) {

        manualColor = false;

        Serial.println(F("[OK] DEFAULT COLOR"));
    }

    else if (strcmp(cmd, "COLOR MANUAL") == 0) {

        manualColor = true;

        Serial.println(F("[OK] MANUAL COLOR"));
    }

    else if (sscanf(cmd, "RGB %d %d %d",
                    &r, &g, &b) == 3) {

        redValue = constrain(r, 0, 255);
        greenValue = constrain(g, 0, 255);
        blueValue = constrain(b, 0, 255);

        manualColor = true;

        Serial.println(F("[OK] RGB UPDATED"));
    }

    else if (strcmp(cmd, "BRIGHT AUTO") == 0) {

        manualBrightness = false;

        Serial.println(F("[OK] AUTO BRIGHTNESS"));
    }

    else if (strcmp(cmd, "BRIGHT MANUAL") == 0) {

        manualBrightness = true;

        Serial.println(F("[OK] MANUAL BRIGHTNESS"));
    }

    else if (sscanf(cmd, "BRIGHT %d", &value) == 1) {

        brightnessValue = constrain(value, 0, 255);
        manualBrightness = true;

        Serial.println(F("[OK] BRIGHTNESS UPDATED"));
    }

    else if (strcmp(cmd, "RESET ALARM") == 0) {

        if (systemMode == MANUAL_MODE &&
            distanceCm >= WARNING_DISTANCE) {

            securityState = SECURITY_NORMAL;
            tooClose = false;

            manualMotor = false;
            exhibitionActive = false;
            detected = false;

            stopMotor();
            noTone(BUZZER_PIN);

            Serial.println(F("[OK] ALARM RESET"));
        }
        else {
            Serial.println(F("[DENIED] Check mode or distance"));
        }
    }

    else if (strcmp(cmd, "STATUS") == 0) {

        printStatus();
    }

    else if (strcmp(cmd, "HELP") == 0) {

        Serial.println(F("AUTO / MANUAL"));
        Serial.println(F("OPEN / CLOSE"));
        Serial.println(F("MOTOR ON / MOTOR OFF"));
        Serial.println(F("COLOR DEFAULT / COLOR MANUAL"));
        Serial.println(F("RGB r g b"));
        Serial.println(F("BRIGHT AUTO / BRIGHT MANUAL"));
        Serial.println(F("BRIGHT 0~255"));
        Serial.println(F("RESET ALARM"));
        Serial.println(F("STATUS / HELP"));
    }

    else {
        Serial.println(F("[ERROR] Unknown command"));
    }
}

// ==================================================
// 21. UART 명령 수신
// ==================================================

void updateUART() {

    while (Serial.available() > 0) {

        char c = Serial.read();

        if (c == '\r') continue;

        if (c == '\n') {

            if (!serialOverflow && serialIndex > 0) {

                serialBuffer[serialIndex] = '\0';

                processCommand(serialBuffer);
            }

            serialIndex = 0;
            serialOverflow = false;
        }

        else if (!serialOverflow) {

            if (serialIndex < sizeof(serialBuffer) - 1) {
                serialBuffer[serialIndex++] = c;
            }
            else {
                serialOverflow = true;
            }
        }
    }
}

// ==================================================
// 22. 초기화
// ==================================================

void setup() {

    Serial.begin(115200);

    pinMode(TRIG_PIN, OUTPUT);
    pinMode(ECHO_PIN, INPUT);

    digitalWrite(TRIG_PIN, LOW);

    pinMode(AIN1_PIN, OUTPUT);
    pinMode(AIN2_PIN, OUTPUT);
    pinMode(PWMA_PIN, OUTPUT);
    pinMode(STBY_PIN, OUTPUT);

    digitalWrite(RELAY_PIN, RELAY_OFF);
    pinMode(RELAY_PIN, OUTPUT);

    pinMode(SW_PIN, INPUT_PULLUP);

    pinMode(BUZZER_PIN, OUTPUT);
    pinMode(LED_PIN, OUTPUT);

    stopMotor();

    digitalWrite(LED_PIN, LOW);
    noTone(BUZZER_PIN);

    // 서보 신호선 초기화
    digitalWrite(SERVO1_PIN, LOW);
    digitalWrite(SERVO2_PIN, LOW);

    pinMode(SERVO1_PIN, OUTPUT);
    pinMode(SERVO2_PIN, OUTPUT);

    doorPosition = 0;
    doorTarget = 0;

    // attach 전에 초기 각도 지정
    servo1.write(SERVO1_CLOSE);
    servo2.write(SERVO2_CLOSE);

    // 서보 제어 시작
    servo1.attach(SERVO1_PIN);
    servo2.attach(SERVO2_PIN);

    // NeoPixel 초기화
    ring.begin();
    ring.clear();
    ring.show();

    // DHT22 초기화
    dht.begin();

    previousLight = analogRead(CDS_PIN);

    // D2 = INT0 외부 인터럽트
    attachInterrupt(
        digitalPinToInterrupt(ECHO_PIN),
        echoISR,
        CHANGE
    );

    Serial.println(F("=========================="));
    Serial.println(F(" SMART EXHIBITION SYSTEM"));
    Serial.println(F("=========================="));
    Serial.println(F("Default mode: AUTO"));
    Serial.println(F("Type HELP for commands"));
}

// ==================================================
// 23. 메인 루프
// ==================================================

void loop() {

    updateUART();

    updateUltrasonic();
    updateADC();

    // DHT 통신과 초음파 Echo 수신 충돌 방지
    if (!waitingEcho) {
        updateDHT();
    }

    updateVisitor();
    updateSwitch();
    updateSecurity();

    updateDoor(); 
    updateMotor();
    updateNeoPixel();
    updateBuzzer();
    updateStatusLED();

    if (millis() - lastSerialTime >= SERIAL_INTERVAL) {

        lastSerialTime = millis();

        printStatus();
    }
}
#endif


#if 0
//dc모터 테스트 코드
#include <Arduino.h>

const int AIN1 = 4;
const int PWMA = 5;
const int AIN2 = 6;
const int RELAY = 7;
const int STBY = A0;

const int SERVO1 = 8;
const int SERVO2 = 9;

void setup() {
    Serial.begin(115200);

    // 서보모터 제어 신호 차단
    pinMode(SERVO1, OUTPUT);
    pinMode(SERVO2, OUTPUT);

    digitalWrite(SERVO1, LOW);
    digitalWrite(SERVO2, LOW);

    // DC 모터 초기화
    pinMode(AIN1, OUTPUT);
    pinMode(AIN2, OUTPUT);
    pinMode(PWMA, OUTPUT);
    pinMode(RELAY, OUTPUT);
    pinMode(STBY, OUTPUT);

    analogWrite(PWMA, 0);
    digitalWrite(STBY, LOW);

    // 릴레이 ON
    digitalWrite(RELAY, HIGH);
    delay(200);

    // DC 모터 회전
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    digitalWrite(STBY, HIGH);

    analogWrite(PWMA, 255);

    Serial.println("DC Motor ON");
}

void loop() {
}
#endif

#if 0
//서보 테스트 코드
#include <Arduino.h>
#include <Servo.h>

Servo servo1;
Servo servo2;

void setup() {
    servo1.attach(8);
    servo2.attach(9);

    servo1.write(90);
    servo2.write(90);

    delay(1000);
}

void loop() {
    servo1.write(70);
    servo2.write(110);

    delay(2000);

    servo1.write(110);
    servo2.write(70);

    delay(2000);
}
#endif