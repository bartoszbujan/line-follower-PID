#include <TRSensors.h>
 
// ================= PINY =================
#define PIN_LEFT_MOTOR_SPEED 5
#define PIN_LEFT_MOTOR_FORWARD A0
#define PIN_LEFT_MOTOR_REVERSE A1
 
#define PIN_RIGHT_MOTOR_SPEED 6
#define PIN_RIGHT_MOTOR_FORWARD A2
#define PIN_RIGHT_MOTOR_REVERSE A3
 
// ================= TRSENSOR =================
#define NUM_SENSORS 5
TRSensors trs;
unsigned int sensorValues[NUM_SENSORS];
 
// ================= PID =================
float Kp = 0.0035;
float Ki = 0.0;
float Kd = 0.0008;
 
float integral = 0.0;
float lastError = 0.0;
float Dfilter = 0.0;
 
const float D_FILTER_ALPHA = 0.2;
const float INTEGRAL_LIMIT = 1000.0;
 
// ================= JAZDA =================
const int BASE_SPEED = 70;
const int DEAD_ZONE = 30;
 
// ================= CZAS =================
unsigned long lastTime = 0;
const int LOOP_TIME = 50;
 
// ================= SEARCH LINE =================
int lastErrorSign = 1; // +1 = robot zjechał w lewo, -1 = w prawo
 
// ================= KOMUNIKACJA =================
String cmdBuffer;
 
// ================= FUNKCJE =================
 
// ===== SILNIKI =====
void setMotorLeft(int speed) {
    speed = constrain(speed, 0, 255);
    if (speed < DEAD_ZONE) speed = 0;
    digitalWrite(PIN_LEFT_MOTOR_FORWARD, LOW);
    digitalWrite(PIN_LEFT_MOTOR_REVERSE, HIGH);
    analogWrite(PIN_LEFT_MOTOR_SPEED, speed);
}
 
void setMotorRight(int speed) {
    speed = constrain(speed, 0, 255);
    if (speed < DEAD_ZONE) speed = 0;
    digitalWrite(PIN_RIGHT_MOTOR_FORWARD, HIGH);
    digitalWrite(PIN_RIGHT_MOTOR_REVERSE, LOW);
    analogWrite(PIN_RIGHT_MOTOR_SPEED, speed);
}
 
// ===== LINE SENSOR =====
bool lostLine() {
    for (int i = 0; i < NUM_SENSORS; i++)
        if (sensorValues[i] > 600) return false; // threshold po kalibracji
    return true;
}
 
// ===== NIEBLOKUJĄCE SZUKANIE LINII =====
void searchForLineStep() {
    int turnSpeed = 30;
 
    // silniki zawsze do przodu, różnica zależna od lastErrorSign
    int leftPWM  = BASE_SPEED - turnSpeed * lastErrorSign;
    int rightPWM = BASE_SPEED + turnSpeed * lastErrorSign;
 
    setMotorLeft(leftPWM);
    setMotorRight(rightPWM);
 
    trs.readLine(sensorValues);
 
    // jeśli znajdzie linię, resetujemy integral i lastError
    for (int i = 0; i < NUM_SENSORS; i++) {
        if (sensorValues[i] > 600) {
            integral = 0;
            lastError = 0;
            return;
        }
    }
}
 
// ===== KOMUNIKACJA =====
void execute(String cmd) {
    cmd.trim();
    if (cmd.startsWith("SET:KP:")) Kp = cmd.substring(7).toFloat();
    else if (cmd.startsWith("SET:KI:")) Ki = cmd.substring(7).toFloat();
    else if (cmd.startsWith("SET:KD:")) Kd = cmd.substring(7).toFloat();
    else if (cmd == "PING") Serial.println("PONG");
}
 
// ===== SETUP =====
void setup() {
    Serial.begin(9600);
 
    Serial.println("Kalibracja sensorów...");
    for (int i = 0; i < 400; i++) {
        trs.calibrate();
        delay(5);
    }
    Serial.println("Kalibracja zakończona.");
 
    pinMode(PIN_LEFT_MOTOR_SPEED, OUTPUT);
    pinMode(PIN_LEFT_MOTOR_FORWARD, OUTPUT);
    pinMode(PIN_LEFT_MOTOR_REVERSE, OUTPUT);
    pinMode(PIN_RIGHT_MOTOR_SPEED, OUTPUT);
    pinMode(PIN_RIGHT_MOTOR_FORWARD, OUTPUT);
    pinMode(PIN_RIGHT_MOTOR_REVERSE, OUTPUT);
 
    lastTime = millis();
}
 
// ===== LOOP =====
void loop() {
    // Serial – odbiór komend
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\n' || c == '\r') {
            if (cmdBuffer.length() > 0) execute(cmdBuffer);
            cmdBuffer = "";
        } else cmdBuffer += c;
    }
 
    unsigned long now = millis();
    if (now - lastTime >= LOOP_TIME) {
        lastTime = now;
 
        trs.readLine(sensorValues);
 
        // Debug – sensory
        Serial.print("t1: "); Serial.print(sensorValues[0]);
        Serial.print(" t2: "); Serial.print(sensorValues[1]);
        Serial.print(" t3: "); Serial.print(sensorValues[2]);
        Serial.print(" t4: "); Serial.print(sensorValues[3]);
        Serial.print(" t5: "); Serial.println(sensorValues[4]);
 
        if (lostLine()) {
            searchForLineStep();
            return;
        }
 
        int pos = trs.readLine(sensorValues);
        float error = pos - 2000; // środek = 2000
 
        // pamiętamy kierunek z którego zjechał robot
        lastErrorSign = (error >= 0) ? 1 : -1;
 
        // Debug – pozycja linii
        Serial.print("POS: "); Serial.print(pos);
        Serial.print(" | ERR: "); Serial.println(error);
 
        // PID
        integral += error * (LOOP_TIME / 1000.0);
        integral = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
 
        float derivative = (error - lastError) / (LOOP_TIME / 1000.0);
        Dfilter = Dfilter * D_FILTER_ALPHA + derivative * (1.0 - D_FILTER_ALPHA);
 
        float output = Kp * error + Ki * integral + Kd * Dfilter;
        lastError = error;
 
        // Zmiana logiki PID:
        // Ograniczymy różnicę prędkości pomiędzy silnikami.
        float leftPWM = BASE_SPEED - output;
        float rightPWM = BASE_SPEED + output;
 
        // Zastosujemy mniejsze zmiany prędkości, aby oba silniki zawsze miały pewną prędkość
        leftPWM = constrain(leftPWM, 0, 255);
        rightPWM = constrain(rightPWM, 0, 255);
 
        // Silniki do przodu
        setMotorLeft(leftPWM);
        setMotorRight(rightPWM);
 
        // Debug PID
        Serial.print("L: "); Serial.print(leftPWM);
        Serial.print(" R: "); Serial.println(rightPWM);
    }
}