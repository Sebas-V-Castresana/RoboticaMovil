#include <Arduino.h>
#include <Servo.h>
#include <VL53L1X.h>
#include <Wire.h>

#define Servo_pin 15 // PWM servo pin
#define LED 2 // LED pin
// === Servo Pins ===
#define SERVO_MAX 135 // Max angle
#define SERVO_MIN 45 // Min angle
#define SERVO_STEPS 3 // Angle steps of servo

// === SHARP Pins ===
#define Sharp_right 2
#define Sharp_left 4
#define Sharp_time 0.07f*100000 // 70 ms
#define m_left 0.042f // Slope Sharp with Dupont
#define m_right 0.0437f // Slope Sharp without Dupont
#define b_left 0.0088f // Y intercept Sharp with Dupont
#define b_right 0.0036f // Y intercept Sharp without Dupont
#define SDA2 33 // I2C pin VL53L1X
#define SCL2 32 // I2C pin VL53L1X

// === Servo Flags ===
bool rotation_dir = 1; // 1: 45 -> 135 0: 135 -> 45
Servo torreta;
int servo_position = 45;

// === Sharp Flags ===
hw_timer_t * Sharp_timer = timerBegin(0, 80, true);
volatile bool readSharp = false;
uint16_t sharp_bits = 0;
float point = 0;
float voltage = 0;
float Sharp_points[2]; // 0 -> left (Dupont), 1 -> right (no Dupont)

// === VL53L1X Flags ===
VL53L1X ToF;
float VL_point = 0;

// === I2C Flags ===
#define I2CAddrss 0x66

// === General Flags ===
int Counter_samples = 0; // 0 -> 2: 3 samples
float samples_sleft[3], samples_sright[3], samples_VL[3];
bool sendData = false;

// === SERVO FUNCTIONS ===
int moveServo(int i){
  torreta.write(i);
  if (rotation_dir){
    i += SERVO_STEPS;
  }
  else{
    i -= SERVO_STEPS;
  }

  if (i == SERVO_MAX || i == SERVO_MIN) {
    rotation_dir = !rotation_dir;
  }

  return i;
}

// === SHARP FUNCTIONS ===
IRAM_ATTR void SharpEnable(){
  readSharp = true;
}

float SharpSensor(int Sensor, float slope, float b){
  sharp_bits = analogRead(Sensor);
  voltage = sharp_bits*3.329f/4095; // Convertir a voltios
  point = slope*voltage + b; // Retorna 1/distancia
  return 1/point;
}

// === VL53L1X FUNCTIONS ===
void sensor_init(VL53L1X::DistanceMode range_mode) {
  Serial.println("Attempting VL53L1X init...");
  Wire.begin(SDA2, SCL2);
    ToF.setTimeout(500);
    if (!ToF.init()) {
        Serial.println("Failed to detect and initialize sensor!");
        while (1);
    }

  ToF.setDistanceMode(range_mode);  
  ToF.setMeasurementTimingBudget(50000);
}

float VL53L1XSensor(){
  if (ToF.timeoutOccurred()) {
      return -1;
    } else {
      return ToF.readRangeSingleMillimeters()/10; // Store in cm
    }
}

// === GENERAL FUNCTIONS ===
float getMedian(float* datos){
  // Organizar los 3 datos de mayor a menor
  float tmp;
  if (datos[0] > datos[1]) {
    tmp = datos[0];
    datos[0] = datos[1];
    datos[1] = tmp;
  }
  if (datos[1] > datos[2]) {
    tmp = datos[1];
    datos[1] = datos[2];
    datos[2] = tmp;
  }
  if (datos[0] > datos[1]) {
    tmp = datos[0];
    datos[0] = datos[1];
    datos[1] = tmp;
  }
  return datos[1];
}

// === I2C FUNCTIONS ===
void onRequest(){
  // Enviar primero Sharp izquierda
  Wire1.write((uint8_t)((uint16_t)Sharp_points[0] >> 8));   // MSB primero
  Wire1.write((uint8_t)((uint16_t)Sharp_points[0] & 0xFF)); // Despues LSB
  // Despues enviar ToF
  Wire1.write((uint8_t)((uint16_t)Sharp_points[0] >> 8));   // MSB primero
  Wire1.write((uint8_t)((uint16_t)Sharp_points[0] & 0xFF)); // Despues LSB
  // Enviar Sharp right
  Wire1.write((uint8_t)((uint16_t)Sharp_points[0] >> 8));   // MSB primero
  Wire1.write((uint8_t)((uint16_t)Sharp_points[0] & 0xFF)); // Despues LSB
  // Enviar servo position
  Wire1.write((uint8_t)servo_position);   // Solo un bit
}

// === SET UP ===
void setup() {
  // === Serial setup ===
  Serial.begin(115200);

  // === I2C setup ===
  Wire1.begin(I2CAddrss, SDA, SCL, 100000);
  Wire1.onRequest(onRequest);
  Serial.println("Slave I2C inicializado");

  // === Servo setup ===
  torreta.attach(Servo_pin);
  torreta.write(servo_position);
  pinMode(LED, OUTPUT);

  // === Sharp setup ===
  pinMode(Sharp_left, INPUT);
  pinMode(Sharp_right, INPUT);
  analogReadResolution(12);

  // === VL53L1X setup ===
  sensor_init(VL53L1X::Short);
  Serial.println("VL53L1X Connected");

  timerAttachInterrupt(Sharp_timer, &SharpEnable, true);
  timerAlarmWrite(Sharp_timer, Sharp_time, true);
  timerAlarmEnable(Sharp_timer);
  timerRestart(Sharp_timer);
  timerStart(Sharp_timer);

}

// === LOOP ===
void loop() {
  if (readSharp){
    // Read Sharp
    samples_sleft[Counter_samples] = SharpSensor(Sharp_left, m_left, b_left);
    samples_sright[Counter_samples] = SharpSensor(Sharp_right, m_right, b_right);

    // Read VL53L1X
    samples_VL[Counter_samples] = VL53L1XSensor();
    if (samples_VL[Counter_samples] == -1) {
      samples_VL[Counter_samples] = 0;
    }

    // Check counter of samples
    if (Counter_samples == 2){
      // Get medians
      Sharp_points[0] = getMedian(samples_sleft);
      Sharp_points[1] = getMedian(samples_sright);
      VL_point = getMedian(samples_VL);

      // Move Servo
      servo_position = moveServo(servo_position);

      // Reset counter
      Counter_samples = 0;

    }
    
    else{
      Counter_samples++;
    }

    readSharp = false;
  }
}


/*
void setup() {
  Wire.begin(SDA, SCL); // use Wire.begin(SDA_PIN, SCL_PIN); for custom I2C pins
  // Wire.setClock(100000);
  Serial.begin(115200);
  Serial.println("\nI2C Scanner Running...");
}

void loop() {
  byte error, address;
  int devices = 0;

  for (address = 1; address < 127; address++) {
    Wire.beginTransmission(address);
    delay(1);
    error = Wire.endTransmission();

    if (error == 0) {
      Serial.print("I2C device found at address 0x");
      if (address < 16)
        Serial.print("0");
      Serial.println(address, HEX);
      devices++;
    }
  }

  if (devices == 0)
    Serial.println("No I2C devices found.\n");
  else
    Serial.println("Scan complete.\n");

  delay(5000); // Wait 15 seconds before the next scan
}*/
