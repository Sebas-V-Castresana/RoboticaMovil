#include <Arduino.h>
#include <Wire.h>

#define LED_PIN LED_BUILTIN // Pin for the LED

// === PINS MOTOR 1 ===
#define Encoder_A1 12 // A output encoder 12
#define Encoder_B1 11 // B output encoder 11
#define Enable_1 10 // L298N enable pin Motor 1
#define Forward_1 9 // Motor 1 Forward
#define Backward_1 8 // Motor 1 Backward

// === PINS MOTOR 2 ===
#define Encoder_A2 7 // A output encoder 7
#define Encoder_B2 6 // B output encoder 6
#define Enable_2 5 // L298N enable pin Motor 2
#define Forward_2 4 // Motor 2 Forward
#define Backward_2 3 // Motor 2 Backward

// === PINS MOTOR 3 ===
#define Encoder_A3 21 // A output encoder 0
#define Encoder_B3 20 // B output encoder 1
#define Enable_3 2 // L298N enable pin Motor 3
#define Forward_3 23 // Motor 3 Forward
#define Backward_3 22 // Motor 3 Backward

// === PINS MOTOR 4 ===
#define Encoder_A4 0 // A output encoder 21
#define Encoder_B4 1 // B output encoder 20
#define Enable_4 15 // L298N enable pin Motor 4
#define Forward_4 16 // Motor 4 Forward
#define Backward_4 17 // Motor 4 Backward

// === I2C Pins ===
#define SDA 18 // I2C data pin
#define SCL 19 // I2C clock pin

// === I2C Address ===
#define Addrss 101 // Address of the Teensy 4.1

// === Additional Pins ===
#define Front_Infrared 14 // Front Infrared Sensor Pin
#define Back_Infrared 24 // Back Infrared Sensor Pin
#define Button 25 // Button Pin

#define PPR 902 // Pulses per revolution (4x225.5)
#define Encoder_time 0.02f // 20 ms
#define Encoder_constant  2*M_PI/(PPR*Encoder_time) // To get rad/pulses*s
#define Interrupt_time Encoder_time*1000000 // 20000 μs
#define LED_time 500000 // LED blink interval

#define Ki 17.5517f // Integral gain
#define Kp 1.2661f // Proportional gain
#define Control_Time Encoder_time // Sampling time

#define w 50 // Width
#define l 75 // Length
#define r 30 // Wheel Radius

IntervalTimer timer;
IntervalTimer LED_timer;

// === System Flags ===
volatile bool ButtonFlag = false;
bool RobotState = false; // 1 - On, 0 - Off
bool Blink = true; // Robot starts off -> Blink on to indicate
volatile bool DataReceived = false; // Control I2C Bus
volatile int16_t Datos[3] = {0, 0, 0};
uint8_t LSB, MSB;
uint8_t SendData = 0;

// === Control Variables ===
volatile bool ControlFlag = false;
float omega = 0;
float error = 0;
float control = 0;
int output = 0;

// === Reference Values ===
float xdot = 0;
float ydot = 0;
float thetadot = 0;

// === MOTOR 1 ===
float integral_error1 = 0;
float referencia1 = 0;
volatile int pulsos1 = 0;
volatile int pulsos_contados1 = 0;

// === MOTOR 2 ===
float integral_error2 = 0;
float referencia2 = 0;
volatile int pulsos2 = 0;
volatile int pulsos_contados2 = 0;

// === MOTOR 3 ===
float integral_error3 = 0;
float referencia3 = 0;
volatile int pulsos3 = 0;
volatile int pulsos_contados3 = 0;

// === MOTOR 4 ===
float integral_error4 = 0;
float referencia4 = 0;
volatile int pulsos4 = 0;
volatile int pulsos_contados4 = 0;

// === Control Functions ===
void CalculateSpeed(){
  noInterrupts();
  pulsos_contados1 = pulsos1;
  pulsos_contados2 = pulsos2;
  pulsos_contados3 = pulsos3;
  pulsos_contados4 = pulsos4;
  pulsos1 = 0;
  pulsos2 = 0;
  pulsos3 = 0;
  pulsos4 = 0;
  ControlFlag = true;
  interrupts();
};

void CountPulses1(){
  pulsos1++;
}

void CountPulses2(){
  pulsos2++;
}

void CountPulses3(){
  pulsos3++;
}

void CountPulses4(){
  pulsos4++;
}

float SetControl(int pulsos_contados, int Enable, float referencia, float integral_error){
  omega = pulsos_contados*Encoder_constant/3; // Escalado de 1/3 por el integral
  error = referencia - omega;
  integral_error += error*Control_Time;
  control = error*Kp + integral_error*Ki;

  if(control > 5){
    control = 5;
  }

  output = map(control, 0, 5, 1100, 4095);
  if(output <= 1100){ // Previene el sonido raro del motor
    output = 0;
  }

  analogWrite(Enable, output);

  Serial.println(3*omega);

  return integral_error;
}


// === Comunication Functions ===
float UpdateDirection(float referencia, int Forward, int Backward){
  if (referencia < 0){
    referencia = -referencia;
    digitalWrite(Forward, LOW);
    digitalWrite(Backward, HIGH);
    }
  else{
    digitalWrite(Forward, HIGH);
    digitalWrite(Backward, LOW);
    }
  return referencia;
}

void SetReferences(){
    digitalWrite(LED_PIN, HIGH);

    // === Obtain reference values ===
    xdot = Serial.readStringUntil('\n').toFloat();
    ydot = Serial.readStringUntil('\n').toFloat();
    thetadot = Serial.readStringUntil('\n').toFloat();

    // === Reset integral errors ===
    integral_error1 = 0;
    integral_error2 = 0;
    integral_error3 = 0;
    integral_error4 = 0;

    digitalWrite(LED_PIN, LOW);

    // === Update control references ===
    referencia1 = (xdot/r - ydot/r - (l+w)*thetadot/r)/3; // Escalado de 1/3 
    referencia2 = (xdot/r + ydot/r + (l+w)*thetadot/r)/3;
    referencia3 = (xdot/r - ydot/r + (l+w)*thetadot/r)/3;
    referencia4 = (xdot/r + ydot/r - (l+w)*thetadot/r)/3;

    // === Check motors directions ===
    referencia1 = UpdateDirection(referencia1, Forward_1, Backward_1);
    referencia2 = UpdateDirection(referencia2, Forward_2, Backward_2);
    referencia3 = UpdateDirection(referencia3, Forward_3, Backward_3);
    referencia4 = UpdateDirection(referencia4, Forward_4, Backward_4);

    // === Check if motors can achieve the speed ===
    if (referencia1 > 5){
      referencia1 = 5;
      SendData = 0; // NACK
    }
    else if (referencia2 > 5){
      referencia2 = 5;
      SendData = 0; // NACK
    }
    else if (referencia3 > 5){
      referencia3 = 5;
      SendData = 0; // NACK
    }
    else if (referencia4 > 5){
      referencia4 = 5;
      SendData = 0; // NACK
    }
    else{
      SendData = 1; // ACK
    }
}

void OnReceive(int len){
  if(len == 6){
    for(uint8_t i=0; i < 3; i++){
      MSB = Wire.read();
      LSB = Wire.read();
      Datos[i] = (int16_t) ((MSB << 8) | LSB);
    }

    DataReceived = true;
  }
  else{
    while (Wire.available()) {
      Wire.read();
    }
  }
}

void onRequest(){
  Wire.write(SendData);
}


// === Button Functions ===
void ButtonPress(){
  ButtonFlag = true;
}

void ChangeRobotState(){
  RobotState = !RobotState;

  if (RobotState){
    // === LED off ===
    digitalWrite(LED_PIN, LOW);

    // === Disable LED blink ===
    Blink = false;
  }
  else{
    // === Enable LED blink ===
    Blink = true;

    // === Turn off motors ===
    analogWrite(Enable_1, 0);
    analogWrite(Enable_2, 0);
    analogWrite(Enable_3, 0);
    analogWrite(Enable_4, 0);
    
    referencia1 = 0;
    referencia2 = 0;
    referencia3 = 0;
    referencia4 = 0;
  }
}

void BlinkLed(){
  if (Blink){
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
  }
}


// === Infrared Functions ===
void StopRobot(){
  digitalWrite(LED_PIN, HIGH);
  Blink = false;
  RobotState = false;

  // === Turn off motors ===
  analogWrite(Enable_1, 0);
  analogWrite(Enable_2, 0);
  analogWrite(Enable_3, 0);
  analogWrite(Enable_4, 0);
  
  referencia1 = 0;
  referencia2 = 0;
  referencia3 = 0;
  referencia4 = 0;
}


// === General Code ===
void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  // === PINS MOTOR 1 ===
  pinMode(Encoder_A1, INPUT);
  pinMode(Encoder_B1, INPUT);
  pinMode(Enable_1, OUTPUT);
  pinMode(Forward_1, OUTPUT);
  pinMode(Backward_1, OUTPUT);

  // === PINS MOTOR 2 ===
  pinMode(Encoder_A2, INPUT);
  pinMode(Encoder_B2, INPUT);
  pinMode(Enable_2, OUTPUT);
  pinMode(Forward_2, OUTPUT);
  pinMode(Backward_2, OUTPUT);

  // === PINS MOTOR 3 ===
  pinMode(Encoder_A3, INPUT);
  pinMode(Encoder_B3, INPUT);
  pinMode(Enable_3, OUTPUT);
  pinMode(Forward_3, OUTPUT);
  pinMode(Backward_3, OUTPUT);

  // === PINS MOTOR 4 ===
  pinMode(Encoder_A4, INPUT);
  pinMode(Encoder_B4, INPUT);
  pinMode(Enable_4, OUTPUT);
  pinMode(Forward_4, OUTPUT);
  pinMode(Backward_4, OUTPUT);

  // === GENERAL PINS ===
  pinMode(Button, INPUT_PULLDOWN);
  pinMode(Front_Infrared, INPUT);
  pinMode(Back_Infrared, INPUT);

  // === Incrementar resolución del PWM ===
  analogWriteResolution(12);

  // === Serial Setup ===
  digitalWrite(LED_PIN, HIGH);
  delay(500);
  Serial.begin(115200);
  delay(500);

  // === I2C Setup ===
  Wire.begin(Addrss);
  Wire.setSCL(SCL);
  Wire.setSDA(SDA);
  delay(500);
  digitalWrite(LED_PIN, LOW);

  // === Poner en 0 los PWMs ===
  analogWrite(Enable_1, 0);
  analogWrite(Enable_2, 0);
  analogWrite(Enable_3, 0);
  analogWrite(Enable_4, 0);

  // === Apagar todos los motores ===
  digitalWrite(Forward_1, LOW);
  digitalWrite(Backward_1, LOW);
  digitalWrite(Forward_2, LOW);
  digitalWrite(Backward_2, LOW);
  digitalWrite(Forward_3, LOW);
  digitalWrite(Backward_3, LOW);
  digitalWrite(Forward_4, LOW);
  digitalWrite(Backward_4, LOW);

  // === Interrupt Motor 1 ===
  attachInterrupt(Encoder_A1, CountPulses1, CHANGE);
  attachInterrupt(Encoder_B1, CountPulses1, CHANGE);

  // === Interrupt Motor 2 ===
  attachInterrupt(Encoder_A2, CountPulses2, CHANGE);
  attachInterrupt(Encoder_B2, CountPulses2, CHANGE);

  // === Interrupt Motor 3 ===
  attachInterrupt(Encoder_A3, CountPulses3, CHANGE);
  attachInterrupt(Encoder_B3, CountPulses3, CHANGE);

  // === Interrupt Motor 4 ===
  attachInterrupt(Encoder_A4, CountPulses4, CHANGE);
  attachInterrupt(Encoder_B4, CountPulses4, CHANGE);

  // === Interrupt Timer ===
  timer.begin(CalculateSpeed, Interrupt_time);

  // === LED Timer ===
  LED_timer.begin(BlinkLed, LED_time);

  // === Interrupt Button ===
  attachInterrupt(Button, ButtonPress, RISING);

  // === Interrupt Infrareds ===
  attachInterrupt(Front_Infrared, StopRobot, FALLING);
  attachInterrupt(Back_Infrared, StopRobot, FALLING);

}

void loop() {

  // === Control Motors ===
  if (ControlFlag){
    if (RobotState){
    integral_error1 = SetControl(pulsos_contados1, Enable_1, referencia1, integral_error1);
    integral_error2 = SetControl(pulsos_contados2, Enable_2, referencia2, integral_error2);
    integral_error3 = SetControl(pulsos_contados3, Enable_3, referencia3, integral_error3);
    integral_error4 = SetControl(pulsos_contados4, Enable_4, referencia4, integral_error4);
    }

    ControlFlag = false;
  }

  // === I2C DATA === 
  if (DataReceived){
    xdot = Datos[0];
    ydot = Datos[1];
    thetadot = Datos[2];
    SetReferences();
  }

  // === Button ===
  if (ButtonFlag){
    ChangeRobotState();

    ButtonFlag = false;
  }

}