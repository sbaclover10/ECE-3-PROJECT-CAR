#include <ECE3.h>

#define L_DIR_NSLP 31
#define R_DIR_NSLP 11
#define L_DIR_PIN 29
#define R_DIR_PIN 30
#define L_PWM_PIN 40
#define R_PWM_PIN 39

uint16_t sensorValues[8];
double previousError = 0.;
double t[8];

double baseSpeed = 175.;
int turnedAround = 0;

// pwm 190?
bool use_15_14_12_8_weights = false;
bool use_8_4_2_1_weights = true;

const double kp =  -0.15;
const double kd =  0.010;

int count = 0;

double fifteen_weights[8] = {-15.,-14.,-12.,-8.,8.,12.,14.,15.};
double eight_weights[8] = {-8.,-4.,-2.,-1.,1.,2.,4.,8.};

double dotProductCuzForSomeReasonThisDoesntExistNatively(double a[], double b[]){
  double result = 0.0;
  for(size_t i = 0; i < 8; ++i){
    result += a[i] * b[i];
  }
  return result;
}

unsigned long startTime = 0;
unsigned long previousTime = 0;
void setup() {
  ECE3_Init();
  Serial.begin(9600);
  delay(2000);
  Serial.println("s");

  pinMode(L_DIR_PIN, OUTPUT);
  pinMode(R_DIR_PIN, OUTPUT);
  pinMode(L_DIR_NSLP, OUTPUT);
  pinMode(R_DIR_NSLP, OUTPUT);
  pinMode(L_PWM_PIN, OUTPUT);
  pinMode(R_PWM_PIN, OUTPUT);
  previousError = 0.0;

  pinMode(58, OUTPUT);
  digitalWrite(58, 0);

}

void loop() {

  
  double error = 0.;
  digitalWrite(L_DIR_NSLP, HIGH);
  digitalWrite(R_DIR_NSLP, HIGH);
  ECE3_read_IR(sensorValues);
  
  double mins[8] = {781., 642., 711., 642., 665., 559., 757., 710.};
  double max = 2500.;


  for (unsigned char i = 0; i < 8; i++)
  {
    t[i] = ((sensorValues[i] - mins[i]) / (max - mins[i])) * 1000.;
    error = (dotProductCuzForSomeReasonThisDoesntExistNatively(t, eight_weights))/8.;
  }
  unsigned currentTime = micros();
  double dt = (currentTime - previousTime) / 1000000.;
  double derivative = (error - previousError) / dt;
  
  
    digitalWrite(L_DIR_PIN, 0);
    digitalWrite(R_DIR_PIN, 0);

    
    analogWrite(L_PWM_PIN, baseSpeed + kp*error - kd*derivative);
    analogWrite(R_PWM_PIN, baseSpeed - kp*error + kd*derivative);

    previousError = error;
    previousTime = currentTime;

    
    if(t[0] + t[1] + t[2] + t[3] + t[4]+ t[5] + t[6] + t[7] >= 7999){
      count++;

    }
    else{
      count = 0;
    }
    if(t[0] + t[1] + t[2] + t[3] + t[4]+ t[5] + t[6] + t[7] >= 7999 && count == 2 && !turnedAround){
      analogWrite(L_PWM_PIN, 0);
      analogWrite(R_PWM_PIN, 0);
      delay(50);
      digitalWrite(R_DIR_PIN, 1);
      analogWrite(L_PWM_PIN, 200);
      analogWrite(R_PWM_PIN, 200);
      delay(264);
      turnedAround = 1;
      count = 0;
      digitalWrite(R_DIR_PIN, 0);
      analogWrite(L_PWM_PIN, 175);
      analogWrite(R_PWM_PIN, 175);
      delay(200);

    }
    if(t[0] + t[1] + t[2] + t[3] + t[4]+ t[5] + t[6] + t[7] >= 7999 && turnedAround && count == 2){
      analogWrite(L_PWM_PIN, 0);
      analogWrite(R_PWM_PIN, 0);
      delay(200000000000000);

    } 

  

}
