#include <ECE3.h>

#define L_DIR_NSLP 31
#define R_DIR_NSLP 11
#define L_DIR_PIN 29
#define R_DIR_PIN 30
#define L_PWM_PIN 40
#define R_PWM_PIN 39


double baseSpeed = 40.;
double turnSpeed = 45.;
int count = 0;


uint16_t sensorValues[8];
double previousError = 0.;
double t[8];
int turnedAround = 0;


// pwm 190?
bool use_15_14_12_8_weights = false;
bool use_8_4_2_1_weights = true;

const double kp =  -0.009;
const double kd =  0.003;


double fifteen_weights[8] = {-15.,-14.,-12.,-8.,8.,12.,14.,15.};
double eight_weights[8] = {-8.,-4.,-2.,-1.,1.,2.,4.,8.};


double dotProductCuzForSomeReasonThisDoesntExistNatively(double a[], double b[]){
  double result = 0.0;
  for(size_t i = 0; i < 8; ++i){
    result += a[i] * b[i];
  }
  return result;
}

void firstSegment(){
  long startTime = millis();
  unsigned long previousTime = 0;

  while(millis() - startTime < 700){
      double error = 0.;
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
/*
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
      delay(305);
      turnedAround = 1;
      count = 0;
      digitalWrite(R_DIR_PIN, 0);
      analogWrite(R_DIR_PIN, 0);
      analogWrite(L_DIR_PIN, 0);
      delay(200);

    }
    if(t[0] + t[1] + t[2] + t[3] + t[4]+ t[5] + t[6] + t[7] >= 7999 && turnedAround && count == 2){
      analogWrite(L_PWM_PIN, 0);
      analogWrite(R_PWM_PIN, 0);
      delay(200000000000000);

    } 
*/

    previousError = error;
    previousTime = currentTime;


  }

  analogWrite(L_PWM_PIN, 0);
  analogWrite(R_PWM_PIN, 0);
}

void firstSegmentBackwardPass(){
  long startTime = millis();
  unsigned long previousTime = 0;

  while(millis() - startTime < 1500){
      double error = 0.;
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

    
    analogWrite(L_PWM_PIN, 20 + kp*error - kd*derivative);
    analogWrite(R_PWM_PIN, 20 - kp*error + kd*derivative);
/*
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
      delay(305);
      turnedAround = 1;
      count = 0;
      digitalWrite(R_DIR_PIN, 0);
      analogWrite(R_DIR_PIN, 0);
      analogWrite(L_DIR_PIN, 0);
      delay(200);

    }
    if(t[0] + t[1] + t[2] + t[3] + t[4]+ t[5] + t[6] + t[7] >= 7999 && turnedAround && count == 2){
      analogWrite(L_PWM_PIN, 0);
      analogWrite(R_PWM_PIN, 0);
      delay(200000000000000);

    } 
*/

    previousError = error;
    previousTime = currentTime;


  }

  analogWrite(L_PWM_PIN, 0);
  analogWrite(R_PWM_PIN, 0);
}

void secondSegment(){
  analogWrite(L_PWM_PIN, baseSpeed);
  delay(1200);
  analogWrite(L_PWM_PIN, 0);
  analogWrite(R_PWM_PIN, baseSpeed);
  analogWrite(L_PWM_PIN, baseSpeed);
  delay(90);
  analogWrite(L_PWM_PIN, 0);
  analogWrite(R_PWM_PIN, 0);
  analogWrite(R_PWM_PIN, baseSpeed);
  delay(400);
  analogWrite(L_PWM_PIN, 0);
  analogWrite(R_PWM_PIN, 0);

}

void secondSegmentBackwardPass(){
  analogWrite(R_PWM_PIN, baseSpeed);
  delay(1200);
  analogWrite(R_PWM_PIN, 0);
  analogWrite(R_PWM_PIN, baseSpeed);
  analogWrite(L_PWM_PIN, baseSpeed);
  delay(90);
  analogWrite(L_PWM_PIN, 0);
  analogWrite(R_PWM_PIN, 0);
  analogWrite(L_PWM_PIN, baseSpeed);
  delay(400);
  analogWrite(L_PWM_PIN, 0);
  analogWrite(R_PWM_PIN, 0);

}

void thirdSegmentBackwardPass(){
// start PID again
long startTime = millis();
  unsigned long previousTime = 0;

  while(millis() - startTime < 3500){
      double error = 0.;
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
    digitalWrite(R_DIR_PIN, 1);

    
    analogWrite(R_PWM_PIN, 15);
    analogWrite(L_PWM_PIN, constrain(turnSpeed - kp*error + kd*derivative,0, 200));

    previousError = error;
    previousTime = currentTime;

  }

  analogWrite(L_PWM_PIN, 0);
  analogWrite(R_PWM_PIN, 0);
  digitalWrite(R_DIR_PIN, 0);


}

void thirdSegment(){
// start PID again
long startTime = millis();
  unsigned long previousTime = 0;

  while(millis() - startTime < 3000){
      double error = 0.;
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
  
  
    digitalWrite(L_DIR_PIN, 1);
    digitalWrite(R_DIR_PIN, 0);

    
    analogWrite(L_PWM_PIN, 11);
    analogWrite(R_PWM_PIN, turnSpeed - kp*error + kd*derivative);

    previousError = error;
    previousTime = currentTime;

  }

  analogWrite(L_PWM_PIN, 0);
  analogWrite(R_PWM_PIN, 0);
  digitalWrite(L_DIR_PIN, 0);


}
/*
void turnAround(){
  // MAKE SURE U TURN AROUND UNTIL U SEE BLACK LINE AGAIN GUARANTEEING ORIGINAL ORIENTATION
  
  analogWrite(L_PWM_PIN, 0);
  analogWrite(R_PWM_PIN, 0);
  delay(60);
  digitalWrite(R_DIR_PIN, 1);
  analogWrite(L_PWM_PIN, 50);
  analogWrite(R_PWM_PIN, 50);
  delay(1000);
  while(1){
    ECE3_read_IR(sensorValues);
    t[i] = ((sensorValues[i] - mins[i]) / (max - mins[i])) * 1000.;
    while(t[0] + t[1] + t[2] + t[3] + t[4]+ t[5] + t[6] + t[7] < 6000){
      delay(1);
    }
    break;
  }
  analogWrite(L_PWM_PIN, 0);
  analogWrite(R_PWM_PIN,0);
  
  turnedAround = 1;
}
*/
void fourthSegment() {

  analogWrite(R_PWM_PIN, baseSpeed);
  delay(1100);
  analogWrite(R_PWM_PIN, 0);
  analogWrite(R_PWM_PIN, baseSpeed);
  analogWrite(L_PWM_PIN, baseSpeed);
  delay(80);
  analogWrite(L_PWM_PIN, 0);
  analogWrite(R_PWM_PIN, 0);
  analogWrite(L_PWM_PIN, baseSpeed);
  delay(1400);
  analogWrite(L_PWM_PIN, 0);
  analogWrite(R_PWM_PIN, 0);
}

void fourthSegmentBackwardPass() {

  analogWrite(R_PWM_PIN, baseSpeed);
  delay(1400);
  analogWrite(R_PWM_PIN, 0);
  analogWrite(R_PWM_PIN, baseSpeed);
  analogWrite(L_PWM_PIN, baseSpeed);
  delay(40);
  analogWrite(L_PWM_PIN, 0);
  analogWrite(R_PWM_PIN, 0);

}
void turnAround(){
  digitalWrite(R_DIR_PIN, 1);
  analogWrite(L_PWM_PIN, 50);
  analogWrite(R_PWM_PIN, 50);
  delay(1090);
  analogWrite(R_DIR_PIN, 0);
  analogWrite(L_DIR_PIN, 0);
}



void setup() {
  digitalWrite(L_DIR_NSLP, HIGH);
  digitalWrite(R_DIR_NSLP, HIGH);

  ECE3_Init();
  Serial.begin(9600);
  delay(2000);
  pinMode(L_DIR_PIN, OUTPUT);
  pinMode(R_DIR_PIN, OUTPUT);
  pinMode(L_DIR_NSLP, OUTPUT);
  pinMode(R_DIR_NSLP, OUTPUT);
  pinMode(L_PWM_PIN, OUTPUT);
  pinMode(R_PWM_PIN, OUTPUT);
  digitalWrite(R_DIR_NSLP, HIGH);
  digitalWrite(L_DIR_NSLP, HIGH);
  firstSegment();
  secondSegment();
  thirdSegment();
  fourthSegment();
  firstSegment();
  turnAround();
  firstSegment();
  secondSegmentBackwardPass();
  thirdSegmentBackwardPass();
  fourthSegmentBackwardPass();
  firstSegment();
  delay(100000);

}

void loop() {

delay(10000000);
}
