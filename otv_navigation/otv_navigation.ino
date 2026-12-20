#include <Enes100.h>
//#include <Servo.h>
#include <Adafruit_INA219.h>

/* Wifi Module */
int TX = 12, RX = 13; //real
//int TX = 52, RX = 50; //tank

int arucoID = 0, room = 0; //real: set to your ArUco marker ID and room number
//int arucoID = 0, room = 0; //tank

/* Motors */
int ENA = 6, motor1A = 5, motor1B = 7, motor2A = 2, motor2B = 4, ENB = 3; //real
/* MOTOR1 IS RIGHT MOTOR2 IS LEFT */
//int motor1A = 11, motor1B = 10, motor2A = 4, motor2B = 5; //tank

int actuatorA = A1, actuatorB = A2;
int servoOut = A0;
//Servo servo;

/* Sensors */
int frontEcho = 11, frontTrig = 10; //real
//int frontEcho = 19, frontTrig = 18; //tank
Adafruit_INA219 currentSensor;
int currentSDA = A4, currentSDL = A5;

/* Navigation */
double theta, x, y, distance = -1;
double theta_end, x_end, y_end;
bool obs[] = {false, false, false};
int reset = 1;
int count = 0;
int firstlocate = 1;

enum event {
    OBSTACLE,
    LIMBO,
    FINISH
};

event phase = OBSTACLE;

void setup() {
  // put your setup code here, to run once:
  delay(1000);
  Enes100.begin("Team Name", MATERIAL, arucoID, room, TX, RX);
  delay(1000);
  Serial.begin(9600);
  pinMode(frontTrig, OUTPUT);
  pinMode(frontEcho, INPUT);
  pinMode(motor1A, OUTPUT);
  pinMode(motor1B, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(motor2A, OUTPUT);
  pinMode(motor2B, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(actuatorA, OUTPUT);
  pinMode(actuatorB, OUTPUT);
  //servo.attach(servoOut);
  currentSensor.begin();
  // To use a slightly lower 32V, 1A range (higher precision on amps):
  //currentSensor.setCalibration_32V_1A();
  // Or to use a lower 16V, 400mA range, call:
  currentSensor.setCalibration_16V_400mA();

  missionNav();
  completeMission();
  theta_end = 0;
  turnTo(theta_end, y>1?1:0);
}

void loop() {
    x = Enes100.getX();
    y = Enes100.getY();
    theta = Enes100.getTheta();
    distance = getDistance();
    while (distance < 0){
        distance = getDistance();
    }
    if(obs[0] && obs[1] && obs[2]){
        obs[0] = false;
        obs[1] = false;
        obs[2] = false;
    }
    if (phase == OBSTACLE){
        x_end = 0.6;
        if (x_end == 0.6 && x >= x_end){
            x_end = 1.5;
            if(firstlocate == 1){
                locateNewObs(true);
                firstlocate = -1;
            }
        }
        if (x_end == 1.5 && x >= x_end){
            if(reset > 0){
                obs[0] = false;
                obs[1] = false;
                obs[2] = false;
                reset = 0;
            }
            x_end = 2.3;
        }

        if (x_end == 0.6 && x < x_end){
            forward(128, 50);
            stop();
        }

        if (x_end > 0.6 &&  x_end < 3 && x < x_end && distance > 20){
            forward(128, 50);
            stop();
        }
        else if (distance <= 15){
            Enes100.print(distance);
            if (y < 0.8){
                obs[0] = true;
            }
            else if (y < 1.3){
                obs[1] = true;
            }
            else{
                obs[2] = true;
            }
            backward(96, 500);
            stop();
            locateNewObs(false);
        }

        if (x_end == 2.3 && x > x_end){
            x_end = 2.7;
            //linearDown();
            delay(100);
            phase = LIMBO;
        }
    }
    else if (phase == LIMBO){
        if(x < x_end){
            forward(128, 10);
            stop();
        }
        else if (x_end < 3.6){
            moveToLimbo();
            x_end = 3.6;
        }
        if (x_end == 3.6 && x >= x_end){
            phase = FINISH;
        }
    }
    else if (phase == FINISH){
        return;
    }

    if (phase == OBSTACLE && count % 20 == 0){
        theta = Enes100.getTheta();
        turnTo(0, theta<0?0:1);
    }
    if (phase == LIMBO && x < 3.34 && count % 50 == 0){
        theta = Enes100.getTheta();
        int diff = -2*theta;
        turn(diff, theta<0?0:1);
    }

    count = count + 1;
}

/*******************

NAVIGATION METHODS

*******************/

void moveToLimbo(){
    int dir = 0;
    y = Enes100.getY();
    y_end = 1.6;
    if (y < 1.){
        theta_end = PI/2;
    }
    else{
        theta_end = -PI/2;
    }

    if((theta > 0 && theta < 1.5) || (theta < -1.5)){
        dir = 0; //left
        }
    else{
        dir = 1; //right
    }


    turnTo(theta_end, dir);

    while (y+0.1 < y_end || y-0.1 > y_end){
        forward(128, 25);
        stop();
        x = Enes100.getX();
        y = Enes100.getY();
        if (count % 10 == 0){
            theta = Enes100.getTheta();
            turnTo(theta_end, theta<theta_end?0:1);
        }
    }

    theta_end = 0;

    turnTo(theta_end, dir==1?0:1);
}

void locateNewObs(bool first){
    int dir = 0;
    theta = Enes100.getTheta();
    y = Enes100.getY();
    x = Enes100.getX();

    if(first || !obs[1]){
        y_end = 1;
    }
    else if(!obs[2]){
        y_end = 1.5;
    }
    else if(!obs[0]){
        y_end = 0.5;
    }

    if (y < y_end){
        theta_end = PI/2;
    }
    else{
        theta_end = -(PI/2);
    }


    if(theta_end < 0){
        dir = 1; //right
        }
    else{
        dir = 0; //left
    }

    turnTo(theta_end, dir);

    //moveToPoint(x_end-0.3, y_end);

    int count = 0;


    while (y+0.1 < y_end || y-0.1 > y_end){
        forward(128, 50);
        stop();
        delay(10);
        x = Enes100.getX();
        y = Enes100.getY();
        count += 1;
        if (count % 10 == 0){
            theta = Enes100.getTheta();
            turnTo(theta_end, theta<theta_end?0:1);
        }
    }

    theta_end = 0;
    turnTo(theta_end, dir==1?0:1);
}

void missionNav(){
    int dir = 0;
    theta = Enes100.getTheta();
    x = Enes100.getX();
    x_end = 0.5;
    y = Enes100.getY();
    /*while(y < 0 || x < 0){
        delay(500);
        y = Enes100.getY();
        x = Enes100.getX();
    }*/
    if(y > 1){
        theta_end = -(PI/2);
        y_end = 0.75;
    }
    else{
        theta_end = PI/2;
        y_end = 1.2;
    }
    if((theta > 0 && theta < 1.5) || (theta < -1.5)){
        dir = 1; //right
        }
    else{
        dir = 0; //left
    }

    turnTo(theta_end, dir);

    int counter = 0;

    while (y+0.1 < y_end || y-0.1 > y_end){
        forward(128, 50);
        stop();
        delay(10);
        x = Enes100.getX();
        y = Enes100.getY();
        if(counter % 10 == 0){
            theta = Enes100.getTheta();
            turnTo(theta_end, theta<theta_end?0:1);
        }
    }
    stop();

    if(theta < theta_end){
        dir = 0; //left
    }
    else{
        dir = 1; //right
    }

    distance = getDistance();
    while(distance < 0){
        distance = getDistance();
    }
    double turned = 0;
    while(distance > 15 && distance < 500){
        Enes100.println(distance);
        turn(0.2, dir);
        turned = turned + 0.2;
        if (turned > PI){
            dir = dir==1?0:1;
            turned = 0;
        }
        distance = getDistance();
    }
}

void moveToPoint(double x_tar, double y_tar){
    double x_start, y_start;

    x_start = Enes100.getX();
    y_start = Enes100.getY();

    int count = 0;

    while (y+0.1 < y_tar || y-0.1 > y_tar){
        forward(128, 25);
        stop();
        x = Enes100.getX();
        y = Enes100.getY();
        count = count + 1;
        if (count % 100 == 0){
            turnToPoint(x, y, x_start, y_start, x_tar, y_tar);
        }
    }
    stop();
}

/*******************

MISSION COMPLETION METHODS

*******************/

void completeMission(){
    /* locate cube so that the cube is <10 cm from the front of the OTV */

    int cm = getDistance();
    if(cm <= 15){
        delay(1000);
        Enes100.println(cm);
        Enes100.mission(MATERIAL_TYPE, PLASTIC);
        delay(1000);
    }
    else{
        delay(1000);
        Enes100.println(cm);
        Enes100.mission(MATERIAL_TYPE, FOAM);
        delay(1000);
    }

    /**** lift cube ****/

    /*
    linearDown();
    delay(50);
    forward(128,500);
    stop();
    closeClaw();
    delay(100);
    linearUp();
    delay(50);
    */

    /* determine weight with current sensor */

    /*
    double current = readCurrent();

    if (current <= 0){
        Enes100.mission(WEIGHT, LIGHT);
    }
    else if(current <= 0){
        Enes100.mission(WEIGHT, MEDIUM);
    }
    else{
        Enes100.mission(WEIGHT, HEAVY);
    }
    */

    /* drop cube */

    /*
    linearDown();
    delay(100);
    openClaw();
    delay(50);
    */

    backward(128, 1500);
    stop();
}

/*******************

MOTION METHODS

*******************/

/*
input: time to move forward in ms
output: returns nothing, rover moves forward
*/
void forward(int pwm, int time){
  /* set speed */
  analogWrite(ENA, pwm);
  analogWrite(ENB, pwm*.83);
  /* control direction */
  digitalWrite(motor1A, HIGH);
  digitalWrite(motor1B, LOW);
  digitalWrite(motor2A, HIGH);
  digitalWrite(motor2B, LOW);
  delay(time);
}

/*
input: time to move forward in ms
output: returns nothing, rover moves backward
*/
void backward(int pwm, int time){
  /* set speed */
  analogWrite(ENA, pwm);
  analogWrite(ENB, pwm*.83);
  /* control direction */
  digitalWrite(motor1A, LOW);
  digitalWrite(motor1B, HIGH);
  digitalWrite(motor2A, LOW);
  digitalWrite(motor2B, HIGH);
  delay(time);
}

/*
input: time to move forward in ms
output: returns nothing, rover turns left
*/
void left(int pwm, int time){
  /* set speed */
  analogWrite(ENA, pwm);
  analogWrite(ENB, pwm*.83);
  /* control direction */
  digitalWrite(motor1A, LOW);
  digitalWrite(motor1B, HIGH);
  digitalWrite(motor2A, HIGH);
  digitalWrite(motor2B, LOW);
  delay(time);
}

/*
input: time to move forward in ms
output: returns nothing, rover turns right
*/
void right(int pwm, int time){
  /* set speed */
  analogWrite(ENA, pwm);
  analogWrite(ENB, pwm*.83);
  /* control direction */
  digitalWrite(motor1A, HIGH);
  digitalWrite(motor1B, LOW);
  digitalWrite(motor2A, LOW);
  digitalWrite(motor2B, HIGH);
  delay(time);
}

void right90(){
    right(96, 2700);
    stop();
}

void left90(){
    left(96, 2700);
    stop();
}

/*
input: none
output: returns nothing, motors stop
*/
void stop(){
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(motor1A, LOW);
  digitalWrite(motor1B, LOW);
  digitalWrite(motor2A, LOW);
  digitalWrite(motor2B, LOW);
}

/*
input: angle wanted to turn and direction to turn (0 = left, 1 = right)
output: returns nothing, turns the angle specified
*/
void turn(double angle, int dir){
    theta = Enes100.getTheta();
    if(dir == 0){
        if(theta + angle > PI){
            double diff = theta + angle - PI;
            turnTo(-PI+diff, dir);
        }
        else{
            turnTo(theta+angle, dir);
        }
    }
    else{
        if(theta - angle < -PI){
            double diff = theta - angle + PI;
            turnTo(PI+diff, dir);
        }
        else{
            turnTo(theta-angle, dir);
        }
    }
}

/*
input: angle you want to turn to, direction (0 for left, 1 for right, -1 for otv to choose)
output: returns nothing, OTV turns to given angle
*/
void turnTo(double angle, int dir){
    theta = Enes100.getTheta();

    if(dir < 0){
        //set direction
        if (theta < 0 && angle > theta ){
            dir = 0;
        }
        else if (theta < 0 && angle <= theta){
            dir = 1;
        }
        else if (theta >= 0 && angle <= theta){
            dir = 1;
        }
        else{
            dir = 0;
        }
    }

    while (theta + 0.15 < angle || theta - 0.15 > angle){
        if (dir == 1){
            right(96, 20);
            stop();
        }
        else{
            left(96, 20);
            stop();
        }
        delay(10);
        theta = Enes100.getTheta();
    }
    stop();
}

void turnToPoint(double x_curr, double y_curr, double x_old, double y_old, double x_tar, double y_tar){
    double a, b, c, angle;

    a = sqrt(pow(x_curr-x_tar, 2) + pow(y_curr-y_tar, 2));
    b = sqrt(pow(x_tar-x_old, 2) + pow(x_tar-y_old, 2));
    c = sqrt(pow(x_curr-x_old, 2) + pow(y_curr-y_old, 2));

    angle = acos((pow(a,2)+pow(b,2)-pow(c,2))/(2*a*b));

    turn(angle, 0);
}

/*******************

ACTUATOR METHODS

*******************/

/*void closeClaw(){
  servo.write(45);
  delay(50);
  servo.detach();
  servo.attach(servoOut);
}

void openClaw(){
  servo.write(0);
  delay(50);
  servo.detach();
  servo.attach(servoOut);
}*/

void linearUp(){
  /* control direction */
  digitalWrite(actuatorA, HIGH);
  digitalWrite(actuatorB, LOW);
  delay(500);
  digitalWrite(actuatorA, LOW);
  digitalWrite(actuatorB, LOW);
}

void linearDown(){
  /* control direction */
  digitalWrite(actuatorA, LOW);
  digitalWrite(actuatorB, HIGH);
  delay(500);
  digitalWrite(actuatorA, LOW);
  digitalWrite(actuatorB, LOW);
}


/*******************

SENSOR METHODS

*******************/

/*
input: none
output: distance in cm from front/rear ultrasonic sensor
*/
double getDistance(){
  /* send pulse */
  digitalWrite(frontTrig, LOW);
  delayMicroseconds(5);
  digitalWrite(frontTrig, HIGH);
  delayMicroseconds(10);
  digitalWrite(frontTrig, LOW);

  /* read from sensor and return it converted to cm */
  return (pulseIn(frontEcho, HIGH)/2)/29.1;
}

double readCurrent(){
  float shuntvoltage = 0;
  float busvoltage = 0;
  float current_mA = 0;
  float loadvoltage = 0;
  float power_mW = 0;

  shuntvoltage = currentSensor.getShuntVoltage_mV();
  busvoltage = currentSensor.getBusVoltage_V();
  current_mA = currentSensor.getCurrent_mA();
  power_mW = currentSensor.getPower_mW();
  loadvoltage = busvoltage + (shuntvoltage / 1000);

  Serial.print("Bus Voltage:   "); Serial.print(busvoltage); Serial.println(" V");
  Serial.print("Shunt Voltage: "); Serial.print(shuntvoltage); Serial.println(" mV");
  Serial.print("Load Voltage:  "); Serial.print(loadvoltage); Serial.println(" V");
  Serial.print("Current:       "); Serial.print(current_mA); Serial.println(" mA");
  Serial.print("Power:         "); Serial.print(power_mW); Serial.println(" mW");
  Serial.println("");

  delay(1000);
}
