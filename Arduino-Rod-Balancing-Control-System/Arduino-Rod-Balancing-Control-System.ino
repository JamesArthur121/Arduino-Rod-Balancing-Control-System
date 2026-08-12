
//Library Initialization
 #include <AccelStepper.h>
 #include <Stepper.h>
 #include <LiquidCrystal.h>
 #include <stdio.h>
 #include <time.h>
 #include <math.h>
  static unsigned long notrn = micros();
  static unsigned long dt = 0;
  static unsigned long initdt = 0;
  static unsigned long deltat = 0;
  static unsigned long t1 = notrn;
  static unsigned long t2 = notrn;
  static unsigned long then = notrn;
  static unsigned long ago = 4;
  static unsigned long now = 4;
  static bool APin = HIGH;
  static bool BPin = LOW;
  volatile uint8_t lastA = 0;
  int index = 0;
  int initial = 0;
  int Zeroing = 0;
  double angvel = 0;
  int dir = 0;
  int lastdir = 0;
  int trudir = 0;
  int lasttrudir = 0;
  bool moveComplete = LOW;
  bool swingMax = LOW;
  bool startTimer = LOW;
  double rollsum[5] = {0};
  double rollsum2 = 0;
  double AbsPos = 0;
  double maxtheta = 0;
  double inputVel = 0;
  volatile long EncStep = 0;
  volatile uint8_t lastState = 0;
  double dirtotal = 0;
  double olddir = 0;
  double filterVel = 0;
  int actComm = 1;
  //numdigits
   int sign(double input) {
    if (input>0){
      return 1;
    }if (input<0){
      return -1;
    }else{
      return 0;
    }
   }
  //Fix

    double fix(double x, int n) {
    double factor = pow(10.0, n);
    return trunc(x * factor) / factor;
   }

//Liquid Crystal Initialization
 LiquidCrystal lcd(9, 8, 4, 5, 6, 7);
//Constants for PID Controller
  const double kfric =  1                         ;
  const double kmom =   1                         ;
  const double kp =     1                         ;
  const double ki =     1                         ;
  const double kd =     1/100                         ;
  int swap = 1;
  double reltheta = 0;
  double lasttheta = 0;
  double LPFvel = 0;
  double SensInp = 0;
  int iter = 0;
  double tau = 0;
  int swing = 1;
  int pdir = 0;
  long long intind = 0;
  double integral = 0;
//Stepper Motor Initialization
 double avg = 0; int i = 0;
 AccelStepper NEMA17(AccelStepper::DRIVER, 10, 11);
   enum Stage {ADD_ENERGY, CAPTURE, BALANCE};
  Stage stage = ADD_ENERGY; // I hate that this is valid syntax
  enum Step {MAX_SWING,DELAY,MOVE};
  Step step = MOVE;
void setup() {
// Stepper Setup
 NEMA17.setMaxSpeed(1600); 
 NEMA17.setAcceleration(10000);
 Serial.begin(115200);
 NEMA17.setCurrentPosition(0);
 lcd.begin(16, 2);
//Encoder Initialization
 pinMode(3,INPUT_PULLUP);
 pinMode(2,INPUT_PULLUP);
 attachInterrupt(digitalPinToInterrupt(2),readEncoder,CHANGE);
 attachInterrupt(digitalPinToInterrupt(3), readEncoder, CHANGE);
}
void readEncoder() {
    // Read PORTD bits 2 and 3 in one CPU cycle
    uint8_t port = PIND;

    uint8_t A = (port >> 2) & 1;   // PD2 → bit 2
    uint8_t B = (port >> 3) & 1;   // PD3 → bit 3

    uint8_t currentState = (A << 1) | B;
    uint8_t transition = (lastState << 2) | currentState;

    switch (transition) {
        case 0b0001:
        case 0b0111:
        case 0b1110:
        case 0b1000:
            EncStep++;   // CW
            break;

        case 0b0010:
        case 0b0100:
        case 0b1101:
        case 0b1011:
            EncStep--;   // CCW
            break;
    }

    lastState = currentState;
}
void loop() {
//Encoder -> Inputs
NEMA17.run();
double theta = EncStep * 360.0 / 2400.0;
double radians = EncStep * (2.0 * 3.1415) / 1200.0;
    reltheta = theta;
  if ((reltheta<0) || (reltheta>360)){
    if (reltheta<0){
      reltheta = reltheta + 360;
    }else{
      reltheta = reltheta - 360;
    }
  }
//Stepper Motor 
  NEMA17.run();
 //Stage select
  if ((reltheta<180-45/2) || (reltheta>180+45/2)){ //Lower Half
    stage = ADD_ENERGY;
  }else{ //Upper Half
   if("dirtheta > 1"){
    stage = CAPTURE;
   }else{
    stage = BALANCE;
   }
  }
NEMA17.run();
 switch(stage){
 //Stage 1 // //Finish move + wait for max + delay => swing
  case ADD_ENERGY:
   if (NEMA17.distanceToGo()==0){
      actComm = -actComm;
      moveComplete = true;
   }else{
    moveComplete = false;
   }
    switch(step){
      case MAX_SWING:
       //Calculate Velocity
        now = micros();
        deltat = ((now-then)*1e-6);
        if(deltat<4e-6){
          deltat = 4e-6;
        }
        angvel = (theta-lasttheta)/deltat;
        then = now;
        lasttheta = theta;
       //Low Pass Filter
        filterVel = .2*angvel+.8*filterVel; //Exponential LPF
       //Deadzone velocity
        if (abs(filterVel)<0.5){
         filterVel = 0;
        }
       //Zero-crossing detection
        if (filterVel>0){
          dir = 1;
        }else if(filterVel<0){
          dir = -1;
        }else{
          dir = 0;
        }
        if((dir != 0) && (lastdir != 0) && (dir != lastdir)){
          step = DELAY;
          initdt = millis();
          theta = maxtheta;
        }
        lastdir = dir;
      break;
      case DELAY:
       dt = millis();
       if((dt-initdt)>(150*(2.0-abs(180.0-maxtheta)/180)) && (moveComplete == true)){
        step = MOVE;
       }
      break;
      case MOVE:
      NEMA17.moveTo(actComm * 25);
      step = MAX_SWING;
      break;
    }
  break;

 //Stage 2 // //Reduce or add energy until 0 velocity occurs near top
  case CAPTURE:

  break;

 //Stage 3 // //Balance
  case BALANCE:

  break;
 }
NEMA17.run();
  if (index == 500){
  lcd.clear();
  lcd.setCursor(0,0);
  lcd.print(stage);
  lcd.setCursor(9,0);
  lcd.print(theta);
  lcd.setCursor(0,1);
  lcd.print((150*(2-abs(180-reltheta)/180)));
  lcd.setCursor(9,1);
  lcd.print(dt-initdt);
  index = 0;
  } else {
    index++;
  }
  NEMA17.run();

}//Confirmation of work


