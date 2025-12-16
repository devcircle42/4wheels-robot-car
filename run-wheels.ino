/*
* DevCircle42
* First draft to run motors on the 4 wheels robot.
*
*/

const int nWheels = 4;
const int nCol = 3;
int PWMPin = 2;
int DFw = 0;
int DBw = 1;
int FL = 0;
int FR = 1;
int RL = 2;
int RR = 3;

int PinMapping[nWheels][nCol] = { { 2, 4, 3 }, { 6, 7, 5 }, { 8, 9, 10 }, { 12, 13, 11 } };


void setup() {
  for (int i = 0; i < nWheels; i++) {
    for (int j = 0; j < nCol; j++) {
      pinMode(PinMapping[i][j], OUTPUT);
    }
  }
}

void SetSpeed(int MotorID, float speed) {
  int* WheelPins = PinMapping[MotorID];
  if (speed < 0) {
    digitalWrite(WheelPins[0], 0);
    digitalWrite(WheelPins[1], 1);
    analogWrite(WheelPins[2], abs(speed));
  } else if (speed > 0) {
    digitalWrite(WheelPins[0], 1);
    digitalWrite(WheelPins[1], 0);
    analogWrite(WheelPins[2], abs(speed));
  } else {
    digitalWrite(WheelPins[0], 0);
    digitalWrite(WheelPins[1], 0);
    analogWrite(WheelPins[2], 0);
  }
}

void SetSpeedAllWheels(float Sp_FL, float Sp_FR, float Sp_RL, float Sp_RR) {
  SetSpeed(FL, Sp_FL);
  SetSpeed(FR, Sp_FR);
  SetSpeed(RL, Sp_RL);
  SetSpeed(RR, Sp_RR);
}

void loop() {
}
