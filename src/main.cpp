#include <Arduino.h>
#include <ArmController.h>

/*

***************************************************************************
***************************************************************************
*** Project: Robotic Arm Control for 3MC3 - Motion Control and robotics ***
*** Brought to you by Vic Cuatico, Nahor Debesay, and Parsa Hashemi     ***
***                                                                     ***
*** Hardware Configuration:                                             ***
*** - Base Servo: Pin 9                                                 ***
*** - Arm Joint 1 Servo (Left Servo): Pin 10                            ***
*** - Arm Joint 2 Servo (Right Servo): Pin 11                           ***
*** - Gripper Servo: Pin 12                                             ***
***************************************************************************
***************************************************************************

*/

ArmController Arm;

const int WorldXMin = 120, WorldXMax = 360;
const int WorldYMin = -120, WorldYMax = 150;
const int WorldZMin = -120, WorldZMax = 100;

bool X_Pos = false;
bool X_Neg = false;
bool Y_Pos = false;
bool Y_Neg = false;
bool Z_Pos = false;
bool Z_Neg = false;

//Manual mode selection
bool ManualMode = false; // Set to true for manual control, false for automatic control
enum PotentiometerMode { DegreeMode, WorldMode };
PotentiometerMode CurrentPotentiometerMode = DegreeMode;

//Manual control variables
  // Pin assignments
  const int ManualModeButtonPin = 2; // Pin for manual mode button

#if defined(ARDUINO_ARCH_ESP32) //This is when I move to Esp32
  const int BaseServoPin = 18;
  const int ArmJoint1ServoPin = 19;
  const int ArmJoint2ServoPin = 21;
  const int GripperServoPin = 22;
  const int BasePotPin = 25;
  const int ArmJoint1PotPin = 26;
  const int ArmJoint2PotPin = 32;
  const int GripperPotPin = 33;
#else
  const int BaseServoPin = 9; // Pin for base servo
  const int ArmJoint1ServoPin = 10; // Pin for arm joint 1 servo
  const int ArmJoint2ServoPin = 11; // Pin for arm joint 2 servo
  const int GripperServoPin = 12; // Pin for gripper servo

  const int BasePotPin = A0; // Pin for base potentiometer
  const int ArmJoint1PotPin = A1; // Pin for arm joint 1 potentiometer
  const int ArmJoint2PotPin = A2; // Pin for arm joint 2 potentiometer
  const int GripperPotPin = A3; // Pin for gripper potentiometer
#endif

// HTML Controller
const char* htmlPage = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
<style>
    body { 
      font-family: sans-serif; 
      text-align: center; 
      margin-top: 50px; 
      user-select: none;
    }
    .btn-container {
      margin-bottom: 20px;
    }
    button {
      width: 200px;
      height: 100px;
      font-size: 24px;
      background-color: #007BFF;
      color: white;
      border: none;
      border-radius: 12px;
      user-select: none;   
      -webkit-user-select: none; 
      -webkit-touch-callout: none;
      touch-action: manipulation; 
      cursor: pointer;
    }
    button:active {
      background-color: #00b32d;
    }
</style>
</head>
<body>
<h2>ROVER Controller</h2>

<div class="X-container">
    <button id="XPositive_Button">X+</button>
    <button id="XNegative_Button">X-</button>
</div>

<div class="Y-container">
  <button id="YPositive_Button">Y+</button>
  <button id="YNegative_Button">Y-</button>
</div>

<div class="Z-container">
  <button id="ZPositive_Button">Z+</button>
  <button id="ZNegative_Button">Z-</button>
</div>

<script>

    function setupHoldButton(buttonId, paramName) {

        const btn = document.getElementById(buttonId);
        let isPressed = false;

        function sendState(state) {
        if (isPressed === state) return;
        isPressed = state;
        fetch('/button?' + paramName + '=' + (state ? '1' : '0'));
        }

        btn.addEventListener('pointerdown', (e) => {
            e.preventDefault();
            sendState(true);
        });

        btn.addEventListener('pointerup', () => sendState(false));
        btn.addEventListener('pointerleave', () => sendState(false));
        btn.addEventListener('pointercancel', () => sendState(false));
    }

    setupHoldButton('XPositive_Button', 'XPosTrue');
    setupHoldButton('XNegative_Button', 'XNegTrue);
    setupHoldButton('YPositive_Button', 'YPosTrue');
    setupHoldButton('YNegative_Button', 'YNegTrue');
    setupHoldButton('ZPositive_Button', 'zPosTrue');
    setupHoldButton('ZNegative_Button', 'ZNegTrue');

</script>
</body>
</html>
)rawliteral";

bool X_Pos = false;
bool X_Neg = false;
bool Y_Pos = false;
bool Y_Neg = false;
bool Z_Pos = false;
bool Z_Neg = false;

void handleButtonInputs() {
    if (server.hasArg("XPosTrue")) {
        X_Pos = (server.arg("XPosTrue") == "1");
        Serial.print("Button State: ");
        Serial.println(Foward ? "TRUE" : "FALSE");
    }
    if (server.hasArg("XNegTrue")) {
        X_Neg = (server.arg("XNegTrue") == "1");
        Serial.print("Button State: ");
        Serial.println(Reverse ? "TRUE" : "FALSE");
    }
    if (server.hasArg("YPosTrue")) {
        Y_Pos = (server.arg("YPosTrue") == "1");
        Serial.print("Button State: ");
        Serial.println(Foward ? "TRUE" : "FALSE");
    }
    if (server.hasArg("YNegTrue")) {
        Y_Neg = (server.arg("YNegTrue") == "1");
        Serial.print("Button State: ");
        Serial.println(Reverse ? "TRUE" : "FALSE");
    }
    if (server.hasArg("ZPosTrue")) {
        Z_Pos = (server.arg("ZPosTrue") == "1");
        Serial.print("Button State: ");
        Serial.println(Foward ? "TRUE" : "FALSE");
    }
    if (server.hasArg("ZNegTrue")) {
        Z_Neg = (server.arg("ZNegTrue") == "1");
        Serial.print("Button State: ");
        Serial.println(Reverse ? "TRUE" : "FALSE");
    }
    server.send(200, "text/plain", "OK");
}

void handleRoot() {
  String html = htmlPage;
  server.send(200, "text/html", html);
}

  //manual control functions
void ManualControl();

  //Automatic control functions
void AutomaticControl();



void setup() 
{
  Serial.begin(9600); // Initialize serial communication for debugging

  Arm.begin(BaseServoPin, ArmJoint1ServoPin, ArmJoint2ServoPin, GripperServoPin);

  //manual control pin modes
  pinMode(BasePotPin, INPUT);
  pinMode(ArmJoint1PotPin, INPUT);
  pinMode(ArmJoint2PotPin, INPUT);
  pinMode(GripperPotPin, INPUT);
  pinMode(ManualModeButtonPin, INPUT);
  
  Serial.println("Robotic Arm Control Initialized");
  delay(1000); // Wait for a second before starting the loop
}

void loop() 
{
  if (Serial.available() > 0) //Future ready for manual control via serial commands in bluetooth or USB serial communication. For now, it will switch between manual and automatic modes based on the received command.
  {
    char command = Serial.read();
    if (command == 'W' || command == 'w')
    {
      CurrentPotentiometerMode = WorldMode;
      Serial.println("World XYZ Mode");
    }
    else if (command == 'D' || command == 'd')
    {
      CurrentPotentiometerMode = DegreeMode;
      Serial.println("Degree Mode");
    }
  }

  ManualMode = digitalRead(ManualModeButtonPin) == HIGH;

  if (digitalRead(ManualModeButtonPin) == HIGH) 
  {
    ManualControl();
    //Serial.println("Manual Mode Mode");
  } 
  else 
  {
    AutomaticControl();
  }

}



void ManualControl() 
{
  int GripperPosition = map(analogRead(GripperPotPin), 0, 1023, 0, 180); // Map potentiometer value to servo angle
  Arm.setManualGripperPosition(GripperPosition);
  bool reachable = true;
  float x = 0.0f, y = 0.0f, z = 0.0f;

  if (CurrentPotentiometerMode == WorldMode)
  {
    static float fx = 512, fy = 512, fz = 512;          // smoothed pot readings
    fx += 0.2f * (analogRead(BasePotPin)      - fx);
    fy += 0.2f * (analogRead(ArmJoint1PotPin) - fy);
    fz += 0.2f * (analogRead(ArmJoint2PotPin) - fz);

    x = WorldXMin + (WorldXMax - WorldXMin) * fx / 1023.0f;
    y = WorldYMin + (WorldYMax - WorldYMin) * fy / 1023.0f;
    z = WorldZMin + (WorldZMax - WorldZMin) * fz / 1023.0f;
    reachable = Arm.moveToPosition(x, y, z, ManualModeButtonPin);
  }
  else
  {
    int BasePosition = map(analogRead(BasePotPin), 0, 1023, 0, 180); // Map potentiometer value to servo angle
    int ArmJoint1Position = map(analogRead(ArmJoint1PotPin), 0, 1023, 0, 180); // Map potentiometer value to servo angle
    int ArmJoint2Position = map(analogRead(ArmJoint2PotPin), 0, 1023, 0, 180); // Map potentiometer value to servo angle

    Arm.moveJoints(BasePosition, ArmJoint1Position, ArmJoint2Position, 1, ManualModeButtonPin);
  }

  static unsigned long LastManualStatusTime = 0;
  if (millis() - LastManualStatusTime >= 250)
  {
    Serial.print("Base: ");
    Serial.print(Arm.baseAngle(), 1);
    Serial.print(" deg, Joint 1: ");
    Serial.print(Arm.armJoint1Angle(), 1);
    Serial.print(" deg, Joint 2: ");
    Serial.print(Arm.armJoint2Angle(), 1);
    Serial.print(" deg, Grip: ");
    Serial.print(Arm.gripperAngle());
    Serial.print(" deg");

    if (CurrentPotentiometerMode == WorldMode)
    {
      Serial.print(" | Target XYZ: ");
      Serial.print(x, 1);
      Serial.print(", ");
      Serial.print(y, 1);
      Serial.print(", ");
      Serial.print(z, 1);
      Serial.print(" | Reachable: ");
      if (reachable)
      {
        Serial.println("true");
      }
      else
      {
        Serial.println("false");
      }
    }
    else
    {
      Serial.println();
    }

    LastManualStatusTime = millis();
  }
}

void AutomaticControl() 
{
}
