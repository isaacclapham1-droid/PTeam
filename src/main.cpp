#include "vex.h"

using namespace vex;
using signature = vision::signature;
using code = vision::code;

// A global instance of brain used for printing to the V5 Brain screen
brain Brain;
//hello
// --- Device Definitions ---
motor leftMotorA = motor(PORT6, ratio6_1, true);
motor leftMotorB = motor(PORT11, ratio6_1, false);
motor leftMotorC = motor(PORT20, ratio6_1, true);
motor_group LeftDriveSmart = motor_group(leftMotorA, leftMotorB, leftMotorC);

motor rightMotorA = motor(PORT16, ratio6_1, false);
motor rightMotorB = motor(PORT19, ratio6_1, true);
motor rightMotorC = motor(PORT17, ratio6_1, false);
motor_group RightDriveSmart = motor_group(rightMotorA, rightMotorB, rightMotorC);

inertial DrivetrainInertial = inertial(PORT15);
smartdrive Drivetrain = smartdrive(LeftDriveSmart, RightDriveSmart, DrivetrainInertial, 299.24, 320, 40, mm, 0.75);

controller Controller1 = controller(primary);

// Mechanism Motors
motor BigMotor = motor(PORT13, ratio6_1, false);
motor MotorR = motor(PORT8, ratio18_1, false);
motor MotorL = motor(PORT5, ratio18_1, false);

// Pneumatics (Check that these match your physical 3-wire ports!)
digital_out Matchload = digital_out(Brain.ThreeWirePort.A);
digital_out Descore = digital_out(Brain.ThreeWirePort.H);

// --- Variables ---
bool RemoteControlCodeEnabled = true;
bool DrivetrainLNeedsToBeStopped_Controller1 = true;
bool DrivetrainRNeedsToBeStopped_Controller1 = true;

// Variables to track Pneumatic States (True = Extended, False = Retracted)
bool matchloadState = false;
bool matchloadLastButton = false; // Remembers if button was pressed last loop

bool descoreState = false;
bool descoreLastButton = false;   // Remembers if button was pressed last loop


// Define a task that will handle monitoring inputs from Controller1
int rc_auto_loop_function_Controller1() {
  
  // Set default max velocity
  BigMotor.setVelocity(100, percent);
  MotorL.setVelocity(100, percent);
  MotorR.setVelocity(100, percent);

  while(true) {
    if(RemoteControlCodeEnabled) {
      
      // --- 1. Drive Control ---
      int drivetrainLeftSideSpeed = Controller1.Axis3.position() + Controller1.Axis1.position();
      int drivetrainRightSideSpeed = Controller1.Axis3.position() - Controller1.Axis1.position();
      
      // Left Drive Deadband Logic
      if (abs(drivetrainLeftSideSpeed) < 5) {
        if (DrivetrainLNeedsToBeStopped_Controller1) {
          LeftDriveSmart.stop();
          DrivetrainLNeedsToBeStopped_Controller1 = false;
        }
      } else {
        DrivetrainLNeedsToBeStopped_Controller1 = true;
        LeftDriveSmart.setVelocity(drivetrainLeftSideSpeed, percent);
        LeftDriveSmart.spin(forward);
      }

      // Right Drive Deadband Logic
      if (abs(drivetrainRightSideSpeed) < 5) {
        if (DrivetrainRNeedsToBeStopped_Controller1) {
          RightDriveSmart.stop();
          DrivetrainRNeedsToBeStopped_Controller1 = false;
        }
      } else {
        DrivetrainRNeedsToBeStopped_Controller1 = true;
        RightDriveSmart.setVelocity(drivetrainRightSideSpeed, percent);
        RightDriveSmart.spin(forward);
      }

      // --- 2. Mechanism Control (Motors) ---
      if (Controller1.ButtonL1.pressing()) {
        BigMotor.spin(forward);
        MotorL.spin(forward);
        MotorR.spin(reverse);
      } 
      else if (Controller1.ButtonL2.pressing()) {
        BigMotor.spin(reverse);
        MotorL.spin(reverse);
        MotorR.spin(reverse);
      } 
      else if (Controller1.ButtonR1.pressing()) {
        BigMotor.spin(forward);
        MotorL.spin(reverse);
        MotorR.spin(reverse);
      } 
      else if (Controller1.ButtonR2.pressing()) {
        BigMotor.spin(reverse);
        MotorL.spin(forward);
        MotorR.spin(reverse);
      }
      else if (Controller1.ButtonUp.pressing()) {
        MotorL.spin(forward);
        BigMotor.stop(); 
        MotorR.stop();
      } 
      else if (Controller1.ButtonDown.pressing()) {
        MotorL.spin(reverse);
        BigMotor.stop();
        MotorR.stop();
      } 
      else {
        BigMotor.stop();
        MotorL.stop();
        MotorR.stop();
      }

      // --- 3. Pneumatics Control (Toggle Logic) ---
      
      // Matchload Toggle (Button X)
      bool currentMatchloadBtn = Controller1.ButtonX.pressing();
      if (currentMatchloadBtn && !matchloadLastButton) {
        // Button was just pushed
        matchloadState = !matchloadState; // Flip state
        Matchload.set(matchloadState);
      }
      matchloadLastButton = currentMatchloadBtn; // Save for next loop

      // Descore Toggle (Button Y)
      bool currentDescoreBtn = Controller1.ButtonY.pressing();
      if (currentDescoreBtn && !descoreLastButton) {
        // Button was just pushed
        descoreState = !descoreState; // Flip state
        Descore.set(descoreState);
      }
      descoreLastButton = currentDescoreBtn; // Save for next loop

    }
    
    // Wait to prevent wasted resources
    wait(20, msec);
  }
  return 0;
}

/**
 * Used to initialize code/tasks/devices added using tools in VEXcode Pro.
 * This should be called at the start of your int main function.
 */
void vexcodeInit(void) {
  Brain.Screen.print("Device initialization...");
  Brain.Screen.setCursor(2, 1);
  
  wait(20, msec);
  DrivetrainInertial.calibrate();
  Brain.Screen.print("Calibrating Inertial...");
  
  while (DrivetrainInertial.isCalibrating()) {
    wait(25, msec);
  }

  Brain.Screen.clearScreen();
  Brain.Screen.setCursor(1,1);
  Brain.Screen.print("Ready to Drive");
  
  // Start the driver control task
  task rc_auto_loop_task_Controller1(rc_auto_loop_function_Controller1);
}

int main() {
  // Initializing Robot Configuration. DO NOT REMOVE!
  vexcodeInit();
  
  // Prevent main from exiting with an infinite loop.
  while (true) {
    wait(100, msec);
  }
}