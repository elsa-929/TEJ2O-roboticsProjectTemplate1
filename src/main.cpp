#include "main.h"

ASSET(path_txt); 

// --- Motors ---
// Standard PROS motor groups. (Negative ports reverse the motor)
MotorGroup leftMotors({1, 9});
MotorGroup rightMotors({-2, -10});

MotorGroup intakeMotors({8, -3}); // the motors at the front of the robot attatched to the wacky gears
Motor liftMotor(-5); // the motor that controls the intake arms (the one that skipped on our robot)
Motor trayMotor(7); // the motor that controls the track the intake-d (intook?) objects go on


// --- Drivetrain Configuration ---
Drivetrain drivetrain(&leftMotors, // left motor group
                      &rightMotors, // right motor group
                      12.0, // track width (12 inches) -> distance from left wheels to right wheels
                      Omniwheel::NEW_4, // wheel type -> 4 inch omniwheels
                      200, // drivetrain rpm
                      2); // drift correction factor cus om drive trains can have drift, and this helps correct it...
                      //higher values make the robot move faster but causes more overshoot on turns...
                      //recommended value of 2 if not using traction wheels, 8 if using traction wheels.


// --- Odometry Sensors ---
Imu imu(11); // inertial sensor; this was already added to the robot
OdomSensors sensors(nullptr, // vertical tracking wheel 1
                    nullptr, // vertical tracking wheel 2
                    nullptr, // horizontal tracking wheel 1
                    nullptr, // horizontal tracking wheel 2
                    &imu); // inertial sensor
                    // means there are no tracking wheels, and we are just using the IMU for odometry


// --- PID Controllers ---
// Placeholder values - you will need to tune these!
ControllerSettings lateral_controller(10, 0, 3, 3, 1, 100, 3, 500, 20); // defines PID (a feedback 
ControllerSettings angular_controller(2, 0, 10, 3, 1, 100, 3, 500, 0);  // control system) constants for movement
// these numbers determine speed, responsiveness, accuracy, and settling behavior


// --- Initialize Chassis ---
Chassis chassis(drivetrain, lateral_controller, angular_controller, sensors);
// main robot movement. this object will be used to control the robot's movement in the rest of the code.


// A callback function for LLEMU's center button.
void on_center_button() { // this function runs when the center button on the LCD is pressed. 
    static bool pressed = false; // static variable to keep track of whether the button is currently pressed or not.
    pressed = !pressed; // toggles between true and false each time the button is pressed.
    if (pressed) {
        lcd::set_text(2, "I was pressed!");
    } else {
        lcd::clear_line(2); // removes the text on line 2
        // note: the '::' is a scope resolution operator. it is basically calling a function without a var. c++ makes it so 
        // that the '::' and '.' are used in different instances. '::' is used to call a function directly from a namespace 
        // (in this case, the lcd namespace), while '.' is used to call a function from an object (like chassis.setPose()).
        // here, since we don't have an lcd object, we use 'lcd::' to call the function directly from the lcd namespace.
        // in other words, when calling the whole system/library; use '::'. when using a var you created, use '.'.
        // so complicated :((
    }
}

// also, void means that the function does not return any value. this sort of function is used very regularly here.

// Runs initialization code.
void initialize() { // runs once the robot starts; heres where all the setup happens.
    lcd::initialize(); // starts the LCD
    lcd::set_text(1, "Hello BH Student!"); // displays the text on the LCD on line 1
    lcd::register_btn1_cb(on_center_button); // links the LCD button to the callback function defined previously
    
    // Encoder limits    
    liftMotor.tare_position(); // the function 'tare_position()' sets the current position to 0, 
    trayMotor.tare_position(); // so the motors count up or down from there => future movement will be relative to this position

    // Set brakes
    liftMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD); // 'HOLD' actively resists movement => so motors try to stay in place.
    trayMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD); // very useful since lift motors are fighting against gravity

    // Calibrate the chassis 
    chassis.calibrate(); // calibrates the IMU and starts odometry
}

// competition functions (required in VEX competitions but can be ignored otherwise)
void disabled() { // runs when the robot is disabled
    lcd::set_text(1, "Robot Disabled");
}  
void competition_initialize() { // for routines and adjustments before a match starts
    chassis.calibrate(); // (for example)
} 
void autonomous() {} // autonomous period; write something here as the challenge?


// path
void follow_path() { // follow the path defined in the asset file
    chassis.setPose(0, 0, 0);
    chassis.follow(path_txt, 10, 2000); // (asset name, lookahead distance, timeout (in milliseconds))
    chassis.waitUntilDone(); // wait until the robot finishes following the path before moving on to the next line of code
}


// Runs the operator control code.
void opcontrol() { // primary function of driver-controlled movement. runs an infinite loop getting joystick inputs
    // Thanks to PROS_USE_SIMPLE_NAMES, we can just say CONTROLLER_MASTER
    Controller master(CONTROLLER_MASTER); // handheld controller (object)
    int driveMode = 1; // 0: Tank, 1: Arcade, 2: Curvature

    // --- Screen UI Initial Setup ---
    lcd::print(1, "mode: arcade"); // print the initial state once before entering the loop

    // --- Encoder Limits ---
    const float LIFT_MAX_POS = 3000.0; // maximum position for the lift motor
    const float TRAY_MAX_POS = 1750.0; // maximum position for the tray lift motor

    // --- Speed Limits ---
    const int INTAKE_MAX_SPEED = 127; // maximum speed for the intake motors (127 is the max for V5 motors)
    const int ARM_UP_MAX_SPEED = 100; // max speed for lifting the arm (79% of full speed)
    const int ARM_DOWN_MAX_SPEED = 80; // max speed for lowering the arm (lower to prevent damage from dropping too fast)
    const int TRAY_OUT_SPEED = 50; 
    const int TRAY_IN_SPEED = 70; 


    while (true) { // infinite loop to continuously check for controller i nputs and update movement accordingly
        // --- Toggle modes ---
        if (master.get_digital_new_press(DIGITAL_R1)) { // if the R1 button was just pressed (not held down)
            driveMode = (driveMode + 1) % 3; // calculates the drive mode from button presses (0 -> 1 -> 2 -> back to 0)
            
            lcd::print(1, "mode: %s", (driveMode == 0 ? "tank" : driveMode == 1 ? "arcade" : "curvature"));
            // this switches the mode on the LCD to match the current drive mode. its a bit of a long line but it just 
            // checks the value of driveMode and prints the corresponding string. '%s' is a placeholder for the strings.
            // '? and' is ternary operator that basically is 'if-else' statement: "condition ? value_if_true : value_if_false"
        }

        // --- Metric Movement Test (~30cm) ---
        if (master.get_digital_new_press(DIGITAL_X)) { // if the X button was just pressed
            follow_path(); // follow the predefined path
        }

        // --- Manual Drive Logic ---
        int leftY = master.get_analog(ANALOG_LEFT_Y); // forward/backward movement from left joystick
        int rightY = master.get_analog(ANALOG_RIGHT_Y); // forward/backward movement from right joystick (for tank drive)
        int rightX = master.get_analog(ANALOG_RIGHT_X); // side-to-side movement from right joystick (arcade and curvature)
        
        if (driveMode == 0) { // tank drive: left joystick controls left motors, right joystick controls right motors
            chassis.tank(leftY, rightY);
        } 
        else if (driveMode == 1) { // arcade drive: left joystick controls forward/backward, right joystick controls turning
            chassis.arcade(leftY, rightX);
        } 
        else if (driveMode == 2) { // curvature drive: similar to arcade but with a different turning algorithm
            chassis.curvature(leftY, rightX);
        }

        // --- Intake Control ---
        if (master.get_digital(DIGITAL_R2)) {
            intakeMotors.move(INTAKE_MAX_SPEED); // run intake motors forward at max speed
        } else if (master.get_digital(DIGITAL_L2)) {
            intakeMotors.move(-INTAKE_MAX_SPEED); // run intake motors backward at max speed
        } else {
            intakeMotors.brake(); // stop intake motors when neither button is pressed
        }

        // --- Get Motor Positions ---
        float currentLiftPos = liftMotor.get_position(); // get current position of the lift motor
        float currentTrayPos = trayMotor.get_position(); // get current position of the tray lift motor

        // --- Lift Control ---
        if (master.get_digital(DIGITAL_R1) && (currentLiftPos < LIFT_MAX_POS)) { // if pressed and lift is below max height
            liftMotor.move(ARM_UP_MAX_SPEED); // move lift up at max speed
        } else if ((master.get_digital(DIGITAL_L1)) && (currentLiftPos > 0)) { // if pressed and lift is above 0
            liftMotor.move(-ARM_DOWN_MAX_SPEED); // move lift down at max speed            
        } else {
            liftMotor.brake(); // stop lift motor when neither button is pressed or if at limits
        }

        // --- Tray Lift Control ---
        if (master.get_digital(DIGITAL_UP) && (currentTrayPos < TRAY_MAX_POS)) { // if pressed and tray lift is below max height
            trayMotor.move(TRAY_OUT_SPEED); // move tray lift up at max speed
        } else if ((master.get_digital(DIGITAL_DOWN)) && (currentTrayPos > 0)) { // if pressed and tray lift is above 0
            trayMotor.move(TRAY_IN_SPEED); // move tray lift down at max speed   
        } else {
            trayMotor.brake(); // stop tray lift motor when neither button is pressed or if at limits
        }

        delay(10); // pause for 10 milliseconds to prevent overwhelming the CPU
    }
}