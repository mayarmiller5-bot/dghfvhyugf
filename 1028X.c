

#include "main.h"
#include "api.h"
#include "pros/misc.h"
#include "pros/misc.hpp"
//#include "pros/motors.h"
#include "pros/motors.hpp"
#include "lemlib/api.hpp" // IWYU pragma: keep
//#include "pros/rotation.hpp"
#include "pros/rtos.hpp"
#include "pros/adi.hpp"
//#include <utility>
bool piston_park_val = false;
bool piston_val = false;
bool piston_score_val = false;

pros::Motor LeftFront(4);
pros::Motor LeftMiddle(18);
pros::Motor LeftBack(11);

pros::Motor RightFront(6);
pros::Motor RightMiddle(7);
pros::Motor RightBack(17);

pros::Motor intake1 (12); //1st inatake
pros::Motor intake2 (3); // reverse inatake
pros::Motor intake_score(8);

pros::Controller master(pros::E_CONTROLLER_MASTER);
pros::MotorGroup left_mg({4, 18, 11});    // Creates a motor group with forwards ports 1 & 3 and reversed port 2
pros::MotorGroup right_mg({-6, -7, -17});  // Creates a motor group with forwards port 5 and reversed ports 4 & 6

// create an imu on port 10
pros::Imu imu(10);
pros::adi::DigitalOut piston('e');
pros::adi::DigitalOut piston_score('c');
pros::adi::DigitalOut piston_park('b');

// initialize function. Runs on program startup
void initialize() {
    pros::lcd::initialize();
    imu.reset();
    while (imu.is_calibrating()) pros::delay(20);
    pros::delay(100);
}


void disabled() {}

void competition_initialize() {}

void movePD(double target, int maxSpeed, int timeout) {

    // Tuned gains
    double kP = 5;
    double kD = 10;

    double error = 0;
    double prevError = 0;
    double derivative = 0;
    double output = 0;

    // Reset encoders
    LeftFront.tare_position();
    RightFront.tare_position();

    int start = pros::millis();

    while (pros::millis() - start < timeout) {

        double leftPos = LeftFront.get_position();
        double rightPos = RightFront.get_position();
        double pos = (leftPos + rightPos) / 2.0;  // average position

        error = target - pos;
        derivative = error - prevError;

        output = kP * error + kD * derivative;

        // Clamp to max speed
        if (output > maxSpeed) output = maxSpeed;
        if (output < -maxSpeed) output = -maxSpeed;

        left_mg.move(output);
        right_mg.move(output);

        prevError = error;

        // Stop once close enough
        pros::lcd::print(1, "IMU: %f", imu.get_heading());


        pros::delay(15);
    }

    left_mg.brake();
    right_mg.brake();
}


double angleError(double target, double current) {
    double error = target - current;
    while (error > 180) error -= 360;
    while (error < -180) error += 360;
    return error;
}

void turnPD(double target, int maxSpeed, int timeout) {
    double kP = 0.5;
    double kD = 0.05;

    imu.reset(); // make target relative
    pros::delay(50);

    double prevError = 0;
    int start = pros::millis();

    while(pros::millis() - start < timeout) {
        double heading = imu.get_rotation();
        double error = target - heading;
        double derivative = error - prevError;

        double output = kP * error + kD * derivative;

        // Clamp
        if(output > maxSpeed) output = maxSpeed;
        if(output < -maxSpeed) output = -maxSpeed;

        // Smooth slow-down near target
        if(fabs(error) < 20) output *= 0.6;
        if(fabs(error) < 5)  output *= 0.3;

        left_mg.move(output);
        right_mg.move(-output);

        prevError = error;
        pros::delay(15);

        if(fabs(error) < 1 && fabs(derivative) < 0.5) break;
    }

    left_mg.brake();
    right_mg.brake();
}



void brake(){
    left_mg.brake();
    right_mg.brake();
}
void intake(int Intake1, int Intake2, int Intake_score, int Intake_poop){
    intake1.move(Intake1);
    intake2.move(Intake2);
    intake_score.move(Intake_score);
    


}
void autonomous() { 
    bool right = true;
    if (right){
         
        turnPD(30, 127 ,5000);
    }
}
    
       
    
     
        




void opcontrol() {
    
    
    

    while (true) {
        pros::lcd::print(0, "%d %d %d", (pros::lcd::read_buttons() & LCD_BTN_LEFT) >> 2,
                         (pros::lcd::read_buttons() & LCD_BTN_CENTER) >> 1,
                         (pros::lcd::read_buttons() & LCD_BTN_RIGHT) >> 0);  // Prints status of the emulated screen LCDs

        // Arcade control scheme
        //dir and turn have swapped
        int dir = -master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);    // Gets amount forward/backward from left joystick
        int turn = -master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);  // Gets the turn left/right from right joystick
        left_mg.move(0.48*dir + turn);                      // Sets left motor voltage
        right_mg.move(0.50*dir - turn); 
                                                                 // Sets right motor voltage
        pros::delay(20);                               // Run for 20 ms then update
        
        
        if(master.get_digital(pros::E_CONTROLLER_DIGITAL_R1)){
            intake(127,127,0,0);
            
        }
        else if(master.get_digital(pros::E_CONTROLLER_DIGITAL_X)){
            piston.set_value(!piston_val);
            piston_val = !piston_val;
            pros::delay(500);
         
        }
        else if(master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)){
            intake(127,127,127,127);
        }   

        else if(master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)){
            intake(-127,-127,-127,-127);
            
        }else if(master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)){
            intake(-90,127,127,127);
        }else if(master.get_digital(pros::E_CONTROLLER_DIGITAL_Y)){
            intake(90,-127,127,127);
        }    
            
        else if(master.get_digital(pros::E_CONTROLLER_DIGITAL_A)){
            piston_score.set_value(!piston_score_val);
            piston_score_val = !piston_score_val;
            pros::delay(500);
        
       
        }
            
        else if(master.get_digital(pros::E_CONTROLLER_DIGITAL_B)){
            piston_park.set_value(!piston_park_val);
            piston_park_val = !piston_park_val;
            pros::delay(500);
        
        }
       
        else{
            intake(0,0,0,0);    
        }
}
}

    
    

