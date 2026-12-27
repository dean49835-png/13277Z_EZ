#include "main.h"
#include <cmath>
#include <cstdio>

#include "driftprofile.hpp"
#include "kalmanfilter.hpp"

using namespace pros;
using namespace std;
using namespace KalmanFilter;

// Chassis constructor
DriftChassis chassis(
    // These are your drive motors, the first motor is used for sensing!
    {-10, -18},     // Left Chassis Ports (negative port will reverse it!)
    {12, 13},  // Right Chassis Ports (negative port will reverse it!)

    20,      // IMU Port
    3.25,  // Wheel Diameter 
    450);   // Wheel RPM = cartridge * (motor gear / wheel gear)

// Uncomment the trackers you're using here!
// - `14` and `12` are smart ports (making these negative will reverse the sensor)
//  - you should get positive values on the encoders going FORWARD and RIGHT
// - `2.0` is the wheel diameter
// - `4.0` is the distance from the center of the wheel to the center of the robot
// vert is parrelle to bot and horiz is perpen to bot

ez::tracking_wheel horiz_tracker(-14, 2.03, 4.62);  //perpen to drivetrain x
ez::tracking_wheel vert_tracker(15, 2.02, 0.05);   // This tracking wheel is parallel to the drive wheels r = 2    2.02

pros::Distance back_distance(2);
pros::Distance front_distance(9);
pros::Distance right_distance(8);
pros::Distance left_distance(7);

KalmanFilter::CardinalDistanceConfig dist_config = {
    .front = {&front_distance,  1.45f,  4.89f},
    .back  = {&back_distance,   5.89f, -3.03f},
    .left  = {&left_distance,   5.65f, -0.10f},
    .right = {&right_distance,  4.79f, -0.99f},
    .field_width = 144.0f,
    .field_length = 144.0f,
    .max_angle_deg = 50.0f,
    .tolerance_in = 2.0f,
    .kidnap_threshold = 4.0f,
    .correction_blend = 0.15f
};


KalmanFilter::Localization localizer(&chassis, dist_config);


void printLoc_f()
  {
      while (true)
      {
          ez::pose pose = chassis.odom_pose_get();
          printf("X: %.2f  Y: %.2f  Theta: %.2f\n", pose.x, pose.y, pose.theta);
          pros::delay(100);
      }
  }

/**
- Runs initialization code. This occurs as soon as the program is started.
 *
- All other competition modes are blocked by initialize; it is recommended
- to keep execution time for this mode under a few seconds.
 */
void initialize() {
  // Print our branding over your terminal :D
  ez::ez_template_print();
  
  pros::delay(500);  // Stop the user from doing anything while legacy ports configure

  
  chassis.odom_tracker_front_set(&horiz_tracker);    //perpen
  chassis.odom_tracker_right_set(&vert_tracker);    //parallel
  chassis.odom_enable(true);

  chassis.drive_imu_scaler_set(1.00525523014);   //1.00551121082

  // Configure your chassis controls
  chassis.opcontrol_curve_buttons_toggle(true);   // Enables modifying the controller curve with buttons on the joysticks
  chassis.opcontrol_drive_activebrake_set(0.0);   // Sets the active brake kP. We recommend ~2.  0 will disable.
  chassis.opcontrol_curve_default_set(0.0, 0.0);  // Defaults for curve. If using tank, only the first parameter is used. (Comment this line out if you have an SD card!)

  // Set the drive to your own constants from autons.cpp!
  default_constants();

  // These are already defaulted to these buttons, but you can change the left/right curve buttons here!
  chassis.opcontrol_curve_buttons_left_set(pros::E_CONTROLLER_DIGITAL_RIGHT, pros::E_CONTROLLER_DIGITAL_LEFT);  // If using tank, only the left side is used.
  // chassis.opcontrol_curve_buttons_right_set(pros::E_CONTROLLER_DIGITAL_Y, pros::E_CONTROLLER_DIGITAL_A);


  

  // Autonomous Selector using LLEMU
  ez::as::auton_selector.autons_add({ 
      {"non color 2pin", noncolor_teamwork_2pin},                                
      {"Skills red", Skills_red},   //not only skills_red and skills_blue are different for colors, they have some differnt movmeents
      {"color 2 pin", color_teamwork_2pin}, 
      {"just toggle", just_toggle}, 
      {"color 1pin", color_teamwork_1pin}, 
      {"non color 1pin", noncolor_teamwork_1pin}, 
      {"Skills blue", Skills_blue}, 


      //{"NO DO USE color auton only pid ", color_teamwork_PID_ONLY},                             //works but not the best    
      {"DO NOT USE non color odom one pin", non_color_odom_one_pin},                             //good                      
      {"DOES NOT WORK color auton odom", odom_color_teamwork},                        //doest work                
      {"DOES NOT WORK color odom less route", color_odom_less_route},                 //doesnt work(house's) 
      {"DOES NOT WORK ukf noncolor", ukf_noncolor},



      
      {"Simple Odom\n\nThis is the same as the drive example, but it uses odom instead!", odom_drive_example},
      {"Pure Pursuit\n\nGo to (0, 30) and pass through (6, 10) on the way.  Come back to (0, 0)", odom_pure_pursuit_example},
      {"Pure Pursuit Wait Until\n\nGo to (24, 24) but start running an intake once the robot passes (12, 24)", odom_pure_pursuit_wait_until_example},
      {"Boomerang\n\nGo to (0, 24, 45) then come back to (0, 0, 0)", odom_boomerang_example},
      {"Boomerang Pure Pursuit\n\nGo to (0, 24, 45) on the way to (24, 24) then come back to (0, 0, 0)", odom_boomerang_injected_pure_pursuit_example},
      {"Measure Offsets\n\nThis will turn the robot a bunch of times and calculate your offsets for your tracking wheels.", measure_offsets},
      
      {"dist offset measure",  measure_distance_offsets},
      {"Ufk localization testing", test_ukf_localization},
      {"turn tune", interfered_example},  

    }

  
);

  // Initialize chassis and auton selector
  chassis.set_alignment(CUSTOM_POSITION);
  chassis.calibrate(true);
  ez::as::initialize();
  chassis.odom_theta_set(0_deg);  
  master.rumble(chassis.drive_imu_calibrated() ? "." : "---");

  static pros::Task printLocTask(printLoc_f, "Print Location Task");
}

/**
- Runs while the robot is in the disabled state of Field Management System or
- the VEX Competition Switch, following either autonomous or opcontrol. When
- the robot is enabled, this task will exit.
 */
void disabled() {
  // . . .
}

/**
- Runs after initialize(), and before autonomous when connected to the Field
- Management System or the VEX Competition Switch. This is intended for
- competition-specific initialization routines, such as an autonomous selector
- on the LCD.
 *
- This task will exit when the robot is enabled and autonomous or opcontrol
- starts.
 */
void competition_initialize() {
  // . . .
}

/**
- Runs the user autonomous code. This function will be started in its own task
- with the default priority and stack size whenever the robot is enabled via
- the Field Management System or the VEX Competition Switch in the autonomous
- mode. Alternatively, this function may be called in initialize or opcontrol
- for non-competition testing purposes.
 *
- If the robot is disabled or communications is lost, the autonomous task
- will be stopped. Re-enabling the robot will restart the task, not re-start it
- from where it left off.
 */

uint32_t global_auton_start_time = 0;
double global_auton_elapsed_time = 0.0;
bool global_auton_finished = false;
bool UKF = false;

void autonomous() {
  global_auton_start_time = pros::millis();
  global_auton_finished = false;

  chassis.pid_targets_reset();                // Resets PID targets to 0
  chassis.drive_imu_reset();                  // Reset gyro position to 0
  chassis.drive_sensor_reset();               // Reset drive sensors to 0

  if (UKF) {
    chassis.odom_theta_set(0_deg);
    chassis.set_alignment(FIELD_CENTERED);
    localizer.start_task();
    localizer.update();
  } else {
    localizer.stop_task();
    chassis.set_alignment(CUSTOM_POSITION);
    chassis.odom_xyt_set(0_in, 0_in, 0_deg);  // Set the current position, you can start at a specific position with this
  }

  chassis.drive_brake_set(MOTOR_BRAKE_HOLD);  // Set motors to hold.  This helps autonomous consistency
  cascade1.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascade2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascade3.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

  ez::as::auton_selector.selected_auton_call();  // Calls selected auton from autonomous selector

  global_auton_elapsed_time = (pros::millis() - global_auton_start_time) / 1000.0;
  global_auton_finished = true;


  /*
  Odometry and Pure Pursuit are not magic

  It is possible to get perfectly consistent results without tracking wheels,
  but it is also possible to have extremely inconsistent results without tracking wheels.
  When you don't use tracking wheels, you need to:
- avoid wheel slip
- avoid wheelies
- avoid throwing momentum around (super harsh turns, like in the example below)
  You can do cool curved motions, but you have to give your robot the best chance
  to be consistent
  */

}

/**
- Simplifies printing tracker values to the brain screen
 */
void screen_print_tracker(ez::tracking_wheel *tracker, std::string name, int line) {
  std::string tracker_value = "", tracker_width = "";
  // Check if the tracker exists
  if (tracker != nullptr) {
    tracker_value = name + " tracker: " + util::to_string_with_precision(tracker->get());             // Make text for the tracker value
    tracker_width = "  width: " + util::to_string_with_precision(tracker->distance_to_center_get());  // Make text for the distance to center
  }
  ez::screen_print(tracker_value + tracker_width, line);  // Print final tracker text
}

/**
- Ez screen task
- Adding new pages here will let you view them during user control or autonomous
- and will help you debug problems you're having
 */
void ez_screen_task() {
  while (true) {
    if (!pros::competition::is_connected()) {
      if (chassis.odom_enabled() && !chassis.pid_tuner_enabled()) {
        
        // Display Auton Time when PID tuner is closed
        if (global_auton_finished)
        {
          ez::screen_print("Auton Time: " + util::to_string_with_precision(global_auton_elapsed_time) + "s (Done)", 2);
        } 
        else if (global_auton_start_time > 0) 
        {
          double current_elapsed = (pros::millis() - global_auton_start_time) / 1000.0;
          ez::screen_print("Auton Time: " + util::to_string_with_precision(current_elapsed) + "s (Running)", 2);
        }

         
        //ez::screen_print("Right Dist: " + std::to_string(right_distance.get()) + " mm", 3);
        //ez::screen_print("Left Dist:  " + std::to_string(left_distance.get()) + " mm", 4);
        //ez::screen_print("Back Dist:  " + std::to_string(back_distance.get()) + " mm", 5);
        //ez::screen_print("Front Dist: " + std::to_string(front_distance.get()) + " mm" , 6);
        

        if (ez::as::page_blank_is_on(0)) {
          ez::screen_print("x: " + util::to_string_with_precision(chassis.odom_x_get()) +
                               "\ny: " + util::to_string_with_precision(chassis.odom_y_get()) +
                               "\na: " + util::to_string_with_precision(chassis.odom_theta_get()),
                           1);  

          screen_print_tracker(chassis.odom_tracker_left, "l", 4);
          screen_print_tracker(chassis.odom_tracker_right, "r", 5);
          screen_print_tracker(chassis.odom_tracker_back, "b", 6);
          screen_print_tracker(chassis.odom_tracker_front, "f", 7);
        }
      }
    } else {
      if (ez::as::page_blank_amount() > 0)
        ez::as::page_blank_remove_all();
    }

    pros::delay(ez::util::DELAY_TIME);
  }
}
pros::Task ezScreenTask(ez_screen_task);

/**
- Gives you some extras to run in your opcontrol:
- - run your autonomous routine in opcontrol by pressing DOWN and B
-   - to prevent this from accidentally happening at a competition, this
-     is only enabled when you're not connected to competition control.
- - gives you a GUI to change your PID values live by pressing X
 */
void ez_template_extras() {
  // Only run this when not connected to a competition switch
  if (!pros::competition::is_connected()) {
    // PID Tuner
    // - after you find values that you're happy with, you'll have to set them in auton.cpp

    // Enable / Disable PID Tuner
    //  When enabled:
    //  * use A and Y to increment / decrement the constants
    //  * use the arrow keys to navigate the constants
    if (master.get_digital_new_press(DIGITAL_Y))     // I chnaged this from X to Y b/c X is already used
      chassis.pid_tuner_toggle();

    // Trigger the selected autonomous routine
    if (master.get_digital(DIGITAL_DOWN) && master.get_digital(DIGITAL_B)) {
      pros::motor_brake_mode_e_t preference = chassis.drive_brake_get();
      autonomous();
      chassis.drive_brake_set(preference);
    }

    // Allow PID Tuner to iterate
    chassis.pid_tuner_iterate();
  }

  // Disable PID Tuner when connected to a comp switch
  else {
    if (chassis.pid_tuner_enabled())
      chassis.pid_tuner_disable();
  }
}

/**
- Runs the operator control code. This function will be started in its own task
- with the default priority and stack size whenever the robot is enabled via
- the Field Management System or the VEX Competition Switch in the operator
- control mode.
 *
- If no competition control is connected, this function will run immediately
- following initialize().
 *
- If the robot is disabled or communications is lost, the
- operator control task will be stopped. Re-enabling the robot will restart the
- task, not resume it from where it left off.
 */
 
bool t = false;
bool p = false;

void opcontrol() {
  // This is preference to what you like to drive on
  chassis.drive_brake_set(MOTOR_BRAKE_COAST);
  cascade1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  cascade2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  cascade3.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);

  while (true) {
    // Gives you some extras to make EZ-Template ezier
    ez_template_extras();

    chassis.opcontrol_tank();  // Tank control
    // chassis.opcontrol_arcade_standard(ez::SPLIT);   // Standard split arcade
    // chassis.opcontrol_arcade_standard(ez::SINGLE);  // Standard single arcade
    // chassis.opcontrol_arcade_flipped(ez::SPLIT);    // Flipped split arcade
    // chassis.opcontrol_arcade_flipped(ez::SINGLE);   // Flipped single arcade

    // . . .
    // Put more user control code here!
    // . . .
    
    pros::delay(ez::util::DELAY_TIME);  // This is used for timer calculations!  Keep this ez::util::DELAY_TIME
  
    // Control buttons for our bot
     
     
   
    // Available sizes: pros::E_TEXT_SMALL, pros::E_TEXT_MEDIUM, pros::E_TEXT_LARGE, pros::E_TEXT_MEDIUM_CENTER, pros::E_TEXT_LARGE_CENTER
    // Only print Cascade and Odom coordinates when the PID Tuner is NOT open

    if (!chassis.pid_tuner_enabled()) {
      pros::lcd::print(7, "X: %.2f  Y: %.2f  Theta: %.2f", chassis.odom_x_get(), chassis.odom_y_get(), chassis.odom_theta_get());
    }
    
    /**
- 
     */

    if(master.get_digital_new_press(DIGITAL_X))
    {
      t = !t;
    }
    if(t)
    {
      toggler.move(105); 
    }
    else
    {
      toggler.move(0); 
    }

    if(master.get_digital_new_press(DIGITAL_L1) || master.get_digital_new_press(DIGITAL_L2))
    {
      p = !p;
    }
    if(p)
    {
      claw.set(true); 
    }
    else
    {
      claw.set(false); 
    }  

    if (master.get_digital(DIGITAL_R1) )          //pull up
    {
      cascade1.move(-127);         //127
      cascade3.move(127);

      cascade2.move(-127);

      /** 
      if(cascade1.get_position() < -2710)
      {
        cascade1.brake();
        cascade2.brake();
        cascade3.brake();
      }
      */
    }
    else if (master.get_digital(DIGITAL_R2))        //push down
    {
      cascade1.move(100);          //90
      cascade3.move(-100);

      cascade2.move(100);

       /** 
      if(cascade1.get_position() > 0)
      {
        cascade1.brake();
        cascade2.brake();
        cascade3.brake();
      }
        */
      
    }
    else
    {
      cascade1.brake();
      cascade2.brake();
      cascade3.brake();
    }

  } 
}