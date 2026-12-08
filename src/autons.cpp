#include "main.h"

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

// These are out of 127
const int DRIVE_SPEED = 115;
const int TURN_SPEED = 110;
const int SWING_SPEED = 95;

const int ds = 120;

void move_cascade_timed(int speed, uint32_t duration_ms) 
{
    cascade1.move(-speed);
    cascade2.move(speed);
    cascade3.move(speed);
    pros::delay(duration_ms);
    cascade1.move(0);
    cascade2.move(0);
    cascade3.move(0);
}

const double RIGHT_OFFSET = 6.12;
const double LEFT_OFFSET  = 6.35;
const double BACK_OFFSET  = 9.73;
const double FRONT_OFFSET = 9.72;

double get_valid_dist_in(pros::Distance& sensor) 
{
  int raw_mm = sensor.get();
  if (raw_mm <= 0 || raw_mm > 2000) return -1.0;
  return raw_mm / 25.4;
}

void reset_y_bottom(pros::Distance& sensor, double offset, double wall_y = 0.0) 
{
  double dist_in = get_valid_dist_in(sensor);
  if (dist_in < 0) return;
  chassis.odom_y_set((wall_y + dist_in + offset) * 1_in);
}

void reset_y_top(pros::Distance& sensor, double offset, double wall_y) 
{
  double dist_in = get_valid_dist_in(sensor);
  if (dist_in < 0) return;
  chassis.odom_y_set((wall_y - dist_in - offset) * 1_in);
}

void reset_x_left_wall(pros::Distance& sensor, double offset, double wall_x = 0.0) 
{
  double dist_in = get_valid_dist_in(sensor);
  if (dist_in < 0) return;
  chassis.odom_x_set((wall_x + dist_in + offset) * 1_in);
}

void reset_x_right_wall(pros::Distance& sensor, double offset, double wall_x) 
{
  double dist_in = get_valid_dist_in(sensor);
  if (dist_in < 0) return;
  chassis.odom_x_set((wall_x - dist_in - offset) * 1_in);
}

void drive_until_back_dist(pros::Distance& sensor, double target_in, int max_speed, uint32_t timeout_ms = 2000) 
{
  double target_heading = chassis.odom_theta_get();
  uint32_t start_time = pros::millis();
  std::string stop_reason = "Timeout";

  while (pros::millis() - start_time < timeout_ms) 
  {
    double dist_in = get_valid_dist_in(sensor);
    
    if (dist_in > 0) 
    {
      double error_in = target_in - dist_in;
      if (error_in <= 0.15) 
      {
        stop_reason = "Hit Target: " + util::to_string_with_precision(dist_in) + " in";
        break;
      }

      int speed = std::clamp((int)(error_in * 12.0), 25, max_speed);
      double heading_error = util::wrap_angle(target_heading - chassis.odom_theta_get());
      int turn_correction = heading_error * 5.0;
      chassis.drive_set(speed + turn_correction, speed - turn_correction);
    }
    else 
    {
      // Drive slowly if sensor is temporarily in deadzone/invalid instead of full speed
      chassis.drive_set(35, 35);
    }

    pros::delay(10);
  }

  chassis.drive_brake_set(MOTOR_BRAKE_HOLD);
  chassis.drive_set(-15, -15);
  pros::delay(60);
  chassis.drive_set(0, 0);
  pros::delay(100);
  ez::screen_print(stop_reason, 7);
}








void default_constants() {
  chassis.drive_width_set(10.75_in);

  chassis.pid_drive_constants_forward_set(12.0, 0.0, 72.0);   //64
  chassis.pid_drive_constants_backward_set(11.0, 0.0, 74.0);
  chassis.pid_heading_constants_set(8.8, 0.0, 52.0);

  // Keeps kP=3.40, kI=0.21, kD=24.5 with min(27) to help the 45° turn reach Small Exit
  chassis.pid_turn_constants_set(3.40, 0.21, 24.5, 8.0);
  chassis.pid_turn_min_set(27);
  chassis.pid_swing_constants_set(10.5, 0.20, 76.0, 3.0);

  // Odom Angular & Boomerang PID (ready to use without extra tuning)
  chassis.pid_odom_angular_constants_set(7.6, 0.04, 64.0);
  chassis.pid_odom_boomerang_constants_set(9.0, 0.0, 34);

  // Tuned Exit Conditions: 1.5° Small Exit gives clean exits without Velocity Exit stalls
  chassis.pid_turn_exit_condition_set(60_ms, 1.5_deg, 140_ms, 2.5_deg, 450_ms, 700_ms);
  chassis.pid_swing_exit_condition_set(65_ms, 1.25_deg, 150_ms, 2.5_deg, 220_ms, 500_ms);
  chassis.pid_drive_exit_condition_set(80_ms, 0.25_in, 160_ms, 0.75_in, 180_ms, 500_ms);

  chassis.pid_odom_drive_exit_condition_set(80_ms, 0.25_in, 200_ms, 0.45_in, 250_ms, 650_ms);
  chassis.pid_odom_drive_exit_condition_set(80_ms, 0.30_in, 160_ms, 0.85_in, 200_ms, 550_ms);

  chassis.pid_turn_chain_constant_set(3_deg);
  chassis.pid_swing_chain_constant_set(5_deg);
  chassis.pid_drive_chain_constant_set(6_in);

  // Turn slew min speed (85) gives short turns an extra kick off the line
  chassis.slew_turn_constants_set(2_deg, 55);
  chassis.slew_drive_constants_set(5.5_in, 45);
  chassis.slew_swing_constants_set(6_in, 65);

  // Odom & Pure Pursuit Settings
  chassis.odom_turn_bias_set(0.90);
  chassis.odom_look_ahead_set(13_in);
  chassis.odom_path_spacing_set(0.75_in);
  chassis.odom_boomerang_distance_set(16_in);
  chassis.odom_boomerang_dlead_set(0.55);

  chassis.pid_angle_behavior_set(ez::shortest);
  chassis.pid_odom_behavior_set(ez::shortest);
}

void combining_movements()      //pid tune
{
  chassis.odom_pose_set({0_in, 0_in, 0_deg});
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();
  chassis.pid_targets_reset();

  // Turn 1: 90° clockwise
  chassis.pid_turn_set(90_deg, ds, cw);
  chassis.pid_wait();

  // Turn 2: 45° counterclockwise (90° -> 45°)
  chassis.pid_turn_set(45_deg, ds, ccw);
  chassis.pid_wait();

  // Turn 3: 180° clockwise (45° -> 180°)
  chassis.pid_turn_set(180_deg, ds, cw);
  chassis.pid_wait();

  // Turn 4: 0° counterclockwise (180° -> 0°)
  chassis.pid_turn_set(0_deg, ds, ccw);
  chassis.pid_wait();

  /**
   * 
   */
}


/**
 * testing 3
 */
void drive_and_turn() {
  chassis.odom_pose_set({0_in, 0_in, 0_deg});
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();

  claw.set(false);

  chassis.drive_mode_set(ez::DISABLE);
  chassis.drive_set(-25, -25);

  toggler.tare_position();
  uint32_t toggleTime = pros::millis();
  const uint32_t TimeCeilToggle = 1250;

  toggler.move_relative(1275, 127);
  while (toggler.get_position() < 1000) {
    if (pros::millis() - toggleTime > TimeCeilToggle) {
      break;
    }
    pros::delay(10);
  }
  toggler.move(0);
  
  chassis.drive_set(0, 0);
  chassis.odom_xyt_set(0_in, 0_in, 0_deg);
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();

  move_cascade_timed(127, 300);
  
  chassis.pid_odom_set({{0.0_in, 16.4_in}, fwd, ds});
  chassis.pid_wait();

  chassis.pid_turn_set(90_deg, ds, cw);
  chassis.pid_wait();

  chassis.pid_odom_set({{8.5_in, 16.4_in}, fwd, ds});
  chassis.pid_wait();

  move_cascade_timed(-90, 300);
  chassis.pid_odom_set({{-6.5_in, 16.4_in}, rev, ds});
  claw.set(true);
  move_cascade_timed(-90, 100);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, ds, ccw);
  chassis.pid_wait();

  chassis.pid_odom_set({{10.82_in, 33.72_in}, fwd, 40});
  pros::delay(1900);
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127, 400);
  chassis.pid_odom_set({{16.91_in, 39.81_in}, fwd, ds});
  chassis.pid_wait();

  chassis.pid_turn_set(180_deg, ds, cw);
  chassis.pid_wait();

  chassis.pid_odom_set({{16.91_in, 24.31_in}, fwd, ds});
  chassis.pid_wait();

  move_cascade_timed(-90, 250);
  claw.set(true);
  chassis.pid_odom_set({{16.91_in, 39.31_in}, rev, ds});
  move_cascade_timed(-90, 150);
  chassis.pid_wait();

  chassis.pid_turn_set(135_deg, ds, ccw);
  chassis.pid_wait();

  chassis.pid_odom_set({{34.23_in, 21.98_in}, fwd, 40});
  pros::delay(1900);
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127, 650);
  chassis.pid_odom_set({{40.95_in, 15.26_in}, fwd, ds});
  chassis.pid_wait();

  chassis.pid_turn_set(-90_deg, ds, cw);
  chassis.pid_wait();

  chassis.pid_odom_set({{23.95_in, 15.26_in}, fwd, ds});
  chassis.pid_wait();

  move_cascade_timed(-90, 150);
  claw.set(true);
  chassis.pid_odom_set({{53.95_in, 15.26_in}, rev, ds});
  move_cascade_timed(-90, 400);
  chassis.pid_wait();
  /**
   * 
   */
}

void drive_example() 
{    //colored 15sec auton(pid movement only)

  chassis.odom_pose_set({0_in, 0_in, 0_deg});
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();
  chassis.pid_targets_reset();

  claw.set(false);

  chassis.drive_mode_set(ez::DISABLE);
  chassis.drive_set(-25, -25);

  toggler.tare_position(); //set motor pos = 0
  uint32_t toggleTime = pros::millis();
  const uint32_t TimeCeilToggle = 1250; 

  toggler.move_relative(1275, 127); 
  while (toggler.get_position() < 1000)
   {
    if (pros::millis() - toggleTime > TimeCeilToggle) 
    {
      break; 
      
    }
    pros::delay(10);
  }
  toggler.move(0);

  
  chassis.drive_set(0, 0);
  chassis.odom_xyt_set(0_in, 0_in, 0_deg);
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();

  move_cascade_timed(127,300);
  chassis.pid_drive_set(16.4_in, ds, true);      //ds
  chassis.pid_wait();

  chassis.pid_turn_set(90_deg, ds, cw);
  chassis.pid_wait();

  chassis.pid_drive_set(8.5_in, ds, true);       //3.4
  chassis.pid_wait();

  move_cascade_timed(-90,300);
  claw.set(true);
  move_cascade_timed(-90,100);
  chassis.pid_drive_set(-15_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, ds, ccw);
  chassis.pid_wait();

  chassis.pid_drive_set(24.5_in, 40, true);
  pros::delay(1900);
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127,400);
  chassis.pid_drive_set(8.6_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(180_deg, ds, cw);
  chassis.pid_wait();

  chassis.pid_drive_set(15.5_in, ds, true);
  chassis.pid_wait();

  move_cascade_timed(-90,250);
  claw.set(true);
  chassis.pid_drive_set(-15_in, ds, true);
  move_cascade_timed(-90,150);
  chassis.pid_wait();

  chassis.pid_turn_set(135_deg, ds, ccw);
  chassis.pid_wait();
  
  chassis.pid_drive_set(24.5_in, 40, true);
  pros::delay(1900);
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127,650);
  chassis.pid_drive_set(9.5_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(-90_deg, ds, cw);
  chassis.pid_wait();

  chassis.pid_drive_set(17_in, ds, true);
  chassis.pid_wait();

  move_cascade_timed(-90,150);
  claw.set(true);
  chassis.pid_drive_set(-30_in, ds, true);
  move_cascade_timed(-90, 400);
  chassis.pid_wait();


  /**
- 
   */

}


void turn_example()    //skills
{

}

///
// Combining Turn + Drive
///


void wait_until_change_speed()                      //Testing1(odom movement)
{  
  chassis.odom_pose_set({0_in, 0_in, 0_deg});
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();
  chassis.pid_targets_reset();

  claw.set(false);

  /** 
  toggler.tare_position();
  uint32_t toggleTime = pros::millis();
  const uint32_t TimeCeilToggle = 1250; 

  toggler.move_relative(1275, 127); 
  while (toggler.get_position() < 1000)
   {
    if (pros::millis() - toggleTime > TimeCeilToggle) 
    {
      break; 
    }
    pros::delay(10);
  }
  toggler.move(0);
  */
  move_cascade_timed(127,300);
  
  chassis.pid_odom_set({{0_in, 16.4_in}, fwd, ds});
  chassis.pid_wait(); 

  chassis.pid_turn_set(90_deg, ds, cw);
  chassis.pid_wait(); 

  /** 
  double Y = chassis.odom_y_get();
  chassis.pid_odom_set({{8.5_in, Y*1_in}, fwd, ds});
  chassis.pid_wait();

  move_cascade_timed(-90,300);
  claw.set(true);
  chassis.pid_odom_set({{-6.5_in, Y*1_in}, rev, ds});
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, ds, ccw);
  chassis.pid_wait();

  chassis.pid_odom_set({{11.18_in, 34.08_in}, fwd, 40});
  pros::delay(1900);
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127,400);
  chassis.pid_odom_set({{18.25_in, 41.15_in}, fwd, ds});
  chassis.pid_wait();

  chassis.pid_turn_set(180_deg, ds, cw);
  chassis.pid_wait();

  chassis.pid_odom_set({{18.25_in, 25.15_in}, fwd, ds});
  chassis.pid_wait();

  move_cascade_timed(-90,250);
  claw.set(true);
  chassis.pid_odom_set({{18.25_in, 40.15_in}, rev, ds});
  move_cascade_timed(-90,100);
  chassis.pid_wait();

  chassis.pid_turn_set(135_deg, ds, ccw);
  chassis.pid_wait();
  
  chassis.pid_odom_set({{35.93_in, 22.47_in}, fwd, 40});
  pros::delay(1900);
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127,650);
  chassis.pid_odom_set({{43.35_in, 15.05_in}, fwd, ds});
  chassis.pid_wait();

  chassis.pid_turn_set(-90_deg, ds, cw);
  chassis.pid_wait();

  chassis.pid_odom_set({{26.35_in, 15.05_in}, fwd, ds});
  chassis.pid_wait();

  move_cascade_timed(-90,150);
  claw.set(true);
  chassis.pid_odom_set({{56.35_in, 15.05_in}, rev, ds});
  move_cascade_timed(-90, 400);
  chassis.pid_wait();
  reset_y_bottom(left_distance, LEFT_OFFSET, -0.15 - LEFT_OFFSET);
  reset_x_right_wall(back_distance, BACK_OFFSET, 57.89 + BACK_OFFSET);


  /**
   * 
   */
 
}




void swing_example()      //non color auton
{                                                                      
  chassis.odom_pose_set({0_in, 0_in, 0_deg});
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();
  chassis.pid_targets_reset();

  claw.set(false);

  toggler.tare_position();
  uint32_t toggleTime = pros::millis();
  const uint32_t TimeCeilToggle = 1250; 

  toggler.move_relative(1275, 127); 
  while (toggler.get_position() < 1000)
  {
    if (pros::millis() - toggleTime > TimeCeilToggle) 
    {
      break; 
    }
    pros::delay(10);
  }
  toggler.move(0);
  move_cascade_timed(127, 300);

  chassis.pid_odom_set({{0_in, 16.4_in}, fwd, ds});
  chassis.pid_wait();

  chassis.pid_turn_set(-90_deg, ds, ccw);
  chassis.pid_wait(); 

  chassis.pid_odom_set({{-8.5_in, 16.4_in}, fwd, ds});
  chassis.pid_wait();

  move_cascade_timed(-90, 300);
  claw.set(true);
  chassis.pid_odom_set({{7.64_in, 16.4_in}, rev, ds});
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, ds, cw);
  chassis.pid_wait();

  chassis.pid_odom_set({{7.64_in, 30.84_in}, fwd, 40});
  pros::delay(1400);
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127,400);
  chassis.pid_odom_set({{7.64_in, 16.4_in}, rev, ds});
  chassis.pid_wait();


  chassis.pid_turn_set(-90_deg, ds, ccw);
  chassis.pid_wait(); 

  chassis.pid_odom_set({{-8.5_in, 16.4_in}, fwd, ds});
  chassis.pid_wait();

  move_cascade_timed(-90, 250);
  claw.set(true);
  chassis.pid_wait();

  chassis.pid_odom_set({{12_in, 16.4_in}, rev, ds});
  move_cascade_timed(-90,100);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, 127, cw);
  chassis.pid_wait();

  chassis.pid_odom_set({{12_in, 0_in}, rev, ds});
  cascade1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  cascade2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  cascade3.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  chassis.pid_wait();


  /**
   * 
   */

}



void motion_chaining()
{                               //testing2
  chassis.odom_pose_set({0_in, 0_in, 0_deg});
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();
  chassis.pid_targets_reset();

  claw.set(false);

  toggler.tare_position();
  uint32_t toggleTime = pros::millis();
  const uint32_t TimeCeilToggle = 1250; 

  toggler.move_relative(1275, 127); 
  while (toggler.get_position() < 1000)
   {
    if (pros::millis() - toggleTime > TimeCeilToggle) 
    {
      break; 
    }
    pros::delay(10);
  }
  toggler.move(0);
  move_cascade_timed(127,300);
  
  drive_until_back_dist(back_distance, 17.0, 40);
  //chassis.odom_y_set(16.4_in);
  chassis.pid_wait(); 

  /** 
  chassis.pid_turn_set(90_deg, ds, cw);
  chassis.pid_wait(); 
  
  /** 
  chassis.pid_odom_set({{8.5_in, chassis.odom_y_get() * 1_in}, fwd, ds});
  chassis.pid_wait();

  move_cascade_timed(-90,300);
  claw.set(true);
  chassis.pid_odom_set({{-6.5_in, chassis.odom_y_get() * 1_in}, rev, ds});
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, ds, ccw);
  chassis.pid_wait();

  chassis.pid_odom_set({{11.18_in, 34.08_in}, fwd, 40});
  pros::delay(1900);
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127,400);
  chassis.pid_odom_set({{18.25_in, 41.15_in}, fwd, ds});
  chassis.pid_wait();

  chassis.pid_turn_set(180_deg, ds, cw);
  chassis.pid_wait();

  chassis.pid_odom_set({{chassis.odom_x_get() * 1_in, 25.15_in}, fwd, ds});
  chassis.pid_wait();

  move_cascade_timed(-90,250);
  claw.set(true);
  chassis.pid_odom_set({{chassis.odom_x_get() * 1_in, 40.15_in}, rev, ds});
  move_cascade_timed(-90,100);
  chassis.pid_wait();

  chassis.pid_turn_set(135_deg, ds, ccw);
  chassis.pid_wait();
  
  chassis.pid_odom_set({{35.93_in, 22.47_in}, fwd, 40});
  pros::delay(1900);
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127,650);
  chassis.pid_odom_set({{43.35_in, 15.05_in}, fwd, ds});
  chassis.pid_wait();

  chassis.pid_turn_set(-90_deg, ds, cw);
  chassis.pid_wait();

  chassis.pid_odom_set({{26.35_in, chassis.odom_y_get() * 1_in}, fwd, ds});
  chassis.pid_wait();

  move_cascade_timed(-90,150);
  claw.set(true);
  chassis.pid_odom_set({{56.35_in, chassis.odom_y_get() * 1_in}, rev, ds});
  move_cascade_timed(-90, 400);
  chassis.pid_wait();
  reset_y_bottom(left_distance, LEFT_OFFSET, -0.15 - LEFT_OFFSET);
  reset_x_right_wall(back_distance, BACK_OFFSET, 57.89 + BACK_OFFSET);

  /**
   * 
   */
}


///
// Interference example
///
void tug(int attempts) {
  for (int i = 0; i < attempts - 1; i++) {
    // Attempt to drive backward
    printf("i - %i", i);
    chassis.pid_drive_set(-12_in, 127);
    chassis.pid_wait();

    // If failsafed...
    if (chassis.interfered) {
      chassis.drive_sensor_reset();
      chassis.pid_drive_set(-2_in, 20);
      pros::delay(1000);
    }
    // If the robot successfully drove back, return
    else {
      return;
    }
  }
}

// If there is no interference, the robot will drive forward and turn 90 degrees.
// If interfered, the robot will drive forward and then attempt to drive backward.
void interfered_example() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  if (chassis.interfered) {
    tug(3);
    return;
  }

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait();
}

///
// Odom Drive PID
///
void odom_drive_example() {
  // This works the same as pid_drive_set, but it uses odom instead!
  // You can replace pid_drive_set with pid_odom_set and your robot will
  // have better error correction.

  chassis.pid_odom_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
}

///
// Odom Pure Pursuit
///
void odom_pure_pursuit_example() {
  // Drive to 0, 30 and pass through 6, 10 and 0, 20 on the way, with slew
  chassis.pid_odom_set({{{6_in, 10_in}, fwd, DRIVE_SPEED},
                        {{0_in, 20_in}, fwd, DRIVE_SPEED},
                        {{0_in, 30_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

  // Drive to 0, 0 backwards
  chassis.pid_odom_set({{0_in, 0_in}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Odom Pure Pursuit Wait Until
///
void odom_pure_pursuit_wait_until_example() {
  chassis.pid_odom_set({{{0_in, 24_in}, fwd, DRIVE_SPEED},
                        {{12_in, 24_in}, fwd, DRIVE_SPEED},
                        {{24_in, 24_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait_until_index(1);  // Waits until the robot passes 12, 24
  // Intake.move(127);  // Set your intake to start moving once it passes through the second point in the index
  chassis.pid_wait();
  // Intake.move(0);  // Turn the intake off
}

///
// Odom Boomerang
///
void odom_boomerang_example() {
  chassis.pid_odom_set({{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Odom Boomerang Injected Pure Pursuit
///
void odom_boomerang_injected_pure_pursuit_example() {
  chassis.pid_odom_set({{{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
                        {{12_in, 24_in}, fwd, DRIVE_SPEED},
                        {{24_in, 24_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

void measure_offsets() {
  int iterations = 10;
  double l_offset = 0.0, r_offset = 0.0, b_offset = 0.0, f_offset = 0.0;

  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->reset();
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->reset();
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->reset();
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->reset();

  for (int i = 0; i < iterations; i++) {
    chassis.pid_targets_reset();
    chassis.drive_imu_reset();
    chassis.drive_sensor_reset();
    chassis.drive_brake_set(MOTOR_BRAKE_HOLD);
    chassis.odom_xyt_set(0_in, 0_in, 0_deg);
    double imu_start = chassis.odom_theta_get();
    double target = i % 2 == 0 ? 90 : 270;

    chassis.pid_turn_set(target, 63, ez::raw);
    chassis.pid_wait();
    pros::delay(250);

    double t_delta = util::to_rad(fabs(util::wrap_angle(chassis.odom_theta_get() - imu_start)));

    double l_delta = chassis.odom_tracker_left != nullptr ? chassis.odom_tracker_left->get() : 0.0;
    double r_delta = chassis.odom_tracker_right != nullptr ? chassis.odom_tracker_right->get() : 0.0;
    double b_delta = chassis.odom_tracker_back != nullptr ? chassis.odom_tracker_back->get() : 0.0;
    double f_delta = chassis.odom_tracker_front != nullptr ? chassis.odom_tracker_front->get() : 0.0;

    l_offset += l_delta / t_delta;
    r_offset += r_delta / t_delta;
    b_offset += b_delta / t_delta;
    f_offset += f_delta / t_delta;
  }

  l_offset /= iterations;
  r_offset /= iterations;
  b_offset /= iterations;
  f_offset /= iterations;

  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->distance_to_center_set(l_offset);
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->distance_to_center_set(r_offset);
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->distance_to_center_set(b_offset);
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->distance_to_center_set(f_offset);

  printf("Measured Offsets -> Front (horiz): %.3f (abs: %.3f) | Right (vert): %.3f (abs: %.3f)\n",
         f_offset, fabs(f_offset), r_offset, fabs(r_offset));
}


// . . .
// Make your own autonomous functions here!
// . . .
void measure_distance_offsets() {
  // Set WALL_DIST_IN to the distance from the front wall to the MIDDLE (tracking center) of your robot.
  // 24.0 = middle of robot is directly over the 1st foam tile seam.
  const double WALL_DIST_IN = 24.0;
  const double TEST_ANGLE_DEG = 20.0;

  chassis.odom_xyt_set(0_in, 0_in, 0_deg);
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();
  chassis.drive_brake_set(MOTOR_BRAKE_HOLD);

  auto avg_sensor_in = [](pros::Distance& s) -> double {
    double sum = 0.0;
    int valid = 0;
    for (int i = 0; i < 15; ++i) {
      int mm = s.get();
      if (mm > 20 && mm < 2000) {
        sum += mm / 25.4;
        valid++;
      }
      pros::delay(15);
    }
    return (valid > 0) ? (sum / valid) : -1.0;
  };

  struct SensorCal {
    const char* name;
    pros::Distance* sensor;
    double face_heading;
    double lateral_sign;
    double raw_in;
    double offset;
    double lateral;
  };

  SensorCal cals[4] = {
      {"front", &front_distance,   0.0,  1.0, 0.0, 0.0, 0.0},
      {"left",  &left_distance,   90.0,  1.0, 0.0, 0.0, 0.0},
      {"back",  &back_distance,  180.0, -1.0, 0.0, 0.0, 0.0},
      {"right", &right_distance, -90.0, -1.0, 0.0, 0.0, 0.0},
  };

  for (int i = 0; i < 4; ++i) {
    // 1. Face the wall straight on to measure `offset`
    chassis.pid_turn_set(cals[i].face_heading, 65, ez::shortest);
    chassis.pid_wait();
    pros::delay(250);

    double d_straight = avg_sensor_in(*cals[i].sensor);
    cals[i].raw_in = d_straight;
    double true_wall_y = WALL_DIST_IN - chassis.odom_y_get();
    if (d_straight > 0.0) {
      cals[i].offset = true_wall_y - d_straight;
    }

    // 2. Turn +20 deg (CW) and read ACTUAL IMU angle
    chassis.pid_turn_set(util::wrap_angle(cals[i].face_heading + TEST_ANGLE_DEG), 65, ez::shortest);
    chassis.pid_wait();
    pros::delay(250);
    double d_cw = avg_sensor_in(*cals[i].sensor);
    double y_cw = chassis.odom_y_get();
    double a_cw = util::to_rad(std::fabs(util::wrap_angle(chassis.odom_theta_get() - cals[i].face_heading)));

    // 3. Turn -20 deg (CCW) and read ACTUAL IMU angle
    chassis.pid_turn_set(util::wrap_angle(cals[i].face_heading - TEST_ANGLE_DEG), 65, ez::shortest);
    chassis.pid_wait();
    pros::delay(250);
    double d_ccw = avg_sensor_in(*cals[i].sensor);
    double y_ccw = chassis.odom_y_get();
    double a_ccw = util::to_rad(std::fabs(util::wrap_angle(chassis.odom_theta_get() - cals[i].face_heading)));

    if (d_cw > 0.0 && d_ccw > 0.0 && a_cw > 0.05 && a_ccw > 0.05) {
      double adj_cw = d_cw * std::cos(a_cw) + y_cw;
      double adj_ccw = d_ccw * std::cos(a_ccw) + y_ccw;
      cals[i].lateral = cals[i].lateral_sign * (adj_cw - adj_ccw) / (std::sin(a_cw) + std::sin(a_ccw));
    }
  }

  chassis.pid_turn_set(0_deg, 65, ez::shortest);
  chassis.pid_wait();

  printf("\n=== Paste into dist_config in main.cpp ===\n");
  for (int i = 0; i < 4; ++i) {
    printf(".%-5s = {&%s_distance, %.2ff, %.2ff},  // sensor read %.2f in\n",
           cals[i].name, cals[i].name, cals[i].offset, cals[i].lateral, cals[i].raw_in);
  }
}

void test_ukf_localization() {
  // 1. Face the +Y wall (0 deg) before starting
  chassis.odom_theta_set(0_deg);

  // 2. Lock initial X/Y from the field walls and start continuous EKF tracking
  chassis.set_alignment(FIELD_CENTERED);
  localizer.start_task();
  localizer.update();
  pros::delay(500);

  ez::pose start = chassis.getPose();
  printf("\n=== UKF SPIN TEST ===\n");
  printf("Start (0 deg)  -> X: %.2f in | Y: %.2f in | Theta: %.2f deg\n", start.x, start.y, start.theta);

  // 3. Turn to +20 deg and check drift
  chassis.pid_turn_set(20_deg, 55, ez::shortest);
  chassis.pid_wait();
  pros::delay(500);
  ez::pose cw = chassis.getPose();
  printf("Turn (+20 deg) -> X: %.2f in | Y: %.2f in | Theta: %.2f deg\n", cw.x, cw.y, cw.theta);

  // 4. Turn to -20 deg and check drift
  chassis.pid_turn_set(-20_deg, 55, ez::shortest);
  chassis.pid_wait();
  pros::delay(500);
  ez::pose ccw = chassis.getPose();
  printf("Turn (-20 deg) -> X: %.2f in | Y: %.2f in | Theta: %.2f deg\n", ccw.x, ccw.y, ccw.theta);

  // 5. Return to 0 deg and print summary
  chassis.pid_turn_set(0_deg, 55, ez::shortest);
  chassis.pid_wait();
  pros::delay(500);
  ez::pose end = chassis.getPose();
  printf("End   (0 deg)  -> X: %.2f in | Y: %.2f in | Theta: %.2f deg\n", end.x, end.y, end.theta);

  double max_dx = std::max({std::fabs(cw.x - start.x), std::fabs(ccw.x - start.x), std::fabs(end.x - start.x)});
  double max_dy = std::max({std::fabs(cw.y - start.y), std::fabs(ccw.y - start.y), std::fabs(end.y - start.y)});
  printf("Max Drift      -> dX: %.2f in | dY: %.2f in\n=====================\n", max_dx, max_dy);

  // Print summary to V5 Brain screen as well
  ez::screen_print("Start: " + util::to_string_with_precision(start.x) + ", " + util::to_string_with_precision(start.y), 3);
  ez::screen_print("+20d:  " + util::to_string_with_precision(cw.x) + ", " + util::to_string_with_precision(cw.y), 4);
  ez::screen_print("-20d:  " + util::to_string_with_precision(ccw.x) + ", " + util::to_string_with_precision(ccw.y), 5);
  ez::screen_print("Drift: dX=" + util::to_string_with_precision(max_dx) + " dY=" + util::to_string_with_precision(max_dy), 6);
}