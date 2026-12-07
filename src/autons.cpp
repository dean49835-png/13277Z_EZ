#include "main.h"

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

// These are out of 127
const int DRIVE_SPEED = 115;
const int TURN_SPEED = 110;
const int SWING_SPEED = 115;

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
  chassis.pid_drive_constants_forward_set(11.8, 0.0, 63.0);
  chassis.pid_drive_constants_backward_set(10.65, 0.0, 76.0);
  chassis.pid_heading_constants_set(8.8, 0.0, 52.0);

  chassis.pid_turn_constants_set(3.45, 0.05, 22.8, 3.0);
  chassis.pid_swing_constants_set(9.0, 0.0, 80.0);

  chassis.pid_odom_angular_constants_set(4.6, 0.0, 42);
  chassis.pid_odom_boomerang_constants_set(9.0, 0.0, 34);

  chassis.pid_turn_exit_condition_set(60_ms, 0.50_deg, 140_ms, 1.5_deg, 160_ms, 500_ms);
  chassis.pid_swing_exit_condition_set(80_ms, 2.0_deg, 200_ms, 5.0_deg, 350_ms, 500_ms);
  chassis.pid_drive_exit_condition_set(60_ms, 0.35_in, 140_ms, 1.0_in, 165_ms, 500_ms);

  chassis.pid_odom_turn_exit_condition_set(60_ms, 0.50_deg, 140_ms, 1.5_deg, 200_ms, 500_ms);
  chassis.pid_odom_drive_exit_condition_set(60_ms, 0.25_in, 160_ms, 0.75_in, 260_ms, 500_ms);
  
  chassis.pid_turn_chain_constant_set(3_deg);
  chassis.pid_swing_chain_constant_set(5_deg);
  chassis.pid_drive_chain_constant_set(3_in);

  chassis.slew_turn_constants_set(4_deg, 65);
  chassis.slew_drive_constants_set(5.5_in, 45);
  chassis.slew_swing_constants_set(3_in, 80);

  chassis.odom_turn_bias_set(1.0);

  chassis.odom_look_ahead_set(24_in);
  chassis.odom_boomerang_distance_set(16_in);
  chassis.odom_boomerang_dlead_set(0.50);

  chassis.pid_angle_behavior_set(ez::shortest);
}

void turn_example()     //supposed to be skills
{
  chassis.odom_pose_set({0_in, 0_in, 0_deg});
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();

  printf("--- Drive +24 in ---\n");
  chassis.pid_drive_set(24_in, ds, true);
  chassis.pid_wait();
  pros::delay(400);

  printf("--- Drive -24 in ---\n");
  chassis.pid_drive_set(-24_in, ds, true);
  chassis.pid_wait();
  pros::delay(400);

  printf("--- Drive +12 in ---\n");
  chassis.pid_drive_set(12_in, ds, true);
  chassis.pid_wait();
  pros::delay(400);

  printf("--- Drive -12 in ---\n");
  chassis.pid_drive_set(-12_in, ds, true);
  chassis.pid_wait();
  pros::delay(400);
}




void drive_example() 
{    //colored 15sec auton(pid movement only)

  chassis.odom_pose_set({0_in, 0_in, 0_deg});
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();
  chassis.pid_targets_reset();

  claw.set(false);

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
  move_cascade_timed(127,300);
  chassis.pid_drive_set(16.4_in, ds, true);      //ds
  chassis.pid_wait();

  chassis.pid_turn_set(90_deg, ds, cw);
  chassis.pid_wait();

  chassis.pid_drive_set(8.5_in, ds, true);
  chassis.pid_wait();

  move_cascade_timed(-90,300);
  claw.set(true);
  chassis.pid_drive_set(-15_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, ds, ccw);
  chassis.pid_wait();

  chassis.pid_drive_set(25_in, 40, true);
  pros::delay(1900);
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127,400);
  chassis.pid_drive_set(10_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(180_deg, ds, cw);
  chassis.pid_wait();

  chassis.pid_drive_set(16_in, ds, true);
  chassis.pid_wait();

  move_cascade_timed(-90,250);
  claw.set(true);
  chassis.pid_drive_set(-15_in, ds, true);
  move_cascade_timed(-90,100);
  chassis.pid_wait();

  chassis.pid_turn_set(135_deg, ds, ccw);
  chassis.pid_wait();
  
  chassis.pid_drive_set(25_in, 40, true);
  pros::delay(1900);
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127,650);
  chassis.pid_drive_set(10.5_in, ds, true);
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
   * 
   */

}


///
// Combining Turn + Drive
///
void drive_and_turn() { // do nothing

  chassis.odom_pose_set({0_in, 0_in, 0_deg});
  chassis.pid_targets_reset();

  claw.set(false);
  chassis.pid_wait_quick_chain();

  toggler.move(127); 
  pros::delay(400);
  toggler.move(0); 

  cascade1.move(-127);
  cascade2.move(127);
  cascade3.move(-127);
  pros::delay(500);      // moving up cascade
  cascade1.move(0);
  cascade2.move(0);
  cascade3.move(0);

}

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
// Auto that tests everything
///
void combining_movements()      //pid tune
{
  chassis.odom_pose_set({0_in, 0_in, 0_deg});
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();
  chassis.pid_targets_reset();

  chassis.pid_drive_set(24_in, ds, true);
  chassis.pid_wait();

  /** 
  chassis.pid_turn_set(90_deg, ds);
  chassis.pid_wait();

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

///
// Calculate the offsets of your tracking wheels
///
void measure_offsets() {
  // Number of times to test
  int iterations = 10;

  // Our final offsets
  double l_offset = 0.0, r_offset = 0.0, b_offset = 0.0, f_offset = 0.0;

  // Reset all trackers if they exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->reset();
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->reset();
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->reset();
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->reset();
  
  for (int i = 0; i < iterations; i++) {
    // Reset pid targets and get ready for running an auton
    chassis.pid_targets_reset();
    chassis.drive_imu_reset();
    chassis.drive_sensor_reset();
    chassis.drive_brake_set(MOTOR_BRAKE_HOLD);
    chassis.odom_xyt_set(0_in, 0_in, 0_deg);
    double imu_start = chassis.odom_theta_get();
    double target = i % 2 == 0 ? 90 : 270;  // Switch the turn target every run from 270 to 90

    // Turn to target at half power
    chassis.pid_turn_set(target, 63, ez::raw);
    chassis.pid_wait();
    pros::delay(250);

    // Calculate delta in angle
    double t_delta = util::to_rad(fabs(util::wrap_angle(chassis.odom_theta_get() - imu_start)));

    // Calculate delta in sensor values that exist
    double l_delta = chassis.odom_tracker_left != nullptr ? chassis.odom_tracker_left->get() : 0.0;
    double r_delta = chassis.odom_tracker_right != nullptr ? chassis.odom_tracker_right->get() : 0.0;
    double b_delta = chassis.odom_tracker_back != nullptr ? chassis.odom_tracker_back->get() : 0.0;
    double f_delta = chassis.odom_tracker_front != nullptr ? chassis.odom_tracker_front->get() : 0.0;

    // Calculate the radius that the robot traveled
    l_offset += l_delta / t_delta;
    r_offset += r_delta / t_delta;
    b_offset += b_delta / t_delta;
    f_offset += f_delta / t_delta;
  }

  // Average all offsets
  l_offset /= iterations;
  r_offset /= iterations;
  b_offset /= iterations;
  f_offset /= iterations;

  // Set new offsets to trackers that exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->distance_to_center_set(l_offset);
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->distance_to_center_set(r_offset);
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->distance_to_center_set(b_offset);
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->distance_to_center_set(f_offset);
}

// . . .
// Make your own autonomous functions here!
// . . .