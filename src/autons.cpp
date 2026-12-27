#include "main.h"

const int DRIVE_SPEED = 115;
const int TURN_SPEED = 110;
const int SWING_SPEED = 95;

const int ds = 105;             //120
const int ts = 105;              //110

// Extends (target_x, target_y) by `extra_in` inches along the direction from (from_x, from_y)
ez::pose extend_point(double from_x, double from_y, double target_x, double target_y, double extra_in) 
{
  const double dx = target_x - from_x;
  const double dy = target_y - from_y;
  const double len = std::hypot(dx, dy);
  if (len <= 1e-6) {
    return {target_x, target_y, 0.0};
  }
  return {
      target_x + (dx / len) * extra_in,
      target_y + (dy / len) * extra_in,
      0.0
  };
}

// Logs the current UKF and odometry pose to the terminal and brain screen
void log_pose_snapshot(const char* tag) {
  ez::pose p = chassis.getPose();
  double odom_x = chassis.odom_x_get();
  double odom_y = chassis.odom_y_get();
  double odom_th = chassis.odom_theta_get();

  printf("[POSE %-14s] getPose: (%.2f, %.2f, %.2f deg) | odom_xyt: (%.2f, %.2f, %.2f deg)\n",
         tag, p.x, p.y, p.theta, odom_x, odom_y, odom_th);

  ez::screen_print(std::string(tag) + ": " +
                       util::to_string_with_precision(p.x, 1) + ", " +
                       util::to_string_with_precision(p.y, 1) + ", " +
                       util::to_string_with_precision(p.theta, 1),
                   3);
}

// Samples the UKF distance sensors to lock the robot's initial field-centered X, Y, and heading
ez::pose align_and_lock_start_pose(double start_heading_deg = 0.0, bool log_to_screen = true) {
  localizer.stop_task();

  chassis.odom_y_set(-62.27_in);
  chassis.odom_theta_set(start_heading_deg * 1_deg);
  chassis.set_alignment(FIELD_CENTERED);

  double sum_x = 0.0, sum_y = 0.0;
  const int samples = 15;
  for (int i = 0; i < samples; ++i) {
    localizer.update();
    ez::pose p = chassis.getPose();
    sum_x += p.x;
    sum_y += p.y;
    pros::delay(10);
  }

  double locked_x = sum_x / samples;
  double locked_y = sum_y / samples;

  if (std::fabs(locked_y) < 10.0) {
    locked_y = -62.27;
  }

  chassis.odom_xyt_set(locked_x * 1_in, locked_y * 1_in, start_heading_deg * 1_deg);
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();

  localizer.start_task();

  if (log_to_screen) {
    printf("LOCKED START POSE -> X: %.2f in | Y: %.2f in | Theta: %.2f deg\n",
           locked_x, locked_y, start_heading_deg);
    ez::screen_print("Start X: " + util::to_string_with_precision(locked_x) + " in", 3);
    ez::screen_print("Start Y: " + util::to_string_with_precision(locked_y) + " in", 4);
    ez::screen_print("Heading: " + util::to_string_with_precision(start_heading_deg) + " deg", 5);
  }

  return {locked_x, locked_y, start_heading_deg};
}

// Runs the cascade lift motors at a given speed for a set duration in milliseconds
void move_cascade_timed(int speed, uint32_t duration_ms) 
{
    cascade1.move(-speed);
    cascade2.move(-speed);
    cascade3.move(speed);
    pros::delay(duration_ms);
    cascade1.move(0);
    cascade2.move(0);
    cascade3.move(0);
}

void default_constants() 
{
  chassis.drive_width_set(10.75_in);

  chassis.pid_drive_constants_forward_set(12.0, 0.0, 93.0);
  chassis.pid_drive_constants_backward_set(12.0, 0.0, 92.0);
  chassis.pid_heading_constants_set(8.8, 0.0, 52.0);  

  chassis.pid_turn_constants_set(3.90, 0.22, 29.0, 7.0);
  chassis.pid_turn_min_set(28);
  chassis.pid_swing_constants_set(10.5, 0.20, 76.0, 3.0);

  chassis.pid_odom_angular_constants_set(7.6, 0.04, 64.0);
  chassis.pid_odom_boomerang_constants_set(9.0, 0.0, 34);

  chassis.pid_turn_exit_condition_set(50_ms, 1.25_deg, 120_ms, 2.5_deg, 350_ms, 550_ms);
  chassis.pid_swing_exit_condition_set(60_ms, 1.25_deg, 140_ms, 2.5_deg, 250_ms, 500_ms);
  chassis.pid_drive_exit_condition_set(60_ms, 0.35_in, 140_ms, 0.75_in, 300_ms, 500_ms);
  chassis.pid_odom_drive_exit_condition_set(60_ms, 0.35_in, 140_ms, 0.85_in, 300_ms, 550_ms);

  chassis.pid_turn_chain_constant_set(3_deg);
  chassis.pid_swing_chain_constant_set(5_deg);
  chassis.pid_drive_chain_constant_set(6_in);

  chassis.slew_turn_constants_set(2_deg, 55);
  chassis.slew_drive_constants_set(5.5_in, 60);
  chassis.slew_swing_constants_set(6_in, 65);

  chassis.odom_turn_bias_set(0.90);
  chassis.odom_look_ahead_set(13_in);
  chassis.odom_path_spacing_set(0.75_in);
  chassis.odom_boomerang_distance_set(16_in);
  chassis.odom_boomerang_dlead_set(0.55);

  chassis.pid_angle_behavior_set(ez::shortest);
  chassis.pid_odom_behavior_set(ez::shortest);

}

void color_teamwork_2pin()    //color teamwork precise grab
{
  chassis.odom_pose_set({0_in, 0_in, 0_deg});
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();

  cascade1.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascade2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascade3.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

  claw.set(false);

  chassis.drive_mode_set(ez::DISABLE);
  chassis.drive_set(-25, -25);
  toggler.tare_position();
  uint32_t toggleTime = pros::millis();
  const uint32_t TimeCeilToggle = 2500; 
  toggler.move_relative(5000, 127);  
  while (toggler.get_position() < 1270)
   {
    if (pros::millis() - toggleTime > TimeCeilToggle) 
    {
      break; 
    }
    pros::delay(10);
  }
  
  toggler.move(0);
  chassis.drive_set(0, 0);

  move_cascade_timed(127,550);        
  chassis.pid_odom_set(16.4_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(90_deg, ts, cw);
  chassis.pid_wait();

  chassis.pid_odom_set(8.5_in, ds, true);
  chassis.pid_wait();

  move_cascade_timed(-127,300);
  claw.set(true);                         //preload
  chassis.pid_wait();

  chassis.pid_odom_set(-16_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, ts, ccw);
  chassis.pid_wait();

  chassis.pid_odom_set(22_in, ds, true);
  chassis.pid_wait();

  chassis.pid_odom_set(6_in, 30);       
  pros::delay(500);     //280           //first pin pickup
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127,750);
  chassis.pid_odom_set(7.5_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(180_deg, ts, cw);
  chassis.pid_wait();

  chassis.pid_odom_set(17_in, ds, true);  //16
  chassis.pid_wait();

  move_cascade_timed(-90,300);
  claw.set(true);
  chassis.pid_wait();

  chassis.pid_odom_set(-14.5_in, ds, true);           //-15.5, backing up part
  
  move_cascade_timed(-90,180);
  chassis.pid_wait();

  chassis.pid_turn_set(135_deg, ts, ccw);
  chassis.pid_wait();

  /** 
  chassis.pid_odom_set(22_in, ds, true);
  chassis.pid_wait();

  chassis.pid_odom_set(4_in, 30);       
  pros::delay(320);                               //second pin pickup
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127,1100);                    //second pin lift
  chassis.pid_odom_set(7.5_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(-90_deg, ts, cw);
  chassis.pid_wait();

  chassis.pid_odom_set(17_in, ds, true);
  chassis.pid_wait();

  move_cascade_timed(-70,400);
  claw.set(true);
  chassis.pid_wait();

  chassis.pid_odom_set(-15_in, ds, true);
  move_cascade_timed(-90, 400);
  chassis.pid_wait();

  chassis.pid_turn_set(-225_deg, ts, ccw);
  chassis.pid_wait();

  chassis.pid_odom_set(-55_in, ds, true);
  chassis.pid_wait();

  cascade1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  cascade2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  cascade3.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  chassis.pid_wait();
  */
}

void color_teamwork_1pin()    //color 1pin
{
  chassis.odom_pose_set({0_in, 0_in, 0_deg});
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();

  cascade1.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascade2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascade3.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

  claw.set(false);

  chassis.drive_mode_set(ez::DISABLE);
  chassis.drive_set(-25, -25);
  toggler.tare_position();
  uint32_t toggleTime = pros::millis();
  const uint32_t TimeCeilToggle = 2500; 
  toggler.move_relative(5000, 127);  
  while (toggler.get_position() < 1270)
   {
    if (pros::millis() - toggleTime > TimeCeilToggle) 
    {
      break; 
    }
    pros::delay(10);
  }
  
  toggler.move(0);
  chassis.drive_set(0, 0);

  move_cascade_timed(127,550);        
  chassis.pid_odom_set(16.4_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(90_deg, ts, cw);
  chassis.pid_wait();

  chassis.pid_odom_set(8.5_in, ds, true);
  chassis.pid_wait();

  move_cascade_timed(-127,300);
  claw.set(true);                         //preload
  chassis.pid_wait();

  chassis.pid_odom_set(-16_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, ts, ccw);
  chassis.pid_wait();

}

void noncolor_teamwork_1pin()
{
  
  chassis.odom_pose_set({0_in, 0_in, 0_deg});
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();

  claw.set(false);

  chassis.drive_mode_set(ez::DISABLE);
  chassis.drive_set(-25, -25);

  toggler.tare_position();
  uint32_t toggleTime = pros::millis();
  const uint32_t TimeCeilToggle = 2500; 
  toggler.move_relative(5000, 127);  
  while (toggler.get_position() < 1270)
   {
    if (pros::millis() - toggleTime > TimeCeilToggle) 
    {
      break; 
    }
    pros::delay(10);
  }

  toggler.move(0);
  chassis.drive_set(0, 0);

  move_cascade_timed(127, 500);                     
  chassis.pid_odom_set(16_in, ds);
  chassis.pid_wait();

  chassis.pid_turn_set(-90_deg, ts, ccw);
  chassis.pid_wait();

  chassis.pid_odom_set(8_in, ds);
  chassis.pid_wait();

  move_cascade_timed(-90, 300);                 //pre load
  claw.set(true);
  
  chassis.pid_odom_set(-15_in, ds);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, ts, cw);
  chassis.pid_wait();

}

void noncolor_teamwork_2pin()
{
  chassis.odom_pose_set({0_in, 0_in, 0_deg});
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();

  claw.set(false);

  chassis.drive_mode_set(ez::DISABLE);
  chassis.drive_set(-25, -25);

  toggler.tare_position();
  uint32_t toggleTime = pros::millis();
  const uint32_t TimeCeilToggle = 2500; 
  toggler.move_relative(5000, 127);  
  while (toggler.get_position() < 1270)
   {
    if (pros::millis() - toggleTime > TimeCeilToggle) 
    {
      break; 
    }
    pros::delay(10);
  }

  toggler.move(0);
  chassis.drive_set(0, 0);

  move_cascade_timed(127, 500);                     
  chassis.pid_odom_set(16_in, ds);
  chassis.pid_wait();

  chassis.pid_turn_set(-90_deg, ts, ccw);
  chassis.pid_wait();

  chassis.pid_odom_set(8_in, ds);
  chassis.pid_wait();

  move_cascade_timed(-90, 300);                 //pre load
  claw.set(true);
  
  chassis.pid_odom_set(-15_in, ds);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, ts, cw);
  chassis.pid_wait();

  chassis.pid_odom_set(21_in, ds);
  chassis.pid_wait();

  chassis.pid_odom_set(5_in, 30);       //4       //first cup
  pros::delay(550);
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127, 900);
  chassis.pid_wait();

  chassis.pid_odom_set(-28_in, ds);               //back up to line up agian
  chassis.pid_wait();

  chassis.pid_turn_set(90_deg, ts, cw);
  chassis.pid_wait_quick();

  chassis.pid_odom_set(18_in, ds);
  chassis.pid_wait();

  move_cascade_timed(-80, 200);
  claw.set(true);
  chassis.pid_wait();

  chassis.pid_odom_set(-10_in, ds);
  chassis.pid_wait();

  move_cascade_timed(-127, 300);
  chassis.pid_wait();
  /**
   * 
   */
}


// Colored teamwork autonomous routine using field-centered UKF odometry
void ukf_noncolor() 
{
  chassis.set_alignment(CUSTOM_POSITION);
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
  move_cascade_timed(127, 300);
  chassis.pid_drive_set(10_in, ds, true);
  chassis.pid_wait();
  chassis.set_alignment(FIELD_CENTERED); 
  chassis.pid_wait_quick();
  chassis.pid_odom_set({{-9_in, -49.57_in}, fwd, ds}, true);
  chassis.pid_wait();

  chassis.pid_turn_set(-90_deg, ts, ccw);
  chassis.pid_wait();

  chassis.pid_odom_set({{-16.74_in, -49.57_in}, fwd, ds}, true);
  chassis.pid_wait();

  move_cascade_timed(-90, 300);
  claw.set(true);

  chassis.pid_odom_set({{-2_in, -48_in}, rev, ds}, true);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, ts, cw);
  chassis.pid_wait();

  chassis.pid_odom_set({{-17.61_in, -34.22_in}, fwd, ds}, true);
  chassis.pid_wait();

  chassis.pid_odom_set({{-19.61_in, -32.55_in}, fwd, 40}, true);
  chassis.pid_wait();

  claw.set(false);
  chassis.pid_wait();

  chassis.pid_turn_set(115_deg, ds, cw);
  chassis.pid_wait();


  


  /** 
  chassis.pid_wait();
  chassis.pid_odom_set({{-9_in, -47_in}, fwd, ds}, true);

  
/**
 * 
 */
  
}

// Colored 15-second autonomous routine using PID-only movements
void color_teamwork_PID_ONLY() 
{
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

  move_cascade_timed(127,300);
  chassis.pid_drive_set(16.4_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(90_deg, ts, cw);
  chassis.pid_wait();

  chassis.pid_drive_set(8.5_in, ds, true);
  chassis.pid_wait();

  move_cascade_timed(-90,300);
  claw.set(true);
  move_cascade_timed(-90,100);
  chassis.pid_drive_set(-15_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, ts, ccw);
  chassis.pid_wait();

  chassis.pid_drive_set(24.5_in, 40, true);
  pros::delay(1900);
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127,500);
  chassis.pid_drive_set(8.6_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(180_deg, ts, cw);
  chassis.pid_wait();

  chassis.pid_drive_set(15.5_in, ds, true);
  chassis.pid_wait();

  move_cascade_timed(-90,250);
  claw.set(true);
  chassis.pid_drive_set(-15.5_in, ds, true);
  move_cascade_timed(-90,150);
  chassis.pid_wait();

  chassis.pid_turn_set(135_deg, ts, ccw);
  chassis.pid_wait();
  
  chassis.pid_drive_set(25.5_in, 40, true);
  pros::delay(1900);
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127,700);
  chassis.pid_drive_set(9.5_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(-90_deg, ts, cw);
  chassis.pid_wait();

  chassis.pid_drive_set(16_in, ds, true);
  chassis.pid_wait();

  move_cascade_timed(-70,170);
  claw.set(true);
  chassis.pid_drive_set(-30_in, ds, true);
  move_cascade_timed(-90, 400);
  chassis.pid_wait();
  cascade1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  cascade2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  cascade3.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  chassis.pid_wait();
}

void just_toggle()
{
  chassis.odom_pose_set({0_in, 0_in, 0_deg});
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();

  cascade1.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascade2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascade3.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

  claw.set(false);

  chassis.drive_mode_set(ez::DISABLE);
  chassis.drive_set(-25, -25);
  toggler.tare_position();
  uint32_t toggleTime = pros::millis();
  const uint32_t TimeCeilToggle = 2500; 
  toggler.move_relative(5000, 127);  
  while (toggler.get_position() < 1270)
   {
    if (pros::millis() - toggleTime > TimeCeilToggle) 
    {
      break; 
    }
    pros::delay(10);
  }
  
  toggler.move(0);
  chassis.drive_set(0, 0);

  move_cascade_timed(127,550);        
  chassis.pid_odom_set(10_in, ds, true);
  chassis.pid_wait();
}

// Skills autonomous routine
void Skills_blue()
{
  chassis.odom_pose_set({0_in, 0_in, 0_deg});
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();

  cascade1.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascade2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascade3.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

  claw.set(false);

  chassis.drive_mode_set(ez::DISABLE);
  chassis.drive_set(-25, -25);
  toggler.tare_position();
  uint32_t toggleTime = pros::millis();
  const uint32_t TimeCeilToggle = 2500; 
  toggler.move_relative(5000, 127);  
  while (toggler.get_position() < 1270)
   {
    if (pros::millis() - toggleTime > TimeCeilToggle) 
    {
      break; 
    }
    pros::delay(10);
  }
  
  toggler.move(0);
  chassis.drive_set(0, 0);

  move_cascade_timed(127,550);        
  chassis.pid_odom_set(16.4_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(90_deg, ts, cw);
  chassis.pid_wait();

  chassis.pid_odom_set(8.5_in, ds, true);
  chassis.pid_wait();

  move_cascade_timed(-127,300);
  claw.set(true);                         //preload
  chassis.pid_wait();

  chassis.pid_odom_set(-16_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, ts, ccw);
  chassis.pid_wait();

  chassis.pid_odom_set(22_in, ds, true);
  chassis.pid_wait();

  chassis.pid_odom_set(6_in, 30);       
  pros::delay(500);     //280           //first pin pickup
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127,750);
  chassis.pid_odom_set(7.5_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(180_deg, ts, cw);
  chassis.pid_wait();

  chassis.pid_odom_set(17_in, ds, true);  //16
  chassis.pid_wait();

  move_cascade_timed(-90,300);
  claw.set(true);
  chassis.pid_wait();

  chassis.pid_odom_set(-14.5_in, ds, true);           //-15.5, backing up part
  
  move_cascade_timed(-90,180);
  chassis.pid_wait();

  chassis.pid_turn_set(135_deg, ts, ccw);
  chassis.pid_wait();

  chassis.pid_odom_set(22_in, ds, true);
  chassis.pid_wait();

  chassis.pid_odom_set(4_in, 30);       
  pros::delay(320);                               //second pin pickup
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127,1100);                    //second pin lift
  chassis.pid_odom_set(7.5_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(-90_deg, ts, cw);
  chassis.pid_wait();

  chassis.pid_odom_set(17_in, ds, true);
  chassis.pid_wait();

  move_cascade_timed(-70,400);
  claw.set(true);
  chassis.pid_wait();

  chassis.pid_odom_set(-15_in, ds, true);
  move_cascade_timed(-90, 400);
  chassis.pid_wait();

  chassis.pid_turn_set(-225_deg, ts, ccw);
  chassis.pid_wait();

  chassis.pid_odom_set(-55_in, ds, true);
  chassis.pid_wait();

  cascade1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  cascade2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  cascade3.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  chassis.pid_wait();


}

void Skills_red()
{
  chassis.odom_pose_set({0_in, 0_in, 0_deg});
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();

  cascade1.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascade2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascade3.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

  claw.set(false);

  chassis.drive_mode_set(ez::DISABLE);
  chassis.drive_set(-25, -25);
  toggler.tare_position();
  uint32_t toggleTime = pros::millis();
  const uint32_t TimeCeilToggle = 2500; 
  toggler.move_relative(5000, 127);  
  while (toggler.get_position() < 1270)
   {
    if (pros::millis() - toggleTime > TimeCeilToggle) 
    {
      break; 
    }
    pros::delay(10);
  }
  
  toggler.move(0);
  chassis.drive_set(0, 0);

  move_cascade_timed(127,400);          //preload lift
  chassis.pid_odom_set(16.4_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(90_deg, ts, cw);
  chassis.pid_wait();

  chassis.pid_odom_set(8.5_in, ds, true);
  chassis.pid_wait();

  move_cascade_timed(-90,300);
  claw.set(true);                         //preload
  chassis.pid_wait();

  chassis.pid_odom_set(-16_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, ts, ccw);
  chassis.pid_wait();

  chassis.pid_odom_set(22_in, ds, true);
  chassis.pid_wait();

  chassis.pid_odom_set(6_in, 30);       
  pros::delay(470);     //280           //first pin pickup
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127,500);          //first pin lift
  chassis.pid_odom_set(7.5_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(180_deg, ts, cw);
  chassis.pid_wait();

  chassis.pid_odom_set(17_in, ds, true);  //16
  chassis.pid_wait();

  move_cascade_timed(-90,300);
  claw.set(true);
  chassis.pid_wait();

  chassis.pid_odom_set(-15.5_in, ds, true);           //-15.5, backing up part
  
  move_cascade_timed(-90,180);
  chassis.pid_wait();

  chassis.pid_turn_set(135_deg, ts, ccw);
  chassis.pid_wait();

  chassis.pid_odom_set(22_in, ds, true);
  chassis.pid_wait();

  chassis.pid_odom_set(5_in, 30);       
  pros::delay(400);                               //second pin pickup
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127,1000);                    //second pin lift
  chassis.pid_odom_set(7.5_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(-90_deg, ts, cw);
  chassis.pid_wait();

  chassis.pid_odom_set(17_in, ds, true);
  chassis.pid_wait();

  move_cascade_timed(-70,400);
  claw.set(true);
  chassis.pid_wait();

  chassis.pid_odom_set(-15_in, ds, true);
  move_cascade_timed(-90, 400);
  chassis.pid_wait();

  chassis.pid_turn_set(-225_deg, ts, ccw);
  chassis.pid_wait();

  chassis.pid_odom_set(-55_in, ds, true);
  chassis.pid_wait();

  cascade1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  cascade2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  cascade3.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  chassis.pid_wait();

}

// Testing1 odometry movement routine
void odom_color_teamwork()
{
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

  chassis.odom_pose_set({0_in, 0_in, 0_deg});

  move_cascade_timed(127, 300);
  chassis.pid_odom_set(16.4_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(90_deg, ts, cw);
  chassis.pid_wait();
  chassis.pid_odom_set(8.5_in, ds, true);
  chassis.pid_wait();

  move_cascade_timed(-90, 300);
  claw.set(true);
  move_cascade_timed(-90, 100);
  chassis.pid_odom_set(-15_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, ts, ccw);
  chassis.pid_wait();
  chassis.pid_odom_set({{10.82_in, 33.72_in}, fwd, 40}, true);
  pros::delay(1900);
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127, 500);
  chassis.pid_odom_set(8.6_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(180_deg, ts, cw);
  chassis.pid_wait();
  chassis.pid_odom_set(15.5_in, ds, true);
  chassis.pid_wait();

  move_cascade_timed(-90, 250);
  claw.set(true);
  chassis.pid_odom_set(-15.5_in, ds, true);
  move_cascade_timed(-90, 150);
  chassis.pid_wait();

  chassis.pid_turn_set(135_deg, ts, ccw);
  chassis.pid_wait();
  chassis.pid_odom_set({{34.93_in, 21.77_in}, fwd, 40}, true);
  pros::delay(1900);
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127, 700);
  chassis.pid_odom_set(9.5_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(-90_deg, ts, cw);
  chassis.pid_wait();
  chassis.pid_odom_set(16_in, ds, true);
  chassis.pid_wait();

  move_cascade_timed(-70, 170);
  claw.set(true);
  chassis.pid_odom_set(-30_in, ds, true);
  move_cascade_timed(-90, 400);
  chassis.pid_wait();

  cascade1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  cascade2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  cascade3.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
}

// Non-color autonomous routine
void non_color_odom_one_pin()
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

  chassis.pid_turn_set(-90_deg, ts, ccw);
  chassis.pid_wait(); 

  chassis.pid_odom_set({{-8.5_in, 16.4_in}, fwd, ds});
  chassis.pid_wait();

  move_cascade_timed(-90, 300);
  claw.set(true);
  chassis.pid_odom_set({{7.64_in, 16.4_in}, rev, ds});
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, ts, cw);
  chassis.pid_wait();

  /** 
  chassis.pid_odom_set({{7.64_in, 30.84_in}, fwd, 40});
  pros::delay(1400);
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127,400);
  chassis.pid_odom_set({{7.64_in, 16.4_in}, rev, ds});
  chassis.pid_wait();

  chassis.pid_turn_set(-90_deg, ts, ccw);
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
  */
  chassis.pid_odom_set({{7.64_in, 0_in}, rev, ds});
  cascade1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  cascade2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  cascade3.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  chassis.pid_wait();
}

// color odom school field pid only
void color_odom_less_route()            
{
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

  move_cascade_timed(127,300);
  chassis.pid_drive_set(17_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(90_deg, ts, cw);
  chassis.pid_wait();

  chassis.pid_drive_set(9_in, ds, true);
  chassis.pid_wait();

  move_cascade_timed(-90,300);
  claw.set(true);
  move_cascade_timed(-90,100);
  chassis.pid_drive_set(-17_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, ts, ccw);
  chassis.pid_wait();

  chassis.pid_drive_set(18_in, ds, true);                             //24.5
  chassis.pid_wait();
  chassis.pid_drive_set(9.5_in, 40, true);
  pros::delay(1000);
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127,500);
  chassis.pid_drive_set(11_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(180_deg, ts, cw);
  chassis.pid_wait();

  chassis.pid_drive_set(17_in, ds, true);
  chassis.pid_wait();

  move_cascade_timed(-90,250);
  claw.set(true);
  chassis.pid_drive_set(-16_in, ds, true);
  move_cascade_timed(-90,150);
  chassis.pid_wait();

  /** 
  chassis.pid_turn_set(135_deg, ts, ccw);
  chassis.pid_wait();
  
  chassis.pid_drive_set(18_in, ds, true);                             //24.5
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(9_in, 50, true);
  pros::delay(1000);
  claw.set(false);
  chassis.pid_wait();

  move_cascade_timed(127,700);
  chassis.pid_drive_set(9.5_in, ds, true);
  chassis.pid_wait();

  chassis.pid_turn_set(-90_deg, ts, cw);
  chassis.pid_wait();

  chassis.pid_drive_set(16_in, ds, true);
  chassis.pid_wait();

  move_cascade_timed(-70,170);
  claw.set(true);
  chassis.pid_drive_set(-30_in, ds, true);
  move_cascade_timed(-90, 400);
  chassis.pid_wait();
  cascade1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  cascade2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  cascade3.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  chassis.pid_wait();
  /**
   * 
   */
}

// Attempts to drive backward to recover from interference
void tug(int attempts) {
  for (int i = 0; i < attempts - 1; i++) {
    printf("i - %i", i);
    chassis.pid_drive_set(-12_in, 127);
    chassis.pid_wait();

    if (chassis.interfered) {
      chassis.drive_sensor_reset();
      chassis.pid_drive_set(-2_in, 20);
      pros::delay(1000);
    }
    else {
      return;
    }
  }
}

void interfered_example()
 {
  chassis.odom_pose_set({0_in, 0_in, 0_deg});
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();

  move_cascade_timed(127, 550);
  chassis.pid_wait();
  
  }

// Demonstrates basic odometry drive PID movements
void odom_drive_example() {
  chassis.pid_odom_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
}

// Demonstrates pure pursuit movement through intermediate waypoints
void odom_pure_pursuit_example() {
  chassis.pid_odom_set({{{6_in, 10_in}, fwd, DRIVE_SPEED},
                        {{0_in, 20_in}, fwd, DRIVE_SPEED},
                        {{0_in, 30_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

// Demonstrates pure pursuit movement with wait_until_index synchronization
void odom_pure_pursuit_wait_until_example() {
  chassis.pid_odom_set({{{0_in, 24_in}, fwd, DRIVE_SPEED},
                        {{12_in, 24_in}, fwd, DRIVE_SPEED},
                        {{24_in, 24_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait_until_index(1);
  chassis.pid_wait();
}

// Demonstrates boomerang odometry movement to a target pose and back
void odom_boomerang_example() {
  chassis.pid_odom_set({{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

// Demonstrates boomerang injected pure pursuit odometry movement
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

// Turns the robot repeatedly to calculate tracking wheel offsets from the tracking center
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

// Calibrates front, left, back, and right distance sensor offsets and lateral positions
void measure_distance_offsets() {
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
    chassis.pid_turn_set(cals[i].face_heading, 65, ez::shortest);
    chassis.pid_wait();
    pros::delay(250);

    double d_straight = avg_sensor_in(*cals[i].sensor);
    cals[i].raw_in = d_straight;
    double true_wall_y = WALL_DIST_IN - chassis.odom_y_get();
    if (d_straight > 0.0) {
      cals[i].offset = true_wall_y - d_straight;
    }

    chassis.pid_turn_set(util::wrap_angle(cals[i].face_heading + TEST_ANGLE_DEG), 65, ez::shortest);
    chassis.pid_wait();
    pros::delay(250);
    double d_cw = avg_sensor_in(*cals[i].sensor);
    double y_cw = chassis.odom_y_get();
    double a_cw = util::to_rad(std::fabs(util::wrap_angle(chassis.odom_theta_get() - cals[i].face_heading)));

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

// Tests UKF localization position drift across +/-20 degree rotations
void test_ukf_localization() {
  chassis.odom_theta_set(0_deg);

  chassis.set_alignment(FIELD_CENTERED);
  localizer.start_task();
  localizer.update();
  pros::delay(500);

  ez::pose start = chassis.getPose();
  printf("\n=== UKF SPIN TEST ===\n");
  printf("Start (0 deg)  -> X: %.2f in | Y: %.2f in | Theta: %.2f deg\n", start.x, start.y, start.theta);

  chassis.pid_turn_set(20_deg, 55, ez::shortest);
  chassis.pid_wait();
  pros::delay(500);
  ez::pose cw = chassis.getPose();
  printf("Turn (+20 deg) -> X: %.2f in | Y: %.2f in | Theta: %.2f deg\n", cw.x, cw.y, cw.theta);

  chassis.pid_turn_set(-20_deg, 55, ez::shortest);
  chassis.pid_wait();
  pros::delay(500);
  ez::pose ccw = chassis.getPose();
  printf("Turn (-20 deg) -> X: %.2f in | Y: %.2f in | Theta: %.2f deg\n", ccw.x, ccw.y, ccw.theta);

  chassis.pid_turn_set(0_deg, 55, ez::shortest);
  chassis.pid_wait();
  pros::delay(500);
  ez::pose end = chassis.getPose();
  printf("End   (0 deg)  -> X: %.2f in | Y: %.2f in | Theta: %.2f deg\n", end.x, end.y, end.theta);

  double max_dx = std::max({std::fabs(cw.x - start.x), std::fabs(ccw.x - start.x), std::fabs(end.x - start.x)});
  double max_dy = std::max({std::fabs(cw.y - start.y), std::fabs(ccw.y - start.y), std::fabs(end.y - start.y)});
  printf("Max Drift      -> dX: %.2f in | dY: %.2f in\n=====================\n", max_dx, max_dy);

  ez::screen_print("Start: " + util::to_string_with_precision(start.x) + ", " + util::to_string_with_precision(start.y), 3);
  ez::screen_print("+20d:  " + util::to_string_with_precision(cw.x) + ", " + util::to_string_with_precision(cw.y), 4);
  ez::screen_print("-20d:  " + util::to_string_with_precision(ccw.x) + ", " + util::to_string_with_precision(ccw.y), 5);
  ez::screen_print("Drift: dX=" + util::to_string_with_precision(max_dx) + " dY=" + util::to_string_with_precision(max_dy), 6);
}