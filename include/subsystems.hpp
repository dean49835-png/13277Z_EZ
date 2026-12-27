#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"
#include "driftprofile.hpp"

extern DriftChassis chassis;

// Your motors, sensors, etc. should go here.  Below are examples

inline pros::Motor cascade1(1);
inline pros::Motor cascade3(19);

inline pros::Motor cascade2(-17);

inline pros::Motor toggler(-11);

inline ez::Piston claw('H', false);         //when flase, starting position is that the claw is closed


// inline pros::Motor intake(1);
// inline pros::adi::DigitalIn limit_switch('A');