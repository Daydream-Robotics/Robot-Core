#pragma once

#include "config/constants/robotSelect.hpp"

// the #else of each ROBOT_15IN block holds the 24 in bot's values, not tuned yet: the 15 in bot's values unless noted, so their comments describe the 15 in bot's measurements

/* - - - - - - - - - - - - - - [PIDS] - - - - - - - - - - - - - - */

#if defined(ROBOT_15IN)
constexpr double DISTANCE_KP = 4.25;
constexpr double DISTANCE_KI = 0.0; 
constexpr double DISTANCE_KD = 0.0; 
constexpr double DISTANCE_KI_THRESHOLD = 1.0;

constexpr double HEADING_KP = 0.01; 
constexpr double HEADING_KI = 0.0;
constexpr double HEADING_KD = 0.0;  
constexpr double HEADING_KI_THRESHOLD = 0.0;

constexpr double TURN_KP = 1.2; 
constexpr double TURN_KI = 0.01; 
constexpr double TURN_KD = 0.001; 
constexpr double TURN_KI_THRESHOLD = 15.0;
#else
constexpr double DISTANCE_KP = 4.25;
constexpr double DISTANCE_KI = 0.0;
constexpr double DISTANCE_KD = 0.0;
constexpr double DISTANCE_KI_THRESHOLD = 1.0;

constexpr double HEADING_KP = 0.01;
constexpr double HEADING_KI = 0.0;
constexpr double HEADING_KD = 0.0;
constexpr double HEADING_KI_THRESHOLD = 0.0;

constexpr double TURN_KP = 1.2;
constexpr double TURN_KI = 0.01;
constexpr double TURN_KD = 0.001;
constexpr double TURN_KI_THRESHOLD = 15.0;
#endif

/* - - - - - - - - - - - - - - [Motion Controllers] - - - - - - - - - - - - - - */
constexpr double END_TOLERANCE = 0.5;
