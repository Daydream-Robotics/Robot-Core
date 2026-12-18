#pragma once

// robot the constants are for, the build defines ROBOT_15IN or ROBOT_24IN, the 15 in bot if neither is defined
#if defined(ROBOT_15IN) && defined(ROBOT_24IN)
    #error "ROBOT_15IN and ROBOT_24IN are both defined, define one"
#endif
#if !defined(ROBOT_15IN) && !defined(ROBOT_24IN)
    #define ROBOT_15IN
#endif
