#include "main.h"

#include "config/subsystems.hpp"

void initialize() {
    pros::lcd::initialize();

    drivetrain.initialize();
    pneumatics.initialize();
    cascade.initialize();
    toggle.initialize();
    claw.initialize();

    // object handler setup
	// pros::Task frame_task(UpdateFrame_task_fn, (void*)"PROS_Task_Param", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "Vision Frame Update");
	printf("[MAIN] Initialize complete\n");

    // the brain keeps the drive until autonomous hands it to the Nano.
    // started after the last printf: over USB the link sends its frames on stdout
    // nanoLink.setNanoControl(false);
    // if (!nanoLink.start()) {
    //     pros::lcd::print(3, "Nano link failed to open");
    // }
}

void disabled() {
    drivetrain.stop();
}

void competition_initialize() {}

void autonomous() {
    // the Nano runs the paths: it reads STATE from the link and drives through COMMAND
    drivetrain.stop();
    nanoLink.setNanoControl(true);
}

void opcontrol() {
    // the brain drives in driver control, so the link stops applying the Nano's commands
    nanoLink.setNanoControl(false);
    pros::Task drivetrainTask(
        [] { drivetrain.control(); },
        TASK_PRIORITY_DEFAULT + 4,
        TASK_STACK_DEPTH_DEFAULT,
        "Drivetrain");
    pros::Task pneumaticsTask(
        [] { pneumatics.control(); },
        TASK_PRIORITY_DEFAULT + 2,
        TASK_STACK_DEPTH_DEFAULT,
        "Pneumatics");
    pros::Task cascadeTask(
        [] { cascade.control(); },
        TASK_PRIORITY_DEFAULT + 2,
        TASK_STACK_DEPTH_DEFAULT,
        "Cascade");
    pros::Task toggleTask(
        [] { toggle.control(); },
        TASK_PRIORITY_DEFAULT + 2,
        TASK_STACK_DEPTH_DEFAULT,
        "Toggle");
    pros::Task clawTask(
        [] { claw.control(); },
        TASK_PRIORITY_DEFAULT + 2,
        TASK_STACK_DEPTH_DEFAULT,
        "Claw");

    while (!pros::competition::is_disabled() && !pros::competition::is_autonomous()) {
        pros::delay(300);
    }
}
