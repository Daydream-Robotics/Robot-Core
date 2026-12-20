#include "main.h"

#include "config/subsystems.hpp"
#include "link/allianceSelector.hpp"
#include "link/nanoStatusScreen.hpp"
#include "tuning/tuningMenu.hpp"

void initialize() {
    pros::lcd::initialize();

    drivetrain.initialize();
    cascade.initialize();
    toggle.initialize();
    claw.initialize();

    // object handler setup
	// pros::Task frame_task(UpdateFrame_task_fn, (void*)"PROS_Task_Param", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "Vision Frame Update");
	printf("[MAIN] Initialize complete\n");

    // the brain keeps the drive until autonomous hands it to the Nano.
    // started after the last printf: over USB the link sends its frames on stdout
    nanoLink.setNanoControl(false);
    // if the link opens show the Nano's link, IMU and EKF status, otherwise show that it failed on the IMU status line
    if (nanoLink.start()) {
        nanoStatusScreen::start(nanoLink);
    }
    else {
        pros::lcd::print(NANO_STATUS_IMU_LCD_LINE, "Nano link failed to open");
    }

    // screen menu that arms a tuning routine for the Nano's next auton
    tuningMenu::initialize(nanoLink);
    // red or blue button for the Nano's auton, red until it's tapped
    allianceSelector::initialize(nanoLink);
}

void disabled() {
    drivetrain.stop();

    // an auton that just ended ran the armed routine, so the next one runs the paths
    tuningMenu::disarm();
}

void competition_initialize() {}

void autonomous() {
    // alliance button goes away
    allianceSelector::hide();
    // the Nano runs the paths: it reads STATE from the link and drives through COMMAND
    drivetrain.stop();
    // the drive brakes when the Nano stops it, the same mode as the link config's drive groups
    drivetrain.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    nanoLink.setNanoControl(true);
}

void opcontrol() {
    // alliance button goes away
    allianceSelector::hide();
    // the brain drives in driver control, so the link stops applying the Nano's commands
    nanoLink.setNanoControl(false);
    // the drive coasts
    drivetrain.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

    // an auton that just ended ran the armed routine, so the next one runs the paths
    tuningMenu::disarm();
    pros::Task drivetrainTask(
        [] { drivetrain.control(); },
        TASK_PRIORITY_DEFAULT + 4,
        TASK_STACK_DEPTH_DEFAULT,
        "Drivetrain");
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
