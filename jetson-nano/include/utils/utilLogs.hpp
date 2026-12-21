// motor
// - temp (all four levels): print motor group name and level to controller
// - Motor disconnects/reconnection: print motor group to controller and make brain screen orange
// - pros::motor_faults_e_t: 


// battery
// - capacity: yellow on 50% and orange on 25%

// rotation sensors:
// -disconnect/reconnects






// all important controller prints make the controller vibrate

// all errors are saved to util_logs.csv


class utilLogs {
    public:
        utilLogs();
        
        void logMotorTemp();
        void logMotorDisconnects();
        void logMotorFaults();

        void logBatteryCapacity();
        
        void logRotationSensorDisconnects();

    private:
};
