#include "main.h"
#include "Configuration.hpp"
#include "Async.hpp"

double asyncDistError = -1; //CHANGE??
double asyncAngleError = -1;
int asyncBool = 0; // 0 is dist 1 is angle
int asyncFlag = 0; //1 means moveFunc ended, 0 means moveFunc in progress

// ASYNCFUNC CLASS CONSTRUCTOR

AsyncFunc::AsyncFunc(int function, int state, int condition){
    this->function = function;
    this->state = state;
    this->condition = condition;
}

std::vector<AsyncFunc> asyncQueue;

/*
fuction:       the piston/intake (all defines in config)
state:         the value (eg. 1,0,127)
condition:     the error needed to exit
*/
void addAsyncFunc (int function, double state, double condition){ 
    AsyncFunc temp(function, state, condition);
    asyncQueue.push_back(temp);
}

void executeAsyncFunc (int function, double state){
    switch(function){
        case INTAKE_ASYNC: //0
            l_intake_motor.move(state);
            r_intake_motor.move(state);
            break;

        case SLAPPER_ASYNC: //1
            l_slapper_motor.move(state);
            r_slapper_motor.move(state);
            break;

        case LEFT_WING_ASYNC: //2
            left_wing_piston.set_value(state);
            break;

        case RIGHT_WING_ASYNC: //3
            right_wing_piston.set_value(state);
            break;

        case SCOOPER_ASYNC: //4
            scooper_piston.set_value(state);
            break;

        case PTO_ASYNC: //5
            pto_piston.set_value(state);
            break;

        case LATCH_ASYNC: //6
            latch_piston.set_value(state);
            break;
    }
}

void async_fn(void* param){
    double error;   // always absolute valued
    while (true){
        if (asyncFlag == 1){
            for (int i = 0; i < asyncQueue.size(); i++){    // ensures that end conditions are still correct even if the target is not reached (timeout or human err)
                executeAsyncFunc(asyncQueue[i].function, asyncQueue[i].state);
            }
            asyncQueue.clear(); // Clears queue between movements
            asyncFlag = 0;  // sets for new func
        }
        if (asyncFlag == 0){
            
            if (asyncBool == 0) error = std::fabs(asyncDistError);
            else if (asyncBool == 1) error = std::fabs(asyncAngleError);

            for (int i = 0; i < asyncQueue.size(); i++){
                if (asyncQueue[i].condition > error){
                    executeAsyncFunc(asyncQueue[i].function, asyncQueue[i].state);
                }
            }
        }
        // std::cout << "error: " << error << "asyncQueue-size: " << asyncQueue.size() << ", asyncFlag: " << asyncFlag << std::endl;
        delay(10);
    }
}
