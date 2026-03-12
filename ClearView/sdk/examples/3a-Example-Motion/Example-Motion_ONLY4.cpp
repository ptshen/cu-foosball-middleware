#include <stdio.h>
#include <string>
#include <iostream>
#include "pubSysCls.h"

using namespace sFnd;

// Motion parameters
#define MOTOR1TO4_ACC_LIM_RPM_PER_SEC  1200
#define VEL_LIM_RPM                    1000
#define TIME_TILL_TIMEOUT              30000

#define MOTOR1TO4_MOVES                2

// Distances for individual motors 1–4
#define MOTOR1_DISTANCE                16000
#define MOTOR2_DISTANCE                25000
#define MOTOR3_DISTANCE                9000
#define MOTOR4_DISTANCE                20000

void msgUser(const char* msg) {
    std::cout << msg;
    getchar();
}

void enableNode(INode& node, SysManager* mgr, size_t nodeIndex) {
    node.EnableReq(false);
    mgr->Delay(200);

    node.Status.AlertsClear();
    node.Motion.NodeStopClear();
    node.EnableReq(true);

    double timeout = mgr->TimeStampMsec() + TIME_TILL_TIMEOUT;
    while (!node.Motion.IsReady()) {
        if (mgr->TimeStampMsec() > timeout) {
            printf("Timeout enabling Node %zu\n", nodeIndex);
            throw std::runtime_error("Enable timeout");
        }
    }

    printf("Node %zu enabled. Homing skipped.\n", nodeIndex);
}

int main(int argc, char* argv[]) {
    msgUser("Starting 4-motor simultaneous motion test. Press Enter to continue.\n");

    std::vector<std::string> comHubPorts;
    SysManager* myMgr = SysManager::Instance();

    try {
        SysManager::FindComHubPorts(comHubPorts);
        if (comHubPorts.empty()) {
            printf("No SC Hubs found.\n");
            return -1;
        }

        for (size_t i = 0; i < comHubPorts.size(); ++i)
            myMgr->ComHubPort(i, comHubPorts[i].c_str());

        myMgr->PortsOpen(comHubPorts.size());

        IPort& myPort = myMgr->Ports(0);
        printf("Port[0]: state=%d, nodes=%d\n", myPort.OpenState(), myPort.NodeCount());

        if (myPort.NodeCount() < 4) {
            printf("Need at least 4 motors connected.\n");
            return -2;
        }

        // Enable only Motors 1–4
        for (size_t i = 0; i < 4; ++i) {
            enableNode(myPort.Nodes(i), myMgr, i);
        }

        // Distances array for motors 1–4
        int32_t motorDistances[4] = {
            MOTOR1_DISTANCE,
            MOTOR2_DISTANCE,
            MOTOR3_DISTANCE,
            MOTOR4_DISTANCE
        };

        // ----------------------------------------
        // Motors 1–4: Move simultaneously
        // ----------------------------------------
        for (int j = 0; j < MOTOR1TO4_MOVES; ++j) {
            printf("\n--- Starting move %d for all motors ---\n", j + 1);

            // Start all motors
            for (size_t i = 0; i < 4; ++i) {
                INode& motor = myPort.Nodes(i);
                motor.AccUnit(INode::RPM_PER_SEC);
                motor.VelUnit(INode::RPM);
                motor.Motion.AccLimit = MOTOR1TO4_ACC_LIM_RPM_PER_SEC;
                motor.Motion.VelLimit = VEL_LIM_RPM;

                int32_t move = (j % 2 == 0) ? motorDistances[i] : -motorDistances[i];
                printf("Motor %zu starting move %d counts (move %d)\n", i + 1, move, j + 1);
                motor.Motion.MovePosnStart(move);
            }

            // Wait for all to finish
            bool allDone = false;
            double timeout = myMgr->TimeStampMsec() + TIME_TILL_TIMEOUT;

            while (!allDone) {
                allDone = true;
                for (size_t i = 0; i < 4; ++i) {
                    if (!myPort.Nodes(i).Motion.MoveIsDone()) {
                        allDone = false;
                        break;
                    }
                }
                if (myMgr->TimeStampMsec() > timeout) {
                    printf("Timeout: not all motors finished move %d\n", j + 1);
                    return -3;
                }
            }

            printf("--- All motors completed move %d ---\n", j + 1);
        }

        // ----------------------------------------
        // Disable all motors (only 1–4 used)
        // ----------------------------------------
        for (size_t i = 0; i < 4; ++i)
            myPort.Nodes(i).EnableReq(false);

        myMgr->PortsClose();
        msgUser("All operations completed. Press Enter to exit.\n");
    }
    catch (mnErr& err) {
        printf("Motion Error: addr=%d, code=0x%08x\nmsg=%s\n", err.TheAddr, err.ErrorCode, err.ErrorMsg);
    }
    catch (std::exception& e) {
        printf("Exception: %s\n", e.what());
    }

    return 0;
}
