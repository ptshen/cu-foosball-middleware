#include <stdio.h>
#include <string>
#include <iostream>
#include "pubSysCls.h"

using namespace sFnd;

#define CHANGE_NUMBER_SPACE 2000    // Position offset after homing (counts)
#define TIME_TILL_TIMEOUT 10000     // Timeout for homing and enabling (ms)

void msgUser(const char* msg) {
    std::cout << msg;
    getchar();
}

int main() {
    msgUser("Homing Motor 1 (Node 0). Press Enter to continue.");

    std::vector<std::string> comHubPorts;
    SysManager* myMgr = SysManager::Instance();

    try {
        SysManager::FindComHubPorts(comHubPorts);
        printf("Found %zu SC Hubs\n", comHubPorts.size());

        if (comHubPorts.empty()) {
            printf("No SC Hub ports found.\n");
            msgUser("Press Enter to exit.");
            return -1;
        }

        // Open first available port
        myMgr->ComHubPort(0, comHubPorts[0].c_str());
        myMgr->PortsOpen(1);

        IPort& myPort = myMgr->Ports(0);

        if (myPort.NodeCount() < 1) {
            printf("No nodes found on port.\n");
            msgUser("Press Enter to exit.");
            return -2;
        }

        INode& motor1 = myPort.Nodes(0);

        printf("Node[0] info:\n");
        printf("  UserID: %s\n", motor1.Info.UserID.Value());
        printf("  Firmware Version: %s\n", motor1.Info.FirmwareVersion.Value());
        printf("  Serial Number: %d\n", motor1.Info.SerialNumber.Value());
        printf("  Model: %s\n", motor1.Info.Model.Value());

        // Enable motor
        motor1.EnableReq(false);
        myMgr->Delay(200);
        motor1.Status.AlertsClear();
        motor1.Motion.NodeStopClear();
        motor1.EnableReq(true);

        double timeout = myMgr->TimeStampMsec() + TIME_TILL_TIMEOUT;
        while (!motor1.Motion.IsReady()) {
            if (myMgr->TimeStampMsec() > timeout) {
                printf("Timeout waiting for Motor 1 to enable.\n");
                msgUser("Press Enter to exit.");
                return -3;
            }
        }
        printf("Motor 1 enabled.\n");

        // Check homing setup
        if (!motor1.Motion.Homing.HomingValid()) {
            printf("Homing not configured for Motor 1 in ClearView. Cannot home.\n");
            msgUser("Press Enter to exit.");
            return -4;
        }

        // Force homing
        if (motor1.Motion.Homing.WasHomed()) {
            printf("Motor 1 was already homed. Re-homing...\n");
        }
        else {
            printf("Motor 1 not homed. Homing now...\n");
        }

        motor1.Motion.Homing.Initiate();

        timeout = myMgr->TimeStampMsec() + TIME_TILL_TIMEOUT;
        while (!motor1.Motion.Homing.WasHomed()) {
            if (myMgr->TimeStampMsec() > timeout) {
                printf("Timeout waiting for Motor 1 to home.\n");
                msgUser("Press Enter to exit.");
                return -5;
            }
            myMgr->Delay(1);
        }

        motor1.Motion.PosnMeasured.Refresh();
        printf("Motor 1 homed successfully. Position: %.0f\n", motor1.Motion.PosnMeasured.Value());

        // Adjust position reference after homing
        printf("Adjusting position by %d counts.\n", CHANGE_NUMBER_SPACE);
        motor1.Motion.AddToPosition(CHANGE_NUMBER_SPACE);

        motor1.Motion.PosnMeasured.Refresh();
        printf("Position after adjustment: %.0f\n", motor1.Motion.PosnMeasured.Value());

        motor1.Motion.Homing.SignalComplete();
        printf("Soft limits reactivated.\n");

        // Disable motor before exit
        printf("Disabling Motor 1.\n");
        motor1.EnableReq(false);

        // Close port
        myMgr->PortsClose();

        msgUser("Homing procedure completed. Press Enter to exit.");
    }
    catch (mnErr& err) {
        printf("Motion Error: addr=%d, code=0x%08x\nmsg=%s\n", err.TheAddr, err.ErrorCode, err.ErrorMsg);
        msgUser("Press Enter to exit.");
        return -10;
    }
    catch (std::exception& e) {
        printf("Exception: %s\n", e.what());
        msgUser("Press Enter to exit.");
        return -11;
    }

    return 0;
}
