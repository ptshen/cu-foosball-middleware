#include <iostream>
#include <vector>
#include <conio.h>
#include <thread>
#include <chrono>
#include "pubSysCls.h"

using namespace sFnd;

#define MOTOR_ACC_LIM_RPM_PER_SEC 7500
#define MOTOR_VEL_LIM_RPM 400
#define TIME_TILL_TIMEOUT 30000

int main() {
    SysManager* myMgr = SysManager::Instance();
    std::vector<std::string> comHubPorts;
    SysManager::FindComHubPorts(comHubPorts);
    if (comHubPorts.empty()) {
        std::cerr << "No SC Hubs found.\n";
        return -1;
    }

    for (size_t i = 0; i < comHubPorts.size(); ++i)
        myMgr->ComHubPort(i, comHubPorts[i].c_str());
    myMgr->PortsOpen(comHubPorts.size());

    IPort& myPort = myMgr->Ports(0);

    // Enable all 8 motors
    for (int i = 0; i < 8; ++i) {
        myPort.Nodes(i).EnableReq(false);
        std::this_thread::sleep_for(std::chrono::milliseconds(200)); // replaced Delay
        myPort.Nodes(i).Status.AlertsClear();
        myPort.Nodes(i).Motion.NodeStopClear();
        myPort.Nodes(i).EnableReq(true);

        double timeout = myMgr->TimeStampMsec() + TIME_TILL_TIMEOUT;
        while (!myPort.Nodes(i).Motion.IsReady()) {
            if (myMgr->TimeStampMsec() > timeout) {
                std::cerr << "Timeout enabling motor " << i + 1 << "\n";
            }
        }
    }

    int selectedRod = 0; // 0-3
    int rotationStep = 50;
    int linearStep = 500;

    std::cout << "Foosball manual control started.\n";
    std::cout << "Select rod (1-4), arrow keys to move.\n";
    std::cout << "w/s: increase/decrease linear speed, a/d: increase/decrease rotation speed, q: quit\n";

    bool running = true;
    while (running) {
        if (_kbhit()) {
            int ch = _getch();

            // Arrow keys
            if (ch == 224) {
                int arrow = _getch();
                int rotMotor = selectedRod;      // 1-4 rotational
                int linMotor = selectedRod + 4;  // 5-8 linear

                switch (arrow) {
                case 72: // Up
                    myPort.Nodes(linMotor).Motion.MovePosnStart(linearStep);
                    break;
                case 80: // Down
                    myPort.Nodes(linMotor).Motion.MovePosnStart(-linearStep);
                    break;
                case 75: // Left
                    myPort.Nodes(rotMotor).Motion.MovePosnStart(rotationStep);
                    break;
                case 77: // Right
                    myPort.Nodes(rotMotor).Motion.MovePosnStart(-rotationStep);
                    break;
                }
            }
            else {
                // Rod selection
                if (ch >= '1' && ch <= '4') {
                    selectedRod = ch - '1';
                    std::cout << "Selected rod " << (selectedRod + 1) << "\n";
                }
                // Linear speed adjustment
                else if (ch == 'w') {
                    linearStep += 100;
                    std::cout << "Linear step increased to " << linearStep << "\n";
                }
                else if (ch == 's') {
                    if (linearStep > 100) linearStep -= 100;
                    std::cout << "Linear step decreased to " << linearStep << "\n";
                }
                // Rotational speed adjustment
                else if (ch == 'd') {
                    rotationStep += 10;
                    std::cout << "Rotation step increased to " << rotationStep << "\n";
                }
                else if (ch == 'a') {
                    if (rotationStep > 10) rotationStep -= 10;
                    std::cout << "Rotation step decreased to " << rotationStep << "\n";
                }
                else if (ch == 'q') {
                    running = false;
                }
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    // Disable motors
    for (int i = 0; i < 8; ++i) {
        myPort.Nodes(i).EnableReq(false);
    }
    myMgr->PortsClose();

    return 0;
}
