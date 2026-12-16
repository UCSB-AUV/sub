/**
 * @file stub_fcu.cpp
 * @author Alvin Lee (nitron532)
 * @date 2026-12-15
 * @brief Implements the StubFCU class for MAVLink communication testing.
 *
 * Provides fake IMU readings that are transmitted in MAVLink over TCP.
 */

#include "stub_fcu.h"

StubFCU::StubFCU(int p){
    this->port = p;
    std::cout << "Hello world: " << this->port << std::endl;
}