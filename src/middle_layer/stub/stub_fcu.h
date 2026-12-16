/**
 * @file stub_fcu.h
 * @author Alvin Lee (nitron532)
 * @date 2026-12-15
 * @brief Declares the StubFCU class for MAVLink communication testing.
 *
 * Provides fake IMU readings that are transmitted in MAVLink over TCP.
 */

#include MAVLINK_HEADER
#include <iostream>

class StubFCU{
    public:
        StubFCU(int p);

    private:
        int port;


};