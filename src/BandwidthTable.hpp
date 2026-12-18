// IF bandwidth -> I/Q sample rate, from the EB500 manual table 6-45.
#pragma once

#include <cstddef>

namespace eb200 {

struct BandwidthEntry
{
    double bandwidth;  // Hz, as accepted by BAND
    double sampleRate; // Hz, I/Q rate in the IF stream; 0 = no streaming
    bool shortOnly;    // receiver forces 16-bit samples
};

// Ascending by bandwidth. 8.333 and 25 kHz are the ATC (aviation) channels.
static const BandwidthEntry BANDWIDTH_TABLE[] = {
    {100, 1e3, false},      {150, 1e3, false},      {300, 2e3, false},
    {600, 4e3, false},      {1000, 4e3, false},     {1500, 4e3, false},
    {2100, 8e3, false},     {2400, 8e3, false},     {2700, 8e3, false},
    {3100, 8e3, false},     {4000, 16e3, false},    {4800, 16e3, false},
    {6000, 16e3, false},    {8333, 32e3, false},    {9000, 32e3, false},
    {12000, 32e3, false},   {15000, 32e3, false},   {25000, 64e3, false},
    {30000, 64e3, false},   {50000, 128e3, false},  {75000, 128e3, false},
    {120000, 320e3, false}, {150000, 320e3, false}, {250000, 320e3, false},
    {300000, 640e3, false}, {500000, 640e3, false}, {800000, 1280e3, false},
    {1000000, 1280e3, false}, {1250000, 3200e3, true}, {1500000, 3200e3, true},
    {2000000, 3200e3, true},  {5000000, 6400e3, true}, {8000000, 12800e3, true},
    {10000000, 12800e3, true}, {12500000, 0, true},   {15000000, 0, true},
    {20000000, 0, true},
};
static const size_t BANDWIDTH_TABLE_SIZE = sizeof(BANDWIDTH_TABLE) / sizeof(BANDWIDTH_TABLE[0]);

} // namespace eb200
