// Unit check of the proposed ImuState::UpdateData dropout handling (no hardware).
#include <iostream>
#include "ImuSensor.hpp"
using namespace sensor;
static SensorData Pkt(double w, double x, uint8_t cal) { SensorData d{}; d.quat[0]=w; d.quat[1]=x; d.calibration=cal; return d; }
int main() {
    int fails = 0; auto check = [&](bool ok, const char* what){ std::cout << (ok ? "PASS " : "FAIL ") << what << "\n"; fails += !ok; };
    ImuState a;
    a.UpdateData(Pkt(0.7071, 0.7071, 0x30), 1);                       // good reading, gyro 3
    bool r = a.UpdateData(Pkt(0, 0, 0), 2);                           // one zero packet (like the forearm today)
    check(!r && a.IsMissing(), "single zero packet: marked missing, no recalibration flag");
    auto q = a.GetNormalizedQuaternion();
    check(std::abs(q[0]-0.7071) < 1e-3 && std::abs(q[1]-0.7071) < 1e-3, "single zero packet: last good reading held");
    r = a.UpdateData(Pkt(0.7071, 0.7071, 0x30), 3);
    check(!r && !a.IsMissing() && !a.NeedsRecalibration(), "back after 1 packet: not missing, no flag");
    for (int i = 0; i < 6; ++i) a.UpdateData(Pkt(0, 0, 0), 4 + i);    // firmware path: zeroed after 5 failed reads
    check(a.IsMissing() && !a.NeedsRecalibration(), "6 zero packets: missing, flag waits for the IMU to return");
    r = a.UpdateData(Pkt(1, 0, 0x00), 20);                             // re-initialized IMU comes back, gyro 0
    check(r && a.NeedsRecalibration() && !a.IsMissing(), "returns after 6 zero packets: recalibration flag set once");
    r = a.UpdateData(Pkt(1, 0, 0x00), 21);
    check(!r && a.NeedsRecalibration(), "flag stays set, warning not repeated");
    a.ClearRecalibration();
    check(!a.NeedsRecalibration(), "ClearRecalibration clears it");
    ImuState b; b.UpdateData(Pkt(1, 0, 0x30), 1); r = b.UpdateData(Pkt(1, 0, 0x00), 2);
    check(r && b.NeedsRecalibration(), "gyro level 3 -> 0 without zero packets: recalibration flag");
    ImuState c; r = c.UpdateData(Pkt(1, 0, 0x00), 1);
    check(!r && !c.NeedsRecalibration(), "first packet after boot with gyro 0: no flag");
    return fails;
}
