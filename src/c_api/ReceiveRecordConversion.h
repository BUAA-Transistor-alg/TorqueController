#pragma once

#include "tcs/c_api/RobotCommunicationC.h"
#include "tcs/communication/ImuDiagnostics.h"
#include "tcs/communication/McuDiagnostics.h"
#include "tcs/communication/McuDataPreprocessor.h"
#include <cstring>

namespace tcs::detail {

inline TcsImuReceiveRecord_C toCRecord(const ImuReceiveSample& sample) {
    TcsImuReceiveRecord_C result{};
    result.sample_id = sample.sample_id;
    result.received_at_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        sample.received_at.time_since_epoch()).count();
    std::memcpy(&result.packet, &sample.packet, sizeof(result.packet));
    std::memcpy(&result.mount_compensated, &sample.compensated_packet, sizeof(result.mount_compensated));
    return result;
}

inline TcsMcuReceiveRecord_C toCRecord(const McuReceiveSample& sample) {
    TcsMcuReceiveRecord_C result{};
    result.sample_id = sample.sample_id;
    result.received_at_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        sample.received_at.time_since_epoch()).count();
    std::memcpy(&result.packet, &sample.packet, sizeof(result.packet));
    McuDataPreprocessor preprocessor;
    const auto processed = preprocessor.processReceive(sample.packet);
    std::memcpy(&result.processed, &processed, sizeof(result.processed));
    return result;
}

} // namespace tcs::detail
