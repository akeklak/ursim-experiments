#ifndef CONTACT_COUPLING_H
#define CONTACT_COUPLING_H

#include <stdint.h>

#define CONTACT_COUPLING_MAGIC 0x55524343u /* "URCC" */
#define CONTACT_COUPLING_VERSION 1u
#define CONTACT_COUPLING_ARMED 0x1u
#define CONTACT_COUPLING_CONTACT 0x2u
#define CONTACT_COUPLING_STALE_NS 100000000ull
#define CONTACT_COUPLING_FILE "/contact-coupling/state.bin"

/* Keep this byte-for-byte compatible with bridge/app/joint_dynamics.py. */
#pragma pack(push, 1)
struct contact_coupling_state {
    uint32_t magic;
    uint32_t version;
    volatile uint32_t sequence;
    uint32_t flags;
    uint64_t heartbeat_ns;
    volatile uint32_t applied_cycles;
    volatile uint32_t hook_status;
    double position_offset[6];
    double velocity_offset[6];
    double current_offset[6];
    double joint_torque[6];
    double tcp_wrench[6];
    volatile uint32_t device_address;
    volatile uint32_t applied_sequence;
    double current_before[6];
    double current_after[6];
    double position_before[6];
    double position_after[6];
};
#pragma pack(pop)

#endif
