#define _GNU_SOURCE

#include "contact_coupling.h"

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

/* Exact, hash-locked URSim 5.25.2 addresses and RealRobotDeviceSim layout. */
#define TARGET_RETURN_ADDRESS 0x08689777u
#define REAL_ROBOT_DEVICE_SIM_VPTR 0x0a22d790u
#define ACTUAL_POSITION_OFFSET 0x1d8u
#define ACTUAL_VELOCITY_OFFSET 0x220u
#define MEASURED_CURRENT_OFFSET 0x520u

static struct contact_coupling_state *shared_state;
static int mapping_attempted;

static struct contact_coupling_state *map_state(void) {
    if (shared_state != NULL || mapping_attempted) {
        return shared_state;
    }
    mapping_attempted = 1;
    int fd = open(CONTACT_COUPLING_FILE, O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        return NULL;
    }
    void *mapping = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (mapping == MAP_FAILED) {
        return NULL;
    }
    shared_state = (struct contact_coupling_state *)mapping;
    shared_state->hook_status = 1u;
    return shared_state;
}

static double wrapped_angle(double value) {
    const double tau = 6.2831853071795864769;
    while (value < 0.0) {
        value += tau;
    }
    while (value >= tau) {
        value -= tau;
    }
    return value;
}

__attribute__((visibility("hidden")))
int contact_clock_gettime(clockid_t clock_id, struct timespec *timestamp,
                          void *device, uintptr_t return_address) {
    int result = (int)syscall(SYS_clock_gettime, clock_id, timestamp);
    if (result != 0 || return_address != TARGET_RETURN_ADDRESS || device == NULL) {
        return result;
    }
    if (*(const uint32_t *)device != REAL_ROBOT_DEVICE_SIM_VPTR) {
        return result;
    }

    struct contact_coupling_state *state = map_state();
    if (state == NULL || state->magic != CONTACT_COUPLING_MAGIC ||
        state->version != CONTACT_COUPLING_VERSION) {
        return result;
    }

    uint32_t sequence_before = state->sequence;
    if ((sequence_before & 1u) != 0u) {
        return result;
    }
    __sync_synchronize();
    uint32_t flags = state->flags;
    uint64_t heartbeat_ns = state->heartbeat_ns;
    double position[6];
    double velocity[6];
    double current[6];
    for (int joint = 0; joint < 6; ++joint) {
        position[joint] = state->position_offset[joint];
        velocity[joint] = state->velocity_offset[joint];
        current[joint] = state->current_offset[joint];
    }
    __sync_synchronize();
    if (sequence_before != state->sequence) {
        return result;
    }

    uint64_t now_ns = (uint64_t)timestamp->tv_sec * 1000000000ull +
                      (uint64_t)timestamp->tv_nsec;
    if ((flags & CONTACT_COUPLING_ARMED) == 0u || now_ns < heartbeat_ns ||
        now_ns - heartbeat_ns > CONTACT_COUPLING_STALE_NS) {
        state->hook_status = 1u;
        return result;
    }

    double *actual_position = (double *)((uint8_t *)device + ACTUAL_POSITION_OFFSET);
    double *actual_velocity = (double *)((uint8_t *)device + ACTUAL_VELOCITY_OFFSET);
    double *measured_current = (double *)((uint8_t *)device + MEASURED_CURRENT_OFFSET);
    state->device_address = (uint32_t)(uintptr_t)device;
    state->applied_sequence = sequence_before;
    for (int joint = 0; joint < 6; ++joint) {
        state->current_before[joint] = measured_current[joint];
        state->position_before[joint] = actual_position[joint];
        actual_position[joint] = wrapped_angle(actual_position[joint] + position[joint]);
        actual_velocity[joint] += velocity[joint];
        measured_current[joint] += current[joint];
        state->current_after[joint] = measured_current[joint];
        state->position_after[joint] = actual_position[joint];
    }
    state->applied_cycles += 1u;
    state->hook_status = (flags & CONTACT_COUPLING_CONTACT) != 0u ? 3u : 2u;
    return result;
}
