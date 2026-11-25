#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct PpfMmsBridge PpfMmsBridge;

enum {
    PPF_MMS_STATUS_OK = 0,
    PPF_MMS_STATUS_INVALID_ARGUMENT = 1,
    PPF_MMS_STATUS_PANIC = 2,
    PPF_MMS_STATUS_STEP_ERROR = 3
};

enum {
    PPF_MMS_INPUT_POSITION = 1u << 0,
    PPF_MMS_INPUT_VELOCITY = 1u << 1,
    PPF_MMS_INPUT_FORCE = 1u << 2
};

typedef struct {
    float position[3];
    float linear_velocity[3];
    float angular_velocity[3];
} PpfMmsBodyDesc;

typedef struct {
    uint32_t index;
    uint32_t flags;
    float position[3];
    float linear_velocity[3];
    float force[3];
} PpfMmsBodyInput;

typedef struct {
    uint32_t body_count;
    const PpfMmsBodyInput* inputs;
    float dt;
} PpfMmsStepInput;

typedef struct {
    float position[3];
    float quaternion[4];
    float linear_velocity[3];
    float angular_velocity[3];
    uint32_t contacts;
} PpfMmsBodyOutput;

typedef struct {
    uint32_t body_count;
    PpfMmsBodyOutput* outputs;
    uint32_t frame;
    int32_t status;
} PpfMmsStepOutput;

int32_t ppf_mms_create(const PpfMmsBodyDesc* descs, uint32_t count, PpfMmsBridge** out);
int32_t ppf_mms_step(PpfMmsBridge* bridge, const PpfMmsStepInput* input, PpfMmsStepOutput* output);
void ppf_mms_destroy(PpfMmsBridge* bridge);
const char* ppf_mms_last_error(void);
uint32_t ppf_mms_error_copy(char* buffer, uint32_t capacity);

#ifdef __cplusplus
}
#endif
