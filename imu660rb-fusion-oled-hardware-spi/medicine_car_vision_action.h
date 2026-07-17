#ifndef MEDICINE_CAR_VISION_ACTION_H
#define MEDICINE_CAR_VISION_ACTION_H

#include "medicine_car.h"

#include <stdbool.h>
#include <stdint.h>

/*
 * Converts repeated MaixCAM observations into one left/right junction action.
 *
 * The route controller arms this module only while the car is stopped before
 * a junction.  A decision is emitted once, after several matching packets,
 * and the module then disarms itself so a 10 Hz OCR heartbeat cannot trigger
 * the same turn repeatedly.
 */

#define MEDICINE_VISION_MIN_SCORE_MILLI       (600)
#define MEDICINE_VISION_CONFIRM_PACKETS       (3U)
#define MEDICINE_VISION_SAMPLE_TIMEOUT_MS      (500U)

typedef enum {
    MEDICINE_VISION_ACTION_NONE = 0,
    MEDICINE_VISION_ACTION_TURN_LEFT,
    MEDICINE_VISION_ACTION_TURN_RIGHT
} medicine_vision_action_t;

typedef struct {
    int32_t split_x;
    int32_t deadband_px;
    uint8_t target_room;
    medicine_vision_action_t candidate;
    uint8_t candidate_count;
    uint32_t last_valid_sample_ms;
    uint32_t decision_count;
    bool have_valid_sample;
    bool armed;
} medicine_vision_action_controller_t;

void medicine_vision_action_init(
    medicine_vision_action_controller_t *controller,
    int32_t split_x,
    int32_t deadband_px);

/* Returns false for an invalid target room and leaves the module disarmed. */
bool medicine_vision_action_arm(
    medicine_vision_action_controller_t *controller,
    uint8_t target_room);

void medicine_vision_action_cancel(
    medicine_vision_action_controller_t *controller);

medicine_vision_action_t medicine_vision_action_update(
    medicine_vision_action_controller_t *controller,
    const medicine_car_inputs_t *inputs);

bool medicine_vision_action_is_armed(
    const medicine_vision_action_controller_t *controller);

#endif /* MEDICINE_CAR_VISION_ACTION_H */
