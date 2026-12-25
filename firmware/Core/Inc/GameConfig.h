/*
 * labyrinth_config.h
 */

#ifndef LABYRINTH_CONFIG_H
#define LABYRINTH_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

#define LABYRINTH_MAX_WAYPOINTS (4U)

typedef enum { PIN_AT_CENTER_DRONE = 0, PIN_AT_CENTER_MAZE = 1 } PinAtCenterMode_t;

typedef struct {
    uint16_t width_cells;
    uint16_t height_cells;
} MazeSizeConfig_t;

typedef struct {
    int32_t x_mm;
    int32_t y_mm;
} Waypoint_t;

typedef struct {
    int32_t gravity_kg_cm_per_s2;
    uint16_t update_frequency_hz;
    PinAtCenterMode_t pin_at_center;
    uint16_t angle_gain_per_1000;
} PhysicsConfig_t;

typedef struct {
    uint32_t max_time_ms;
    uint32_t power_mw;
    uint32_t min_activation_energy_mj;
} DisruptorConfig_t;

typedef struct {
    uint32_t max_energy_mj;
    uint32_t recharge_rate_mw;
} EnergyStoreConfig_t;

typedef struct {
    DisruptorConfig_t disruptor;
    EnergyStoreConfig_t energy_store;
    uint16_t diameter_mm;
} DroneConfig_t;

typedef struct {
    uint16_t wall_per_1000;
    uint16_t hole_per_1000;
} ObstacleProbabilityConfig_t;

typedef struct {
    uint16_t number;
    uint16_t diameter_mm;
    bool reuse;
    Waypoint_t locations[LABYRINTH_MAX_WAYPOINTS];
} WaypointsConfig_t;

typedef struct {
    uint32_t time_to_complete_ms;
    uint16_t cell_size_mm;
    MazeSizeConfig_t size;
    ObstacleProbabilityConfig_t obstacle_probability;
    uint16_t hole_diameter_mm;
    bool hard_edged;
    WaypointsConfig_t waypoints;
} MazeConfig_t;

typedef struct {
    PhysicsConfig_t physics;
    DroneConfig_t drone;
    MazeConfig_t maze;
} LabyrinthConfig_t;

static const LabyrinthConfig_t g_labyrinth_default_config = {
    .physics = {.gravity_kg_cm_per_s2 = 980, .update_frequency_hz = 50, .pin_at_center = PIN_AT_CENTER_DRONE, .angle_gain_per_1000 = 500},

    .drone = {.disruptor = {.max_time_ms = 1000, .power_mw = 10000, .min_activation_energy_mj = 6000},
              .energy_store = {.max_energy_mj = 15000, .recharge_rate_mw = 1000},
              .diameter_mm = 10},

    .maze = {.time_to_complete_ms = 30000,
             .cell_size_mm = 12,
             .size = {.width_cells = 15, .height_cells = 15},
             .obstacle_probability = {.wall_per_1000 = 100, .hole_per_1000 = 200},
             .hole_diameter_mm = 11,
             .hard_edged = true,
             .waypoints = {.number = 4, .diameter_mm = 90, .reuse = false, .locations = {{50, 50}, {130, 50}, {130, 130}, {50, 130}}}}};

#endif /* LABYRINTH_CONFIG_H */
