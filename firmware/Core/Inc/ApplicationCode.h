#ifndef INC_APPLICATIONCODE_H_
#define INC_APPLICATIONCODE_H_

#include "GameConfig.h"

// TODO remove these and use the config. I'm just defining these temporarily to get a demo working
#define LABYRINTH_MAX_CELLS (15U * 15U)            // maze is 15x15
#define LABYRINTH_MAX_HOLES (LABYRINTH_MAX_CELLS)  // any cell could be a hole

#define PIXELS_PER_MM 1.3333f  // For drawing physics objects to the LCD. Our lcd is 320*240, and our maze is 180*180
#define LABYRINTH_MAX_TILT_DEG (20.0f)
#define LABYRINTH_LOSS_TILT_DEG (90.0f)

typedef enum { GAME_MENU = 0, GAME_RUNNING = 1, GAME_WIN, GAME_LOSS } GameStatus_t;

/// @brief Floating point 2D vector for ball, hole, and waypoint physics
typedef struct {
    float x;  // mm
    float y;  // mm
} Vec2f;

/// @brief Drone state, including position and velocity
typedef struct {
    Vec2f position;      // mm
    Vec2f velocity;      // mm/s
    Vec2f acceleration;  // mm/s^2
    float energy_mj;     // mJ
    bool disruptor_active;
} Drone;

typedef struct {
    Vec2f position;  // mm
} Hole;

typedef struct {
    Vec2f position;  // mm
    bool reached;
} Waypoint;

typedef enum {
    MAZE_WALL_NORTH = (1U << 0),
    MAZE_WALL_SOUTH = (1U << 1),
    MAZE_WALL_EAST = (1U << 2),
    MAZE_WALL_WEST = (1U << 3),
} MazeWallMask_t;

typedef struct {
    uint16_t width_cells;
    uint16_t height_cells;
    uint16_t cell_size_mm;
    uint16_t wall_thickness_mm;
    bool initialized;

    uint8_t cell_walls[LABYRINTH_MAX_CELLS];
} MazeState;

/// @brief Shared game state, protected by mutex
typedef struct {
    Drone drone;  // pos, vel, acc (mm, mm/s, mm/s^2)
    Vec2f tilt_deg;

    GameStatus_t status;
    GameStatus_t last_run_result;
    uint32_t elapsed_time_ms;
    float score;

    MazeState maze;

    Hole holes[LABYRINTH_MAX_HOLES];  // array of holes in the maze
    uint16_t num_holes;               // current number of holes in the maze

    Waypoint waypoints[LABYRINTH_MAX_WAYPOINTS];  // array of waypoints in the maze
    uint16_t num_waypoints;                       // current number of waypoints in the maze
    uint16_t next_waypoint_index;
    uint16_t waypoints_reached;
} GameState;

void ApplicationInit(void);
void ApplicationInitTasks(void);

#endif /* INC_APPLICATIONCODE_H_ */
