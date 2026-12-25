#include "GameTask.h"

#include <math.h>

#include "GameConfig.h"
#include "Gyro_Driver.h"
#include "cmsis_os2.h"
#include "main.h"

/*
This file implements the game-state task and its helpers.
It generates mazes and holes, initializes each run, samples the gyroscope and USER button,
updates drone physics and disruptor energy, tracks waypoint progress and score, and moves the
game between menu, running, win, and loss states.

@roccoagain
*/

osThreadId_t gameTaskHandle;
const osThreadAttr_t gameTaskAttr = {
    .name = "GameTask",
    .stack_size = 1024 * 4,
    .priority = (osPriority_t)osPriorityNormal,
};

GameState shared_game_state;
osMutexId_t shared_game_state_mutex;

typedef enum {
    MAZE_DIR_NORTH = 0,
    MAZE_DIR_SOUTH,
    MAZE_DIR_EAST,
    MAZE_DIR_WEST,
} MazeDirection_t;

typedef struct {
    uint16_t row;
    uint16_t col;
} MazeCell_t;

static bool visited_cells_buffer[LABYRINTH_MAX_CELLS];
static bool north_walls_buffer[LABYRINTH_MAX_CELLS];
static bool south_walls_buffer[LABYRINTH_MAX_CELLS];
static bool east_walls_buffer[LABYRINTH_MAX_CELLS];
static bool west_walls_buffer[LABYRINTH_MAX_CELLS];
static MazeCell_t maze_stack_buffer[LABYRINTH_MAX_CELLS];
static volatile bool user_button_pressed;

#define DEG_TO_RAD (0.01745329252f)
#define VELOCITY_DAMPING_PER_SECOND (0.92f)
#define DISRUPTOR_RESOLVE_STEP_MM (0.25f)
#define DISRUPTOR_MAX_RESOLVE_STEPS (1024U)
#define DISRUPTOR_SEARCH_DIRECTIONS (16U)

/**
 * @brief Helper that calculates the index of a cell in the maze based on its row and column.
 *
 * @param row The row of the cell.
 * @param col The column of the cell.
 * @param width_cells The number of cells in each row.
 * @return uint16_t The index of the cell in the maze array.
 */
static uint16_t maze_cell_index(uint16_t row, uint16_t col, uint16_t width_cells) { return (uint16_t)(row * width_cells + col); }

/**
 * @brief Clamps a float value between a min and max.
 *
 * @param value The input value to clamp.
 * @param min_value The minimum value to clamp to.
 * @param max_value The maximum value to clamp to.
 * @return float The clamped value.
 */
static float clampf(float value, float min_value, float max_value) {
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }

    return value;
}

/**
 * @brief Clamps a uint16_t value between a min and max.
 *
 * @param value The input value to clamp.
 * @param min_value The minimum value to clamp to.
 * @param max_value The maximum value to clamp to.
 * @return uint16_t The clamped value.
 */
static uint16_t clamp_u16(uint16_t value, uint16_t min_value, uint16_t max_value) {
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }

    return value;
}

/**
 * @brief Checks whether a circle overlaps an axis-aligned rectangle. Used as a helper for collision detection between the drone and maze walls.
 *
 * @param circle_x X position of the circle center in mm.
 * @param circle_y Y position of the circle center in mm.
 * @param radius Radius of the circle in mm.
 * @param rect_min_x Minimum X position of the rectangle in mm.
 * @param rect_min_y Minimum Y position of the rectangle in mm.
 * @param rect_max_x Maximum X position of the rectangle in mm.
 * @param rect_max_y Maximum Y position of the rectangle in mm.
 * @return true The circle overlaps or touches the rectangle.
 * @return false The circle does not overlap the rectangle.
 */
static bool circle_overlaps_rect(float circle_x, float circle_y, float radius, float rect_min_x, float rect_min_y, float rect_max_x, float rect_max_y) {
    const float closest_x = clampf(circle_x, rect_min_x, rect_max_x);
    const float closest_y = clampf(circle_y, rect_min_y, rect_max_y);
    const float dx = circle_x - closest_x;
    const float dy = circle_y - closest_y;

    return ((dx * dx) + (dy * dy)) <= (radius * radius);
}

/**
 * @brief Checks if the drone overlaps any walls in the maze, based on its current position and radius.
 *
 * @param maze A const pointer to the maze state.
 * @param x_mm The x position of the drone center in mm.
 * @param y_mm The y position of the drone center in mm.
 * @param radius_mm The radius of the drone in mm.
 * @return true The drone overlaps a wall and is colliding with it.
 * @return false The drone does not overlap any walls.
 */
static bool drone_overlaps_any_wall(const MazeState* maze, float x_mm, float y_mm, float radius_mm) {
    const float cell_size_mm = (float)maze->cell_size_mm;
    const float wall_thickness_mm = (float)maze->wall_thickness_mm;
    const float half_wall_thickness_mm = wall_thickness_mm * 0.5f;
    const float min_x_mm = x_mm - radius_mm;
    const float max_x_mm = x_mm + radius_mm;
    const float min_y_mm = y_mm - radius_mm;
    const float max_y_mm = y_mm + radius_mm;
    uint16_t min_col = (uint16_t)(min_x_mm / cell_size_mm);
    uint16_t max_col = (uint16_t)(max_x_mm / cell_size_mm);
    uint16_t min_row = (uint16_t)(min_y_mm / cell_size_mm);
    uint16_t max_row = (uint16_t)(max_y_mm / cell_size_mm);

    min_col = clamp_u16(min_col, 0U, (uint16_t)(maze->width_cells - 1U));
    max_col = clamp_u16(max_col, 0U, (uint16_t)(maze->width_cells - 1U));
    min_row = clamp_u16(min_row, 0U, (uint16_t)(maze->height_cells - 1U));
    max_row = clamp_u16(max_row, 0U, (uint16_t)(maze->height_cells - 1U));

    for (uint16_t row = min_row; row <= max_row; row++) {
        for (uint16_t col = min_col; col <= max_col; col++) {
            const uint16_t cell_idx = maze_cell_index(row, col, maze->width_cells);
            const uint8_t cell_mask = maze->cell_walls[cell_idx];
            const float x0 = (float)col * cell_size_mm;
            const float y0 = (float)row * cell_size_mm;
            const float x1 = x0 + cell_size_mm;
            const float y1 = y0 + cell_size_mm;

            if (((cell_mask & MAZE_WALL_NORTH) != 0U) && circle_overlaps_rect(x_mm, y_mm, radius_mm, x0, y0 - half_wall_thickness_mm, x1, y0 + half_wall_thickness_mm)) {
                return true;
            }

            if (((cell_mask & MAZE_WALL_WEST) != 0U) && circle_overlaps_rect(x_mm, y_mm, radius_mm, x0 - half_wall_thickness_mm, y0, x0 + half_wall_thickness_mm, y1)) {
                return true;
            }

            if (((cell_mask & MAZE_WALL_SOUTH) != 0U) && circle_overlaps_rect(x_mm, y_mm, radius_mm, x0, y1 - half_wall_thickness_mm, x1, y1 + half_wall_thickness_mm)) {
                return true;
            }

            if (((cell_mask & MAZE_WALL_EAST) != 0U) && circle_overlaps_rect(x_mm, y_mm, radius_mm, x1 - half_wall_thickness_mm, y0, x1 + half_wall_thickness_mm, y1)) {
                return true;
            }
        }
    }

    return false;
}

/**
 * @brief Gets a random number from an RNG state, and stores the updated state for the next call.
 *
 * @param state A pointer to the RNG state to use and update.
 * @return uint32_t The next random number in the sequence.
 */
static uint32_t maze_next_random(uint32_t* state) {
    *state = (*state * 1664525UL) + 1013904223UL;
    return *state;
}

/**
 * @brief Checks if the drone contacts any hole in the maze.
 *
 * @param state Pointer to the GameState to check.
 * @return true if the drone contacts any hole, false otherwise.
 */
static bool drone_contacts_any_hole(const GameState* state) {
    const float ball_radius_mm = (float)g_labyrinth_default_config.drone.diameter_mm * 0.5f;
    const float hole_radius_mm = (float)g_labyrinth_default_config.maze.hole_diameter_mm * 0.5f;
    const float contact_distance_sq = (ball_radius_mm + hole_radius_mm) * (ball_radius_mm + hole_radius_mm);

    for (uint16_t i = 0; i < state->num_holes; i++) {
        const float dx = state->drone.position.x - state->holes[i].position.x;
        const float dy = state->drone.position.y - state->holes[i].position.y;
        const float distance_sq = (dx * dx) + (dy * dy);

        if (distance_sq <= contact_distance_sq) {
            return true;
        }
    }

    return false;
}

/**
 * @brief Checks if a point is inside a waypoint's area. Used to determine if the drone has reached a waypoint.
 *
 * @param waypoint A const pointer to the Waypoint to check against.
 * @param x_mm The x position of the drone in mm.
 * @param y_mm The y position of the drone in mm.
 * @return true The drone is inside the waypoint area and has reached it.
 * @return false The drone is not inside the waypoint area.
 */
static bool drone_is_inside_waypoint(const Waypoint* waypoint, float x_mm, float y_mm) {
    const float waypoint_radius_mm = (float)g_labyrinth_default_config.maze.waypoints.diameter_mm * 0.5f;
    const float dx = x_mm - waypoint->position.x;
    const float dy = y_mm - waypoint->position.y;

    return ((dx * dx) + (dy * dy)) <= (waypoint_radius_mm * waypoint_radius_mm);
}

/**
 * @brief Snaps a position in millimeters to the center of the nearest maze cell.
 *
 * @param position_mm Position to snap in mm.
 * @param cell_size_mm Size of one maze cell in mm.
 * @param cell_count Number of cells along the axis being snapped.
 * @return float Position of the nearest cell center in mm.
 */
static float snap_mm_to_cell_center(int32_t position_mm, uint16_t cell_size_mm, uint16_t cell_count) {
    const float cell_size = (float)cell_size_mm;
    int32_t cell_index = (int32_t)lroundf(((float)position_mm / cell_size) - 0.5f);

    if (cell_index < 0) {
        cell_index = 0;
    }
    if (cell_index >= (int32_t)cell_count) {
        cell_index = (int32_t)cell_count - 1;
    }

    return ((float)cell_index + 0.5f) * cell_size;
}

/**
 * @brief Checks whether a generated hole would overlap the configured spawn waypoint.
 *
 * @param state A const pointer to the game state, used to read waypoint 0 when it exists.
 * @param hole_x_mm The x position of the hole in mm.
 * @param hole_y_mm The y position of the hole in mm.
 * @return true The hole overlaps waypoint 0 and would collide with the spawn area.
 * @return false The hole does not overlap waypoint 0, or no waypoint-based spawn is configured.
 */
static bool hole_overlaps_spawn_location(const GameState* state, float hole_x_mm, float hole_y_mm) {
    if (state->num_waypoints == 0U) {
        return false;
    }

    const float ball_radius_mm = (float)g_labyrinth_default_config.drone.diameter_mm * 0.5f;
    const float hole_radius_mm = (float)g_labyrinth_default_config.maze.hole_diameter_mm * 0.5f;
    const float overlap_distance_sq = (ball_radius_mm + hole_radius_mm) * (ball_radius_mm + hole_radius_mm);
    const float dx = hole_x_mm - state->waypoints[0].position.x;
    const float dy = hole_y_mm - state->waypoints[0].position.y;
    const float distance_sq = (dx * dx) + (dy * dy);

    return distance_sq <= overlap_distance_sq;
}

/**
 * @brief Gets the index of the first waypoint that should count toward scoring.
 *
 * @param state Pointer to the current game state.
 * @return uint16_t Index of the first scoring waypoint, or num_waypoints if no scoring waypoint exists.
 */
static uint16_t waypoint_first_scoring_index(const GameState* state) { return (state->num_waypoints > 1U) ? 1U : state->num_waypoints; }

/**
 * @brief Gets the next waypoint index to use when waypoint reuse is enabled.
 *
 * @param state Pointer to the current game state.
 * @param waypoint_index Current waypoint index.
 * @return uint16_t Next waypoint index, or num_waypoints if no reusable scoring waypoint exists.
 */
static uint16_t waypoint_next_reuse_index(const GameState* state, uint16_t waypoint_index) {
    if (state->num_waypoints <= 1U) {
        return state->num_waypoints;
    }

    waypoint_index++;
    if (waypoint_index >= state->num_waypoints) {
        waypoint_index = 1U;
    }

    return waypoint_index;
}

/**
 * @brief Sets the game state to the menu.
 *
 * @param state Pointer to the GameState to modify.
 */
static void game_state_enter_menu(GameState* state) {
    const GameStatus_t last_run_result = state->last_run_result;

    *state = (GameState){0};
    state->status = GAME_MENU;
    state->last_run_result = last_run_result;
}

/**
 * @brief Recomputes the score from the current waypoint mode, elapsed time, and game status.
 *
 * @param state Pointer to the current game state.
 */
static void update_waypoint_score(GameState* state) {
    const WaypointsConfig_t* waypoints = &g_labyrinth_default_config.maze.waypoints;
    const float elapsed_time_s = (float)state->elapsed_time_ms / 1000.0f;

    if (!waypoints->reuse) {
        if (state->status == GAME_WIN) {
            state->score = elapsed_time_s;
        } else {
            state->score = 0.0f;
        }
        return;
    }

    if (elapsed_time_s <= 0.0f) {
        state->score = 0.0f;
        return;
    }

    state->score = (float)state->waypoints_reached / elapsed_time_s;
}

/**
 * @brief Updates waypoint captures for the drone's current position and applies any resulting state changes.
 *
 * @param state Pointer to the current game state.
 */
static void update_waypoint_progress(GameState* state) {
    const WaypointsConfig_t* waypoints = &g_labyrinth_default_config.maze.waypoints;

    if ((state->status != GAME_RUNNING) || (state->num_waypoints <= 1U) || (state->next_waypoint_index >= state->num_waypoints)) {
        return;
    }

    if (!waypoints->reuse) {
        while ((state->next_waypoint_index < state->num_waypoints) &&
               drone_is_inside_waypoint(&state->waypoints[state->next_waypoint_index], state->drone.position.x, state->drone.position.y)) {
            state->waypoints[state->next_waypoint_index].reached = true;
            state->waypoints_reached++;
            state->next_waypoint_index++;
        }

        if (state->next_waypoint_index >= state->num_waypoints) {
            state->status = GAME_WIN;
            update_waypoint_score(state);
        }
        return;
    }

    uint16_t captures_remaining = (uint16_t)(state->num_waypoints - 1U);
    while ((captures_remaining > 0U) && drone_is_inside_waypoint(&state->waypoints[state->next_waypoint_index], state->drone.position.x, state->drone.position.y)) {
        state->waypoints_reached++;
        state->next_waypoint_index = waypoint_next_reuse_index(state, state->next_waypoint_index);
        captures_remaining--;
    }

    update_waypoint_score(state);
}

/**
 * @brief Moves the drone to the nearest valid position after the disruptor is turned off inside a wall.
 *
 * @param state Pointer to the current game state.
 * @param min_x_mm Minimum valid X position for the drone in mm.
 * @param max_x_mm Maximum valid X position for the drone in mm.
 * @param min_y_mm Minimum valid Y position for the drone in mm.
 * @param max_y_mm Maximum valid Y position for the drone in mm.
 * @param radius_mm Radius of the drone in mm.
 */
static void resolve_drone_after_disruptor(GameState* state, float min_x_mm, float max_x_mm, float min_y_mm, float max_y_mm, float radius_mm) {
    if (!drone_overlaps_any_wall(&state->maze, state->drone.position.x, state->drone.position.y, radius_mm)) {
        return;
    }

    // First, try stepping forward along the current motion to exit the wall cleanly.
    const float speed_mm_per_s = sqrtf((state->drone.velocity.x * state->drone.velocity.x) + (state->drone.velocity.y * state->drone.velocity.y));
    if (speed_mm_per_s > 0.001f) {
        const float direction_x = state->drone.velocity.x / speed_mm_per_s;
        const float direction_y = state->drone.velocity.y / speed_mm_per_s;

        for (uint16_t i = 0; i < DISRUPTOR_MAX_RESOLVE_STEPS; i++) {
            if (!drone_overlaps_any_wall(&state->maze, state->drone.position.x, state->drone.position.y, radius_mm)) {
                return;
            }

            state->drone.position.x = clampf(state->drone.position.x + (direction_x * DISRUPTOR_RESOLVE_STEP_MM), min_x_mm, max_x_mm);
            state->drone.position.y = clampf(state->drone.position.y + (direction_y * DISRUPTOR_RESOLVE_STEP_MM), min_y_mm, max_y_mm);
        }

        if (!drone_overlaps_any_wall(&state->maze, state->drone.position.x, state->drone.position.y, radius_mm)) {
            return;
        }
    }

    const float start_x_mm = state->drone.position.x;
    const float start_y_mm = state->drone.position.y;
    const float max_search_distance_mm = (float)state->maze.cell_size_mm * 2.0f;

    // If forward motion fails, search nearby positions in expanding rings.
    for (float distance_mm = DISRUPTOR_RESOLVE_STEP_MM; distance_mm <= max_search_distance_mm; distance_mm += DISRUPTOR_RESOLVE_STEP_MM) {
        for (uint16_t direction_idx = 0; direction_idx < DISRUPTOR_SEARCH_DIRECTIONS; direction_idx++) {
            const float angle_rad = (2.0f * 3.14159265359f * (float)direction_idx) / (float)DISRUPTOR_SEARCH_DIRECTIONS;
            const float candidate_x_mm = clampf(start_x_mm + (cosf(angle_rad) * distance_mm), min_x_mm, max_x_mm);
            const float candidate_y_mm = clampf(start_y_mm + (sinf(angle_rad) * distance_mm), min_y_mm, max_y_mm);

            if (!drone_overlaps_any_wall(&state->maze, candidate_x_mm, candidate_y_mm, radius_mm)) {
                state->drone.position.x = candidate_x_mm;
                state->drone.position.y = candidate_y_mm;
                return;
            }
        }
    }
}

/**
 * @brief Removes the shared wall between two adjacent maze cells in the specified direction.
 *
 * @param direction Direction from the current cell to the adjacent cell.
 * @param current_idx Index of the current cell.
 * @param next_idx Index of the adjacent cell.
 * @param north_walls Array tracking north walls for each cell.
 * @param south_walls Array tracking south walls for each cell.
 * @param east_walls Array tracking east walls for each cell.
 * @param west_walls Array tracking west walls for each cell.
 */
static void maze_remove_shared_wall(MazeDirection_t direction, uint16_t current_idx, uint16_t next_idx, bool* north_walls, bool* south_walls, bool* east_walls, bool* west_walls) {
    switch (direction) {
        case MAZE_DIR_NORTH:
            north_walls[current_idx] = false;
            south_walls[next_idx] = false;
            break;
        case MAZE_DIR_SOUTH:
            south_walls[current_idx] = false;
            north_walls[next_idx] = false;
            break;
        case MAZE_DIR_EAST:
            east_walls[current_idx] = false;
            west_walls[next_idx] = false;
            break;
        case MAZE_DIR_WEST:
            west_walls[current_idx] = false;
            east_walls[next_idx] = false;
            break;
        default:
            break;
    }
}

/**
 * @brief Generates hole positions from the maze obstacle probability while keeping the spawn area safe.
 *
 * @param state A pointer to the game state used to store the generated holes.
 * @param maze_seed A pointer to the random seed used for hole generation. Must not be null.
 */
static void maze_generate_holes(GameState* state, uint32_t* maze_seed) {
    const MazeConfig_t* maze = &g_labyrinth_default_config.maze;
    const uint16_t width_cells = maze->size.width_cells;
    const uint16_t height_cells = maze->size.height_cells;
    const float cell_size_mm = (float)maze->cell_size_mm;
    uint16_t hole_count = 0U;

    for (uint16_t row = 0; row < height_cells; row++) {
        for (uint16_t col = 0; col < width_cells; col++) {
            if (((row == 0U) && (col == 0U)) || ((row == 0U) && (col == 1U)) || ((row == 1U) && (col == 0U))) {
                continue;  // Keep the spawn cell and its immediate exits safe.
            }

            const float hole_x_mm = ((float)col * cell_size_mm) + (cell_size_mm * 0.5f);
            const float hole_y_mm = ((float)row * cell_size_mm) + (cell_size_mm * 0.5f);

            if (hole_overlaps_spawn_location(state, hole_x_mm, hole_y_mm)) {
                continue;
            }

            const bool spawn_hole = (maze_next_random(maze_seed) % 1000U) < maze->obstacle_probability.hole_per_1000;

            if (spawn_hole) {
                if (hole_count >= LABYRINTH_MAX_HOLES) {
                    // If we've reached the max, stop spawning and return early.
                    state->num_holes = hole_count;
                    return;
                }

                state->holes[hole_count].position.x = hole_x_mm;
                state->holes[hole_count].position.y = hole_y_mm;
                hole_count++;
            }
        }
    }
    state->num_holes = hole_count;
}

/**
 * @brief Generates a perfect maze layout with randomized depth-first search and stores the wall masks.
 *
 * @param maze_state A pointer to the MazeState to store the generated maze in. Must not be NULL.
 * @param maze_seed A pointer to the random seed used for maze generation. Must not be null.
 */
static void maze_generate(MazeState* maze_state, uint32_t* maze_seed) {
    const MazeConfig_t* maze = &g_labyrinth_default_config.maze;
    const uint16_t width_cells = maze->size.width_cells;
    const uint16_t height_cells = maze->size.height_cells;
    const uint16_t total_cells = (uint16_t)(width_cells * height_cells);

    bool* visited = visited_cells_buffer;
    bool* north_walls = north_walls_buffer;
    bool* south_walls = south_walls_buffer;
    bool* east_walls = east_walls_buffer;
    bool* west_walls = west_walls_buffer;
    MazeCell_t* stack = maze_stack_buffer;
    uint16_t stack_depth = 0;
    uint16_t visited_cells = 0;

    maze_state->width_cells = width_cells;
    maze_state->height_cells = height_cells;
    maze_state->cell_size_mm = maze->cell_size_mm;
    maze_state->wall_thickness_mm = 1U;
    maze_state->initialized = false;

    for (uint16_t i = 0; i < total_cells; i++) {
        visited[i] = false;
        north_walls[i] = true;
        south_walls[i] = true;
        east_walls[i] = true;
        west_walls[i] = true;
        maze_state->cell_walls[i] = 0U;
        stack[i] = (MazeCell_t){0};
    }

    stack[stack_depth++] = (MazeCell_t){.row = 0, .col = 0};
    visited[0] = true;
    visited_cells = 1;

    // DFS to carve a nice looking maze.
    while ((stack_depth > 0U) && (visited_cells < total_cells)) {
        const MazeCell_t current = stack[stack_depth - 1U];
        const uint16_t current_idx = maze_cell_index(current.row, current.col, width_cells);
        MazeCell_t neighbors[4] = {0};
        MazeDirection_t directions[4] = {0};
        uint16_t neighbor_count = 0;

        if (current.row > 0U) {
            const MazeCell_t next = {.row = (uint16_t)(current.row - 1U), .col = current.col};
            const uint16_t next_idx = maze_cell_index(next.row, next.col, width_cells);
            if (!visited[next_idx]) {
                neighbors[neighbor_count] = next;
                directions[neighbor_count++] = MAZE_DIR_NORTH;
            }
        }

        if ((uint16_t)(current.row + 1U) < height_cells) {
            const MazeCell_t next = {.row = (uint16_t)(current.row + 1U), .col = current.col};
            const uint16_t next_idx = maze_cell_index(next.row, next.col, width_cells);
            if (!visited[next_idx]) {
                neighbors[neighbor_count] = next;
                directions[neighbor_count++] = MAZE_DIR_SOUTH;
            }
        }

        if ((uint16_t)(current.col + 1U) < width_cells) {
            const MazeCell_t next = {.row = current.row, .col = (uint16_t)(current.col + 1U)};
            const uint16_t next_idx = maze_cell_index(next.row, next.col, width_cells);
            if (!visited[next_idx]) {
                neighbors[neighbor_count] = next;
                directions[neighbor_count++] = MAZE_DIR_EAST;
            }
        }

        if (current.col > 0U) {
            const MazeCell_t next = {.row = current.row, .col = (uint16_t)(current.col - 1U)};
            const uint16_t next_idx = maze_cell_index(next.row, next.col, width_cells);
            if (!visited[next_idx]) {
                neighbors[neighbor_count] = next;
                directions[neighbor_count++] = MAZE_DIR_WEST;
            }
        }

        if (neighbor_count == 0U) {
            stack_depth--;
            continue;
        }

        const uint16_t choice = (uint16_t)(maze_next_random(maze_seed) % neighbor_count);
        const MazeCell_t next = neighbors[choice];
        const uint16_t next_idx = maze_cell_index(next.row, next.col, width_cells);

        maze_remove_shared_wall(directions[choice], current_idx, next_idx, north_walls, south_walls, east_walls, west_walls);
        visited[next_idx] = true;
        visited_cells++;
        stack[stack_depth++] = next;
    }

    for (uint16_t row = 0; row < height_cells; row++) {
        for (uint16_t col = 0; col < width_cells; col++) {
            const uint16_t cell_idx = maze_cell_index(row, col, width_cells);
            uint8_t cell_mask = 0U;

            if (north_walls[cell_idx]) {
                cell_mask |= MAZE_WALL_NORTH;
            }
            if (south_walls[cell_idx]) {
                cell_mask |= MAZE_WALL_SOUTH;
            }
            if (east_walls[cell_idx]) {
                cell_mask |= MAZE_WALL_EAST;
            }
            if (west_walls[cell_idx]) {
                cell_mask |= MAZE_WALL_WEST;
            }

            maze_state->cell_walls[cell_idx] = cell_mask;
        }
    }

    maze_state->initialized = true;
}

/**
 * @brief Initializes one run by snapping waypoints to cells, resetting drone state, and generating a maze and holes.
 *
 * @param state A pointer to the GameState to initialize. Must not be NULL.
 */
static void game_state_init(GameState* state) {
    const MazeConfig_t* maze = &g_labyrinth_default_config.maze;
    const DroneConfig_t* drone = &g_labyrinth_default_config.drone;
    const WaypointsConfig_t* waypoints = &maze->waypoints;
    uint32_t generation_seed = HAL_GetTick();

    state->num_waypoints = clamp_u16(waypoints->number, 0U, LABYRINTH_MAX_WAYPOINTS);
    for (uint16_t i = 0; i < state->num_waypoints; i++) {
        state->waypoints[i].position.x = snap_mm_to_cell_center(waypoints->locations[i].x_mm, maze->cell_size_mm, maze->size.width_cells);
        state->waypoints[i].position.y = snap_mm_to_cell_center(waypoints->locations[i].y_mm, maze->cell_size_mm, maze->size.height_cells);
        state->waypoints[i].reached = false;
    }

    if (state->num_waypoints > 0U) {
        state->drone.position = state->waypoints[0].position;
    } else {
        state->drone.position.x = (float)maze->cell_size_mm * 0.5f;
        state->drone.position.y = (float)maze->cell_size_mm * 0.5f;
    }

    state->drone.velocity = (Vec2f){0.0f, 0.0f};
    state->drone.acceleration = (Vec2f){0.0f, 0.0f};
    state->tilt_deg = (Vec2f){0.0f, 0.0f};
    state->drone.energy_mj = (float)drone->energy_store.max_energy_mj;
    state->drone.disruptor_active = false;
    state->status = GAME_RUNNING;
    state->elapsed_time_ms = 0U;
    state->score = 0.0f;
    state->waypoints_reached = 0U;
    state->next_waypoint_index = waypoint_first_scoring_index(state);
    maze_generate(&state->maze, &generation_seed);
    maze_generate_holes(state, &generation_seed);

    if (!waypoints->reuse && (state->num_waypoints <= 1U)) {
        state->status = GAME_WIN;
    }
}

/**
 * @brief EXTI callback for the USER button that latches the current button level into user_button_pressed.
 *
 * @param GPIO_Pin The GPIO pin that triggered the interrupt. Should be B1_Pin for the USER button.
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin != B1_Pin) {
        return;
    }

    user_button_pressed = HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_SET;
}

/**
 * @brief Main periodic task that calibrates the gyro, enters the menu, and runs the game loop.
 *
 * @param args Unused task argument.
 */
void GameTask(void* args) {
    (void)args;
    const PhysicsConfig_t* physics = &g_labyrinth_default_config.physics;
    const MazeConfig_t* maze = &g_labyrinth_default_config.maze;
    const DroneConfig_t* drone = &g_labyrinth_default_config.drone;

    Gyro_Init();

    osMutexAcquire(shared_game_state_mutex, osWaitForever);
    game_state_enter_menu(&shared_game_state);
    osMutexRelease(shared_game_state_mutex);

    const uint32_t update_hz = physics->update_frequency_hz;
    const uint32_t period_ticks = 1000U / update_hz;
    const float dt = 1.0f / (float)update_hz;
    const float gravity_mm_per_s2 = (float)physics->gravity_kg_cm_per_s2 * 10.0f;
    const float angle_gain = (float)physics->angle_gain_per_1000 / 1000.0f;
    const float maze_width_mm = (float)(maze->size.width_cells * maze->cell_size_mm);
    const float maze_height_mm = (float)(maze->size.height_cells * maze->cell_size_mm);
    const float ball_radius_mm = (float)drone->diameter_mm * 0.5f;
    const float half_wall_thickness_mm = (float)shared_game_state.maze.wall_thickness_mm * 0.5f;
    const float min_x_mm = ball_radius_mm + half_wall_thickness_mm;
    const float max_x_mm = maze_width_mm - ball_radius_mm - half_wall_thickness_mm;
    const float min_y_mm = ball_radius_mm + half_wall_thickness_mm;
    const float max_y_mm = maze_height_mm - ball_radius_mm - half_wall_thickness_mm;
    const float max_motion_step_mm = 1.0f;
    const float net_disruptor_power_mw = (float)drone->disruptor.power_mw - (float)drone->energy_store.recharge_rate_mw;
    const float min_activation_energy_mj = (float)drone->disruptor.min_activation_energy_mj;
    const float max_energy_mj = (float)drone->energy_store.max_energy_mj;
    const uint32_t max_disruptor_on_time_ms = drone->disruptor.max_time_ms;

    int32_t gyro_x_bias_sum = 0;
    int32_t gyro_y_bias_sum = 0;
    const uint32_t bias_samples = 100U;
    for (uint32_t i = 0; i < bias_samples; i++) {
        gyro_x_bias_sum += Gyro_Get_X_Velocity();
        gyro_y_bias_sum += Gyro_Get_Y_Velocity();
        osDelay(5);
    }
    const float gyro_x_bias = (float)gyro_x_bias_sum / (float)bias_samples;
    const float gyro_y_bias = (float)gyro_y_bias_sum / (float)bias_samples;

    uint32_t tick = osKernelGetTickCount();
    uint32_t run_start_tick = tick;
    float tilt_x_deg = 0.0f;
    float tilt_y_deg = 0.0f;
    uint32_t disruptor_timeout_tick = 0U;
    bool button_was_pressed = false;

    user_button_pressed = HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_SET;

    for (;;) {
        const int16_t raw_x = Gyro_Get_X_Velocity();
        const int16_t raw_y = Gyro_Get_Y_Velocity();
        const float rate_x_dps = ((float)raw_x - gyro_x_bias) * GYRO_DPS_PER_LSB;
        const float rate_y_dps = ((float)raw_y - gyro_y_bias) * GYRO_DPS_PER_LSB;
        const float damping = clampf(1.0f - ((1.0f - VELOCITY_DAMPING_PER_SECOND) * dt), 0.0f, 1.0f);
        const bool button_pressed = user_button_pressed;

        tilt_x_deg += rate_x_dps * dt;
        tilt_y_deg += rate_y_dps * dt;
        const bool excessive_tilt = (fabsf(tilt_x_deg) > LABYRINTH_LOSS_TILT_DEG) || (fabsf(tilt_y_deg) > LABYRINTH_LOSS_TILT_DEG);
        const float control_tilt_x_deg = clampf(tilt_x_deg, -LABYRINTH_MAX_TILT_DEG, LABYRINTH_MAX_TILT_DEG);
        const float control_tilt_y_deg = clampf(tilt_y_deg, -LABYRINTH_MAX_TILT_DEG, LABYRINTH_MAX_TILT_DEG);

        osMutexAcquire(shared_game_state_mutex, osWaitForever);

        const uint32_t now_tick = osKernelGetTickCount();
        bool reset_run = false;

        if (shared_game_state.status == GAME_MENU) {
            if (button_pressed && !button_was_pressed) {
                game_state_init(&shared_game_state);
                tilt_x_deg = 0.0f;
                tilt_y_deg = 0.0f;
                shared_game_state.tilt_deg = (Vec2f){0.0f, 0.0f};
                reset_run = true;
            }
        } else if (shared_game_state.status == GAME_RUNNING) {
            bool disruptor_just_deactivated = false;
            shared_game_state.tilt_deg.x = control_tilt_x_deg;
            shared_game_state.tilt_deg.y = control_tilt_y_deg;

            if (excessive_tilt) {
                shared_game_state.status = GAME_LOSS;
            }

            if (!shared_game_state.drone.disruptor_active) {
                if (button_pressed && !button_was_pressed && (shared_game_state.drone.energy_mj >= min_activation_energy_mj)) {
                    shared_game_state.drone.disruptor_active = true;
                    disruptor_timeout_tick = now_tick + max_disruptor_on_time_ms;
                }
            }

            shared_game_state.drone.acceleration.x = gravity_mm_per_s2 * (control_tilt_y_deg * DEG_TO_RAD) * angle_gain;
            shared_game_state.drone.acceleration.y = gravity_mm_per_s2 * (control_tilt_x_deg * DEG_TO_RAD) * angle_gain;

            shared_game_state.drone.velocity.x = (shared_game_state.drone.velocity.x * damping) + (shared_game_state.drone.acceleration.x * dt);
            shared_game_state.drone.velocity.y = (shared_game_state.drone.velocity.y * damping) + (shared_game_state.drone.acceleration.y * dt);

            if (shared_game_state.drone.disruptor_active) {
                if (net_disruptor_power_mw > 0.0f) {
                    shared_game_state.drone.energy_mj = fmaxf(0.0f, shared_game_state.drone.energy_mj - (net_disruptor_power_mw * dt));
                }

                const bool timed_out = (int32_t)(now_tick - disruptor_timeout_tick) >= 0;
                const bool out_of_energy = shared_game_state.drone.energy_mj <= 0.0f;
                const bool released = !button_pressed;

                if (timed_out || out_of_energy || released) {
                    shared_game_state.drone.disruptor_active = false;
                    disruptor_just_deactivated = true;
                }
            } else {
                shared_game_state.drone.energy_mj = fminf(max_energy_mj, shared_game_state.drone.energy_mj + ((float)drone->energy_store.recharge_rate_mw * dt));
            }

            const float delta_x_mm = shared_game_state.drone.velocity.x * dt;
            const float delta_y_mm = shared_game_state.drone.velocity.y * dt;
            const float total_motion_mm = fmaxf(fabsf(delta_x_mm), fabsf(delta_y_mm));
            const uint16_t substeps = (uint16_t)fmaxf(1.0f, ceilf(total_motion_mm / max_motion_step_mm));
            const float step_x_mm = delta_x_mm / (float)substeps;
            const float step_y_mm = delta_y_mm / (float)substeps;

            for (uint16_t step = 0; step < substeps; step++) {
                const float next_x_mm = clampf(shared_game_state.drone.position.x + step_x_mm, min_x_mm, max_x_mm);
                if (shared_game_state.drone.disruptor_active || !drone_overlaps_any_wall(&shared_game_state.maze, next_x_mm, shared_game_state.drone.position.y, ball_radius_mm)) {
                    shared_game_state.drone.position.x = next_x_mm;
                } else {
                    shared_game_state.drone.velocity.x = 0.0f;
                }

                const float next_y_mm = clampf(shared_game_state.drone.position.y + step_y_mm, min_y_mm, max_y_mm);
                if (shared_game_state.drone.disruptor_active || !drone_overlaps_any_wall(&shared_game_state.maze, shared_game_state.drone.position.x, next_y_mm, ball_radius_mm)) {
                    shared_game_state.drone.position.y = next_y_mm;
                } else {
                    shared_game_state.drone.velocity.y = 0.0f;
                }
            }

            if (disruptor_just_deactivated &&
                drone_overlaps_any_wall(&shared_game_state.maze, shared_game_state.drone.position.x, shared_game_state.drone.position.y, ball_radius_mm)) {
                resolve_drone_after_disruptor(&shared_game_state, min_x_mm, max_x_mm, min_y_mm, max_y_mm, ball_radius_mm);
            }

            if ((shared_game_state.drone.position.y <= min_y_mm) || (shared_game_state.drone.position.y >= max_y_mm)) {
                shared_game_state.drone.velocity.y = 0.0f;
            }

            if ((shared_game_state.drone.position.x <= min_x_mm) || (shared_game_state.drone.position.x >= max_x_mm)) {
                shared_game_state.drone.velocity.x = 0.0f;
            }

            update_waypoint_progress(&shared_game_state);
            shared_game_state.elapsed_time_ms = now_tick - run_start_tick;
            update_waypoint_score(&shared_game_state);

            if ((shared_game_state.status == GAME_RUNNING) && (shared_game_state.elapsed_time_ms >= maze->time_to_complete_ms)) {
                if (maze->waypoints.reuse && (shared_game_state.waypoints_reached > 0U)) {
                    shared_game_state.status = GAME_WIN;
                } else {
                    shared_game_state.status = GAME_LOSS;
                }
                shared_game_state.elapsed_time_ms = maze->time_to_complete_ms;
                update_waypoint_score(&shared_game_state);
            }

            if ((shared_game_state.status == GAME_RUNNING) && !shared_game_state.drone.disruptor_active && drone_contacts_any_hole(&shared_game_state)) {
                shared_game_state.status = GAME_LOSS;
            }
        } else {
            shared_game_state.drone.acceleration = (Vec2f){0.0f, 0.0f};
            shared_game_state.drone.velocity = (Vec2f){0.0f, 0.0f};
            shared_game_state.drone.disruptor_active = false;
        }

        if ((shared_game_state.status == GAME_WIN) || (shared_game_state.status == GAME_LOSS)) {
            shared_game_state.last_run_result = shared_game_state.status;
            game_state_enter_menu(&shared_game_state);
        }

        if (reset_run) {
            run_start_tick = now_tick;
        }

        osMutexRelease(shared_game_state_mutex);
        button_was_pressed = button_pressed;

        tick += period_ticks;
        osDelayUntil(tick);
    }
}
