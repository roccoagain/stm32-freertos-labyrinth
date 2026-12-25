#include "LcdTask.h"

/*
This file implements the LCD rendering task and its helpers.
It snapshots the shared game state, converts maze-space measurements to LCD pixels,
draws the maze, drone, holes, waypoints, HUD, and menu screen, and refreshes the display periodically.

@roccoagain
*/

#include "ApplicationCode.h"
#include "GameTask.h"
#include "LCD_Driver.h"

osThreadId_t lcdTaskHandle;

const osThreadAttr_t lcdTaskAttr = {
    .name = "LcdTask",
    .stack_size = 1024 * 4,
    .priority = (osPriority_t)osPriorityLow,
};

static MazeState lcd_maze_snapshot;
static Drone lcd_drone_snapshot;
static Hole lcd_holes_snapshot[LABYRINTH_MAX_HOLES];
static uint16_t lcd_num_holes_snapshot;
static Waypoint lcd_waypoints_snapshot[LABYRINTH_MAX_WAYPOINTS];
static uint16_t lcd_num_waypoints_snapshot;
static uint16_t lcd_next_waypoint_index_snapshot;
static uint16_t lcd_waypoints_reached_snapshot;
static uint32_t lcd_elapsed_time_ms_snapshot;
static GameStatus_t lcd_status_snapshot;
static GameStatus_t lcd_last_run_result_snapshot;
static Vec2f lcd_tilt_deg_snapshot;

#define ENERGY_BAR_MARGIN_PX (8U)
#define ENERGY_BAR_HEIGHT_PX (14U)
#define ENERGY_BAR_BOTTOM_GAP_PX (8U)
#define WAYPOINT_MARKER_DIAMETER_MM (8U)
#define TILT_INDICATOR_CENTER_X_PX (224U)
#define TILT_INDICATOR_CENTER_Y_PX (22U)
#define TILT_INDICATOR_RADIUS_PX (10U)

/**
 * @brief Converts a distance in millimeters to LCD pixels.
 *
 * @param mm Distance in millimeters.
 * @return uint16_t Equivalent pixel distance, rounded to the nearest pixel.
 */
static uint16_t mm_to_px(float mm) {
    if (mm <= 0.0f) {
        return 0U;
    }

    return (uint16_t)((mm * PIXELS_PER_MM) + 0.5f);
}

/**
 * @brief Computes the LCD pixel origin needed to center the maze on screen.
 *
 * @param maze Pointer to the maze snapshot being drawn.
 * @return Vec2f Top-left maze origin in LCD pixel coordinates.
 */
static Vec2f lcd_get_centered_maze_origin_px(const MazeState* maze) {
    const uint16_t cell_px = mm_to_px((float)maze->cell_size_mm);
    const uint16_t grid_width_px = (uint16_t)(maze->width_cells * cell_px);
    const uint16_t grid_height_px = (uint16_t)(maze->height_cells * cell_px);

    Vec2f origin = {
        .x = (float)((LCD_PIXEL_WIDTH - grid_width_px) / 2U),
        .y = (float)((LCD_PIXEL_HEIGHT - grid_height_px) / 2U),
    };

    return origin;
}

/**
 * @brief Clamps an X pixel coordinate so it remains within the LCD bounds.
 *
 * @param x X coordinate in pixels.
 * @return uint16_t Clamped X coordinate.
 */
static uint16_t clamp_x_px(uint16_t x) { return (x >= LCD_PIXEL_WIDTH) ? (LCD_PIXEL_WIDTH - 1U) : x; }

/**
 * @brief Clamps a Y pixel coordinate so it remains within the LCD bounds.
 *
 * @param y Y coordinate in pixels.
 * @return uint16_t Clamped Y coordinate.
 */
static uint16_t clamp_y_px(uint16_t y) { return (y >= LCD_PIXEL_HEIGHT) ? (LCD_PIXEL_HEIGHT - 1U) : y; }

/**
 * @brief Clamps a signed pixel coordinate so it remains within the LCD bounds.
 *
 * @param value Signed coordinate in pixels.
 * @param max_value Exclusive upper LCD bound for this axis.
 * @return uint16_t Clamped coordinate.
 */
static uint16_t clamp_signed_px(int16_t value, uint16_t max_value) {
    if (value < 0) {
        return 0U;
    }
    if (value >= (int16_t)max_value) {
        return (uint16_t)(max_value - 1U);
    }
    return (uint16_t)value;
}

/**
 * @brief Draws a line described in maze millimeters onto the LCD.
 *
 * @param x0_mm Starting X position in millimeters.
 * @param y0_mm Starting Y position in millimeters.
 * @param x1_mm Ending X position in millimeters.
 * @param y1_mm Ending Y position in millimeters.
 * @param thickness_mm Line thickness in millimeters.
 * @param origin_px Pixel origin used to offset maze coordinates on screen.
 */
static void lcd_draw_line_mm(float x0_mm, float y0_mm, float x1_mm, float y1_mm, uint16_t thickness_mm, Vec2f origin_px) {
    const uint16_t start_x = clamp_x_px((uint16_t)(origin_px.x + mm_to_px(x0_mm)));
    const uint16_t start_y = clamp_y_px((uint16_t)(origin_px.y + mm_to_px(y0_mm)));
    const uint16_t end_x = clamp_x_px((uint16_t)(origin_px.x + mm_to_px(x1_mm)));
    const uint16_t end_y = clamp_y_px((uint16_t)(origin_px.y + mm_to_px(y1_mm)));
    uint16_t thickness_px = mm_to_px((float)thickness_mm);

    if (thickness_px == 0U) {
        thickness_px = 1U;
    }

    LCD_Draw_Line(start_x, start_y, end_x, end_y, thickness_px, LCD_COLOR_BLACK);
}

/**
 * @brief Draws all maze walls for the current maze snapshot.
 *
 * @param maze Pointer to the maze snapshot to render.
 * @param origin_px Pixel origin used to offset maze coordinates on screen.
 */
static void lcd_draw_maze(const MazeState* maze, Vec2f origin_px) {
    const float cell_size_mm = (float)maze->cell_size_mm;

    for (uint16_t row = 0; row < maze->height_cells; row++) {
        for (uint16_t col = 0; col < maze->width_cells; col++) {
            const uint16_t cell_idx = (uint16_t)(row * maze->width_cells + col);
            const uint8_t cell_mask = maze->cell_walls[cell_idx];
            const float x0 = (float)col * cell_size_mm;
            const float y0 = (float)row * cell_size_mm;
            const float x1 = x0 + cell_size_mm;
            const float y1 = y0 + cell_size_mm;

            if ((row == 0U) && ((cell_mask & MAZE_WALL_NORTH) != 0U)) {
                lcd_draw_line_mm(x0, y0, x1, y0, maze->wall_thickness_mm, origin_px);
            }
            if ((col == 0U) && ((cell_mask & MAZE_WALL_WEST) != 0U)) {
                lcd_draw_line_mm(x0, y0, x0, y1, maze->wall_thickness_mm, origin_px);
            }
            if ((cell_mask & MAZE_WALL_SOUTH) != 0U) {
                lcd_draw_line_mm(x0, y1, x1, y1, maze->wall_thickness_mm, origin_px);
            }
            if ((cell_mask & MAZE_WALL_EAST) != 0U) {
                lcd_draw_line_mm(x1, y0, x1, y1, maze->wall_thickness_mm, origin_px);
            }
        }
    }
}

/**
 * @brief Draws the drone as a filled circle at the given maze position.
 *
 * @param x_mm Drone center X position in millimeters.
 * @param y_mm Drone center Y position in millimeters.
 * @param diameter_mm Drone diameter in millimeters.
 * @param origin_px Pixel origin used to offset maze coordinates on screen.
 */
static void lcd_draw_ball_mm(float x_mm, float y_mm, uint16_t diameter_mm, Vec2f origin_px) {
    uint16_t radius_px = mm_to_px((float)diameter_mm * 0.5f);
    if (radius_px == 0U) {
        radius_px = 1U;
    }

    const uint16_t center_x = clamp_x_px((uint16_t)(origin_px.x + mm_to_px(x_mm)));
    const uint16_t center_y = clamp_y_px((uint16_t)(origin_px.y + mm_to_px(y_mm)));

    LCD_Draw_Circle_Fill(center_x, center_y, radius_px, LCD_COLOR_RED);
}

/**
 * @brief Draws a hole as a filled circle at the given maze position.
 *
 * @param x_mm Hole center X position in millimeters.
 * @param y_mm Hole center Y position in millimeters.
 * @param diameter_mm Hole diameter in millimeters.
 * @param origin_px Pixel origin used to offset maze coordinates on screen.
 */
static void lcd_draw_hole_mm(float x_mm, float y_mm, uint16_t diameter_mm, Vec2f origin_px) {
    uint16_t radius_px = mm_to_px((float)diameter_mm * 0.5f);
    if (radius_px == 0U) {
        radius_px = 1U;
    }

    const uint16_t center_x = clamp_x_px((uint16_t)(origin_px.x + mm_to_px(x_mm)));
    const uint16_t center_y = clamp_y_px((uint16_t)(origin_px.y + mm_to_px(y_mm)));

    LCD_Draw_Circle_Fill(center_x, center_y, radius_px, LCD_COLOR_BLACK);
}

/**
 * @brief Draws a waypoint marker as a filled circle at the given maze position.
 *
 * @param x_mm Waypoint center X position in millimeters.
 * @param y_mm Waypoint center Y position in millimeters.
 * @param diameter_mm Waypoint diameter in millimeters.
 * @param color LCD color used for the waypoint marker.
 * @param origin_px Pixel origin used to offset maze coordinates on screen.
 */
static void lcd_draw_waypoint_mm(float x_mm, float y_mm, uint16_t diameter_mm, uint16_t color, Vec2f origin_px) {
    uint16_t radius_px = mm_to_px((float)diameter_mm * 0.5f);
    if (radius_px == 0U) {
        radius_px = 1U;
    }

    const uint16_t center_x = clamp_x_px((uint16_t)(origin_px.x + mm_to_px(x_mm)));
    const uint16_t center_y = clamp_y_px((uint16_t)(origin_px.y + mm_to_px(y_mm)));

    LCD_Draw_Circle_Fill(center_x, center_y, radius_px, color);
}

/**
 * @brief Draws all waypoint markers, highlighting the active target when applicable.
 *
 * @param origin_px Pixel origin used to offset maze coordinates on screen.
 */
static void lcd_draw_waypoints(Vec2f origin_px) {
    const bool reuse_waypoints = g_labyrinth_default_config.maze.waypoints.reuse;

    if ((lcd_status_snapshot == GAME_RUNNING) && (lcd_next_waypoint_index_snapshot < lcd_num_waypoints_snapshot)) {
        lcd_draw_waypoint_mm(lcd_waypoints_snapshot[lcd_next_waypoint_index_snapshot].position.x, lcd_waypoints_snapshot[lcd_next_waypoint_index_snapshot].position.y,
                             g_labyrinth_default_config.maze.waypoints.diameter_mm, LCD_COLOR_YELLOW, origin_px);
    }

    for (uint16_t i = 0; i < lcd_num_waypoints_snapshot; i++) {
        uint16_t color = LCD_COLOR_BLUE;

        if (i == 0U) {
            color = LCD_COLOR_CYAN;
        } else if (!reuse_waypoints && lcd_waypoints_snapshot[i].reached) {
            color = LCD_COLOR_GREEN;
        } else if ((lcd_status_snapshot == GAME_RUNNING) && (i == lcd_next_waypoint_index_snapshot)) {
            color = LCD_COLOR_YELLOW;
        }

        lcd_draw_waypoint_mm(lcd_waypoints_snapshot[i].position.x, lcd_waypoints_snapshot[i].position.y, WAYPOINT_MARKER_DIAMETER_MM, color, origin_px);
    }
}

/**
 * @brief Draws the disruptor energy bar near the bottom of the LCD.
 *
 * @param energy_mj Current stored drone energy in millijoules.
 */
static void lcd_draw_energy_bar(float energy_mj) {
    const float max_energy_mj = (float)g_labyrinth_default_config.drone.energy_store.max_energy_mj;
    const float min_activation_energy_mj = (float)g_labyrinth_default_config.drone.disruptor.min_activation_energy_mj;
    const float clamped_ratio = (max_energy_mj > 0.0f) ? (energy_mj / max_energy_mj) : 0.0f;
    const float energy_ratio = (clamped_ratio < 0.0f) ? 0.0f : ((clamped_ratio > 1.0f) ? 1.0f : clamped_ratio);
    const uint16_t bar_x = ENERGY_BAR_MARGIN_PX;
    const uint16_t bar_y = LCD_PIXEL_HEIGHT - ENERGY_BAR_MARGIN_PX - ENERGY_BAR_HEIGHT_PX;
    const uint16_t bar_width = LCD_PIXEL_WIDTH - bar_x - ENERGY_BAR_MARGIN_PX;
    const uint16_t fill_width = (uint16_t)(((float)bar_width * energy_ratio) + 0.5f);
    const uint16_t threshold_x = bar_x + (uint16_t)(((float)bar_width * (min_activation_energy_mj / max_energy_mj)) + 0.5f);

    if (fill_width > 0U) {
        LCD_Draw_Rectangle_Fill(bar_x, bar_y, fill_width, ENERGY_BAR_HEIGHT_PX, LCD_COLOR_GREEN);
    }

    LCD_Draw_Rectangle_Fill(threshold_x, bar_y, 1U, ENERGY_BAR_HEIGHT_PX, LCD_COLOR_BLACK);
}

/**
 * @brief Draws a tiny top-right tilt indicator with red X-axis and blue Y-axis lines.
 */
static void lcd_draw_tilt_indicator(void) {
    const float x_ratio = lcd_tilt_deg_snapshot.y / LABYRINTH_MAX_TILT_DEG;
    const float y_ratio = lcd_tilt_deg_snapshot.x / LABYRINTH_MAX_TILT_DEG;
    const int16_t center_x = (int16_t)TILT_INDICATOR_CENTER_X_PX;
    const int16_t center_y = (int16_t)TILT_INDICATOR_CENTER_Y_PX;
    const int16_t x_tip = center_x + (int16_t)(x_ratio * (float)TILT_INDICATOR_RADIUS_PX);
    const int16_t y_tip = center_y + (int16_t)(y_ratio * (float)TILT_INDICATOR_RADIUS_PX);

    LCD_Draw_Line(TILT_INDICATOR_CENTER_X_PX, TILT_INDICATOR_CENTER_Y_PX, clamp_signed_px(x_tip, LCD_PIXEL_WIDTH), TILT_INDICATOR_CENTER_Y_PX, 1U, LCD_COLOR_RED);
    LCD_Draw_Line(TILT_INDICATOR_CENTER_X_PX, TILT_INDICATOR_CENTER_Y_PX, TILT_INDICATOR_CENTER_X_PX, clamp_signed_px(y_tip, LCD_PIXEL_HEIGHT), 1U, LCD_COLOR_BLUE);
}

/**
 * @brief Draws the gameplay HUD, including timer, waypoint progress, and status text.
 */
static void lcd_draw_hud(void) {
    const uint32_t time_limit_ms = g_labyrinth_default_config.maze.time_to_complete_ms;
    const uint32_t elapsed_time_ms = (lcd_elapsed_time_ms_snapshot > time_limit_ms) ? time_limit_ms : lcd_elapsed_time_ms_snapshot;
    const uint32_t remaining_time_ms = (elapsed_time_ms >= time_limit_ms) ? 0U : (time_limit_ms - elapsed_time_ms);
    const uint16_t remaining_time_s = (uint16_t)((remaining_time_ms + 999U) / 1000U);

    LCD_SetFont(&Font12x12);
    LCD_SetTextColor(LCD_COLOR_BLACK);

    LCD_DisplayString(8U, 8U, "TIME");
    LCD_DisplayNumber(70U, 8U, remaining_time_s);

    if (g_labyrinth_default_config.maze.waypoints.reuse) {
        LCD_DisplayString(110U, 8U, "HITS");
        LCD_DisplayNumber(170U, 8U, lcd_waypoints_reached_snapshot);
    } else {
        LCD_DisplayString(110U, 8U, "NEXT");
        if (lcd_next_waypoint_index_snapshot < lcd_num_waypoints_snapshot) {
            LCD_DisplayNumber(170U, 8U, lcd_next_waypoint_index_snapshot);
        } else {
            LCD_DisplayString(170U, 8U, "DONE");
        }
    }

    if (lcd_status_snapshot == GAME_WIN) {
        LCD_DisplayString(8U, 24U, "WIN");
    } else if (lcd_status_snapshot == GAME_LOSS) {
        LCD_DisplayString(8U, 24U, "LOSS");
    } else {
        LCD_DisplayString(8U, 24U, "RUN");
        LCD_DisplayString(65U, 24U, "NEXT");
        if (lcd_next_waypoint_index_snapshot < lcd_num_waypoints_snapshot) {
            LCD_DisplayNumber(125U, 24U, lcd_next_waypoint_index_snapshot);
        } else {
            LCD_DisplayString(125U, 24U, "DONE");
        }
    }
}

/**
 * @brief Draws the menu screen shown before gameplay starts.
 */
static void lcd_draw_menu(void) {
    LCD_Clear(0, LCD_COLOR_WHITE);

    LCD_SetTextColor(LCD_COLOR_BLACK);
    LCD_SetFont(&Font16x24);
    LCD_DisplayString(50U, 48U, "LABYRINTH");

    LCD_SetTextColor(LCD_COLOR_BLACK);
    LCD_SetFont(&Font12x12);
    LCD_DisplayString(40U, 150U, "Press USER");
    LCD_DisplayString(70U, 166U, "button!");

    LCD_SetTextColor(LCD_COLOR_BLUE);
    LCD_SetFont(&Font16x24);
    if (lcd_last_run_result_snapshot == GAME_WIN) {
        LCD_DisplayString(88U, 292U, "WIN!");
    } else if (lcd_last_run_result_snapshot == GAME_LOSS) {
        LCD_DisplayString(88U, 292U, "LOSS");
    }
}

/**
 * @brief Periodic LCD task that snapshots the shared game state and redraws the display.
 *
 * @param args Unused RTOS task argument.
 */
void LcdTask(void* args) {
    (void)args;
    uint32_t tick = osKernelGetTickCount();
    uint32_t period_ticks = osKernelGetTickFreq() / 30U;

    if (period_ticks == 0U) {
        period_ticks = 1U;
    }

    LTCD__Init();
    LTCD_Layer_Init(0);
    LCD_Clear(0, LCD_COLOR_WHITE);

    for (;;) {
        osMutexAcquire(shared_game_state_mutex, osWaitForever);
        lcd_maze_snapshot = shared_game_state.maze;
        lcd_drone_snapshot = shared_game_state.drone;
        lcd_num_holes_snapshot = shared_game_state.num_holes;
        lcd_num_waypoints_snapshot = shared_game_state.num_waypoints;
        lcd_next_waypoint_index_snapshot = shared_game_state.next_waypoint_index;
        lcd_waypoints_reached_snapshot = shared_game_state.waypoints_reached;
        lcd_elapsed_time_ms_snapshot = shared_game_state.elapsed_time_ms;
        lcd_status_snapshot = shared_game_state.status;
        lcd_last_run_result_snapshot = shared_game_state.last_run_result;
        lcd_tilt_deg_snapshot = shared_game_state.tilt_deg;
        for (uint16_t i = 0; i < lcd_num_holes_snapshot; i++) {
            lcd_holes_snapshot[i] = shared_game_state.holes[i];
        }
        for (uint16_t i = 0; i < lcd_num_waypoints_snapshot; i++) {
            lcd_waypoints_snapshot[i] = shared_game_state.waypoints[i];
        }
        osMutexRelease(shared_game_state_mutex);

        if (lcd_status_snapshot == GAME_MENU) {
            lcd_draw_menu();
        } else if (lcd_maze_snapshot.initialized) {
            const Vec2f origin_px = lcd_get_centered_maze_origin_px(&lcd_maze_snapshot);
            LCD_Clear(0, LCD_COLOR_WHITE);
            lcd_draw_hud();
            lcd_draw_tilt_indicator();
            lcd_draw_energy_bar(lcd_drone_snapshot.energy_mj);
            lcd_draw_waypoints(origin_px);
            lcd_draw_maze(&lcd_maze_snapshot, origin_px);
            for (uint16_t i = 0; i < lcd_num_holes_snapshot; i++) {
                lcd_draw_hole_mm(lcd_holes_snapshot[i].position.x, lcd_holes_snapshot[i].position.y, g_labyrinth_default_config.maze.hole_diameter_mm, origin_px);
            }
            lcd_draw_ball_mm(lcd_drone_snapshot.position.x, lcd_drone_snapshot.position.y, g_labyrinth_default_config.drone.diameter_mm, origin_px);
        }

        tick += period_ticks;
        osDelayUntil(tick);
    }
}
