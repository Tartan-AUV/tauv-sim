/**
 * @file comp.h
 * @brief RoboSub competition layouts and setup. The looks and prop specs they place
 *        (WoollettPool, LaneRope, ...) live in registry.h.
 *
 * Models are +Z up with their origin on the water surface. Layout transforms here are in that
 * "pool frame"; the caller passes world_T_pool to map it into Stonefish's NED world. The setup_*
 * functions at the bottom are what TauvSimulationManager::BuildScenario calls.
 */

#pragma once

#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "tauv_sim/registry.h"
#include "tauv_sim/scenario.h"
#include "tauv_sim/static_prop.h"

namespace comp {

/**
 * @brief Three lane ropes splitting the Woollett pool into four equal sections, in the pool frame.
 *
 * Each is a 75 ft (22.86 m) rope parallel to the short (25 yd) edge, spanning wall to wall along
 * Y, placed at x = -12.5, 0 and +12.5 m. The 50 m length is cut into four 12.5 m sections. The ropes
 * float on the surface.
 */
inline std::vector<props::PlacedProp> WoollettQuarterDividers() {
    constexpr int kDividers = WOOLLETT_SECTIONS - 1;
    const double section = WOOLLETT_LENGTH / (kDividers + 1);  // 12.5 m
    // Rope models run along X; rotate +90 deg about Z so they run along Y (across the pool).
    const sf::Quaternion across(sf::Vector3(0, 0, 1), M_PI / 2);

    std::vector<props::PlacedProp> dividers;
    for (int i = 0; i < kDividers; ++i) {
        const double x = -WOOLLETT_LENGTH / 2 + section * (i + 1);  // -12.5, 0, +12.5
        dividers.push_back(
            {LaneRope("lane_divider_" + std::to_string(i + 1)),
             sf::Transform(across, sf::Vector3(x, 0, 0))});
    }
    return dividers;
}

/**
 * @brief Every prop of the RoboSub 2026 scenarios, in the Woollett pool frame.
 *
 * Shared by all comp2026 variants (they differ only in the robot start); add new course props here.
 */
inline std::vector<props::PlacedProp> Comp2026Props() {
    std::vector<props::PlacedProp> placed = WoollettQuarterDividers();
    return placed;
}

// Robot starts are against the "front" long wall (y = -WOOLLETT_WIDTH / 2), facing away from it
// into the pool (+Y). Sections A..D run along +X.
// [m] front wall to robot centre: Osprey's hull reaches 0.295 m from its centre, so ~5 cm gap.
constexpr double COMP2026_START_WALL_OFFSET = 0.35;

/**
 * @brief Start frame at the centre of section `section` (0 = A ... 3 = D), next to the front wall.
 * @return pool_T_start: origin = start position on the surface, +X = heading (into the pool, +Y)
 */
inline sf::Transform Comp2026StartPose(int section) {
    const double width = WOOLLETT_LENGTH / WOOLLETT_SECTIONS;  // 12.5 m
    const double x = -WOOLLETT_LENGTH / 2 + width * (section + 0.5);  // -18.75, -6.25, 6.25, 18.75
    const double y = -WOOLLETT_WIDTH / 2 + COMP2026_START_WALL_OFFSET;
    const sf::Quaternion face_plus_y(sf::Vector3(0, 0, 1), M_PI / 2);  // start +X -> pool +Y
    return sf::Transform(face_plus_y, sf::Vector3(x, y, 0));
}

// ---------------------------------------------------------------------------------------------
// Setup entry points (implemented in comp.cpp). `assets_path` has a trailing slash; world_T_pool
// maps the pool frame (+Z up, origin on the water surface) into the simulation world.

/** @brief Creates every competition look. Call once before any other comp setup. */
void create_looks(sf::SimulationManager& sim, const std::string& assets_path);

/** @brief Adds the Woollett pool and sets competition water (no suspended particles). */
std::vector<sf::StaticEntity*> setup_woollett_pool(sf::SimulationManager& sim,
                                                   const std::string& assets_path,
                                                   const sf::Transform& world_T_pool);

/** @brief What a comp2026 scenario added, and where the robot should start (comp2026A-D). */
struct Scenario2026 {
    std::vector<sf::StaticEntity*> entities;     ///< created props (owned by Stonefish)
    std::optional<sf::Transform> world_T_start;  ///< start frame for AlignStartPose, if any
};

/**
 * @brief Adds the RoboSub 2026 course props (Comp2026Props) and picks the robot start.
 * @param scenario must be one of the comp2026 scenarios
 */
Scenario2026 setup_2026_scenario(sf::SimulationManager& sim,
                                 const std::string& assets_path,
                                 const sf::Transform& world_T_pool,
                                 Scenario scenario);

}  // namespace comp
