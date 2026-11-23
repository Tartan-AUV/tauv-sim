/**
 * @file registry.h
 * @brief Shared registries for tauv_sim: materials, looks, link names and static prop definitions.
 *
 * Prop models are +Z up with their origin on the water surface ("pool frame"); placing them in the
 * world is up to the caller (see comp.h for the competition layouts).
 */

#pragma once

#include <StonefishCommon.h>
#include <core/SimulationManager.h>

#include <array>
#include <cmath>
#include <string>

#include "static_prop.h"

struct Material {
    std::string name;
    float density;
    float restitution;
};

struct Look {
    std::string name;
    sf::Color color;
    float roughness;
    float metalness;
    float reflectivity;
    // Optional texture paths, relative to the assets directory ("" = untextured).
    std::string albedo_texture = "";
    std::string normal_texture = "";  // tangent-space normal map (OpenGL convention)
};

/**
 * @brief Creates a look in Stonefish, resolving its texture paths against the assets directory.
 * @param assets_path assets directory, with a trailing slash
 */
inline void create_look(sf::SimulationManager& sim, const Look& look, const std::string& assets_path) {
    const auto full_path = [&](const std::string& rel) {
        return rel.empty() ? rel : assets_path + rel;
    };
    sim.CreateLook(look.name,
                   look.color,
                   look.roughness,
                   look.metalness,
                   look.reflectivity,
                   full_path(look.albedo_texture),
                   full_path(look.normal_texture));
}

namespace materials {

static const auto ALUMINUM = Material{"aluminum", 2700.0, 0.8};

static const auto POOL = Material{"pool", 1000.0, 0.5};

static const auto PLASTIC = Material{"plastic", 2000.0, 0.6};

static const auto all_materials = std::array{
    ALUMINUM,
    POOL,
    PLASTIC,
};

}  // namespace materials

namespace looks {

static const auto OSPREY_RED_HULL =
    Look{"osprey_red_hull", sf::Color::RGB(1.0F, 0.0F, 0.0F), 0.8F, 0.8F, 0.1F};

static const auto OSPREY_BLUE_PROP = Look{
    "osprey_blue_prop",
    sf::Color::RGB(0.0F, 0.0F, 0.5F),
    0.3F,
    0.0F,
    0.1F,
};

static const auto GLASS = Look{
    "glass",
    sf::Color::RGB(0.2F, 0.2F, 0.275F),
    0.0F,
    0.25F,
    1.0F,
};

// UC pool (assets/UC); textured looks use a white base color.
static const std::string UC_TEX = "UC/textures/";

static const auto POOL_TILE_LIGHT_GRAY_1IN = Look{"pool_tile_light_gray_1in",
                                                  sf::Color::RGB(1.0F, 1.0F, 1.0F),
                                                  0.9F,
                                                  0.0F,
                                                  0.0F,
                                                  UC_TEX + "tile_light_1in.png",
                                                  UC_TEX + "tile_light_1in_normal.png"};

/** @brief Looks created for every scenario. */
static const auto all_looks = std::array{
    OSPREY_RED_HULL,
    OSPREY_BLUE_PROP,
    POOL_TILE_LIGHT_GRAY_1IN,
    GLASS,
};

// Woollett competition pool (assets/comp_common/woollett). Values mirror the model's .mtl files
// (Ks 0.05, Ns 10 -> rough, non-metallic); textured looks use a white base color.
static const std::string WOOLLETT_TEX = "comp_common/woollett/textures/";

static const auto POOL_STONE = Look{"pool_stone",
                                    sf::Color::RGB(1.0F, 1.0F, 1.0F),
                                    0.9F,
                                    0.0F,
                                    0.0F,
                                    WOOLLETT_TEX + "pool_stone.png",
                                    WOOLLETT_TEX + "pool_stone_normal.png"};

static const auto POOL_TILE_BAND_5IN = Look{"pool_tile_band_5in",
                                            sf::Color::RGB(1.0F, 1.0F, 1.0F),
                                            0.9F,
                                            0.0F,
                                            0.0F,
                                            WOOLLETT_TEX + "tile_band_5in.png",
                                            WOOLLETT_TEX + "tile_band_5in_normal.png"};

static const auto POOL_TILE_DARK_1IN = Look{"pool_tile_dark_1in",
                                            sf::Color::RGB(1.0F, 1.0F, 1.0F),
                                            0.9F,
                                            0.0F,
                                            0.0F,
                                            WOOLLETT_TEX + "tile_dark_1in.png",
                                            WOOLLETT_TEX + "tile_dark_1in_normal.png"};

static const auto POOL_TILE_MEDIUM_1IN = Look{"pool_tile_medium_1in",
                                              sf::Color::RGB(1.0F, 1.0F, 1.0F),
                                              0.9F,
                                              0.0F,
                                              0.0F,
                                              WOOLLETT_TEX + "tile_medium_1in.png",
                                              WOOLLETT_TEX + "tile_medium_1in_normal.png"};

static const auto POOL_DECK_CONCRETE =
    Look{"pool_deck_concrete", sf::Color::RGB(0.72F, 0.70F, 0.66F), 0.9F, 0.0F, 0.0F};

// Lane ropes (assets/comp_common/lane_dividers): plastic float discs plus steel and tensioner parts.
// Colours mirror the models' .mtl files; every colour variant reuses these five looks.
static const auto LANE_RED = Look{"lane_red", sf::Color::RGB(0.86F, 0.07F, 0.09F), 0.5F, 0.0F, 0.05F};
static const auto LANE_WHITE =
    Look{"lane_white", sf::Color::RGB(0.95F, 0.95F, 0.95F), 0.5F, 0.0F, 0.05F};
static const auto LANE_BLUE = Look{"lane_blue", sf::Color::RGB(0.05F, 0.22F, 0.72F), 0.5F, 0.0F, 0.05F};
static const auto LANE_STEEL =
    Look{"lane_steel", sf::Color::RGB(0.62F, 0.63F, 0.65F), 0.4F, 1.0F, 0.2F};
static const auto LANE_TENSIONER =
    Look{"lane_tensioner", sf::Color::RGB(0.90F, 0.90F, 0.88F), 0.6F, 0.0F, 0.05F};

/** @brief Competition looks (Woollett pool, lane ropes), created by comp::create_looks. */
static const auto comp_looks = std::array{
    POOL_STONE,
    POOL_TILE_BAND_5IN,
    POOL_TILE_DARK_1IN,
    POOL_TILE_MEDIUM_1IN,
    POOL_DECK_CONCRETE,
    LANE_RED,
    LANE_WHITE,
    LANE_BLUE,
    LANE_STEEL,
    LANE_TENSIONER,
};

}  // namespace looks

namespace links {

using Link = std::string;

const Link OSPREY_BASE = "osprey_base";

const Link OSPREY_PRESSURE = "osprey_pressure";

}  // namespace links

// ---------------------------------------------------------------------------------------------
// Static prop definitions

/** @brief The simple Irvine pool (single mesh, no textures, exact triangle-mesh collision). */
inline props::StaticPropSpec BasicPool() {
    return props::StaticPropSpec{
        "pool",
        {{"pool/irvine_pool.obj", ""}},
        props::collision::VisualMesh{},
        materials::POOL.name,
    };
}

/** @brief UC pool: exact triangle-mesh collision on every part. */
inline props::StaticPropSpec UCPool() {
    const std::string dir = "UC/by_material/CMU_Cohon_Pool_";
    return props::StaticPropSpec{
        "pool",
        {
            {dir + "deck_concrete.obj", looks::POOL_STONE.name},
            {dir + "steel.obj", looks::OSPREY_BLUE_PROP.name},
            {dir + "tile_band_5in.obj", looks::POOL_TILE_BAND_5IN.name},
            {dir + "tile_light_1in.obj", looks::POOL_TILE_LIGHT_GRAY_1IN.name},
             {dir + "tile_dark_1in.obj", looks::POOL_TILE_DARK_1IN.name},
            {dir + "window_glass.obj", looks::GLASS.name},
        },
        props::collision::VisualMesh{},
        materials::POOL.name,
    };
}

// Woollett basin, inside the walls (50 m x 25 yd); pool frame origin = centre of the water surface.
constexpr double WOOLLETT_LENGTH = 50.0;  // along X
constexpr double WOOLLETT_WIDTH = 22.86;  // along Y
constexpr int WOOLLETT_SECTIONS = 4;      // equal sections along X, split by lane dividers

/** @brief Woollett competition pool: exact triangle-mesh collision on every part. */
inline props::StaticPropSpec WoollettPool() {
    const std::string dir = "comp_common/woollett/by_material/Woollett_CompetitionPool_";
    return props::StaticPropSpec{
        "pool",
        {
            {dir + "pool_stone.obj", looks::POOL_STONE.name},
            {dir + "tile_band_5in.obj", looks::POOL_TILE_BAND_5IN.name},
            {dir + "deck_concrete.obj", looks::POOL_DECK_CONCRETE.name},
            {dir + "tile_dark_1in.obj", looks::POOL_TILE_DARK_1IN.name},
            {dir + "tile_medium_1in.obj", looks::POOL_TILE_MEDIUM_1IN.name},
        },
        props::collision::VisualMesh{},
        materials::POOL.name,
    };
}

/** @brief Tip-to-tip length of the lane rope model [m] (75 ft). */
constexpr double LANE_ROPE_LENGTH = 75 * 0.3048;

/**
 * @brief Antiwave-style 75 ft tricolor lane rope (assets/comp_common/lane_dividers), rope along X,
 *        centred on the origin, axis on the water surface.
 *
 * The visual mesh is ~64k triangles, so collision is a single capsule of the float radius instead.
 */
inline props::StaticPropSpec LaneRope(const std::string& name) {
    constexpr double kFloatRadius = 4.75 * 0.0254 / 2;  // 4.75" float discs

    const std::string R = looks::LANE_RED.name, W = looks::LANE_WHITE.name,
                      B = looks::LANE_BLUE.name;
    // Slot colours in slot order lead, sec0..sec5 (from the model's .mtl file)
    const std::array<std::string, 7> slots = {R, W, B, R, W, B, R};

    const std::string stem =
        "comp_common/lane_dividers/by_material/LaneRope_75ft_LOD1_Tricolor_Cycle_";
    props::StaticPropSpec spec{name, {}, {}, materials::PLASTIC.name};
    spec.parts.push_back({stem + "lead.obj", slots[0]});
    for (int i = 0; i < 6; ++i) {
        spec.parts.push_back({stem + "sec" + std::to_string(i) + ".obj", slots[i + 1]});
    }
    spec.parts.push_back({stem + "steel.obj", looks::LANE_STEEL.name});
    spec.parts.push_back({stem + "tensioner_body.obj", looks::LANE_TENSIONER.name});

    // Capsule axis is local Z; rotate +90 deg about Y so it runs along the rope (X).
    spec.collision = props::collision::Capsule{
        kFloatRadius,
        LANE_ROPE_LENGTH,
        sf::Transform(sf::Quaternion(sf::Vector3(0, 1, 0), M_PI / 2), sf::Vector3(0, 0, 0))};
    return spec;
}
