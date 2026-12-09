/*****************************************************************************
 * Copyright (c) 2014-2026 OpenRCT2 developers
 *
 * For a complete list of all authors, please refer to contributors.md
 * Interested in contributing? Visit https://github.com/OpenRCT2/OpenRCT2
 *
 * OpenRCT2 is licensed under the GNU General Public License version 3.
 *****************************************************************************/

#include "TestData.h"

#include <algorithm>
#include <bit>
#include <gtest/gtest.h>
#include <memory>
#include <openrct2/Context.h>
#include <openrct2/Game.h>
#include <openrct2/GameState.h>
#include <openrct2/OpenRCT2.h>
#include <openrct2/actions/CommandFlag.h>
#include <openrct2/core/Numerics.hpp>
#include <openrct2/entity/Guest.h>
#include <openrct2/peep/GuestPathfinding.h>
#include <openrct2/scenario/Scenario.h>
#include <openrct2/world/Footpath.h>
#include <openrct2/world/Map.h>
#include <openrct2/world/tile_element/PathElement.h>
#include <openrct2/world/tile_element/SurfaceElement.h>
#include <openrct2/world/tile_element/TileElement.h>
#include <string>
#include <vector>

using namespace OpenRCT2;

namespace
{
    struct Layout
    {
        const char* name;
        std::vector<std::string> rows;
    };

    // '.' footpath, 'S' start (footpath), 'G' goal (footpath), anything else: no footpath.
    // The layout is placed with its top left corner at kOrigin.
    constexpr TileCoordsXY kOrigin{ 4, 4 };
} // namespace

class GuestLineOfSightTest : public testing::Test
{
public:
    static void SetUpTestCase()
    {
        gOpenRCT2Headless = true;
        gOpenRCT2NoGraphics = true;
        _context = CreateContext();
        ASSERT_TRUE(_context->Initialise());
        GetContext()->LoadParkFromFile(TestData::GetParkPath("pathfinding-tests.sv6"));
        GameLoadInit();

        // Reuse the footpath objects of the loaded park.
        for (int32_t y = 0; y < getGameState().mapSize.y && !_pathFound; y++)
        {
            for (int32_t x = 0; x < getGameState().mapSize.x && !_pathFound; x++)
            {
                for (auto* element = MapGetFirstElementAt(TileCoordsXY{ x, y }); element != nullptr; element++)
                {
                    if (auto* path = element->asPath(); path != nullptr && !path->isQueue())
                    {
                        _surfaceIndex = path->getSurfaceEntryIndex();
                        _railingsIndex = path->getRailingsEntryIndex();
                        _pathFound = true;
                        break;
                    }
                    if (element->isLastForTile())
                        break;
                }
            }
        }
        ASSERT_TRUE(_pathFound);
    }

    static void TearDownTestCase()
    {
        _context = nullptr;
    }

protected:
    struct Result
    {
        int32_t steps;
        bool reached;
    };

    static void BuildLayout(const Layout& layout, TileCoordsXYZ& start, TileCoordsXYZ& goal)
    {
        MapInit({ 128, 128 }, Drawing::Colour::grey);
        const auto flags = GameActions::CommandFlags{ GameActions::CommandFlag::apply };
        for (size_t row = 0; row < layout.rows.size(); row++)
        {
            const auto& line = layout.rows[row];
            for (size_t column = 0; column < line.size(); column++)
            {
                const char c = line[column];
                if (c != '.' && c != 'S' && c != 'G')
                    continue;
                const TileCoordsXY tile{ kOrigin.x + static_cast<int32_t>(column), kOrigin.y + static_cast<int32_t>(row) };
                const auto coords = tile.toCoordsXY();
                const auto z = MapGetSurfaceElementAt(coords)->getBaseZ();
                auto* path = TileElementInsert<PathElement>({ coords, z }, 0b1111);
                path->setClearanceZ(z + kPathClearance);
                path->setSurfaceEntryIndex(_surfaceIndex);
                path->setRailingsEntryIndex(_railingsIndex);
                FootpathConnectEdges(coords, reinterpret_cast<TileElement*>(path), flags);
                const TileCoordsXYZ loc{ TileCoordsXYZ{ CoordsXYZ{ coords, z } } };
                if (c == 'S')
                    start = loc;
                if (c == 'G')
                    goal = loc;
            }
        }
        // Run the wide path flag update over the whole map, in the order the game does.
        for (int32_t pass = 0; pass < 2; pass++)
            for (int32_t y = 0; y < 128; y++)
                for (int32_t x = 0; x < 128; x++)
                    FootpathUpdatePathWideFlags(TileCoordsXY{ x, y }.toCoordsXY());
    }

    // Mirrors CalculateNextDestination for a guest heading for a goal: no backtracking unless at a dead end,
    // wide paths are avoided when a thin path is available, and junctions use ChooseDirection.
    static Result Walk(TileCoordsXYZ pos, const TileCoordsXYZ& goal, int32_t maxSteps)
    {
        auto* guest = Guest::generate(pos.toCoordsXYZ().toTileCentre());
        guest->outsideOfPark = false;
        guest->peepDirection = 0;
        guest->resetPathfindGoal();
        Result result{ 0, false };
        for (; result.steps < maxSteps; result.steps++)
        {
            if (pos == goal)
            {
                result.reached = true;
                break;
            }
            guest->nextLoc = pos.toCoordsXYZ();
            auto* path = MapGetFootpathElement(pos.toCoordsXYZ());
            uint8_t edges = path->getEdges();
            const uint8_t back = result.steps == 0 ? 0 : 1 << DirectionReverse(guest->peepDirection);
            if (edges & ~back)
                edges &= ~back;
            Direction direction = kInvalidDirection;
            if (std::popcount(edges) == 1)
                direction = Numerics::bitScanForward(static_cast<uint32_t>(edges));
            else
                direction = PathFinding::ChooseDirection(pos, goal, *guest, true, RideId::GetNull());
            if (direction == kInvalidDirection)
            {
                guest->resetPathfindGoal();
                direction = Numerics::bitScanForward(static_cast<uint32_t>(edges));
            }
            guest->peepDirection = direction;
            pos += TileDirectionDelta[direction];
        }
        PeepEntityRemove(guest);
        return result;
    }

    static Result Run(const Layout& layout, bool lineOfSight)
    {
        TileCoordsXYZ start, goal;
        BuildLayout(layout, start, goal);
        ScenarioRandSeed(0x12345678, 0x87654321);
        PathFinding::SetGuestLineOfSightEnabled(lineOfSight);
        auto result = Walk(start, goal, 600);
        PathFinding::SetGuestLineOfSightEnabled(true);
        return result;
    }

private:
    static std::shared_ptr<IContext> _context;
    static ObjectEntryIndex _surfaceIndex;
    static ObjectEntryIndex _railingsIndex;
    static bool _pathFound;
};

std::shared_ptr<IContext> GuestLineOfSightTest::_context;
ObjectEntryIndex GuestLineOfSightTest::_surfaceIndex;
ObjectEntryIndex GuestLineOfSightTest::_railingsIndex;
bool GuestLineOfSightTest::_pathFound;

static std::string Repeat(char c, size_t n)
{
    return std::string(n, c);
}

static std::vector<Layout> MakeLayouts()
{
    std::vector<Layout> layouts;

    // Goal across a lake: a spur points straight at it but dead-ends; the real route goes around.
    auto detour = [](const char* name, size_t length, bool twoLanes) {
        Layout layout{ name, {} };
        layout.rows.push_back("G" + Repeat('.', length - 1));
        for (int i = 0; i < 12; i++)
        {
            std::string row(length, ' ');
            row[length - 1] = '.';
            if (i >= 5)
                row[0] = '.';
            layout.rows.push_back(row);
        }
        if (twoLanes)
            layout.rows.push_back(Repeat('.', length));
        layout.rows.push_back("S" + Repeat('.', length - 1));
        return layout;
    };
    layouts.push_back(detour("Detour, one lane, 30", 30, false));
    layouts.push_back(detour("Detour, two lanes, 30", 30, true));

    // As above, but the spur leads into a block of paths near the goal that does not connect to it.
    // The search can reach the block easily, so it is a trap unless the real route is found.
    auto trap = [](const char* name, size_t length, bool twoLanes) {
        Layout layout{ name, {} };
        layout.rows.push_back("G" + Repeat('.', length - 1));
        for (int i = 1; i <= 12; i++)
        {
            std::string row(length, ' ');
            row[length - 1] = '.';
            if (i >= 4 && i <= 10)
            {
                // A 7x7 block with a cross in the middle.
                for (int x = 0; x < 7; x++)
                    if (i == 4 || i == 7 || i == 10 || x == 0 || x == 3 || x == 6)
                        row[x] = '.';
            }
            if (i > 10)
                row[0] = '.';
            layout.rows.push_back(row);
        }
        if (twoLanes)
            layout.rows.push_back(Repeat('.', length));
        layout.rows.push_back("S" + Repeat('.', length - 1));
        return layout;
    };
    layouts.push_back(trap("Trap, one lane, 60", 60, false));
    layouts.push_back(trap("Trap, two lanes, 60", 60, true));

    // A straight corridor with many side branches; the goal is at the end of the corridor.
    auto comb = [](const char* name, size_t length) {
        Layout layout{ name, {} };
        std::string teeth(length, ' ');
        for (size_t i = 2; i < length - 1; i += 2)
            teeth[i] = '.';
        std::string back = teeth;
        for (size_t i = 2; i < length - 1; i++)
            back[i] = '.';
        layout.rows.push_back(back);
        layout.rows.push_back(teeth);
        layout.rows.push_back("S" + Repeat('.', length - 2) + "G");
        layout.rows.push_back(teeth);
        return layout;
    };
    layouts.push_back(comb("Comb, goal 30 tiles ahead", 31));

    // A grid of one lane paths with a junction every four tiles.
    {
        Layout layout{ "Grid 9x9 blocks", {} };
        const size_t size = 37;
        for (size_t y = 0; y < size; y++)
        {
            std::string row(size, ' ');
            for (size_t x = 0; x < size; x++)
                if (x % 4 == 0 || y % 4 == 0)
                    row[x] = '.';
            layout.rows.push_back(row);
        }
        layout.rows[0][0] = 'S';
        layout.rows[size - 1][size - 1] = 'G';
        layouts.push_back(layout);
    }

    // A grid of one lane paths crossed by two lane avenues.
    {
        const size_t size = 37;
        Layout layout{ "Grid with avenues", {} };
        for (size_t y = 0; y < size; y++)
        {
            std::string row(size, ' ');
            for (size_t x = 0; x < size; x++)
                if (x % 4 == 0 || y % 4 == 0 || x % 12 == 1 || y % 12 == 1)
                    row[x] = '.';
            layout.rows.push_back(row);
        }
        layout.rows[0][0] = 'S';
        layout.rows[size - 1][size - 1] = 'G';
        layouts.push_back(layout);
    }

    // A plaza between the guest and the goal.
    {
        Layout layout{ "Plaza 8x8", {} };
        layout.rows.push_back("S....          ");
        for (int i = 0; i < 8; i++)
            layout.rows.push_back("    ........   ");
        layout.rows.push_back("          .....G");
        layouts.push_back(layout);
    }
    return layouts;
}

// Line of sight must never make a guest take longer to reach its goal.
TEST_F(GuestLineOfSightTest, NoLayoutGetsWorse)
{
    for (const auto& layout : MakeLayouts())
    {
        const auto without = Run(layout, false);
        const auto with = Run(layout, true);
        EXPECT_TRUE(with.reached) << layout.name;
        if (without.reached)
            EXPECT_LE(with.steps, without.steps) << layout.name;
    }
}

// On a two lane road the wide path grid adds a thin junction every 8 tiles. Without line of sight
// these use up the junction search limit, and a guest trying to get around a lake to a goal 60 tiles
// away never finds the way. With line of sight the junctions along the road are free.
TEST_F(GuestLineOfSightTest, TwoLaneRoadAroundLake)
{
    const auto layout = MakeLayouts();
    const auto it = std::find_if(
        layout.begin(), layout.end(), [](const Layout& l) { return std::string(l.name) == "Trap, two lanes, 60"; });
    ASSERT_NE(it, layout.end());
    EXPECT_FALSE(Run(*it, false).reached);
    EXPECT_TRUE(Run(*it, true).reached);
}
