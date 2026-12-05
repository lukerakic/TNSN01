#pragma once
#include <stdint.h>
#include "cell.h"

#define CELL_WALL -1
#define CELL_EXIT -2

#define MAZE_ROWS 7
#define MAZE_COLS 7

constexpr Coordinate START_CELL_COORDINATE      = {6, 3};
constexpr Coordinate EXIT_CELL_COORDINATE       = {6, 3};
const DIRECTIONS     EXIT_DIRECTION  = DIRECTIONS::SOUTH;


static_assert(START_CELL_COORDINATE.row == 6 && START_CELL_COORDINATE.col == 3,
              "Coordinate must be declared as { row, col } for START_CELL_COORDINATE and EXIT_CELL_COORDINATE");

extern const DIRECTIONS ROUTE_FOR_STRATEGY_MAP[];
const uint16_t ROUTE_FOR_STRATEGY_MAP_LEN = 67;

extern const TURN_ACTION ROUTE_FOR_STRATEGY_ROUTE[];
extern const uint16_t ROUTE_FOR_STRATEGY_ROUTE_LEN;

uint8_t indexOfCoordinate(Coordinate cord);

const Cell& cellAt(Coordinate cord);

Coordinate neighborCoordinate(Coordinate cord, DIRECTIONS d);

int8_t neighborIndex(Coordinate cord, DIRECTIONS d);

const Cell* neighborCell(Coordinate cord, DIRECTIONS d);
