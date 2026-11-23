#include "maze_data.h"

static const Cell MAZE[] = {
  { true,  false, false, true,   false, true,  true,  false,  DIRECTIONS::SOUTH  },  // 00
  { true,  true,  false, false,  false, false, true,  true,   DIRECTIONS::SOUTH  },  // 01
  { true,  true,  false, true,   false, false, true,  false,  DIRECTIONS::SOUTH  },  // 02
  { true,  false, false, true,   false, true,  true,  false,  DIRECTIONS::SOUTH  },  // 03
  { true,  true,  true,  false,  false, false, false, true,   DIRECTIONS::WEST   },  // 04
  { true,  false, true,  true,   false, true,  false, false,  DIRECTIONS::EAST   },  // 05
  { true,  true,  false, false,  false, false, true,  true,   DIRECTIONS::SOUTH  },  // 06
  { false, true,  false, true,   true,  false, true,  false,  DIRECTIONS::SOUTH  },  // 10
  { false, false, true,  true,   true,  true,  false, false,  DIRECTIONS::EAST   },  // 11
  { false, true,  false, false,  true,  false, true,  true,   DIRECTIONS::SOUTH  },  // 12
  { false, true,  false, true,   true,  false, true,  false,  DIRECTIONS::SOUTH  },  // 13
  { true,  false, false, true,   false, true,  true,  false,  DIRECTIONS::SOUTH  },  // 14
  { true,  false, true,  false,  false, true,  false, true,   DIRECTIONS::WEST   },  // 15
  { false, true,  true,  false,  true,  false, false, true,   DIRECTIONS::WEST   },  // 16
  { false, true,  false, true,   true,  false, true,  false,  DIRECTIONS::SOUTH  },  // 20
  { true,  false, false, true,   false, true,  true,  false,  DIRECTIONS::SOUTH  },  // 21
  { false, true,  false, false,  true,  false, true,  true,   DIRECTIONS::WEST   },  // 22
  { false, false, true,  true,   true,  true,  false, false,  DIRECTIONS::EAST   },  // 23
  { false, true,  false, false,  false, false, false, false,  DIRECTIONS::SOUTH  },  // 24
  { true,  false, false, true,   false, true,  true,  false,  DIRECTIONS::SOUTH  },  // 25
  { true,  true,  true,  false,  false, false, false, true,   DIRECTIONS::WEST   },  // 26
  { false, true,  false, true,   true,  false, true,  false,  DIRECTIONS::SOUTH  },  // 30
  { false, true,  false, true,   true,  false, true,  false,  DIRECTIONS::SOUTH  },  // 31
  { false, false, true,  true,   true,  true,  false, false,  DIRECTIONS::EAST   },  // 32
  { true,  false, true,  false,  false, false, false, false,  DIRECTIONS::EAST   },  // 33
  { false, true,  false, false,  true,  false, true,  true,   DIRECTIONS::SOUTH  },  // 34
  { false, false, true,  true,   true,  true,  false, false,  DIRECTIONS::EAST   },  // 35
  { true,  true,  false, false,  false, false, true,  true,   DIRECTIONS::SOUTH  },  // 36
  { false, true,  false, true,   true,  false, true,  false,  DIRECTIONS::SOUTH  },  // 40
  { false, true,  false, true,   true,  false, true,  false,  DIRECTIONS::SOUTH  },  // 41
  { true,  false, true,  true,   false, true,  false, false,  DIRECTIONS::EAST   },  // 42
  { true,  false, false, false,  false, true,  true,  true,   DIRECTIONS::SOUTH  },  // 43
  { false, false, true,  false,  true,  true,  false, true,   DIRECTIONS::WEST   },  // 44
  { true,  true,  false, false,  false, false, true,  true,   DIRECTIONS::WEST   },  // 45
  { false, true,  false, true,   true,  false, true,  false,  DIRECTIONS::SOUTH  },  // 46
  { false, false, true,  true,   true,  true,  false, false,  DIRECTIONS::EAST   },  // 50
  { false, false, false, false,  true,  true,  true,  true,   DIRECTIONS::EAST   },  // 51
  { true,  false, false, false,  false, true,  true,  true,   DIRECTIONS::SOUTH  },  // 52
  { false, true,  true,  false,  true,  false, false, true,   DIRECTIONS::WEST   },  // 53
  { true,  false, false, true,   false, true,  true,  false,  DIRECTIONS::EAST   },  // 54
  { false, true,  true,  false,  true,  false, false, true,   DIRECTIONS::NORTH  },  // 55
  { false, true,  false, true,   true,  false, true,  false,  DIRECTIONS::SOUTH  },  // 56
  { true,  false, true,  true,   false, true,  false, false,  DIRECTIONS::EAST   },  // 60
  { false, true,  true,  false,  true,  false, false, true,   DIRECTIONS::NORTH  },  // 61
  { false, false, true,  true,   true,  true,  false, false,  DIRECTIONS::EAST   },  // 62
  { true,  true,  false, false,  false, false, true,  true,   DIRECTIONS::SOUTH  },  // 63
  { false, false, true,  true,   true,  true,  false, false,  DIRECTIONS::NORTH  },  // 64
  { true,  false, true,  false,  false, true,  false, true,   DIRECTIONS::WEST   },  // 65
  { false, true,  true,  false,  true,  false, false, true,   DIRECTIONS::WEST   },  // 66
};
static_assert(sizeof(MAZE) / sizeof(MAZE[0]) == MAZE_ROWS * MAZE_COLS,
              "MAZE needs exactly one row per cell");

const DIRECTIONS EXPLORATION_ROUTE[] = {
  DIRECTIONS::WEST, DIRECTIONS::NORTH, DIRECTIONS::WEST, DIRECTIONS::SOUTH, DIRECTIONS::WEST, DIRECTIONS::EAST,
  DIRECTIONS::NORTH, DIRECTIONS::NORTH, DIRECTIONS::NORTH, DIRECTIONS::NORTH, DIRECTIONS::SOUTH, DIRECTIONS::SOUTH,
  DIRECTIONS::SOUTH, DIRECTIONS::WEST, DIRECTIONS::NORTH, DIRECTIONS::NORTH, DIRECTIONS::NORTH, DIRECTIONS::NORTH,
  DIRECTIONS::NORTH, DIRECTIONS::EAST, DIRECTIONS::SOUTH, DIRECTIONS::EAST, DIRECTIONS::NORTH, DIRECTIONS::SOUTH,
  DIRECTIONS::SOUTH, DIRECTIONS::SOUTH, DIRECTIONS::EAST, DIRECTIONS::EAST, DIRECTIONS::NORTH, DIRECTIONS::WEST,
  DIRECTIONS::NORTH, DIRECTIONS::NORTH, DIRECTIONS::EAST, DIRECTIONS::WEST, DIRECTIONS::SOUTH, DIRECTIONS::SOUTH,
  DIRECTIONS::EAST, DIRECTIONS::NORTH, DIRECTIONS::EAST, DIRECTIONS::EAST, DIRECTIONS::NORTH, DIRECTIONS::WEST,
  DIRECTIONS::EAST, DIRECTIONS::SOUTH, DIRECTIONS::WEST, DIRECTIONS::WEST, DIRECTIONS::SOUTH, DIRECTIONS::SOUTH,
  DIRECTIONS::SOUTH, DIRECTIONS::WEST, DIRECTIONS::WEST, DIRECTIONS::EAST, DIRECTIONS::SOUTH, DIRECTIONS::NORTH,
  DIRECTIONS::EAST, DIRECTIONS::EAST, DIRECTIONS::SOUTH, DIRECTIONS::WEST, DIRECTIONS::SOUTH, DIRECTIONS::EAST,
  DIRECTIONS::EAST, DIRECTIONS::NORTH, DIRECTIONS::NORTH, DIRECTIONS::NORTH, DIRECTIONS::WEST, DIRECTIONS::NORTH,
  DIRECTIONS::EAST,
};
static_assert(sizeof(EXPLORATION_ROUTE) / sizeof(EXPLORATION_ROUTE[0]) == EXPLORATION_LEN,
              "EXPLORATION_LEN in maze_data.h doesn't match EXPLORATION_ROUTE");

uint8_t indexOfCoordinate(Coordinate cord) {
  return uint8_t(cord.row * MAZE_COLS + cord.col);
}

const Cell& cellAt(Coordinate cord) {
  return MAZE[indexOfCoordinate(cord)];
}

Coordinate neighborCoordinate(Coordinate cord, DIRECTIONS d) {
  switch (d) {
    case DIRECTIONS::NORTH: cord.row--; break;
    case DIRECTIONS::EAST:  cord.col++; break;
    case DIRECTIONS::SOUTH: cord.row++; break;
    case DIRECTIONS::WEST:  cord.col--; break;
  }
  return cord;
}

int8_t neighborIndex(Coordinate cord, DIRECTIONS d) {
  bool isExit = cord.row == EXIT_CELL_COORDINATE.row && cord.col == EXIT_CELL_COORDINATE.col && d == EXIT_DIRECTION;
  if (isExit) return CELL_EXIT;
  if (MAZE[indexOfCoordinate(cord)].hasWall(d)) return CELL_WALL;
  return int8_t(indexOfCoordinate(neighborCoordinate(cord, d)));
}

const Cell* neighborCell(Coordinate cord, DIRECTIONS d) {
  int8_t n = neighborIndex(cord, d);
  return n >= 0 ? &MAZE[n] : nullptr;
}