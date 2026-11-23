#ifndef MAZE_DATA_H
#define MAZE_DATA_H

#pragma once
#include <stdint.h>

// Special neighbor codes
#define CELL_WALL -1
#define CELL_EXIT -2

// Helper macro to convert (row, col) into MAZE[] index (0..48)
#define CELL_IDX(r, c) ((r) * 7 + (c))

struct Cell {
  const char* name;
  int8_t north;
  int8_t south;
  int8_t east;
  int8_t west;
  bool hasLine;
  const char* exitRoute; // e.g. "SSSSSEESES"
};

const Cell MAZE[49] = {
  {"00", -1, 7, 1, -1, true, "SSSSSEESES"}, // N:WALL, S:10, E:01, W:WALL
  {"01", -1, 8, -1, 0, true, "SESWSSSESES"}, // N:WALL, S:11, E:WALL, W:00
  {"02", -1, 9, -1, -1, true, "SSWSSSESES"}, // N:WALL, S:12, E:WALL, W:WALL
  {"03", -1, 10, 4, -1, true, "SSESSWSWSES"}, // N:WALL, S:13, E:04, W:WALL
  {"04", -1, -1, -1, 3, true, "WSSESSWSWSES"}, // N:WALL, S:WALL, E:WALL, W:03
  {"05", -1, -1, 6, -1, true, "ESWWSSSWSWSES"}, // N:WALL, S:WALL, E:06, W:WALL
  {"06", -1, 13, -1, 5, true, "SWWSSSWSWSES"}, // N:WALL, S:16, E:WALL, W:05
  {"10", 0, 14, -1, -1, true, "SSSSEESES"}, // N:00, S:20, E:WALL, W:WALL
  {"11", 1, -1, 9, -1, true, "ESWSSSESES"}, // N:01, S:WALL, E:12, W:WALL
  {"12", 2, 16, -1, 8, true, "SWSSSESES"}, // N:02, S:22, E:WALL, W:11
  {"13", 3, 17, -1, -1, true, "SESSWSWSES"}, // N:03, S:23, E:WALL, W:WALL
  {"14", -1, 18, 12, -1, true, "SSSWSWSES"}, // N:WALL, S:24, E:15, W:WALL
  {"15", -1, -1, 13, 11, true, "WSSSWSWSES"}, // N:WALL, S:WALL, E:16, W:14
  {"16", 6, -1, -1, 12, true, "WWSSSWSWSES"}, // N:06, S:WALL, E:WALL, W:15
  {"20", 7, 21, -1, -1, true, "SSSEESES"}, // N:10, S:30, E:WALL, W:WALL
  {"21", -1, 22, 16, -1, true, "SSSESES"}, // N:WALL, S:31, E:22, W:WALL
  {"22", 9, 23, -1, 15, true, "WSSSESES"}, // N:12, S:32, E:WALL, W:21
  {"23", 10, -1, 18, -1, true, "ESSWSWSES"}, // N:13, S:WALL, E:24, W:WALL
  {"24", 11, 25, -1, 17, false, "SSWSWSES"}, // N:14, S:34, E:WALL, W:23
  {"25", -1, 26, 20, -1, true, "SESSSWWNENWWSWSES"}, // N:WALL, S:35, E:26, W:WALL
  {"26", -1, -1, -1, 19, true, "WSESSSWWNENWWSWSES"}, // N:WALL, S:WALL, E:WALL, W:25
  {"30", 14, 28, -1, -1, true, "SSEESES"}, // N:20, S:40, E:WALL, W:WALL
  {"31", 15, 29, -1, -1, true, "SSESES"}, // N:21, S:41, E:WALL, W:WALL
  {"32", 16, -1, 24, -1, true, "EESWSWSES"}, // N:22, S:WALL, E:33, W:WALL
  {"33", -1, -1, 25, 23, false, "ESWSWSES"}, // N:WALL, S:WALL, E:34, W:32
  {"34", 18, 32, -1, 24, true, "SWSWSES"}, // N:24, S:44, E:WALL, W:33
  {"35", 19, -1, 27, -1, true, "ESSSWWNENWWSWSES"}, // N:25, S:WALL, E:36, W:WALL
  {"36", -1, 34, -1, 26, true, "SSSWWNENWWSWSES"}, // N:WALL, S:46, E:WALL, W:35
  {"40", 21, 35, -1, -1, true, "SEESES"}, // N:30, S:50, E:WALL, W:WALL
  {"41", 22, 36, -1, -1, true, "SESES"}, // N:31, S:51, E:WALL, W:WALL
  {"42", -1, -1, 31, -1, true, "ESWSES"}, // N:WALL, S:WALL, E:43, W:WALL
  {"43", -1, 38, 32, 30, true, "SWSES"}, // N:WALL, S:53, E:44, W:42
  {"44", 25, -1, 33, 31, true, "WSWSES"}, // N:34, S:WALL, E:45, W:43
  {"45", -1, 40, -1, 32, true, "WWSWSES"}, // N:WALL, S:55, E:WALL, W:44
  {"46", 27, 41, -1, -1, true, "SSWWNENWWSWSES"}, // N:36, S:56, E:WALL, W:WALL
  {"50", 28, -1, 36, -1, true, "EESES"}, // N:40, S:WALL, E:51, W:WALL
  {"51", 29, 43, 37, 35, true, "ESES"}, // N:41, S:61, E:52, W:50
  {"52", -1, 44, 38, 36, true, "SES"}, // N:WALL, S:62, E:53, W:51
  {"53", 31, -1, -1, 37, true, "WSES"}, // N:43, S:WALL, E:WALL, W:52
  {"54", -1, 46, 40, -1, true, "ENWWSWSES"}, // N:WALL, S:64, E:55, W:WALL
  {"55", 33, -1, -1, 39, true, "NWWSWSES"}, // N:45, S:WALL, E:WALL, W:54
  {"56", 34, 48, -1, -1, true, "SWWNENWWSWSES"}, // N:46, S:66, E:WALL, W:WALL
  {"60", -1, -1, 43, -1, true, "ENESES"}, // N:WALL, S:WALL, E:61, W:WALL
  {"61", 36, -1, -1, 42, true, "NESES"}, // N:51, S:WALL, E:WALL, W:60
  {"62", 37, -1, 45, -1, true, "ES"}, // N:52, S:WALL, E:63, W:WALL
  {"63", -1, -2, -1, 44, true, "S"}, // N:WALL, S:EXIT, E:WALL, W:62
  {"64", 39, -1, 47, -1, true, "NENWWSWSES"}, // N:54, S:WALL, E:65, W:WALL
  {"65", -1, -1, 48, 46, true, "WNENWWSWSES"}, // N:WALL, S:WALL, E:66, W:64
  {"66", 41, -1, -1, 47, true, "WWNENWWSWSES"}, // N:56, S:WALL, E:WALL, W:65
};

const uint8_t START_CELL_IDX = 45; // '63'
const char EXPLORATION_ROUTE[] = "WNWSWENNNNSSSWNNNNNESENSSSEENWNNEWSSENEENWESWWSSSWWESNEESWSEENNNWNE";
const uint16_t EXPLORATION_LEN = 67;

#endif