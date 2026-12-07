#pragma once
#include <stdint.h>
#include <Arduino.h>

// Map directions, relative to cell (0,0) in the top left corner:
// NORTH = lower row, SOUTH = higher row, WEST = lower col, EAST = higher col.
enum class DIRECTIONS : uint8_t{
    NORTH,
    EAST,
    SOUTH,
    WEST,
};

struct Coordinate{
    uint8_t row;
    uint8_t col;
};

enum class TURN_ACTION : uint8_t {
    STRAIGHT,
    LEFT,
    RIGHT,
    AROUND,
    UNKNOWN,
};

enum class NAVIGATION_STRATEGY : uint8_t {
    MAP,
    ROUTE,
    RANDOM
};

inline float turnActionToAngle(TURN_ACTION turnAction){
    switch (turnAction)
    {
    case TURN_ACTION::STRAIGHT:
        return 0;

    case TURN_ACTION::LEFT:
        return 90.0;
    
    case TURN_ACTION::RIGHT:
        return -90.0;
    
    case TURN_ACTION::AROUND:
        return 180.0;
    
    default:
        return 0;
    }
}

inline const __FlashStringHelper* turnActionToString(TURN_ACTION turnAction){
    switch (turnAction)
    {
    case TURN_ACTION::STRAIGHT: return F("STRAIGHT");
    case TURN_ACTION::LEFT:     return F("LEFT");
    case TURN_ACTION::RIGHT:    return F("RIGHT");
    case TURN_ACTION::AROUND:   return F("AROUND");
    case TURN_ACTION::UNKNOWN:  return F("UNKNOWN");
    default:                    return F("?");
    }
}

inline const __FlashStringHelper* directionToString(DIRECTIONS direction){
    switch (direction)
    {
    case DIRECTIONS::NORTH: return F("NORTH");
    case DIRECTIONS::EAST:  return F("EAST");
    case DIRECTIONS::SOUTH: return F("SOUTH");
    case DIRECTIONS::WEST:  return F("WEST");
    default:                return F("?");
    }
}

inline DIRECTIONS leftOf(DIRECTIONS direction) {
  switch (direction) {
    case DIRECTIONS::NORTH: return DIRECTIONS::WEST;
    case DIRECTIONS::WEST:  return DIRECTIONS::SOUTH;
    case DIRECTIONS::SOUTH: return DIRECTIONS::EAST;
    case DIRECTIONS::EAST:  return DIRECTIONS::NORTH;
  }
  return direction;
}

inline DIRECTIONS rightOf(DIRECTIONS direction) {
  switch (direction) {
    case DIRECTIONS::NORTH: return DIRECTIONS::EAST;
    case DIRECTIONS::EAST:  return DIRECTIONS::SOUTH;
    case DIRECTIONS::SOUTH: return DIRECTIONS::WEST;
    case DIRECTIONS::WEST:  return DIRECTIONS::NORTH;
  }
  return direction;
}

inline TURN_ACTION relativeTurn(DIRECTIONS heading, DIRECTIONS desired) {
  if (desired == heading)          return TURN_ACTION::STRAIGHT;
  if (desired == leftOf(heading))  return TURN_ACTION::LEFT;
  if (desired == rightOf(heading)) return TURN_ACTION::RIGHT;
  return TURN_ACTION::AROUND;
}

inline DIRECTIONS newHeadingAfterAppliedTurnAction(DIRECTIONS heading, TURN_ACTION turnAction){
  switch (turnAction) {
    case TURN_ACTION::LEFT:     return leftOf(heading);
    case TURN_ACTION::RIGHT:    return rightOf(heading);
    case TURN_ACTION::AROUND:   return leftOf(leftOf(heading));
    
    case TURN_ACTION::STRAIGHT:
    case TURN_ACTION::UNKNOWN:
    default:                    return heading;
  }
}

class Cell {
public:
    constexpr Cell() : flags_(0), nextDirToExit_(DIRECTIONS::NORTH) {}
 
    constexpr Cell(bool wallN, bool wallE, bool wallS, bool wallW,
                   bool lineN, bool lineE, bool lineS, bool lineW,
                   DIRECTIONS nextDirToExit)
        : flags_(uint8_t((wallN << 0) | (wallE << 1) | (wallS << 2) | (wallW << 3) |
                         (lineN << 4) | (lineE << 5) | (lineS << 6) | (lineW << 7))),
          nextDirToExit_(nextDirToExit) {}
 
    uint8_t flags() const { return flags_; }
 
    bool hasWall(DIRECTIONS d) const { return flags_ & wallBit(d); }
    bool hasLine(DIRECTIONS d) const { return flags_ & lineBit(d); }
    void setWall(DIRECTIONS d, bool on = true) { setBit(wallBit(d), on); }
    void setLine(DIRECTIONS d, bool on = true) { setBit(lineBit(d), on); }
 
    DIRECTIONS nextDirToExit() const { return nextDirToExit_; }
    void setNextDirToExit(DIRECTIONS d) { nextDirToExit_ = d; }
 
    uint8_t walls() const { return flags_ & 0x0F; }   // all 4 wall bits
    uint8_t lines() const { return flags_ >> 4; }     // all 4 line bits
 
private:
    uint8_t    flags_;          // bits 0-3: walls N,E,S,W | bits 4-7: lines N,E,S,W
    DIRECTIONS nextDirToExit_;  // first step of the shortest route to the exit
 
    static uint8_t wallBit(DIRECTIONS d) { return uint8_t(1u << static_cast<uint8_t>(d)); }
    static uint8_t lineBit(DIRECTIONS d) { return uint8_t(1u << (static_cast<uint8_t>(d) + 4)); }
 
    void setBit(uint8_t bit, bool on) {
        if (on) flags_ |= bit;
        else    flags_ &= uint8_t(~bit);
    }
};