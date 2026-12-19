#include "cell.h"

__attribute__((noinline)) const __FlashStringHelper* turnActionToString(TURN_ACTION turnAction){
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

__attribute__((noinline)) const __FlashStringHelper* directionToString(DIRECTIONS direction){
    switch (direction)
    {
    case DIRECTIONS::NORTH: return F("NORTH");
    case DIRECTIONS::EAST:  return F("EAST");
    case DIRECTIONS::SOUTH: return F("SOUTH");
    case DIRECTIONS::WEST:  return F("WEST");
    default:                return F("?");
    }
}
