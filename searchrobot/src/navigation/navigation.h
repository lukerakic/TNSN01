#ifndef NAVIGATION_H
#define NAVIGATION_H
 
#include <Arduino.h>

enum class NAVIGATION_STATE
{
  FOLLOWING,
  TURNING,
  EXPLORING,
  RECOVERING,
  STOPPED
};

const char* navigationStateName(NAVIGATION_STATE state);

void navigationReset();
 
void navigationUpdate();

NAVIGATION_STATE navigationGetState();
 
#endif