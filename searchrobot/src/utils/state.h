enum class STATE{
    FOLLOWING,
    EXAMING,
    TURNING,
    RECOVERING,
    CALIBRATING,
    STOPPED,
    UNKNOWN,
};

STATE stateGetState();

void stateSetState(STATE newState);

char* stateStateToString(STATE state);

