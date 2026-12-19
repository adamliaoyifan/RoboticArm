# One receipt per stop request. stamp is the host acquisition time of
# the GrpStop return (or exception), before standstill verification.
builtin_interfaces/Time stamp
string source_instance
string goal_id
uint64 request_sequence
# -1 if no return code was received.
int32 stop_return_code
bool robot_state_valid
bool moving
bool estop
bool safety_guard
bool standstill_confirmed
bool stop_confirmed
bool fault_latched
string reason
