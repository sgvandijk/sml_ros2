# Sent whenever the active states change

# When they changed
std_msgs/Header header

# Name of the state machine's transition table, e.g. "Delivery"
string machine

# The active state of each parallel region; a machine without them has one.
# A nested state comes after the composite states it is in, e.g.
# ["Operating/Navigating", "BatteryOk"]. Empty when the machine has been reset.
string[] active_states

# How each active state was entered, composite states included and before the
# states in them
StateEntry[] entries

# Last event that a transition handled by then; empty if none yet
string last_event
