# Sent whenever the active states change

# When they changed
std_msgs/Header header

# Name of the state machine's transition table, e.g. "Delivery"
string machine

# One path per region; a machine without parallel regions has one, e.g.
# [["Operating", "Navigating"], ["BatteryOk"]]
# Empty when the machine has been reset
StatePath[] active_states

# Last event that a transition handled by then; empty if none yet
string last_event
